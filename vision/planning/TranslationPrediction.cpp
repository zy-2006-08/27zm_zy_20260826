#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"

namespace auto_aim
{
  void Planner::correct_translation(Target & target, double flight_time)
  {
    // ★2026-10-07 平移时用"直接拟合最近观测"修正预测(yaml obs_fit_enable, 缺省关)。
    //   【原因】EKF 是匀速模型, 起步/加速时车速估计慢半拍, 预测落后。离线评估(9 份平移日志, 预测 0.1s 后):
    //     起步加速 EKF 偏差 -0.76 度 / 误差 0.85 度(40% 超过 1 度); 二阶拟合 -0.03 / 0.23(1.4%)
    //     匀速     EKF -0.37 / 0.48; 二阶拟合 +0.03 / 0.20      减速 EKF +0.13 / 0.80; 二阶拟合 +0.18 / 0.33
    //   【做法】target.obs_hist = 同一块板最近的原始观测位置(换板清空)。对 x、y 各做 obs_fit_order 阶最小二乘
    //   (窗口 obs_fit_window 秒), 外推到"本次瞄准对应的时刻"(target 的预测时刻 + 已预测的飞行时间),
    //   得到板的位置和速度, 和 EKF 预测的同一块板比, 差值整体加到车中心位置和速度上。
    //   只在平移(没在转、车速 >= trans_fire_speed)用; 修正量限 obs_fit_max_shift 米, 观测不够就不修。
    //   小陀螺/静止完全不走这里。
    debug_obs_fit_used_ = false;
    fire_raw_speed_valid_ = false;
    if (obs_fit_enable_)
    {
      const auto xf = target.ekf_x();
      fire_raw_speed_ = std::hypot(xf[1], xf[3]);
      fire_raw_speed_valid_ = true;
      const bool spinning = is_high_spin(target) || std::abs(xf[7]) >= low_speed_yaw_spin_vyaw_;
      const auto & oh = target.obs_hist;
      const auto al = target.armor_xyza_list();
      const int id = (target.last_id >= 0 && target.last_id < static_cast<int>(al.size())) ? target.last_id : -1;
      // 第二版: 本周期算出的"原始修正量"(不适用时为 0)先低通, 再加到 target 上, 不让瞄准点每帧乱跳。
      //   第一版回放: 修正量每周期跳, 指令每周期变化 0.09 -> 0.13 度, 云台跟不上, 匀速开火 70% -> 30%。
      Eigen::Vector2d raw_shift = Eigen::Vector2d::Zero(), raw_dv = Eigen::Vector2d::Zero();
      bool raw_ok = false;
      if (!spinning && id >= 0 && std::hypot(xf[1], xf[3]) >= trans_fire_speed_ && oh.size() >= 6)
      {
        const auto t_last = oh.back().t;
        size_t lo = oh.size() - 1;
        while (lo > 0 && tools::delta_time(t_last, oh[lo - 1].t) <= obs_fit_window_) lo--;
        const int n = static_cast<int>(oh.size() - lo);
        const double span = tools::delta_time(t_last, oh[lo].t);
        const int order = obs_fit_order_;
        if (n >= order + 4 && span >= 0.6 * obs_fit_window_)
        {
          Eigen::MatrixXd A(n, order + 1);
          Eigen::MatrixXd b(n, 2);
          for (int i = 0; i < n; i++)
          {
            const double dt = tools::delta_time(oh[lo + i].t, t_last);
            for (int p = 0; p <= order; p++) A(i, p) = std::pow(dt, p);
            b(i, 0) = oh[lo + i].x;
            b(i, 1) = oh[lo + i].y;
          }
          const Eigen::MatrixXd c = A.colPivHouseholderQr().solve(b);
          const double d = tools::delta_time(target.last_obs_t(), t_last) + flight_time;  // 从最后一帧观测到瞄准时刻
          Eigen::Vector2d pos = Eigen::Vector2d::Zero(), vel = Eigen::Vector2d::Zero();
          for (int p = 0; p <= order; p++)
          {
            pos += c.row(p).transpose() * std::pow(d, p);
            if (p >= 1) vel += c.row(p).transpose() * (p * std::pow(d, p - 1));
          }
          Eigen::Vector2d shift = pos - Eigen::Vector2d(al[id](0), al[id](1));
          if (obs_fit_vel_only_)
          {
            // 第三版(只修速度): 位置还用 EKF 的, 只把"拟合出的速度/加速度"换进来:
            //   shift = (v_fit(现在) - v_ekf) * T + 0.5 * a_fit * T^2
            //   第二版诊断: 直接用拟合位置时, 原始修正量每周期跳 22mm(二阶外推放大了观测噪声), 云台跟不上;
            //   位置截距是噪声大头, 速度/加速度要平稳得多。
            const double d_now = tools::delta_time(target.last_obs_t(), t_last);
            Eigen::Vector2d v_now = Eigen::Vector2d::Zero(), acc = Eigen::Vector2d::Zero();
            for (int p = 1; p <= order; p++) v_now += c.row(p).transpose() * (p * std::pow(d_now, p - 1));
            if (order >= 2) acc = 2.0 * c.row(2).transpose();
            shift = (v_now - Eigen::Vector2d(xf[1], xf[3])) * flight_time + 0.5 * acc * flight_time * flight_time;
          }
          if (shift.norm() <= obs_fit_max_shift_)
          {
            Eigen::Vector2d dv = vel - Eigen::Vector2d(xf[1], xf[3]);
            if (dv.norm() > obs_fit_max_dv_) dv *= obs_fit_max_dv_ / dv.norm();
            raw_shift = shift * obs_fit_blend_;
            raw_dv = dv * obs_fit_blend_;
            raw_ok = true;
          }
        }
      }
      // 低通: 丢目标/换板(obs_hist 被清空)时直接清零; 不适用时朝 0 衰减, 进出平移不会一下跳
      const auto now_f = now();
      const double dtf = tools::delta_time(now_f, obs_fit_last_t_);
      obs_fit_last_t_ = now_f;
      if (spinning || dtf > 0.2 || oh.size() < 2 || id != obs_fit_last_id_)
      {
        // 在转 / 丢目标 / 换板: 立刻清零, 小陀螺完全不受影响
        obs_fit_shift_f_.setZero();
        obs_fit_dv_f_.setZero();
      }
      else
      {
        // 自适应平滑: 修正量变化小(抖动) -> 用 obs_fit_smooth_tau 平滑; 变化大(真在加减速) -> 立刻跟上。
        //   回放: 固定平滑时匀速开火回来了, 但减速变准差(误差 1.19 -> 1.7 度); 所以大变化不平滑。
        double a = obs_fit_smooth_tau_ > 0.0 ? dtf / (obs_fit_smooth_tau_ + dtf) : 1.0;
        if (obs_fit_fast_thr_ > 0.0 && (raw_shift - obs_fit_shift_f_).norm() > obs_fit_fast_thr_) a = 1.0;
        obs_fit_shift_f_ += a * (raw_shift - obs_fit_shift_f_);
        obs_fit_dv_f_ += a * (raw_dv - obs_fit_dv_f_);
      }
      obs_fit_last_id_ = id;
      debug_obs_fit_raw_ok_ = raw_ok;
      debug_obs_fit_raw_ = raw_shift;
      debug_obs_fit_applied_ = obs_fit_shift_f_;
      if (obs_fit_shift_f_.norm() > 1e-6 || obs_fit_dv_f_.norm() > 1e-6)
      {
        target.shift_center(obs_fit_shift_f_.x(), obs_fit_shift_f_.y(), obs_fit_dv_f_.x(), obs_fit_dv_f_.y());
        debug_obs_fit_used_ = true;
      }
    }

    //   【做法】用 EKF 车中心速度 trans_accel_window 秒的差分估加速度, 乘 gain(EKF 速度本身滞后, 差分偏小),
    //   限幅 trans_accel_max, 然后车中心位置 += 0.5*a*T^2、速度 += a*T。
    //   T = 已预测的时间(弹丸飞行时间) + trans_accel_extra_time(补云台跟随)。
    //   只在平移(不在转: |vyaw| < low_speed_yaw_spin_vyaw 且不是高速打法)时用, 小陀螺完全不受影响。
    if (trans_accel_gain_ > 0.0)
    {
      const auto now_a = now();
      const auto xa = target.ekf_x();
      if (tools::delta_time(now_a, trans_accel_last_t_) > 0.2) trans_accel_hist_.clear();
      trans_accel_last_t_ = now_a;
      trans_accel_hist_.push_back({now_a, Eigen::Vector2d(xa[1], xa[3])});
      while (trans_accel_hist_.size() > 1 &&
             tools::delta_time(now_a, trans_accel_hist_.front().first) > trans_accel_window_)
        trans_accel_hist_.pop_front();
      const bool spinning = is_high_spin(target) || std::abs(xa[7]) >= low_speed_yaw_spin_vyaw_;
      const double dta = tools::delta_time(now_a, trans_accel_hist_.front().first);
      const Eigen::Vector2d vel(xa[1], xa[3]);
      // 第二版: 只补"沿着运动方向在变快"的那部分, 且加速度超过死区才补。
      //   第一版回放: 静止/匀速时 EKF 车速的噪声被差分放大, 瞄准点乱跳, 静止开火掉了 1~10%;
      //   减速时也补(提前量变小), 减速段开火掉一半。减速本来有急刹规则管, 这里不碰。
      if (!spinning && dta > 0.5 * trans_accel_window_ && vel.norm() >= trans_fire_speed_)
      {
        const Eigen::Vector2d dir = vel.normalized();
        const double a_raw = (vel - trans_accel_hist_.front().second).dot(dir) / dta;  // 沿运动方向, >0 = 在变快
        double a_par = (a_raw > trans_accel_deadzone_) ? (a_raw - trans_accel_deadzone_) * trans_accel_gain_ : 0.0;
        a_par = std::min(a_par, trans_accel_max_);
        Eigen::Vector2d a = a_par * dir;
        const double T = flight_time + trans_accel_extra_time_;
        target.apply_center_accel(a.x(), a.y(), T);
        debug_trans_accel_ = a;
      }
      else
      {
        debug_trans_accel_.setZero();
      }
    }
  }
}
