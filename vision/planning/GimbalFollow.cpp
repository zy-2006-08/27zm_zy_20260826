#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"

namespace auto_aim
{
  void Planner::follow_target(Plan & plan, const Target & target, const Eigen::Vector2d & yaw_pitch)
  {
    // 高速时直接取本次瞄准角，避免 MPC 在高度跳变时产生前馈脉冲。
    const bool high_spin_plan = is_high_spin(target);
    if (high_spin_plan)
    {
      plan.yaw = yaw_pitch(0);
      plan.yaw_vel = 0;
      plan.yaw_acc = 0;
      // ★2026-10-08 高速反陀螺 + 平移: yaw 速度前馈 = 车中心方位角速度(yaml high_spin_center_vel_ff, 缺省关)。
      //   【现象】实车 17-54-52 边转边平移, 往左平移开火 22~42%, 往右平移 1~8%, 两边转速估计一样(~2.9), 都在高速档。
      //   【原因】这里前馈固定 0, 电控只能靠位置误差追平移, 云台落后指令 ~80ms(车速 1.2+ 时 ~2 度);
      //   靶车的板在视野里从右往左扫, 锁定的板过正中再往左 leaving_angle(20 度)就换下一块:
      //   往左平移云台落在右边, 板扫过来正好经过云台; 往右平移云台落在左边, 板走不到就换板了,
      //   回放: 往右时换板前一刻板离云台还差 1.5 度。转向反过来时, 打不出的就是往左。
      //   【做法】把车中心的方位角速度告诉电控。它只和整车平移有关, 和 MPC/换板无关,
      //   实车逐帧跳变最大 2.6 deg/s, 不会像 MPC 前馈那样换板时冲 100+ deg/s。
      //   车速 < high_spin_center_ff_min_speed 时不发: 原地高速小陀螺(车速 ~0.15)完全原行为。
      if (high_spin_center_vel_ff_)
      {
        const auto xh = target.ekf_x();
        const double r2h = xh(0) * xh(0) + xh(2) * xh(2);
        if (r2h > 0.04 && std::hypot(xh(1), xh(3)) >= high_spin_center_ff_min_speed_)
        {
          double w = (xh(0) * xh(3) - xh(2) * xh(1)) / r2h;  // rad/s, 车中心方位角速度
          if (low_speed_yaw_vel_limit_ > 0.0 && std::abs(w) > low_speed_yaw_vel_limit_)
            w = std::copysign(low_speed_yaw_vel_limit_, w);
          plan.yaw_vel = w;
        }
      }
      plan.pitch = yaw_pitch(1);
      plan.pitch_vel = 0;
      plan.pitch_acc = 0;
    }

    // 低速换板时限制单次指令跳变，失去目标超过 0.2s 后重新初始化。
    if (!high_spin_plan)
    {
      const auto now_t = now();
      // 超过 0.2s 没调用(丢目标/没控制)就重新初始化, 直接用当前指令, 不做限幅。
      if (!yaw_command_initialized_ || tools::delta_time(now_t, last_yaw_command_t_) > 0.2)
      {
        last_yaw_command_ = plan.yaw;
        yaw_command_initialized_ = true;
        yaw_switch_state_init_ = false;
      }
      // ★2026-10-07 第二版: 开关打开时, 目标在转(|vyaw| >= low_speed_yaw_spin_vyaw)就完全走 A 版。
      //   【原因】第一版慢速小陀螺也放开了, 实车 17-01-40: 每次换板 MPC 速度前馈冲到 100~176 deg/s,
      //   云台来回抖, 慢速段开火 0%。A 版每周期限幅时顺带把前馈清零, 所以不抖。
      //   换板频率区分不了(平移时 EKF 也频繁换板, 31~58% 周期), 只能用转速, 平移时约 14% 周期被误判成在转,
      //   误判时退回 A 版(稍慢, 但不抖)。转速掉到阈值以下要持续 low_speed_yaw_spin_hold 秒才放开, 防止来回切。
      bool spin_mode = !low_speed_yaw_limit_switch_only_;
      if (low_speed_yaw_limit_switch_only_)
      {
        const double vyaw_abs = std::abs(target.ekf_x()(7));
        if (vyaw_abs >= low_speed_yaw_spin_vyaw_) last_spin_seen_t_ = now_t;
        spin_mode = tools::delta_time(now_t, last_spin_seen_t_) < low_speed_yaw_spin_hold_;
        if (spin_mode) yaw_switch_state_init_ = false;  // 下次放开时从当前指令开始慢慢追, 不跳
      }
      // ★2026-10-07 限幅加上"车中心方位角本周期的变化"(yaml low_speed_yaw_step_follow_center, 缺省关 = A 版)。
      //   【原因】实车 14-59-23: 快速平移(1~1.6m/s)时 EKF 转速被带偏到 0.3~0.9, 进了上面的 A 版限幅,
      //   指令被钉在 0.05 度/周期 = 8.9 deg/s, 板却在以 40~60 deg/s 移动, 1 秒内落后十几度, 板出画面丢目标。
      //   28 次丢目标里 10 次是板从画面边上出去的, 出去前指令都卡在 8.9 deg/s。
      //   【做法】每周期允许的变化 = step_limit + |车中心方位角本周期的变化|:
      //   平移带来的方位变化直接放行, 换板跳变(车中心不动、板跳)照样只走 step_limit。
      //   原地小陀螺车中心基本不动, 和 A 版几乎一样。
      // 第二版: 不用车中心位置的逐周期差分(位置估计每周期在跳, 慢速小陀螺时把限幅放开了, 前馈峰值 52 -> 106 deg/s),
      //   改用 EKF 车中心速度的横向分量算方位角速度 x 周期时长, 而且只在车速 >= low_speed_yaw_follow_min_speed 时生效。
      //   原地/慢速小陀螺车速 < 0.5m/s, 完全是 A 版。
      const auto xc = target.ekf_x();
      double center_step = 0.0;
      const double c_r2 = xc(0) * xc(0) + xc(2) * xc(2);
      const double c_speed = std::hypot(xc(1), xc(3));
      //   注: 这里故意不加 !spin_mode。center_step 只放宽位置限幅, 不发速度前馈, 不会引起抖;
      //   而平移时约 14% 的周期 EKF 转速被带偏到 0.6 以上误判成 spin_mode,
      //   加上之后回放 13-50-38 平移开火 70.4% -> 50.6%, 14-59-23 84.4% -> 72.8%。
      if (low_speed_yaw_step_follow_center_ && c_r2 > 0.04 && c_speed >= low_speed_yaw_follow_min_speed_)
      {
        const double az_rate = (xc(0) * xc(3) - xc(2) * xc(1)) / c_r2;  // rad/s, 车中心方位角变化率
        const double dt_cyc = std::clamp(tools::delta_time(now_t, last_yaw_command_t_), 0.0, 0.02);
        // 只放宽"跟车中心同方向"的那一边: 反方向的抖动/换板回跳照样只走 step_limit。
        //   回放 14-37-44(边平移边慢转): 两边都放宽时指令来回锯齿, 前馈冲到 106 deg/s。
        const double want = tools::limit_rad(plan.yaw - last_yaw_command_);
        if (want * az_rate > 0.0) center_step = std::abs(az_rate) * dt_cyc * low_speed_yaw_follow_gain_;
      }
      // ★2026-10-08 限幅生效时, 前馈改成"指令自己的角速度"而不是 0(yaml low_speed_yaw_vel_follow_cmd, 缺省关)。
      //   【原因】电控 SMC 里 d_error = 实际角速度 - 目标角速度, 前馈给 0 等于告诉电控"目标是静止的",
      //   电控只能靠位置误差积累驱动, 必然稳态落后。实车 15-51-18: 视觉发的 yaw 前馈 63.8% 的周期是 0,
      //   平均只有 2.5 deg/s, 而平移时板实际在以 20~30 deg/s 移动。
      //   【做法】被限幅那一周期, 指令实际走了 step 度, 用时 dt, 所以指令自己的角速度就是 step/dt。
      //   发这个值既和指令一致(不会像 MPC 原始前馈那样位置被限住还猛推), 又不会让电控以为目标静止。
      //   只在"车真的在平移"(车速 >= low_speed_yaw_follow_min_speed)时生效: 原地/慢速小陀螺车速 < 0.5m/s,
      //   前馈照旧清零, 和 A 版一样不抖。
      //   ★2026-10-08 同上, 必须同时 !spin_mode。原来只看车速, 边转边平移时前馈照发:
      //   实车 17-00-08 慢速段车速 >= 0.5 的周期占 59%, 这些周期 100% 发了前馈(平均 25 deg/s),
      //   改之前(16-19-05)只有 0.6; 云台逐周期动 0.34 -> 2.12 度, 顺向开火 0.4%。
      //   10-06 已验证: 慢速小陀螺收到速度前馈就来回抖, 所以 A 版限幅时要顺带清零。
      const bool vel_ff_ok = low_speed_yaw_vel_follow_cmd_ && !spin_mode &&
                             c_speed >= low_speed_yaw_follow_min_speed_;
      const double vel_dt = std::clamp(tools::delta_time(now_t, last_yaw_command_t_), 0.003, 0.02);
      auto cmd_vel_ff = [&](double step_rad, double sign) {
        double w = step_rad / vel_dt;
        if (low_speed_yaw_vel_limit_ > 0.0 && w > low_speed_yaw_vel_limit_) w = low_speed_yaw_vel_limit_;
        return std::copysign(w, sign);
      };
      if (spin_mode)
      {
        // A 版原行为: 每周期都限幅
        const double yaw_delta = tools::limit_rad(plan.yaw - last_yaw_command_);
        if (std::abs(yaw_delta) > low_speed_yaw_step_limit_ + center_step)
        {
          const double step = low_speed_yaw_step_limit_ + center_step;
          plan.yaw = tools::limit_rad(last_yaw_command_ + std::copysign(step, yaw_delta));
          plan.yaw_vel = vel_ff_ok ? cmd_vel_ff(step, yaw_delta) : 0.0;
          plan.yaw_acc = 0.0;
        }
        // 放宽生效的周期没被限住时, MPC 前馈会直接放出去; 和放开路径一样限到 low_speed_yaw_vel_limit。
        //   回放 14-37-44: 不限时慢速段前馈峰值 52 -> 91 deg/s。
        if (center_step > 0.0 && low_speed_yaw_vel_limit_ > 0.0 && std::abs(plan.yaw_vel) > low_speed_yaw_vel_limit_)
          plan.yaw_vel = std::copysign(low_speed_yaw_vel_limit_, plan.yaw_vel);
      }
      else
      {
        // ★2026-10-07 只在换板时限幅(yaml low_speed_yaw_limit_switch_only, 缺省关)。
        //   【原因】A 版每周期都限 0.05 度, 纯平移时 78~91% 的周期被限住, 指令落后 10~17 度, 打不中。
        //   按"单周期变化 > 0.5 度才限"也不行: 急刹/急起时 EKF 速度修正会让瞄准角单周期跳 1~9 度,
        //   和换板跳变一样大, 会被误限(回放: 急刹段 13~28% 周期落后 > 1 度)。
        //   【做法】不看幅度大小, 看"是不是真的换了板"。本周期或上一周期出现下面任一信号算换板:
        //     1. EKF 匹配的板 last_id 变了
        //     2. aim_point 瞄的板变了(瞄准板朝向单周期变 > 30 度, 和 check_fire 的 armor_switched 同一判据)
        //     3. EKF 重建(update_count_ 变小)
        //   换板且跳变 > low_speed_yaw_switch_jump_deg: 从旧指令开始按 low_speed_yaw_step_limit 追, 并清前馈。
        //   追赶期间每周期最多走"原始瞄准角本周期的变化 + step_limit", 既跟住平移又慢慢追平, 差值不累加。
        //   没换板: 指令 = 原始瞄准角, 不限幅, 前馈不动。
        const double raw_yaw = plan.yaw;
        const double aim_armor_yaw = debug_xyza(3);  // 上面 aim_point(target_now) 刚写入, 本周期瞄准的板朝向
        if (!yaw_switch_state_init_)
        {
          last_raw_yaw_ = raw_yaw;
          last_aim_armor_yaw_ = aim_armor_yaw;
          last_target_id_ = target.last_id;
          last_update_count_ = target.update_count_;
          last_switch_signal_ = false;
          // 刚从 A 版(在转)切过来时, 指令可能还落后原始瞄准角, 从当前指令慢慢追, 不一步跳过去
          yaw_catching_up_ = std::abs(tools::limit_rad(raw_yaw - last_yaw_command_)) > low_speed_yaw_step_limit_;
          yaw_switch_state_init_ = true;
        }
        const bool sig_id = target.last_id != last_target_id_;
        const bool sig_aim = std::abs(tools::limit_rad(aim_armor_yaw - last_aim_armor_yaw_)) > 30. / 57.3;
        const bool sig_rebuild = target.update_count_ < last_update_count_;
        const bool sig_now = sig_id || sig_aim || sig_rebuild;
        const double raw_delta = tools::limit_rad(raw_yaw - last_raw_yaw_);
        const bool switch_jump = (sig_now || last_switch_signal_) && std::abs(raw_delta) > low_speed_yaw_switch_jump_;
        if (switch_jump) yaw_catching_up_ = true;

        if (yaw_catching_up_)
        {
          // 换板跳变那一周期只走 step_limit; 之后跟上原始瞄准角的变化再多追 step_limit
          const double step = switch_jump ? low_speed_yaw_step_limit_ : std::abs(raw_delta) + low_speed_yaw_step_limit_;
          const double err = tools::limit_rad(raw_yaw - last_yaw_command_);
          if (std::abs(err) > step)
          {
            plan.yaw = tools::limit_rad(last_yaw_command_ + std::copysign(step, err));
            plan.yaw_vel = vel_ff_ok ? cmd_vel_ff(step, err) : 0.0;
            plan.yaw_acc = 0.0;
          }
          else
          {
            yaw_catching_up_ = false;  // 已追平, 本周期直接用原始瞄准角
          }
        }
        // 保险: yaw 速度前馈限幅。平移时实车前馈 25~55 deg/s, 换板尖峰 100~176 deg/s。
        //   万一转速判断漏掉, 也不会被一下猛推。只作用在放开的这条路径, A 版路径不变。
        if (low_speed_yaw_vel_limit_ > 0.0 && std::abs(plan.yaw_vel) > low_speed_yaw_vel_limit_)
          plan.yaw_vel = std::copysign(low_speed_yaw_vel_limit_, plan.yaw_vel);

        last_raw_yaw_ = raw_yaw;
        last_aim_armor_yaw_ = aim_armor_yaw;
        last_target_id_ = target.last_id;
        last_update_count_ = target.update_count_;
        last_switch_signal_ = sig_now;
      }
      last_yaw_command_ = plan.yaw;
      last_yaw_command_t_ = now_t;
    }
    else
    {
      yaw_command_initialized_ = false;
      yaw_switch_state_init_ = false;
    }
  }

  void Planner::check_outpost(Plan & plan, const Target & target)
  {
    if (target.name == ArmorName::outpost)
    {
      // 原判据看垂直速度和更新次数，不是固定的等待时间。
      outpost_ready_ = !(target.ekf_x()(5) > 0.09 || target.update_count_ < 500);

      if (!outpost_ready_)
      {
        const auto fallback = outpost_aim(target, 100000);
        plan.yaw = fallback(0);
        plan.yaw_vel = 0;
        plan.yaw_acc = 0;

        plan.pitch = fallback(1);
        plan.pitch_vel = 0;
        plan.pitch_acc = 0;
      }
    }
  }
}
