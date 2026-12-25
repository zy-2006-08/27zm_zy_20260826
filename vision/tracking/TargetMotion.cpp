#include "TargetMotion.hpp"

#include <cmath>
#include <numeric>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

// 物理常量定义
constexpr double TOWER_ARMOR_DH = 0.10;   // 前哨站两个装甲板之间的标准高低差(m)
constexpr double TOWER_ARMOR_DTB = 0.16;  // 前哨装甲大跳变阈值(m)
constexpr double TOWER_ARMOR_XTB = 0.05;  // 前哨装甲小跳变阈值(m)

namespace auto_aim
{
  Target::Target(const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num, Eigen::VectorXd P0_dig)
  : name(armor.name), armor_type(armor.type), armor_num_(armor_num), t_(t), last_update_t_(t)
  {
    auto r = radius;
    const Eigen::VectorXd & xyz = armor.xyz_in_world;
    const Eigen::VectorXd & ypr = armor.ypr_in_world;

    // 根据当前装甲板位置和半径，反推旋转中心的坐标
    auto center_x = xyz[0] + r * std::cos(ypr[0]);
    auto center_y = xyz[1] + r * std::sin(ypr[0]);
    auto center_z = xyz[2];

    if (name == ArmorName::outpost)
    {
      tower_armor_hs[0].first = true;       // 标记 0 号位已成功初始化
      tower_armor_hs[0].second = center_z;  // 记录真实高度
    }


    // ==========================================
    // EKF 11维状态向量定义:
    // [0]x, [1]vx, [2]y, [3]vy, [4]z, [5]vz,
    // [6]yaw(偏航角), [7]vyaw(自转角速度),
    // [8]r(基础半径), [9]r_(半径补偿量), [10]z_(高度补偿量)
    // ==========================================
    Eigen::VectorXd x0 = Eigen::VectorXd::Zero(11);

    // 如果是前哨站，将 z_ (x[10]) 的初始值设为物理理论值
    double initial_dz = (name == ArmorName::outpost) ? TOWER_ARMOR_DH : 0.0;

    x0 << center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, 0, initial_dz;

    Eigen::MatrixXd P0 = P0_dig.asDiagonal();

    // 自定义状态加法，确保角度(Yaw)在 -PI 到 PI 之间
    auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
      Eigen::VectorXd c = a + b;
      c[6] = tools::limit_rad(c[6]);
      return c;
    };

    ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);
  }

  // 预测：从上一次的状态推算到指定时刻，还没有用新一帧的观测修正。
  void Target::predict(std::chrono::steady_clock::time_point t)
  {
    auto dt = tools::delta_time(t, t_);
    predict(dt);
    t_ = t;
  }

  void Target::predict(double dt)
  {
    auto q = noise;
    if (name == ArmorName::outpost)
    {
      if (!is_converged_ && update_count_ > 10 && !diverged()) is_converged_ = true;
      q.trans_q = is_converged_ ? 0.1 : 20.;
      q.vyaw_q = 0.1;
      if (is_converged_ && std::abs(ekf_.x[7]) > 2) ekf_.x[7] = ekf_.x[7] > 0 ? 2.51 : -2.51;
    }

    // x、y、z、yaw 各自与速度组成一个匀速预测块。
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(11, 11);
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(11, 11);
    for (int i : {0, 2, 4, 6})
    {
      const double variance = i == 6 ? q.vyaw_q : q.trans_q;
      F(i, i + 1) = dt;
      Q(i, i) = dt3 * dt / 4 * variance;
      Q(i, i + 1) = Q(i + 1, i) = dt3 / 2 * variance;
      Q(i + 1, i + 1) = dt2 * variance;
    }

    auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
      Eigen::VectorXd x_prior = F * x;
      x_prior[6] = tools::limit_rad(x_prior[6]);
      return x_prior;
    };

    ekf_.predict(F, Q, f);
  }

  Eigen::Vector4d Target::predicted_observation(const Eigen::VectorXd & x, int id) const
  {
    const auto ypd = tools::xyz2ypd(h_armor_xyz(x, id));
    return {ypd[0], ypd[1], ypd[2], tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_)};
  }

  // 关联和 EKF 更新共用同一观测模型，距离以外的三项都是角度。
  static Eigen::VectorXd residual(const Eigen::VectorXd & z, const Eigen::VectorXd & predicted)
  {
    Eigen::VectorXd y = z - predicted;
    for (int i : {0, 1, 3}) y[i] = tools::limit_rad(y[i]);
    return y;
  }

  static bool valid_geometry(double r, double l, double dz)
  {
    return r > 0.05 && r < 0.5 && l > 0.05 && l < 0.5 && std::abs(dz) < 0.3;
  }

  void Target::update(const Armor & armor, const Armor * extra)
  {
    const auto & ypd = armor.ypd_in_world;
    const Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], armor.ypr_in_world[0]}};
    // 同一帧的关联与更新使用同一份观测噪声，包括换镜头保护。
    ++update_count_;
    const auto R = measurement_noise(armor);
    int id = 0;

    if (this->name == ArmorName::outpost)
    {
      // 【策略 A：前哨站专用】
      // 纯几何匹配(距离+复合角度)，绕开因高度阶梯跳变导致 EKF 协方差波动的干扰
      auto min_angle_error = 1e10;
      std::vector<std::pair<Eigen::Vector4d, int>> candidates;
      for (int i = 0; i < armor_num_; i++)
        candidates.emplace_back(predicted_observation(ekf_.x, i), i);

      // 角度误差相同时仍优先近板。
      std::sort(candidates.begin(), candidates.end(), [](const auto & a, const auto & b) {
        return a.first[2] < b.first[2];
      });

      // 只取最近的3个装甲板验证角度匹配度
      for (int i = 0; i < 3; i++)
      {
        const auto & [predicted, index] = candidates[i];
        const double angle_error = std::abs(tools::limit_rad(z[3] - predicted[3])) +
                                   std::abs(tools::limit_rad(z[0] - predicted[0]));

        if (angle_error < min_angle_error)
        {
          id = index;
          min_angle_error = angle_error;
        }
      }
    }
    else
    {
      // 【策略 B：其他兵种通用】
      // 马氏距离匹配 + 迟滞防抖，有效应对平移带来的透视形变
      double best = 1e10, previous = 1e10;

      for (int i = 0; i < armor_num_; i++)
      {
        const auto y = residual(z, predicted_observation(ekf_.x, i));

        // 【马氏距离是什么】"考虑了不确定性的距离"。
        // 普通欧氏距离把每个方向一视同仁；马氏距离先用协方差 S 做归一化，
        // 于是"在本来就不确定的方向上差一点"惩罚小，"在很确定的方向上差一点"惩罚大。
        // 这正是我们要的：距离测不准，所以距离差一点可以容忍；角度测得准，角度差一点就很可疑。
        // S = H*P*H' + R 是"预测的不确定性 + 观测的不确定性"，即残差本该有多大的方差。
        Eigen::MatrixXd H = h_jacobian(ekf_.x, i);
        Eigen::MatrixXd S = H * ekf_.P * H.transpose() + R;

        const double distance = y.transpose() * S.inverse() * y;
        if (i == last_id) previous = distance;
        if (distance < best)
        {
          best = distance;
          id = i;
        }
      }

      // 4 自由度卡方 95% 门槛只决定是否偏向上一块板，不是观测剔除线。
      if (previous < 9.488 && best > previous - 1.0) id = last_id;
    }

    if (id != last_id)
    {
      if (name == ArmorName::outpost && tower_armor_hs_datas_ptr[last_id] > 0)
        tower_armor_hs[last_id] = {true, tower_armor_hs_datas[last_id] / tower_armor_hs_datas_ptr[last_id]};
    }

    // 累加当前块装甲板的高度特征
    if (name == ArmorName::outpost)
    {
      double a = 0.1;  // 互补滤波系数
      tower_armor_h = a * armor.xyz_in_world[2] + (1 - a) * last_tower_armor_h[id];

      tower_armor_hs_datas[id] += tower_armor_h;
      last_tower_armor_h[id] = tower_armor_h;
      tower_armor_hs_datas_ptr[id]++;

      // 历史高度数据保护机制，防止长时间追踪导致累加溢出
      if (tower_armor_hs_datas[id] > 10000)
      {
        tower_armor_hs_datas[id] = (tower_armor_hs_datas[id] / tower_armor_hs_datas_ptr[id]) * 600;
        tower_armor_hs_datas_ptr[id] = 600;
      }
    }

    last_id = id;

    auto h = [&](const Eigen::VectorXd & x) { return predicted_observation(x, id); };
    ekf_.update(z, h_jacobian(ekf_.x, id), R, h, residual);
    last_update_t_ = t_;

    if (!extra || armor_num_ != 4 || !armor.pose_valid || !extra->pose_valid || diverged() ||
        extra->color != armor.color || extra->name != name || extra->type != armor_type ||
        !extra->ypr_in_world.allFinite() || !extra->ypd_in_world.allFinite()) return;

    // 相邻板的内法线正交。板心差投影到两条法线上，必须能还原同一中心的两条合法半径。
    const double turn = tools::limit_rad(extra->ypr_in_world[0] - z[3]);
    const int side = turn > 0 ? 1 : -1;
    if (std::abs(turn - side * CV_PI / 2) >= CV_PI / 4) return;
    const int neighbor = (id + side + 4) % 4;
    const double yaw = ekf_.x[6] + id * CV_PI / 2;
    const Eigen::Vector3d d = extra->xyz_in_world - armor.xyz_in_world;
    const double r = d.x() * std::cos(yaw) + d.y() * std::sin(yaw);
    const double l = side * (d.x() * std::sin(yaw) - d.y() * std::cos(yaw));
    if (!valid_geometry(r, l, d.z())) return;

    const auto predict_neighbor = [&](const Eigen::VectorXd & x) { return predicted_observation(x, neighbor); };
    const auto H = h_jacobian(ekf_.x, neighbor);
    const auto noise = measurement_noise(*extra);
    Eigen::Vector4d second;
    second << extra->ypd_in_world, extra->ypr_in_world[0];
    const Eigen::VectorXd y = residual(second, predict_neighbor(ekf_.x));
    const Eigen::MatrixXd S = H * ekf_.P * H.transpose() + noise;
    const double distance = y.dot(S.ldlt().solve(y));
    if (!(distance >= 0 && distance < 9.488)) return;

    // 副观测失败不污染主观测；主板 ID、时间和帧计数不变。
    auto next = ekf_;
    next.update(second, H, noise, predict_neighbor, residual, true);
    if (next.x.allFinite() && next.P.allFinite() && std::isfinite(next.last_nis) &&
        valid_geometry(next.x[8], next.x[8] + next.x[9], next.x[10])) ekf_ = std::move(next);
  }

  // 真正把观测喂进 EKF 的地方。观测量 z 是 4 维：(yaw方位角, pitch俯仰角, distance距离, 板朝向角)。
  //
  // 【为什么用球坐标而不是 xyz】相机的误差特性天生不均匀：测角度很准（像素位置精确），
  // 测距离很糙（靠装甲板在图上的大小反推，稍微识别偏一点距离就差不少）。
  // 用 (yaw,pitch,distance) 表示，就能在下面的 R 里分别给它们不同的信任度；
  // 如果用 xyz，这三个方向的误差会耦合在一起，没法这样区分对待。
  //
  // 【R 是什么】观测噪声矩阵，即"这次测量有多不可信"。和 Q 正好是一对：
  // R 小 = 信观测（跟得紧、抖）；R 大 = 信预测（平滑、滞后）。
  // 这里的 R 不是常数，而是按当前情况**启发式**算出来的（下面几行），这是本文件的一个特色：
  //   r2_azimuth / r2_pitch  角度观测，固定给 4e-3（很小 = 很信任，因为测角准）
  //   r2_angle               板朝向角的噪声，随距离增大而增大（越远，yaw 越不可信）
  //   r2_d                   距离噪声，随"板正面偏离视线的角度"增大而增大
  //                          —— 因为板越侧，PnP 解出的距离越不准，这符合物理直觉
  Eigen::MatrixXd Target::measurement_noise(const Armor & armor)
  {
    auto center_yaw = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
    auto delta_angle = tools::limit_rad(armor.ypr_in_world[0] - center_yaw);

    auto r2_azimuth = 4e-3;
    auto r2_pitch = 4e-3;
    auto r2_angle = log(std::abs(armor.ypd_in_world[2]) + 1) / 200 + 9e-2;
    auto r2_d = log(std::abs(delta_angle) + 1) + 1;

    const auto now = std::chrono::steady_clock::now();
    if (last_cam_is_short != cam_is_short)
    {
      cam_is_switch_time_point = now;
      last_cam_is_short = cam_is_short;
    }
    // 换镜头（长焦/短焦切换）后的 0.7 秒内，把噪声抬到极大（4e+4 相当于"这段观测基本别信"）。
    // 原因：切焦距瞬间视野和成像比例突变，那几帧的解算结果不可靠，若照常喂进 EKF 会把
    // 已经收敛的状态一把带飞。抬高 R 让滤波器这段时间主要靠预测撑过去。
    // update_count_ > 50 这个条件是说：只有已经跟了一阵子（状态可信）才需要这样保护，
    // 刚起手时本来就没什么可保的。
    if (update_count_ > 50 && tools::delta_time(now, cam_is_switch_time_point) < 0.7)
    {
      r2_azimuth = 4e+4;
      r2_angle *= 300;
      r2_d *= 300;
    }

    // R 是对角矩阵：认为四个观测量的误差互不相关（工程上的常见简化）
    Eigen::VectorXd R_dig{{r2_azimuth, r2_pitch, r2_d, r2_angle}};
    return R_dig.asDiagonal();
  }

  // 获取滤波器常引用
  const tools::ExtendedKalmanFilter & Target::ekf() const { return ekf_; }

  // 返回所有装甲板的预测四维状态 (X, Y, Z, Angle) 列表
  std::vector<Eigen::Vector4d> Target::armor_xyza_list() const
  {
    std::vector<Eigen::Vector4d> _armor_xyza_list;
    for (int i = 0; i < armor_num_; i++)
    {
      auto angle = tools::limit_rad(ekf_.x[6] + i * 2 * CV_PI / armor_num_);
      Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
      _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
    }
    return _armor_xyza_list;
  }

  // 检查滤波器半径是否发散
  bool Target::diverged() const
  {
    if (!ekf_.x.allFinite() || !ekf_.P.allFinite()) return true;
    // ★2026-09-27: 两层装甲板高度差 x[10] 也纳入发散判断。
    //   实测云台狂震后, 两层板的 id 奇偶被关联错, x[4] 与 x[10] 被拉开:
    //   两层瞄准高度从 0.12 / 0.25 变成 -0.08 / 0.52(x[10] 约 0.6, 真值约 0.13),
    //   而且之后不会自己恢复 —— 这就是"关自瞄后框框乱了"。
    //   原来只检查半径 r / l, 这种发散判不出来, tracker 永远不重建。
    //   阈值 0.3m: 正常平衡步兵/本靶标约 0.1~0.15, 前哨站 x[10]=0.10。
    return !valid_geometry(ekf_.x[8], ekf_.x[8] + ekf_.x[9], ekf_.x[10]);
  }

  int Target::outpost_height_step(int id) const
  {
    const double dz = tower_armor_hs[id].second - tower_armor_hs[0].second;
    if (std::abs(dz) > TOWER_ARMOR_DTB) return dz > 0 ? 2 : -2;
    if (std::abs(dz) > TOWER_ARMOR_XTB) return dz > 0 ? 1 : -1;
    return 0;
  }

  // 核心函数：根据 EKF 状态和 ID 推算该装甲板在世界坐标系下的理论位置 XYZ
  Eigen::Vector3d Target::h_armor_xyz(const Eigen::VectorXd & x, int id) const
  {
    auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

    auto r = (use_l_h) ? x[8] + x[9] : x[8];
    auto armor_x = x[0] - r * std::cos(angle);
    auto armor_y = x[2] - r * std::sin(angle);

    const double armor_z = name == ArmorName::outpost ? x[4] + x[10] * outpost_height_step(id)
                                                       : (use_l_h ? x[4] + x[10] : x[4]);
    return {armor_x, armor_y, armor_z};
  }

  // 计算当前预测观测函数的雅可比矩阵
  Eigen::MatrixXd Target::h_jacobian(const Eigen::VectorXd & x, int id) const
  {
    auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

    auto r = (use_l_h) ? x[8] + x[9] : x[8];
    auto dx_da = r * std::sin(angle);
    auto dy_da = -r * std::cos(angle);
    auto dx_dr = -std::cos(angle);
    auto dy_dr = -std::sin(angle);
    auto dx_dl = (use_l_h) ? -std::cos(angle) : 0.0;
    auto dy_dl = (use_l_h) ? -std::sin(angle) : 0.0;

    const double dz_dh = name == ArmorName::outpost ? outpost_height_step(id) : (use_l_h ? 1.0 : 0.0);

    // 11 维位置偏导雅可比矩阵
    Eigen::MatrixXd H_armor_xyza = Eigen::MatrixXd::Zero(4, 11);
    H_armor_xyza(0, 0) = 1;
    H_armor_xyza(0, 6) = dx_da;
    H_armor_xyza(0, 8) = dx_dr;
    H_armor_xyza(0, 9) = dx_dl;
    H_armor_xyza(1, 2) = 1;
    H_armor_xyza(1, 6) = dy_da;
    H_armor_xyza(1, 8) = dy_dr;
    H_armor_xyza(1, 9) = dy_dl;
    H_armor_xyza(2, 4) = 1;
    H_armor_xyza(2, 10) = dz_dh;
    H_armor_xyza(3, 6) = 1;

    // 将 XYZ 偏导转换到 YPD 球坐标系下
    Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
    Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);

    Eigen::MatrixXd H_armor_ypda{
      {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0},
      {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0},
      {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0},
      {0, 0, 0, 1}};

    // 链式求导法 H_Final = H_ypda * H_xyza
    return H_armor_ypda * H_armor_xyza;
  }

  // 检查是否完成初始化

}  // namespace auto_aim
