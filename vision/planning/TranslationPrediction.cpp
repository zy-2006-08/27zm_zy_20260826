#include "AimPlanner.hpp"

#include "tools/math_tools.hpp"

namespace auto_aim
{
  void Planner::correct_translation(Target & target, double flight_time,
                                    const MotionState & state)
  {
    // 仅平移时拟合；断更或换板后的第一次拟合只算不写。
    debug_obs_fit_raw_.setZero();
    debug_obs_fit_applied_.setZero();
    if (!obs_fit_enable_) return;

    const auto & oh = target.obs_hist;
    const int id = target.last_armor_id();

    const auto now_f = now();
    const double dtf = tools::delta_time(now_f, obs_fit_last_t_);
    obs_fit_last_t_ = now_f;
    const bool hold = dtf > 0.2 || id != obs_fit_last_id_;
    obs_fit_last_id_ = id;

    if (!(state.translating && id >= 0 && oh.size() >= 6)) return;

    const auto t_last = oh.back().t;
    size_t lo = oh.size() - 1;
    while (lo > 0 && tools::delta_time(t_last, oh[lo - 1].t) <= obs_fit_window_) lo--;
    const int n = static_cast<int>(oh.size() - lo);
    const double span = tools::delta_time(t_last, oh[lo].t);
    if (!(n >= 6 && span >= 0.6 * obs_fit_window_)) return;

    Eigen::MatrixXd A(n, 3);
    Eigen::MatrixXd b(n, 2);
    for (int i = 0; i < n; i++)
    {
      const double dt = tools::delta_time(oh[lo + i].t, t_last);
      A(i, 0) = 1.0;
      A(i, 1) = dt;
      A(i, 2) = dt * dt;
      b(i, 0) = oh[lo + i].x;
      b(i, 1) = oh[lo + i].y;
    }
    const Eigen::MatrixXd c = A.colPivHouseholderQr().solve(b);
    debug_obs_fit_solved_ = true;
    const auto & xf = target.ekf_x();
    const Eigen::Vector2d ekf_vel(xf[1], xf[3]);
    const double d_now = tools::delta_time(target.last_obs_t(), t_last);  // 从最后一帧观测到现在
    const Eigen::Vector2d acc = 2.0 * c.row(2).transpose();
    const Eigen::Vector2d v_now = c.row(1).transpose() + acc * d_now;
    const Eigen::Vector2d shift = (v_now - ekf_vel) * flight_time + 0.5 * acc * flight_time * flight_time;
    if (!(shift.norm() <= obs_fit_max_shift_)) return;
    Eigen::Vector2d dv = c.row(1).transpose() + acc * (d_now + flight_time) - ekf_vel;
    if (dv.norm() > obs_fit_max_dv_) dv *= obs_fit_max_dv_ / dv.norm();
    debug_obs_fit_raw_ok_ = true;
    debug_obs_fit_raw_ = shift;
    if (hold) return;
    debug_obs_fit_applied_ = shift;
    if (!(shift.norm() > 1e-6 || dv.norm() > 1e-6)) return;
    target.shift_center(shift.x(), shift.y(), dv.x(), dv.y());
    debug_obs_fit_used_ = true;
  }
}
