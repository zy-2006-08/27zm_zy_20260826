#include "ArmorTracker.hpp"

#include <yaml-cpp/yaml.h>

#include <numeric>
#include <stdexcept>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
  static bool closer_to_image_center(const Armor & a, const Armor & b)
  {
    cv::Point2f img_center(1440 / 2, 1080 / 2);  // TODO
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  }

  Tracker::Tracker(const std::string & config_path, Solver * solver)
  : solver_{solver}, detect_count_(0), temp_lost_count_(0), state_{"lost"}
  {
    const auto yaml = YAML::LoadFile(config_path);
    for (const auto * key : retired_tracker_keys)
      if (yaml[key]) throw std::invalid_argument(std::string("AutoAim: retired tracker key: ") + key);
    const auto color = yaml["enemy_color"].as<std::string>();
    auto_color_ = color == "auto";
    enemy_color_ = color == "red" ? Color::red : Color::blue;
    min_detect_count_ = yaml["min_detect_count"].as<int>();
    max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
    outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();

    // 空窗后转速修正限幅, 可选键, 缺省关闭 = 原行为。
    if (yaml["ekf_gap_vyaw_limit"]) gap_vyaw_cfg_.enable = yaml["ekf_gap_vyaw_limit"].as<bool>();
    if (yaml["ekf_gap_s"]) gap_vyaw_cfg_.gap_s = yaml["ekf_gap_s"].as<double>();
    if (yaml["ekf_gap_max_dvyaw"]) gap_vyaw_cfg_.max_dvyaw = yaml["ekf_gap_max_dvyaw"].as<double>();
    if (yaml["ekf_vyaw_q"]) gap_vyaw_cfg_.vyaw_q = yaml["ekf_vyaw_q"].as<double>();
    if (yaml["ekf_trans_q"]) gap_vyaw_cfg_.trans_q = yaml["ekf_trans_q"].as<double>();
    if (gap_vyaw_cfg_.trans_q > 0) tools::logger()->warn("[Tracker] 平移过程噪声 v1 覆盖为 {:.0f}(原 100)", gap_vyaw_cfg_.trans_q);
    if (gap_vyaw_cfg_.vyaw_q > 0) tools::logger()->warn("[Tracker] 转速过程噪声 v2 覆盖为 {:.0f}(原 400)", gap_vyaw_cfg_.vyaw_q);
    if (gap_vyaw_cfg_.enable)
      tools::logger()->warn("[Tracker] 空窗后转速限幅开启: 空窗>{:.0f}ms 时 vyaw 单帧修正限 ±{:.2f} rad/s", gap_vyaw_cfg_.gap_s * 1e3, gap_vyaw_cfg_.max_dvyaw);

  }

  std::string Tracker::state() const { return state_; }

  std::list<Target> Tracker::track(std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
                                  std::optional<TrackSample> sample, bool cam_is_short)
  {
    return track_frame(armors, t, sample, cam_is_short, Entry::standard);
  }

  std::list<Target> Tracker::test_track(std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
                                       bool cam_is_short)
  {
    return track_frame(armors, t, std::nullopt, cam_is_short, Entry::test);
  }

  std::list<Target> Tracker::track_frame(std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
                                        std::optional<TrackSample> sample, bool cam_is_short, Entry entry)
  {
    // 缺状态的帧也占用时间戳，重放不能让时间倒退。
    if (last_timestamp_ && t <= *last_timestamp_) return {};
    const double dt = last_timestamp_ ? tools::delta_time(t, *last_timestamp_) : 0.;
    last_timestamp_ = t;
    if (entry != Entry::test && !sample)
    {
      tools::logger()->error("[Tracker] 缺少跟踪状态样本");
      return {};
    }
    if (state_ != "lost" && dt > 0.1)
    {
      tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
      state_ = "lost";
    }

    if (auto_color_ && sample) enemy_color_ = sample->enemy_color == 0 ? Color::red : Color::blue;
    target_.cam_is_short = cam_is_short;
    armors.remove_if([&](const Armor & a) { return a.color != enemy_color_; });
    armors.sort(closer_to_image_center);

    const bool switched = sample && last_mode_was_zero_ && sample->mode == 1;
    const bool replace = switched && state_ != "lost" && !armors.empty() &&
      (target_.name != armors.front().name || target_.armor_type != armors.front().type);
    const bool found = state_ == "lost" || replace ? set_target(armors, t) : update_target(armors, t);
    if (replace)
    {
      state_ = "detecting";
      detect_count_ = 1;
    }
    if (sample) last_mode_was_zero_ = sample->mode == 0;
    state_machine(found);
    if (state_ == "lost") return {};
    if (target_.diverged())
    {
      state_ = "lost";
      return {};
    }
    const auto & ekf = target_.ekf();
    if (std::accumulate(ekf.recent_nis_failures.begin(), ekf.recent_nis_failures.end(), 0) >= 0.4 * ekf.window_size)
    {
      tools::logger()->debug("[Target] Bad Converge Found!");
      state_ = "lost";
      return {};
    }
    return {target_};
  }

  // ============================================================================
  // 跟踪状态机：决定"这一帧到底算不算跟上了目标"。
  // 这是全仓库最像电控代码的一段——一个四态机，和你写过的按键消抖/状态切换一个套路。
  //
  //   lost       完全没目标。见到一块板就进 detecting。
  //   detecting  疑似发现，还在攒证据。连续 found 累计到 min_detect_count 才升级 tracking；
  //              中间断一帧就立刻掉回 lost（要求连续，不容忍抖动）。
  //   tracking   稳定跟踪中。detecting 和 temp_lost 也可能返回目标，非空不代表已跟稳。
  //   temp_lost  短暂丢失：被己方车挡住、目标转到背面、识别抖了一帧，都属于这类。
  //              这期间 EKF 继续靠预测往前推，不喂新观测；
  //              连续丢超过 max_temp_lost_count 帧才判定真丢，回到 lost。
  //
  // 两个 yaml 参数的取舍：
  //   min_detect_count     调大：不容易被误识别骗到，但发现目标慢半拍；
  //                        调小：反应快，但可能对着反光的白墙就开始"跟踪"。
  //   max_temp_lost_count  调大：目标转背面/被短暂遮挡时不丢跟踪，小陀螺跟得更连贯，
  //                        但目标真跑了以后还会对着空气预测一阵；
  //                        调小：丢得快，容易在小陀螺时反复重新初始化，EKF 一直收敛不了。
  // 前哨站单独用一套更大的 max_temp_lost_count（:364-369），因为它转速固定且会长时间只露侧面。
  // ============================================================================
  void Tracker::state_machine(bool found)
  {
    if (state_ == "lost")
    {
      if (!found) return;

      state_ = "detecting";
      detect_count_ = 1;
    }

    else if (state_ == "detecting")
    {
      if (found)
      {
        detect_count_++;
        if (detect_count_ >= min_detect_count_) state_ = "tracking";
      }
      else
      {
        detect_count_ = 0;
        state_ = "lost";
      }
    }

    else if (state_ == "tracking")
    {
      if (found) return;

      temp_lost_count_ = 1;
      state_ = "temp_lost";
    }

    else if (state_ == "temp_lost")
    {
      if (found)
      {
        state_ = "tracking";
      }
      else
      {
        temp_lost_count_++;
        const int limit = target_.name == ArmorName::outpost ? outpost_max_temp_lost_count_ : max_temp_lost_count_;
        if (temp_lost_count_ > limit) state_ = "lost";
      }
    }
  }

  // 初次建轨或切换模式时，解算入口排序后的第一块板，按兵种构造 Target。
  //
  // 【构造参数的含义 —— 理解各兵种差异的关键】Target(armor, t, r, armor_num, P0_dig)：
  //   r         旋转中心到装甲板的初始半径【米】。普通车 0.2、前哨站 0.2765、基地 0.3205。
  //             这是"车有多大"的先验，给错了 EKF 要花很多帧才修正回来。
  //   armor_num 该目标有几块装甲板：普通车 4、平衡步兵 2、前哨站/基地 3。
  //             它决定 h_armor_xyz 里 id*2π/armor_num 的角度间隔，是几何模型的骨架。
  //   P0_dig    EKF 初始协方差的对角线，即"一开始各维有多不确定"，11 维、顺序同状态向量。
  //             注意 vyaw 那一维给到 100（很不确定）——刚看到车时完全不知道它转不转；
  //             而前哨站/基地把 r 给 1e-4、r_/z_ 给 0，意思是"这几维我很确定，别乱改"，
  //             因为前哨站尺寸是固定已知的，不需要滤波器去估。
  // ★这些 P0 值写死在代码里、不在 yaml，改了必须重新编译。
  bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
  {
    if (armors.empty()) return false;

    auto & armor = armors.front();
    solver_->solve(armor);
    if (!armor.pose_valid) return false;

    // 根据兵种优化初始化参数
    auto is_balance = (armor.type == ArmorType::big) && (armor.name == ArmorName::three || armor.name == ArmorName::four || armor.name == ArmorName::five);

    if (is_balance)
    {
      Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
      target_ = Target(armor, t, 0.2, 2, P0_dig);
    }

    else if (armor.name == ArmorName::outpost)
    {
      Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0}};
      target_ = Target(armor, t, 0.2765, 3, P0_dig);
    }

    else if (armor.name == ArmorName::base)
    {
      Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
      target_ = Target(armor, t, 0.3205, 3, P0_dig);
    }

    else
    {
      Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
      target_ = Target(armor, t, 0.2, 4, P0_dig);
    }

    target_.gap_vyaw_cfg = gap_vyaw_cfg_;
    return true;
  }
  // 更新已有目标（跟踪中每帧调用）。这就是卡尔曼滤波"预测-更新"的完整一轮：
  //   1. predict(t) 先按运动模型把状态推进到当前时刻（无论这帧有没有看到板，都要推）；
  //   2. 在本帧识别结果里找一块"与正在跟的目标同兵种、同板型"的板，找到就 update 喂进 EKF。
  //
  // 匹配只看 name + type，不看位置——位置的合理性交由 Target::update 内部的马氏距离卡方门限
  // 把关（见 TargetMotion.cpp），是双层筛选。
  // 因为 armors 已按"离图像中心近"排序，所以第一个匹配上的就是视野最正、畸变最小的那块，
  // 拿到即 break。返回 false（没找到）会让状态机走向 temp_lost。
  bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
  {
    target_.predict(t);

    for (auto & armor : armors)
    {
      if (armor.name == target_.name && armor.type == target_.armor_type)
      {
        solver_->solve(armor);
        if (!armor.pose_valid) return false;
        target_.update(armor);
        return true;
      }
    }

    return false;
  }

}  // namespace auto_aim
