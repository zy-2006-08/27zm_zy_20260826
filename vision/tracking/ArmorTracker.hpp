#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <chrono>
#include <cstdint>
#include <list>
#include <optional>
#include <string>

#include "vision/detection/ArmorData.hpp"
#include "vision/tracking/PoseSolver.hpp"
#include "TargetMotion.hpp"

namespace auto_aim
{
  // 同一次状态读取的两个字节。没有数据源时传 nullopt，模式 0 是有效值。
  struct TrackSample
  {
    std::uint8_t enemy_color;
    std::uint8_t mode;
  };

  class Tracker
  {
    public:
    Tracker(const std::string & config_path, Solver * solver);

    std::string state() const;

    std::list<Target> track(std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
                            std::optional<TrackSample> sample, bool cam_is_short = true);

    std::list<Target> test_track(std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool cam_is_short = true);

    private:
    Solver * solver_;
    Color enemy_color_;
    bool auto_color_;
    int min_detect_count_;
    int max_temp_lost_count_;
    int detect_count_;
    int temp_lost_count_;
    int outpost_max_temp_lost_count_;
    std::string state_;
    Target::GapVyawConfig gap_vyaw_cfg_;
    Target target_;
    std::optional<std::chrono::steady_clock::time_point> last_timestamp_;
    bool last_mode_was_zero_ = false;  // 首帧没有上一帧，不触发 0 → 1 切换。
    enum class Entry { standard, test };
    std::list<Target> track_frame(std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
                                  std::optional<TrackSample> sample, bool cam_is_short, Entry entry);
    void state_machine(bool found);

    bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

    bool update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);
  };

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
