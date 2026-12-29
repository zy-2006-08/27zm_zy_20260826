#include "vision/planning/AimPlanner.hpp"
#include "vision/tracking/ArmorTracker.hpp"
#include "src/FrameTiming.hpp"
#include "tools/math_tools.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

using namespace auto_aim;
using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  if (argc > 2 || (argc == 2 && std::string(argv[1]) != "--safety")) return 2;
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::time_point{} + 10s;
  const std::string config = "../configs/AutoAim.yaml";
  const double yaw = YAML::LoadFile(config)["yaw_offset"].as<double>();
  int failures = 0;
  auto check = [&](bool ok, const char * name) {
    std::cout << (ok ? "PASS " : "FAIL ") << name << '\n';
    if (!ok) ++failures;
  };
  auto observation = [](ArmorName name) {
    Armor a(10, 0.99f, {1, 1, 50, 20}, {{1, 1}, {51, 1}, {51, 21}, {1, 21}});
    a.name = name;
    a.xyz_in_world = {4.5, 0., .3};
    a.ypr_in_world.setZero();
    a.ypd_in_world = tools::xyz2ypd(a.xyz_in_world);
    return a;
  };
  auto make_target = [&](ArmorName name) {
    return Target(observation(name), start, .23, name == ArmorName::outpost ? 3 : 4, Eigen::VectorXd::Ones(11));
  };
  auto refresh = [&](Target t, int ms) {
    t.predict(start + std::chrono::milliseconds(ms));
    t.update(observation(t.name));
    return t;
  };
  auto sample = [&](Planner & p, const std::optional<Target> & t, int ms) {
    p.clock_override = start + std::chrono::milliseconds(ms);
    return p.plan(t, 24.4, yaw);
  };
  const Target first = make_target(ArmorName::three);
  const Target other = make_target(ArmorName::four);
  // 只修改测试用的非 const 副本，不给生产接口保留改写 EKF 状态的入口。
  auto state = [](Target & t) -> Eigen::VectorXd & { return const_cast<Eigen::VectorXd &>(t.ekf_x()); };
  // 单独运行安全判据，失败要返回非零，不能把复现风险算成通过。
  if (argc == 2)
  {
    Planner repeated(config);
    bool requested = false;
    for (int ms = 0; ms <= 60; ms += 5)
      requested |= sample(repeated, first, ms).fire;
    check(!requested, "one unchanged observation cannot complete confirmation");

    auto predicted = first;
    predicted.predict(start + 65ms);
    check(!sample(repeated, predicted, 65).fire, "prediction alone is not a new measurement");
    const auto early = refresh(first, 10);
    check(!sample(repeated, early, 70).fire && !sample(repeated, early, 75).fire,
          "wall time cannot replace measurement span");
    check(sample(repeated, refresh(first, 80), 80).fire, "fresh evidence can complete confirmation");
    check(!sample(repeated, early, 85).fire, "out-of-order measurement cancels confirmation");

    Planner delayed(config);
    sample(delayed, first, 55);
    check(!sample(delayed, refresh(first, 60), 60).fire, "measurement span cannot replace wall time");
    delayed.invalidate_track();
    sample(delayed, refresh(first, 60), 65);
    check(!sample(delayed, refresh(first, 120), 120).fire, "replayed sample cannot restart confirmation");

    Planner continuous(config), interrupted(config);
    auto moving = first;
    state(moving)[1] = 1.;
    sample(continuous, moving, 0);
    sample(interrupted, moving, 0);
    interrupted.invalidate_track();
    const auto stopped = refresh(first, 40);
    const auto normal = sample(continuous, stopped, 40);
    const auto resumed = sample(interrupted, stopped, 40);
    check(normal.control && resumed.control && moving.track_id() == stopped.track_id() &&
          (continuous.debug_fire_gate_ & 8), "control case detects deceleration on the same track");
    check((interrupted.debug_fire_gate_ & 8) != 0, "brief invalidation preserves pending brake evidence");
    check(!resumed.fire, "no request on first call after invalidation");
    Planner replaced(config);
    sample(replaced, moving, 0);
    replaced.invalidate_track();
    sample(replaced, refresh(other, 40), 40);
    check(!(replaced.debug_fire_gate_ & 8), "a different track cannot inherit speed samples");
    return failures ? 1 : 0;
  }
  {
    auto primary = observation(ArmorName::three);
    primary.pose_valid = true;
    auto neighbor = primary;
    neighbor.xyz_in_world = {4.73, -.23, .3};
    neighbor.ypd_in_world = tools::xyz2ypd(neighbor.xyz_in_world);
    neighbor.ypr_in_world[0] = CV_PI / 2;
    auto single = first, paired = first;
    single.update(primary);
    paired.update(primary, &neighbor);
    check(paired.ekf().P(9, 9) < single.ekf().P(9, 9) && paired.last_armor_id() == single.last_armor_id(),
          "adjacent observation refines second radius without replacing primary");
    check(paired.ekf().recent_nis_failures == single.ekf().recent_nis_failures,
          "two observations count as one frame");
    auto ignored = [&](const Armor & extra) {
      auto t = first;
      t.update(primary, &extra);
      return t.ekf_x() == single.ekf_x() && t.ekf().P == single.ekf().P &&
             t.ekf().recent_nis_failures == single.ekf().recent_nis_failures;
    };
    check(ignored(primary), "duplicate observation ignored");
    auto bad = neighbor;
    bad.pose_valid = false;
    check(ignored(bad), "invalid secondary preserves primary");
    bad = neighbor;
    bad.xyz_in_world[0] += 2.;
    bad.ypd_in_world = tools::xyz2ypd(bad.xyz_in_world);
    check(ignored(bad), "same class with incompatible center ignored");
    bad = neighbor;
    bad.ypr_in_world[0] = std::numeric_limits<double>::quiet_NaN();
    check(ignored(bad), "nonfinite secondary preserves primary");
  }
  {
    Solver solver(config);
    char path[] = "planner-tracker-XXXXXX";
    const int fd = mkstemp(path);
    if (fd < 0) return 1;
    close(fd);
    struct Cleanup { const char * path; ~Cleanup() { unlink(path); } } cleanup{path};
    auto tracker = [&](const char * overrides, const char * color = "blue") {
      std::ofstream file(path);
      file.exceptions(std::ios::failbit | std::ios::badbit);
      file << "enemy_color: " << color << "\nmin_detect_count: 5\nmax_temp_lost_count: 11\n"
              "outpost_max_temp_lost_count: 75\n" << overrides;
      file.close();
      return Tracker(path, &solver);
    };
    for (const char * key : retired_tracker_keys)
    {
      bool rejected = false;
      try { tracker((std::string(key) + ": 1\n").c_str()); }
      catch (const std::invalid_argument & e) { rejected = std::string(e.what()).find(key) != std::string::npos; }
      check(rejected, key);
    }
    auto red = observation(ArmorName::three);
    red.color = Color::red;
    auto blue = observation(ArmorName::four);
    blue.color = Color::blue;
    auto standard = tracker("", "auto");
    std::list<Armor> both{red, blue};
    const auto main_first = standard.track(both, start, TrackSample{0, 0});
    check(!main_first.empty() && main_first.front().name == red.name && both.size() == 1,
          "infantry auto color 0 keeps red");
    std::list<Armor> change{red, blue};
    const auto switched = standard.track(change, start + 20ms, TrackSample{1, 1});
    check(!switched.empty() && !main_first.empty() && switched.front().name == blue.name &&
          switched.front().track_id() != main_first.front().track_id(), "mode 0 to 1 replaces a different target");
    auto missing = tracker("");
    check(missing.track(change, start, std::nullopt).empty() && missing.test_track(change, start).empty() &&
          !missing.test_track(change, start + 20ms).empty(), "missing sample consumes its timestamp across entries");
    blue.center = {720, 540};
    auto farther = red;
    farther.color = Color::blue;
    std::list<Armor> pair{farther, blue};
    const auto by_distance = tracker("").track(pair, start, TrackSample{1, 0});
    check(!by_distance.empty() && by_distance.front().name == blue.name, "infantry sorts by image-center distance");
    for (const auto name : {one, two, three, four, five, sentry, outpost, base})
    {
      std::list<Armor> input{observation(name)};
      input.front().color = Color::blue;
      input.front().type = yolov8_type(name, false);
      const auto tracked = tracker("").track(input, start, TrackSample{1, 0});
      check(!tracked.empty() && tracked.front().name == name, ARMOR_NAMES.at(name).c_str());
    }
    auto acquire = [&](Tracker & tr, Clock::time_point t) {
      std::list<Armor> armors{observation(ArmorName::three)};
      armors.front().color = Color::blue;
      return tr.test_track(armors, t);
    };
    auto uses_noise = [](Target target, double q) {
      const double before = target.ekf().P(1, 1);
      target.predict(0.1);
      return std::abs(target.ekf().P(1, 1) - before - 0.01 * q) < 1e-9;
    };
    auto a = tracker("ekf_trans_q: 200\n");
    const auto original = acquire(a, start);
    auto b = tracker("ekf_trans_q: 300\n");
    const auto second = acquire(b, start);
    auto defaults = tracker("");
    const auto plain = acquire(defaults, start);
    const auto rebuilt = acquire(a, start + 200ms);
    check(!original.empty() && uses_noise(original.front(), 200), "existing A target retains its noise");
    check(!second.empty() && uses_noise(second.front(), 300), "B target uses its own noise");
    check(!plain.empty() && uses_noise(plain.front(), 100), "missing noise key uses default");
    auto zero = tracker("ekf_trans_q: 0\nekf_vyaw_q: 0\n");
    const auto fallback = acquire(zero, start);
    check(!fallback.empty() && uses_noise(fallback.front(), 100) && fallback.front().noise.vyaw_q == 400,
          "zero overrides keep default process noise");
    check(!original.empty() && !rebuilt.empty() && rebuilt.front().track_id() != original.front().track_id() &&
          uses_noise(rebuilt.front(), 200), "rebuilt A target retains A noise");

    // dt=0 隔离运动预测，只比较朝向观测权重。
    auto still = first, rotating = first, lens_change = first;
    state(rotating)[7] = 4.;
    lens_change.update_count_ = 50;
    lens_change.cam_is_short = false;
    auto measured = observation(ArmorName::three);
    measured.ypr_in_world[0] = 0.15;
    for (auto * t : {&still, &rotating, &lens_change}) {
      t->predict(0.);
      t->update(measured);
    }
    check(rotating.ekf_x()[6] > 0 && still.ekf_x()[6] == rotating.ekf_x()[6] && still.ekf().P.isApprox(rotating.ekf().P),
          "same observation weight regardless of spin");
    check(lens_change.update_count_ == 51 && lens_change.ekf_x()[6] < still.ekf_x()[6],
          "lens switch still reduces trust at update 51");

    auto tr = tracker("");
    std::list<Armor> invalid{observation(ArmorName::three)};
    auto & bad = invalid.front();
    bad.color = Color::blue;
    solver.solve(bad);
    check(bad.pose_valid, "four finite corners produce a pose");
    bad.points.pop_back();
    check(tr.test_track(invalid, start).empty() && !bad.pose_valid && tr.state() == "lost",
          "missing corner invalidates a reused pose and prevents track creation");
    Planner startup(config);
    for (int i = 1; i <= 4; ++i)
    {
      const auto candidate = acquire(tr, start + i * 20ms);
      if (candidate.empty()) return 1;
      const auto plan = sample(startup, candidate.front(), i * 20);
      check(tr.state() == "detecting" && !plan.control && !plan.fire, "tentative track cannot command the gimbal");
    }
    const auto steady = acquire(tr, start + 100ms);
    if (steady.empty()) return 1;
    const auto confirmed = sample(startup, steady.front(), 100);
    check(tr.state() == "tracking" && confirmed.control && !confirmed.fire, "first confirmed frame starts without fire");
    bad.points.push_back({std::numeric_limits<float>::quiet_NaN(), 21});
    const auto gap = tr.test_track(invalid, start + 120ms);
    check(!steady.empty() && !gap.empty() && !bad.pose_valid && tr.state() == "temp_lost" &&
          gap.front().last_measurement() == start + 100ms, "invalid pose cannot refresh measurement time");
    const auto recovered = acquire(tr, start + 140ms);
    check(!steady.empty() && !recovered.empty() && tr.state() == "tracking" &&
          recovered.front().track_id() == steady.front().track_id() &&
          recovered.front().last_measurement() == start + 140ms, "valid pose resumes the same track");

    for (bool offline : {false, true})
    {
      auto ordered = tracker("");
      auto feed = [&](Clock::time_point t) {
        std::list<Armor> armors{observation(ArmorName::three)};
        armors.front().color = Color::blue;
        return offline ? ordered.test_track(armors, t) : ordered.track(armors, t, TrackSample{1, 0});
      };
      const auto first_frame = feed(start);
      const auto duplicate = feed(start);
      const auto older = feed(start - 200ms);
      const auto replay = feed(start);
      const auto next = feed(start + 20ms);
      check(duplicate.empty() && older.empty() && replay.empty() && !first_frame.empty() && !next.empty() &&
            next.front().track_id() == first_frame.front().track_id() && next.front().update_count_ == 1 &&
            next.front().last_measurement() == start + 20ms && ordered.state() == "detecting",
            offline ? "test_track rejects duplicate and older frames without rewinding" :
                      "track rejects duplicate and older frames without rewinding");
    }

    auto invalid_state = observation(ArmorName::three);
    invalid_state.xyz_in_world[0] = std::numeric_limits<double>::quiet_NaN();
    check(Target(invalid_state, start, .23, 4, Eigen::VectorXd::Ones(11)).diverged(),
          "reject non-finite position even with a valid radius");
    Eigen::VectorXd covariance = Eigen::VectorXd::Ones(11);
    covariance[1] = std::numeric_limits<double>::infinity();
    check(Target(observation(ArmorName::three), start, .23, 4, covariance).diverged(),
          "reject non-finite covariance even with a valid state");

    auto rejected = [&](const char * values) {
      std::ofstream(path) << "R_gimbal2imubody: " << values << '\n';
      try { Solver invalid_solver(path); }
      catch (const std::invalid_argument &) { return true; }
      return false;
    };
    check(rejected("[1, 0]"), "reject truncated calibration before mapping");
    check(rejected("[1,0,0,0,1,0,0,0,.nan]"), "reject non-finite calibration");
    check(rejected("[1,0,0,0,1,0,0,0,-1]"), "reject mirrored calibration");
    check(rejected("[0,0,0,0,0,0,0,0,0]"), "reject degenerate calibration");

    auto rejected_setting = [&](const char * key, const char * value) {
      auto yaml = YAML::LoadFile(config);
      yaml[key] = YAML::Load(value);
      std::ofstream(path) << yaml;
      try { Planner invalid_planner(path); }
      catch (const YAML::BadConversion &) { return true; }
      catch (const std::invalid_argument &) { return true; }
      return false;
    };
    check(rejected_setting("mpc_Q", "[1]"), "reject undersized state weights");
    check(rejected_setting("mpc_R", "[1,2]"), "reject oversized input weights");
    check(rejected_setting("mpc_Q", "[-1,0]"), "reject negative state weight");
    check(rejected_setting("mpc_R", "[.nan]"), "reject nonfinite input weight");
    check(rejected_setting("max_pitch_acc", "-1"), "reject negative acceleration bound");
    check(rejected_setting("yaw_offset", ".inf"), "reject nonfinite angle offset");
    check(rejected_setting("yaw_feedforward_limit_deg_s", ".nan"), "reject nonfinite feedforward limit");
    check(rejected_setting("yaw_feedforward_limit_deg_s", "-1"), "reject negative feedforward limit");
    for (const char * key : retired_planner_keys)
      check(rejected_setting(key, "1"), key);

    Planner normal(config);
    Planner guarded(config);
    check(sample(guarded, first, 0).control, "finite input accepted");
    guarded.clock_override = start + 5ms;
    const auto bad_feedback = guarded.plan(first, 24.4, std::numeric_limits<double>::quiet_NaN());
    auto corrupted = first;
    state(corrupted)[7] = std::numeric_limits<double>::infinity();
    const auto bad_state = sample(guarded, corrupted, 10);
    const auto after_invalid = sample(guarded, first, 15);
    check(!bad_feedback.control && !bad_feedback.fire && !bad_state.control && !bad_state.fire &&
          after_invalid.control && !after_invalid.fire, "invalid MPC input blocks stale output and requires fresh confirmation");
    auto angled = observation(ArmorName::three);
    angled.ypr_in_world[0] = .55;
    Target t(angled, start, .23, 4, Eigen::VectorXd::Ones(11));
    const auto initial = sample(normal, t, 0);
    state(t)[2] += .5;
    const auto first_step = sample(normal, t, 5);
    check(initial.control && first_step.control && std::abs(first_step.yaw - initial.yaw) > 1. / 57.3,
          "no position ramp after MPC");
    const auto duplicate = sample(normal, t, 5);
    const auto earlier = sample(normal, t, 3);
    check(!duplicate.control && !duplicate.fire && !earlier.control && !earlier.fire && !sample(normal, t, 4).control,
          "duplicate and backwards timestamps cannot publish or rewind the clock");
    const auto next = sample(normal, t, 15);
    check(next.control && !next.fire, "fresh time resumes motion without inheriting confirmation");
    auto cap_config = YAML::LoadFile(config);
    cap_config["yaw_feedforward_limit_deg_s"] = 1.;
    std::ofstream(path) << cap_config;
    Planner capped(path), default_cap(config);
    auto lateral = first;
    state(lateral)[3] = 1.;
    const auto limited = sample(capped, lateral, 0);
    const auto uncapped = sample(default_cap, lateral, 0);
    const auto & point = default_cap.debug_xyza;
    check(uncapped.control && std::abs(uncapped.target_yaw - std::atan2(point.y(), point.x()) - yaw / 57.3) < 1e-6,
          "decision and reference use the same prediction time");
    check(limited.control && uncapped.control && std::abs(uncapped.yaw_vel) > 1. / 57.3 &&
          std::abs(std::abs(limited.yaw_vel) - 1. / 57.3) < 1e-6 && limited.yaw == uncapped.yaw &&
          limited.yaw_acc == uncapped.yaw_acc, "velocity cap preserves MPC position and acceleration");
    state(t)[1] = 1.;
    check(sample(normal, t, 255).control && normal.debug_fire_trans_, "translation still checks feedback");
  }
  {
    // 相同观测时间表下，快速旋转也不能跳过统一的确认等待。
    const auto confirm_ms = std::lround(YAML::LoadFile(config)["fire_confirm_time"].as<double>() * 1000);
    for (double rate : {-6., 6.})
    {
      Planner reference(config), rotating(config);
      auto t = make_target(ArmorName::three);
      // 旧测试的固定零位不再落窗；先验证窗外拒绝，再用固定的对齐反馈隔离确认计时。
      auto probe = refresh(t, 0);
      state(probe)[7] = rate;
      const auto outside = sample(reference, probe, 0);
      check(outside.control && !outside.fire && (reference.debug_fire_gate_ & 1), "rotation outside window is blocked");
      bool held = true;
      for (int ms = 0; ms < confirm_ms; ms += 5)
      {
        auto frame = refresh(t, ms);
        state(frame)[7] = rate;
        rotating.clock_override = start + std::chrono::milliseconds(ms);
        const auto r = rotating.plan(frame, 24.4, outside.target_yaw * 57.3);
        held = held && r.control && !r.fire && rotating.debug_fire_gate_ == 0;
      }
      check(confirm_ms > 5 && held, "rotation cannot bypass confirmation inside the window");
    }
  }
  {
    auto invalid_id = first;
    invalid_id.last_id = -2;
    check(invalid_id.last_armor_id() == -1, "negative plate index is invalid");
    invalid_id.last_id = static_cast<int>(first.armor_xyza_list().size());
    check(invalid_id.last_armor_id() == -1, "out-of-range plate index is invalid");
  }
  Planner p(config);
  const auto initial = sample(p, first, 0);
  check(initial.control && !initial.fire, "first observation requires confirmation");
  check(std::abs(initial.target_yaw * 57.3 - yaw) < 1e-5, "target yaw converted to degrees exactly once");
  const auto fresh = refresh(first, 60);
  check(fresh.track_id() == first.track_id() && fresh.last_measurement() == start + 60ms &&
        sample(p, fresh, 60).fire, "same track with a new measurement retains confirmation");
  check(!sample(p, other, 65).fire, "different target cannot inherit latch");
  check(!sample(p, first, 90).fire, "switch back cannot reuse confirmation");
  check(!sample(p, other, 120).fire, "two partial confirmations cannot combine");
  check(sample(p, refresh(other, 180), 180).fire, "uninterrupted observation confirms independently");
  check(!sample(p, make_target(ArmorName::four), 185).fire, "same label rebuilt is a new track");

  Planner partial(config);
  sample(partial, first, 0);
  sample(partial, other, 35);
  check(!sample(partial, other, 60).fire, "confirmation clock starts with the new track");

  Planner gap(config);
  sample(gap, first, 0);
  check(sample(gap, fresh, 60).fire, "gap test starts confirmed");
  const auto absent = sample(gap, std::nullopt, 65);
  check(!absent.control && !absent.fire && !sample(gap, refresh(first, 70), 70).fire, "missing observation invalidates latch");

  Planner timing(config);
  sample(timing, first, 0);
  check(sample(timing, fresh, 60).fire, "timestamp test starts confirmed");
  const auto invalidated = start + 65ms;
  auto timed_sample = [&](const Target & t, int ms) {
    const auto now = start + std::chrono::milliseconds(ms);
    if (!frame_timing::usable(now, t.last_measurement(), now, invalidated))
      return sample(timing, std::nullopt, ms);
    return sample(timing, t, ms);
  };
  const auto boundary = timed_sample(refresh(first, 65), 66);
  const auto future = timed_sample(refresh(first, 80), 70);
  check(!boundary.control && !boundary.fire && !future.control && !future.fire,
        "invalidated and future observations rejected");
  const auto recovered = timed_sample(refresh(first, 80), 81);
  check(recovered.control && !recovered.fire, "fresh recovery does not reuse confirmation");

  Planner alternating(config);
  bool isolated = true;
  for (int i = 0; i < 40; ++i) {
    const auto plan = sample(alternating, refresh(i % 2 ? first : other, 5 * i + 5), 5 * i + 5);
    isolated &= plan.control && !plan.fire;
  }
  check(isolated, "40 alternating fresh observations never share confirmation");

  Planner tower(config);
  const Target pending = make_target(ArmorName::outpost);
  auto heights = pending;
  heights.tower_armor_hs[0] = {true, 0.};
  for (int sign : {-1, 1})
  {
    auto height = [&](double dz) {
      heights.tower_armor_hs[1] = {true, sign * dz};
      return heights.h_armor_xyz(heights.ekf_x(), 1).z();
    };
    check(std::abs(height(.05) - .3) < 1e-9 && std::abs(height(.16) - (.3 + sign * .1)) < 1e-9 &&
          std::abs(height(.17) - (.3 + sign * .2)) < 1e-9, "outpost height steps use strict thresholds");
  }
  sample(tower, pending, 0);
  check(!sample(tower, pending, 60).fire, "unready outpost remains inhibited");
  check(!sample(tower, first, 65).fire, "switch from outpost requires new confirmation");
  check(sample(tower, refresh(first, 125), 125).fire, "outpost state does not leak into normal track");
  tower.invalidate_track();
  check(!sample(tower, refresh(first, 130), 130).fire, "discarded command invalidates confirmation");

  auto below = observation(ArmorName::outpost);
  below.xyz_in_world.z() = -.5;
  below.ypd_in_world = tools::xyz2ypd(below.xyz_in_world);
  Target low_tower(below, start + 140ms, .23, 3, Eigen::VectorXd::Ones(11));
  low_tower.tower_armor_hs[1] = {true, -.3};
  low_tower.tower_armor_hs[2] = {true, -.4};
  const auto fallback = sample(tower, low_tower, 140);
  check(fallback.yaw_vel == 0 && fallback.yaw_acc == 0 && fallback.pitch_vel == 0 && fallback.pitch_acc == 0,
        "outpost fallback clears both axes' velocity and acceleration");
  check(fallback.control && !fallback.fire && std::abs(tower.debug_xyza.z() + .4) < 1e-9,
        "unready outpost stays inhibited with all three heights negative");

  Planner reference(config);
  auto high = make_target(ArmorName::four);
  state(high)[0] -= 2.;
  sample(p, high, 188);
  const auto cold = sample(reference, first, 190);
  const auto switched = sample(p, first, 190);
  check(cold.control && switched.control && cold.pitch == switched.pitch &&
        cold.pitch_vel == switched.pitch_vel && cold.pitch_acc == switched.pitch_acc,
        "pitch solver does not inherit old iterations");

  Planner brake(config);
  auto moving = make_target(ArmorName::three);
  state(moving)[1] = 1.;
  sample(brake, moving, 0);
  state(moving)[1] = 0.;
  sample(brake, moving, 40);
  check((brake.debug_fire_gate_ & 8) != 0, "brake hold established");
  sample(brake, first, 45);
  check(!sample(brake, first, 110).fire && (brake.debug_fire_gate_ & 8),
        "new track cannot cancel an active brake hold");

  Planner settling(config);
  sample(settling, first, 0);
  auto turned = observation(ArmorName::four);
  turned.ypr_in_world[0] = -0.7;
  const Target changed(turned, start + 5ms, .23, 4, Eigen::VectorXd::Ones(11));
  sample(settling, changed, 5);
  check((settling.debug_fire_gate_ & 4) != 0, "switch hold established");
  settling.invalidate_track();
  const auto held = sample(settling, changed, 65);
  check(held.control && !held.fire && (settling.debug_fire_gate_ & 4),
        "invalidation cannot cancel an active switch hold");

  Planner locked(config);
  auto corner = observation(ArmorName::three);
  corner.xyz_in_world = {3., 3.23, .3};  // 中心在 45° 方向，0/1 号板等距
  corner.ypd_in_world = tools::xyz2ypd(corner.xyz_in_world);
  auto tied = Target(corner, start, .23, 4, Eigen::VectorXd::Ones(11));
  const auto base = sample(locked, tied, 0);
  const double held_angle = locked.debug_xyza[3];
  const int held_id = ((std::lround(held_angle / (CV_PI / 2)) % 4) + 4) % 4;
  auto nudge_a = tied;
  state(nudge_a)[6] = 0.03;  // 0 号板近约 1cm
  const auto plan_a = sample(locked, nudge_a, 5);
  const double angle_a = locked.debug_xyza[3];
  auto nudge_b = tied;
  state(nudge_b)[6] = -0.03;  // 1 号板近约 1cm
  const auto plan_b = sample(locked, nudge_b, 10);
  const double angle_b = locked.debug_xyza[3];
  const double plate_offset = held_id * CV_PI / 2;
  check(base.control && plan_a.control && plan_b.control &&
        std::abs(tools::limit_rad(angle_a - (0.03 + plate_offset))) < 1e-6 &&
        std::abs(tools::limit_rad(angle_b - (-0.03 + plate_offset))) < 1e-6,
        "near-tied plates keep the locked aim plate");

  auto far = tied;
  state(far)[6] = held_id == 0 ? -0.35 : 0.35;  // 另一块板近约 12cm
  const auto switched_far = sample(locked, far, 15);
  const auto far_armors = far.armor_xyza_list();
  size_t far_nearest = 0;
  for (size_t i = 1; i < far_armors.size(); ++i)
    if (far_armors[i].head<2>().norm() < far_armors[far_nearest].head<2>().norm()) far_nearest = i;
  check(switched_far.control &&
        std::abs(tools::limit_rad(locked.debug_xyza[3] - far_armors[far_nearest][3])) < 1e-6,
        "clearly nearer plate switches the locked aim plate");
  return failures ? 1 : 0;
}
