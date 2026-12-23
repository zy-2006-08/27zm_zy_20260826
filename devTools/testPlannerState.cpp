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
    moving.shift_center(0, 0, 1., 0);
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
    check(!original.empty() && !rebuilt.empty() && rebuilt.front().track_id() != original.front().track_id() &&
          uses_noise(rebuilt.front(), 200), "rebuilt A target retains A noise");

    auto tr = tracker("");
    std::list<Armor> invalid{observation(ArmorName::three)};
    auto & bad = invalid.front();
    bad.color = Color::blue;
    solver.solve(bad);
    check(bad.pose_valid, "four finite corners produce a pose");
    bad.points.pop_back();
    check(tr.test_track(invalid, start).empty() && !bad.pose_valid && tr.state() == "lost",
          "missing corner invalidates a reused pose and prevents track creation");
    for (int i = 1; i <= 4; ++i) acquire(tr, start + i * 20ms);
    const auto steady = acquire(tr, start + 100ms);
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
    check(rejected_setting("Q_yaw", "[1,0]"), "reject retired axis weights");
    check(rejected_setting("low_speed_yaw_step_limit_deg", "0.05"), "reject per-call step setting");
    check(rejected_setting("yaw_slew_rate_deg_s", "0") && rejected_setting("yaw_slew_rate_deg_s", ".nan"),
          "reject invalid yaw slew rate");
    check(rejected_setting("yaw_feedforward_limit_deg_s", "-1"), "reject negative feedforward limit");
    check(rejected_setting("high_spin_left_shift_min_speed", "invalid"), "reject malformed optional shift threshold");
    check(rejected_setting("obs_fit_enable", "invalid"), "reject malformed optional flag");
    check(rejected_setting("trans_accel_gain", "1.0"), "reject retired acceleration path");
    check(rejected_setting("high_speed_delay_time", "0.03"), "reject retired speed delay");
    check(rejected_setting("decision_delay_slope", ".nan"), "reject non-finite decision delay");
    check(rejected_setting("decision_delay_floor", "-0.01"), "reject negative decision delay floor");

    const auto yaml = YAML::LoadFile(config);
    const DecisionDelay delay{yaml["decision_delay_intercept"].as<double>(), yaml["decision_delay_slope"].as<double>(),
                              yaml["decision_delay_floor"].as<double>()};
    for (double d : {0., 2., 3., 4., 8., 13., 20.})
    {
      const double previous = .030 + std::max(0., .055 + (d - 2.) / 2. * (.045 - .055));
      check(std::abs(delay.at(d) - previous) < 1e-12, "decision delay retains interpolation, extrapolation and floor");
    }

    // 同一份观测强制分到不同转速档，隔离状态门限与真实运动的影响。
    auto forced = YAML::LoadFile(config);
    forced["spin_enter_high"] = 0.;
    forced["spin_exit_high"] = 0.;
    std::ofstream(path) << forced;
    Planner normal(config), high_mode(path);
    auto angled = observation(ArmorName::three);
    angled.ypr_in_world[0] = .55;
    Target t(angled, start, .23, 4, Eigen::VectorXd::Ones(11));
    const auto slow = sample(normal, t, 0);
    const auto fast = sample(high_mode, t, 0);
    check(slow.control && fast.control && normal.debug_xyza.isApprox(high_mode.debug_xyza) &&
          slow.yaw == fast.yaw && slow.pitch == fast.pitch && slow.yaw_vel == fast.yaw_vel &&
          slow.pitch_vel == fast.pitch_vel && slow.yaw_acc == fast.yaw_acc && slow.pitch_acc == fast.pitch_acc,
          "spin mode alone cannot replace the selected plate or MPC motion");
    t.shift_center(0, .5, 0, 0);
    const auto slow_step = sample(normal, t, 5);
    const auto fast_step = sample(high_mode, t, 5);
    const double step = forced["yaw_slew_rate_deg_s"].as<double>() * .005 / 57.3;
    check(slow_step.control && fast_step.control && slow_step.yaw == fast_step.yaw &&
          std::abs(slow_step.yaw - slow.yaw - step) < 1e-6 && slow_step.yaw_vel == 0 &&
          fast_step.yaw_vel == 0 && slow_step.yaw_acc == 0 && fast_step.yaw_acc == 0,
          "both modes bound the same horizontal step and clear feedforward");
    const auto duplicate = sample(normal, t, 5);
    const auto earlier = sample(normal, t, 3);
    check(duplicate.yaw == slow_step.yaw && earlier.yaw == slow_step.yaw && earlier.yaw_vel == 0 && earlier.yaw_acc == 0,
          "no new yaw budget on repeated or backwards time");
    const auto next = sample(normal, t, 15);
    const auto split = sample(normal, t, 25);
    const auto whole = sample(high_mode, t, 25);
    check(next.control && split.control && whole.control && std::abs(next.yaw - slow_step.yaw - 2 * step) < 1e-6 &&
          std::abs(whole.yaw - fast_step.yaw - 4 * step) < 1e-6 && std::abs(split.yaw - whole.yaw) < 1e-6,
          "two 10 ms steps and one 20 ms step give the same bounded yaw travel");
    const auto resumed = sample(high_mode, t, 250);
    check(resumed.control && resumed.yaw > whole.yaw + 45 * step, "long gap resets the horizontal step reference");
    t.shift_center(0, 0, 1., 0);
    check(sample(normal, t, 255).control && sample(high_mode, t, 255).control &&
          normal.debug_fire_trans_ && !high_mode.debug_fire_trans_,
          "the common motion state still distinguishes translation from fast spin");
  }
  {
    Planner fit(config), baseline(config);
    auto moving = first;
    moving.shift_center(0, 0, 1., 0);
    // 同一条 EKF 轨迹，只改变观测里的横向速度。9 点覆盖 160 ms，避开窗口边界。
    auto history = [&](double vy) {
      auto t = moving;
      for (int ms = -160; ms <= 0; ms += 20)
        t.obs_hist.push_back({start + std::chrono::milliseconds(ms), 4.5 + ms * .001, vy * ms * .001});
      return t;
    };
    const auto valid = history(.5);
    const auto plain = sample(baseline, moving, 0);
    check(plain.control && !baseline.debug_obs_fit_solved_ && !baseline.debug_obs_fit_raw_ok_ &&
          !baseline.debug_obs_fit_used_, "no history skips observation fit");
    const auto cold = sample(fit, valid, 0);
    check(cold.control && fit.debug_obs_fit_solved_ && fit.debug_obs_fit_raw_ok_ &&
          !fit.debug_obs_fit_used_ && fit.debug_obs_fit_raw_.y() > .01 && fit.debug_obs_fit_applied_.isZero() &&
          cold.target_yaw == plain.target_yaw, "first accepted fit does not change target yaw");

    const auto rejected = sample(baseline, history(5.), 10);
    check(rejected.control && baseline.debug_obs_fit_solved_ && !baseline.debug_obs_fit_raw_ok_ &&
          !baseline.debug_obs_fit_used_, "excessive shift rejected after solving");
    const auto corrected = sample(fit, valid, 10);
    const double dy = fit.debug_obs_fit_applied_.y();
    check(corrected.control && fit.debug_obs_fit_solved_ && fit.debug_obs_fit_raw_ok_ && fit.debug_obs_fit_used_ &&
          dy > .01 && std::abs(fit.debug_xyza.y() - baseline.debug_xyza.y() - dy) < 1e-6,
          "accepted correction reaches the predicted plate on the planning copy");
    check(std::abs(corrected.target_yaw - rejected.target_yaw) > 1e-4, "correction changes public target yaw");
    check(sample(fit, valid, 230).control && fit.debug_obs_fit_raw_ok_ && !fit.debug_obs_fit_used_ &&
          fit.debug_obs_fit_applied_.isZero(), "first fit after a long gap is not applied");
    auto switched = valid;
    switched.last_id = (valid.last_id + 1) % 4;
    check(sample(fit, switched, 240).control && fit.debug_obs_fit_raw_ok_ && !fit.debug_obs_fit_used_ &&
          fit.debug_obs_fit_applied_.isZero(), "first fit on another plate is not applied");
    check(!sample(fit, std::nullopt, 250).control && !fit.debug_obs_fit_solved_ &&
          !fit.debug_obs_fit_raw_ok_ && !fit.debug_obs_fit_used_, "missing target clears all fit flags");
    auto invalid_id = valid;
    invalid_id.last_id = -2;
    check(invalid_id.last_armor_id() == -1, "negative plate index is invalid");
    invalid_id.last_id = static_cast<int>(valid.armor_xyza_list().size());
    check(invalid_id.last_armor_id() == -1 && sample(fit, invalid_id, 260).control && !fit.debug_obs_fit_solved_,
          "out-of-range plate skips fit even with a full history");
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
  high.shift_center(-2., 0., 0., 0.);
  sample(p, high, 188);
  const auto cold = sample(reference, first, 190);
  const auto switched = sample(p, first, 190);
  check(cold.control && switched.control && cold.pitch == switched.pitch &&
        cold.pitch_vel == switched.pitch_vel && cold.pitch_acc == switched.pitch_acc,
        "pitch solver does not inherit old iterations");

  Planner brake(config);
  auto moving = make_target(ArmorName::three);
  moving.shift_center(0, 0, 1., 0);
  sample(brake, moving, 0);
  moving.shift_center(0, 0, -1., 0);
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
  return failures ? 1 : 0;
}
