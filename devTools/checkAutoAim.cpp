// 独立离线检查。同步 RobotMain 及各构造函数的读取契约，不链接设备或规划器。
#include <yaml-cpp/yaml.h>
#include "tools/math_tools.hpp"

#include <cmath>
#include <iostream>
#include <iterator>
#include <set>
#include <sstream>
#include <string>

namespace
{
  using std::string;
  enum Type { Number, Integer, Boolean, Text, Roi, V1, V2, V3, V5, V9 };
  constexpr const char * names[] = {"数", "整数", "布尔", "字符串", "映射", "数[1]", "数[2]", "数[3]", "数[5]", "数[9]"};
  struct Field
  {
    string key;
    Type type;
    string unit, role;
    string fallback = "";  // 空表示无默认值；条件必填在检查时判定。
  };

  // src/RobotMain.cpp、hardware/{camera,gimbal/gimbal}.cpp、vision/{tracking,detection}
  const Field general[] = {
    {"time_source", Text, "模式", "车端/对时保护", "receipt"},
    {"mapped_pose_offset_ms", Number, "ms", "车端/对时保护"},
    {"camera_gimbal_offset_ms", Number, "ms", "车端/对时保护", "3"},
    {"clock_sync_debug", Boolean, "开关", "车端/诊断", "false"},
    {"camera_name", Text, "品牌", "车端"}, {"camera_sn", Text, "序列号", "车端", "空串"},
    {"exposure_us", Number, "µs", "车端"}, {"gain", Number, "单位未核", "车端"},
    {"camera_fps", Number, "帧/s", "车端/仅海康", "保留设备值"},
    {"gamma", Number, "指数", "车端/仅大恒"}, {"img_gamma", Number, "指数", "车端"},
    {"flip", Boolean, "开关", "车端"}, {"mirror", Boolean, "开关", "车端"},
    {"com_port", Text, "路径", "车端"}, {"gimbal_y1", Integer, "有符号轴号", "车端"},
    {"gimbal_p2", Integer, "有符号轴号", "车端"}, {"gimbal_r3", Integer, "有符号轴号", "车端"},
    {"R_gimbal2imubody", V9, "旋转", "车端"}, {"camera_matrix", V9, "内参/像素", "车端"},
    {"distort_coeffs", V5, "畸变系数", "车端"}, {"R_camera2gimbal", V9, "旋转", "车端"},
    {"t_camera2gimbal", V3, "m", "车端"}, {"enemy_color", Text, "敌色", "车端/筛选"},
    {"yolo_name", Text, "模型", "识别"}, {"yolov8_model_path", Text, "路径", "识别"},
    {"classify_model", Text, "路径", "识别"}, {"device", Text, "设备", "车端"},
    {"min_confidence", Number, "置信度", "识别"}, {"use_traditional", Boolean, "开关", "识别", "false"},
    {"use_roi", Boolean, "开关", "识别"}, {"roi", Roi, "像素", "识别"},
    {"threshold", Number, "灰度", "识别"}, {"max_angle_error", Number, "°", "识别"},
    {"min_lightbar_ratio", Number, "比值", "识别"}, {"max_lightbar_ratio", Number, "比值", "识别"},
    {"min_lightbar_length", Number, "像素", "识别"}, {"min_armor_ratio", Number, "比值", "识别"},
    {"max_armor_ratio", Number, "比值", "识别"}, {"max_side_ratio", Number, "比值", "识别"},
    {"max_rectangular_error", Number, "°", "识别"}, {"min_detect_count", Integer, "帧", "跟踪/确认"},
    {"max_temp_lost_count", Integer, "帧", "跟踪/丢失"}, {"outpost_max_temp_lost_count", Integer, "帧", "跟踪/丢失"},
  };

  // vision/planning/{PlannerConfig.cpp,AimPlanner.hpp,GimbalMpc.cpp}；类别见 doc/规划器换车核对表.md。
  const Field planner[] = {
    {"yaw_offset", Number, "°", "车"}, {"pitch_offset", Number, "°", "车"},
    {"low_speed_yaw_step_limit_deg", Number, "°/规划调用", "车/限幅保护", "1"},
    {"low_speed_yaw_vel_limit_deg", Number, "°/s", "车/限幅保护", "60"},
    {"fire_cmd_gimbal_tol_deg", Number, "°", "车/跟随保护", "0"},
    {"max_yaw_acc", Number, "rad/s²", "车/规划限幅"}, {"max_pitch_acc", Number, "rad/s²", "车/规划限幅"},
    {"leaving_angle", Number, "°", "策"}, {"spin_select_tau", Number, "s", "策", "0"},
    {"spin_enter_high", Number, "rad/s", "策", "90/57.3"}, {"spin_exit_high", Number, "rad/s", "策", "90/57.3"},
    {"low_speed_yaw_spin_vyaw", Number, "rad/s", "策/限幅分支", "0.6"},
    {"small_armor_tolerance", Number, "m", "策/窗口"}, {"big_armor_tolerance", Number, "m", "策/窗口"},
    {"tower_and_base_armor_tolerance_", Number, "m", "策/窗口"},
    {"fire_exit_scale", Number, "倍", "策/窗口", "1"}, {"fire_confirm_time", Number, "s", "策/确认保护", "0"},
    {"fire_switch_settle_time", Number, "s", "策/换板保护", "0"},
    {"high_spin_window_vyaw_slow", Number, "rad/s", "策/窗口", "3"},
    {"high_spin_armor_tolerance_slow", Number, "m", "策/窗口", "0"},
    {"high_spin_window_vyaw_fast", Number, "rad/s", "策/窗口", "7"},
    {"high_spin_armor_tolerance", Number, "m", "策/窗口", "0"},
    {"high_spin_center_vel_ff", Boolean, "开关", "策", "false"},
    {"high_spin_center_ff_min_speed", Number, "m/s", "策", "0.3"},
    {"trans_fire_speed", Number, "m/s", "策/判定分支", "0.3"},
    {"fire_brake_decel", Number, "m/s²", "策/急刹保护", "0"}, {"fire_brake_hold", Number, "s", "策/减速保护", "0.15"},
    {"fire_trans_aim_tol_deg", Number, "°", "策/平移保护", "0"}, {"fire_trans_hold_scale", Number, "倍", "策/平移保护", "1.25"},
    {"obs_fit_enable", Boolean, "开关", "策", "false"}, {"obs_fit_window", Number, "s", "策", "0.2"},
    {"obs_fit_order", Integer, "阶", "策", "2"}, {"obs_fit_max_shift", Number, "m", "策/修正限制", "0.3"},
    {"obs_fit_max_dv", Number, "m/s", "策/修正限制", "1.5"}, {"obs_fit_vel_only", Boolean, "开关", "策", "false"},
    {"Q_yaw", V2, "权重", "策"}, {"R_yaw", V1, "权重", "策"},
    {"Q_pitch", V2, "权重", "策"}, {"R_pitch", V1, "权重", "策"},
    {"low_speed_yaw_limit_switch_only", Boolean, "开关", "补/限幅", "false"},
    {"low_speed_yaw_switch_jump_deg", Number, "°", "补/限幅", "0.5"},
    {"low_speed_yaw_spin_hold", Number, "s", "补/限幅", "0.3"},
    {"low_speed_yaw_step_follow_center", Boolean, "开关", "补/限幅", "false"},
    {"low_speed_yaw_follow_min_speed", Number, "m/s", "补/限幅", "0.5"},
    {"low_speed_yaw_follow_gain", Number, "倍", "补/限幅", "1.5"},
    {"low_speed_yaw_vel_follow_cmd", Boolean, "开关", "补/限幅", "false"},
    {"fire_extra_delay", Number, "s", "补/判定"}, {"shoot_latency_near_dist", Number, "m", "补/延迟表"},
    {"shoot_latency_near", Number, "s", "补/延迟表"}, {"shoot_latency_far_dist", Number, "m", "补/延迟表"},
    {"shoot_latency_far", Number, "s", "补/延迟表"}, {"high_spin_left_shift", Number, "m", "补/窗口", "0"},
    {"high_spin_left_shift_min_speed", Number, "m/s", "补/窗口", "0.5"},
    {"target_dist_error", Number, "m", "零"}, {"decision_speed", Number, "rad/s", "零"},
    {"high_speed_delay_time", Number, "s", "零"}, {"low_speed_delay_time", Number, "s", "零"},
  };
  const Field optional[] = {
    {"fire_max_duration", Number, "s", "未核/时长保护", "0"}, {"fire_center_ratio", Number, "比值", "未核/窗口", "1"},
    {"low_speed_coming_angle", Number, "°", "未核/选板", "60"}, {"low_speed_leaving_angle", Number, "°", "未核/选板", "leaving_angle"},
    {"spin_high_settle_time", Number, "s", "未核/稳定保护", "0"}, {"spin_vyaw_settle_time", Number, "s", "未核/稳定保护", "0"},
    {"spin_vyaw_stable_band", Number, "rad/s", "未核/稳定保护", "0"},
    {"fire_decel_ratio", Number, "比值", "未核/减速保护", "0"}, {"fire_decel_window", Number, "s", "未核/减速保护", "0.1"},
    {"trans_accel_gain", Number, "倍", "未核", "0"}, {"trans_accel_window", Number, "s", "未核", "0.1"},
    {"trans_accel_max", Number, "m/s²", "未核", "4"}, {"trans_accel_extra_time", Number, "s", "未核", "0"},
    {"trans_accel_deadzone", Number, "m/s²", "未核", "1"}, {"obs_fit_smooth_tau", Number, "s", "未核", "0"},
    {"obs_fit_blend", Number, "比值", "未核", "1"}, {"obs_fit_fast_thr", Number, "m", "未核", "0"},
  };
  static_assert(std::size(general) == 43 && std::size(planner) == 57 && std::size(optional) == 17);

  // 当前文件以外，主链还能识别的开关和覆盖项（TargetMotion.hpp、YoloSelector.cpp）。
  const Field extra[] = {
    {"rmuc_2027", Boolean, "开关", "启动保护", "false"}, {"yolo_debug", Boolean, "开关", "诊断", "false"},
    {"yolov8_backend", Text, "后端", "车端", "auto"}, {"yolov8_engine_path", Text, "路径", "车端", "../assets/yolov8_fp16.engine"},
    {"yolo11_model_path", Text, "路径", "识别"}, {"yolov5_model_path", Text, "路径", "识别"},
    {"ekf_gap_vyaw_limit", Boolean, "开关", "跟踪", "false"}, {"ekf_gap_s", Number, "s", "跟踪", "0.06"},
    {"ekf_gap_max_dvyaw", Number, "rad/s", "跟踪", "0.3"}, {"ekf_vyaw_q", Number, "单位未核", "跟踪", "0"},
    {"ekf_trans_q", Number, "单位未核", "跟踪", "0"}, {"ekf_angle_r_scale", Number, "倍", "跟踪", "1"},
    {"ekf_angle_r_max_vyaw", Number, "rad/s", "跟踪", "1e9"}, {"ekf_angle_r_warmup", Integer, "次", "跟踪", "0"},
    {"ekf_angle_r_gate_deg", Number, "°", "跟踪", "内部1e9 rad"}, {"ekf_angle_r_bypass_frames", Integer, "帧", "跟踪", "30"},
    {"ekf_angle_r_min_vyaw", Number, "rad/s", "跟踪", "0"},
  };

  struct Report
  {
    std::ostream & out;
    int errors = 0, warnings = 0;
    void error(const string & msg) { ++errors; out << "错误：" << msg << '\n'; }
    void warn(const string & msg) { ++warnings; out << "警告：" << msg << '\n'; }
  };

  void keys(const YAML::Node & map, const std::set<string> & known, Report & r, string prefix = "")
  {
    std::set<string> seen;
    for (const auto & entry : map)
    {
      if (!entry.first.IsScalar()) { r.error(prefix + "键必须是标量"); continue; }
      const string key = entry.first.Scalar();
      if (!seen.insert(key).second) r.error(prefix + key + " 重复键");
      if (!known.count(key)) r.warn(prefix + key + " 未知键，当前清单未使用");
    }
  }

  void value(const YAML::Node & n, const Field & f, Report & r, bool use_roi)
  {
    auto number = [&](const YAML::Node & v) {
      if (!std::isfinite(v.as<double>())) r.error(f.key + " 含非有限数");
    };
    if (f.type == Roi)
    {
      if (!n.IsMap()) { r.error("roi 应为映射"); return; }
      const std::set<string> parts{"x", "y", "width", "height"};
      keys(n, parts, r, "roi.");
      for (const auto & p : parts)
      {
        if (!n[p]) { r.error("缺少 roi." + p); continue; }
        try { n[p].as<int>(); }
        catch (const YAML::Exception &) { r.error("roi." + p + " 应为整数"); }
      }
      if (use_roi)
      {
        for (string axis : {"x", "y"})
        {
          int start = n[axis].as<int>(0), size = n[axis == "x" ? "width" : "height"].as<int>(1);
          if (start < 0 || (size <= 0 && !(size == -1 && start == 0)))
            r.error("roi." + axis + " 起点须非负，尺寸须正或从零开始取全幅(-1)");
        }
      }
      else r.out << "  未使用：use_roi=false，仍须读取四个整数\n";
    }
    else if (f.type >= V1)
    {
      constexpr size_t sizes[] = {1, 2, 3, 5, 9};
      if (!n.IsSequence() || n.size() != sizes[f.type - V1]) r.error(f.key + " 形状应为 " + names[f.type]);
      else for (const auto & v : n) number(v);
    }
    else if (f.type == Number) number(n);
    else if (f.type == Integer) n.as<int>();
    else if (f.type == Boolean) n.as<bool>();
    else if (!n.IsScalar() || (n.Scalar().empty() && f.key != "camera_sn")) r.error(f.key + " 应为非空字符串标量");
  }

  Report check(const YAML::Node & cfg, std::ostream & out)
  {
    Report r{out};
    if (!cfg.IsMap()) { r.error("顶层应为单个映射"); return r; }
    std::set<string> known;
    auto text = [&](const string & k, string d = "") {
      const auto n = cfg[k];
      return n && n.IsScalar() ? n.Scalar() : d;
    };
    const string source = text("time_source", "receipt"), camera = text("camera_name"), model = text("yolo_name");
    const bool mapped = source == "mapped", v8 = model == "yolov8";
    const bool use_roi = cfg["use_roi"].as<bool>(false);
    int supplied = 0, required = 0;
    auto section = [&](const auto & fields, bool baseline, bool planning) {
      for (const Field & f : fields)
      {
        const auto & k = f.key;
        known.insert(k);
        const auto n = cfg[k];
        bool unused = (k == "mapped_pose_offset_ms" && !mapped) || (k == "camera_gimbal_offset_ms" && mapped) ||
          (k == "camera_fps" && camera == "daheng") || (k == "gamma" && camera == "hikrobot") ||
          (k == "yolo11_model_path" && model != "yolo11") || (k == "yolov5_model_path" && model != "yolov5") ||
          (k == "yolov8_model_path" && (model == "yolo11" || model == "yolov5")) ||
          ((k == "yolov8_backend" || k == "yolov8_engine_path") && !v8) ||
          (k == "use_traditional" && !v8 && model != "yolov5");
        bool conditional = k == "gamma" && camera == "auto";
        bool must = f.fallback.empty() || (k == "use_traditional" && model == "yolov5");
        if (planning) { supplied += n.IsDefined(); required += must; }
        if (!planning && !baseline && !n && (unused || !must)) continue;
        out << k << " | " << names[f.type] << ' ' << f.unit << " | " << f.role << " | ";
        if (unused) out << "本分支未使用";
        else if (conditional) out << "自动选到大恒时必填";
        else if (must) out << "必填";
        else out << "可选，默认=" << f.fallback;
        if (!n)
        {
          out << " | 未写\n";
          if (unused) continue;
          if (conditional) r.warn(k + " 缺失，自动选到大恒将无法启动");
          else if (must) r.error("缺少必填项 " + k);
          else if (baseline) r.warn(k + " 缺少基线可选项，回退到 " + f.fallback);
          continue;
        }
        out << " | ";
        if (k == "camera_sn") out << (text(k).empty() ? "空串" : "已隐藏");
        else if (n.IsScalar()) out << n.Scalar();
        else out << (n.IsMap() ? "映射" : n.IsSequence() ? "序列" : "空值") << "(" << n.size() << ")";
        out << '\n';
        try { value(n, f, r, use_roi); }
        catch (const YAML::Exception &) { r.error(k + " 类型应为 " + names[f.type]); }
      }
    };
    out << "键 | 类型/单位 | 属性 | 读取规则 | 输入（未使用分支仍核类型）\n";
    section(general, true, false);
    out << "规划：车=换车复核，策=策略，补=历史补偿，零=基线等效；属性按基线，不代表实测。\n";
    section(planner, true, true);
    section(optional, false, true);
    section(extra, false, false);
    keys(cfg, known, r);
    out << "顶层条目=" << cfg.size() << "；规划已写=" << supplied << "/74，必填=" << required
        << "，未写=" << 74 - supplied << "（基线 100/57/17）\n";
    if (r.errors) return r;  // 后续只在类型和依赖齐全时求生效值。

    auto num = [&](const string & k, double d = 0) { return cfg[k].as<double>(d); };
    if (cfg["rmuc_2027"].as<bool>(false)) r.error("rmuc_2027=true：RobotMain 拒绝启动");
    if (!mapped && source != "receipt") r.error("time_source 只允许 mapped/receipt");
    if (mapped && std::abs(num("mapped_pose_offset_ms")) >= 100) r.error("mapped_pose_offset_ms 绝对值须 <100 ms");
    if (!mapped && (num("camera_gimbal_offset_ms", 3) < 0 || num("camera_gimbal_offset_ms", 3) >= 100))
      r.error("camera_gimbal_offset_ms 须在 [0,100) ms");
    if (camera != "auto" && camera != "daheng" && camera != "hikrobot") r.error("camera_name 只允许 auto/daheng/hikrobot");
    if (cfg["camera_fps"] && camera != "daheng")
    {
      float fps = cfg["camera_fps"].as<float>(0);
      if (!std::isfinite(fps) || fps <= 0) r.error("camera_fps 海康分支要求有限正 float");
    }
    if (!tools::valid_gimbal_axes(cfg["gimbal_y1"].as<int>(), cfg["gimbal_p2"].as<int>(), cfg["gimbal_r3"].as<int>()))
      r.error("gimbal_y1 轴索引与 gimbal_p2、gimbal_r3 必须分别使用不同的轴（±1/±2/±3）");
    for (string k : {"R_camera2gimbal", "R_gimbal2imubody"})
    {
      const auto data = cfg[k].as<std::vector<double>>();
      if (!tools::valid_rotation(Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(data.data())))
        r.error(k + " 须为右手正交旋转矩阵");
    }
    const string color = text("enemy_color");
    if (color != "auto" && color != "blue" && color != "red") r.error("enemy_color 应为 auto/blue/red，其他值会落到 blue");
    if (!v8 && model != "yolo11" && model != "yolov5" && model != "yolo7" && model != "yolov7") r.error("yolo_name 未知模型");
    if (v8 && text("yolov8_backend", "auto") != "auto" && text("yolov8_backend") != "openvino" && text("yolov8_backend") != "tensorrt")
      r.warn("yolov8_backend 未知，将走 OpenVINO 分支");
    for (string k : {"lightbar_ratio", "armor_ratio"})
      if (num("min_" + k) >= num("max_" + k)) r.error(k + " 严格筛选区间为空");
    for (string k : {"max_yaw_acc", "max_pitch_acc"})
      if (num(k) < 0) r.error(k + " 为负会使规划下界高于上界");
    if (std::abs(num("shoot_latency_far_dist") - num("shoot_latency_near_dist")) <= 0.1)
      r.error("shoot_latency_far_dist 与 shoot_latency_near_dist 绝对差须 >0.1 m");
    if (!cfg["low_speed_leaving_angle"]) out << "低速离板角继承 leaving_angle=" << text("leaving_angle") << "°\n";
    if (num("spin_exit_high", 90./57.3) > num("spin_enter_high", 90./57.3))
      r.warn("spin_exit_high 将下调至 spin_enter_high=" + text("spin_enter_high", "90/57.3"));
    if (num("obs_fit_order", 2) < 1 || num("obs_fit_order", 2) > 2) r.warn("obs_fit_order 将截到 [1,2]");
    if (num("obs_fit_blend", 1) < 0 || num("obs_fit_blend", 1) > 1) r.warn("obs_fit_blend 将截到 [0,1]");
    if (num("fire_trans_hold_scale", 1.25) < 1) r.warn("fire_trans_hold_scale 将提升至 1");
    if (num("high_spin_armor_tolerance_slow") > 0 && (num("high_spin_armor_tolerance") <= 0 ||
        num("high_spin_window_vyaw_fast", 7) <= num("high_spin_window_vyaw_slow", 3)))
      r.warn("high_spin_armor_tolerance_slow 未使用：快端宽度非正或快端转速不高于慢端");
    if (num("fire_brake_decel") <= 0) r.warn("fire_brake_decel：急刹检测关闭");
    if (num("fire_brake_hold", 0.15) <= 0) r.warn("fire_brake_hold：无正保持时间");
    if (num("fire_confirm_time") <= 0) r.warn("fire_confirm_time：无正确认时长，仍有新观测要求");
    if (num("fire_switch_settle_time") <= 0) r.warn("fire_switch_settle_time：无正换板等待");
    if (num("fire_cmd_gimbal_tol_deg") <= 0 || num("fire_trans_aim_tol_deg") <= 0)
      r.warn("fire_cmd_gimbal_tol_deg 或 fire_trans_aim_tol_deg 非正，平移双角度规则未启用");
    if (num("low_speed_yaw_vel_limit_deg", 60) <= 0) r.warn("low_speed_yaw_vel_limit_deg：对应前馈限幅关闭");
    return r;
  }

  int self_test()
  {
    // 合成最小输入，不依赖现场文件；只验证离线契约。
    string base;
    auto append = [&](const auto & group) {
      for (const auto & f : group)
      {
        if (!f.fallback.empty() || f.key == "mapped_pose_offset_ms" || f.key == "gamma") continue;
        const char * samples[] = {"1", "1", "false", "test", "{x: 0, y: 0, width: -1, height: -1}",
                                  "[1]", "[1,0]", "[1,2,3]", "[1,2,3,4,5]", "[1,0,0,0,1,0,0,0,1]"};
        string v = samples[f.type];
        if (f.key == "camera_name") v = "hikrobot";
        if (f.key == "gimbal_p2") v = "2";
        if (f.key == "gimbal_r3") v = "3";
        if (f.key == "enemy_color") v = "auto";
        if (f.key == "yolo_name") v = "yolov8";
        if (f.key == "shoot_latency_far_dist" || f.key == "max_lightbar_ratio" || f.key == "max_armor_ratio") v = "2";
        base += f.key + ": " + v + "\n";
      }
    };
    append(general);
    append(planner);
    int failures = 0;
    auto test = [&](string old, string replacement, string expected, bool reject = true) {
      string input = base;
      input.replace(input.find(old), old.size(), replacement);
      std::ostringstream log;
      auto result = check(YAML::Load(input), log);
      bool ok = (result.errors != 0) == reject && log.str().find(expected) != string::npos;
      std::cout << (ok ? "通过：" : "失败：") << expected << '\n';
      if (!ok) ++failures;
    };
    test("", "", "低速离板角继承 leaving_angle=1", false);
    test("", "fire_brake_decell: 3\n", "警告：fire_brake_decell 未知键", false);
    test("", "obs_fit_order: 3\n", "警告：obs_fit_order 将截到", false);
    test("", "time_source: mapped\n", "缺少必填项 mapped_pose_offset_ms");
    test("", "camera_fps: 0\n", "错误：camera_fps");
    test("", "gain: 2\n", "gain 重复键");
    test("x: 0", "x: 1, x: 0", "roi.x 重复键");
    test("height: -1", "height: false", "roi.height 应为整数");
    test("yaw_offset: 1", "", "缺少必填项 yaw_offset");
    test("Q_yaw: [1,0]", "Q_yaw: [1]", "Q_yaw 形状");
    test("R_pitch: [1]", "R_pitch: [.inf]", "R_pitch 含非有限数");
    test("", "fire_confirm_time: .nan\n", "fire_confirm_time 含非有限数");
    test("", "obs_fit_enable: 0.2\n", "obs_fit_enable 类型");
    test("shoot_latency_far_dist: 2", "shoot_latency_far_dist: 1", "绝对差须 >0.1");
    test("gimbal_y1: 1", "gimbal_y1: 0", "gimbal_y1 轴索引");
    test("gimbal_p2: 2", "gimbal_p2: -2", "低速离板角继承 leaving_angle=1", false);
    test("gimbal_p2: 2", "gimbal_p2: -1", "轴索引");
    test("R_camera2gimbal: [1,0,0,0,1,0,0,0,1]", "R_camera2gimbal: [1,0,0,0,1,0,0,0,-1]", "R_camera2gimbal 须为右手正交旋转矩阵");
    test("R_gimbal2imubody: [1,0,0,0,1,0,0,0,1]", "R_gimbal2imubody: [0,0,0,0,0,0,0,0,0]", "R_gimbal2imubody 须为右手正交旋转矩阵");
    return failures ? 1 : 0;
  }
}

int main(int argc, char ** argv)
{
  if (argc != 2) { std::cout << "用法：./checkAutoAim ../configs/AutoAim.yaml 或 --self-test\n"; return 2; }
  try
  {
    if (string(argv[1]) == "--self-test") return self_test();
    const auto docs = YAML::LoadAllFromFile(argv[1]);
    if (docs.size() != 1) { std::cout << "错误：需要恰好一个 YAML 文档\n"; return 1; }
    auto result = check(docs.front(), std::cout);
    std::cout << "未核：未列出的范围、设备身份、标定精度、图像边界、模型及实车保护效果。软件判定不等于硬件禁发。\n"
              << "错误 " << result.errors << "，警告 " << result.warnings << '\n';
    return result.errors ? 1 : 0;
  }
  catch (const YAML::Exception & e) { std::cout << "错误：YAML 读取失败：" << e.what() << '\n'; return 1; }
}
