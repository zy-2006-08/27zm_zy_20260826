#include <cmath>
#include <fmt/core.h>  //字符串格式化

#include <atomic>
#include <chrono>              // C++ 的时间库
#include <optional>
#include <opencv2/opencv.hpp>  //OpenCV，图像处理库。OpenCV 是什么：一个装满了" 图像操作函数"的工具箱。读图、画线、画圆、缩放、显示窗口，全靠它
#include <thread>              //线程库
 
//#include <xxx> 是"系统/第三方库"，#include "xxx" 是"本工程自己的文件"。

#include "FrameTiming.hpp"
#include "TargetPublication.hpp"
#include "tools/crc.hpp"
#include "RobotDebug.hpp"
#include "hardware/camera.hpp"                       // 第 9 行：相机驱动，负责从大恒相机取图
#include "hardware/gimbal/gimbal.hpp"                // 第 10 行：串口通信，跟你的 C 板收发数据
#include "vision/detection/TraditionalDetector.hpp"  // 传统 CV 装甲板识别器
#include "vision/detection/YoloSelector.hpp"         // 神经网络识别器
#include "vision/tracking/PoseSolver.hpp"            // 坐标解算（像素 → 三维世界坐标）
#include "vision/tracking/ArmorTracker.hpp"          // 目标跟踪 + 卡尔曼滤波
#include "vision/planning/AimPlanner.hpp"            // 弹道规划 + 火控决策
#include "tools/exiter.hpp"                    // 第 18 行：捕获 Ctrl+C，让程序优雅退出
#include "tools/img_tools.hpp"                 // 第 19 行：画字、画点的小工具
#include "tools/logger.hpp"                    // 第 20 行：打日志（等于串口 printf）
#include "tools/math_tools.hpp"                // 第 21 行：数学工具（四元数转欧拉角、算时间差）
#include "tools/plotter.hpp"                   // 第 22 行：把数据发出去画曲线
#include "tools/thread_safe_queue.hpp"         // 第 23 行：线程安全队列
#include "tools/yaml.hpp"

using namespace std::chrono_literals;  //这行让你能直接写 5ms、3ms 这种字面量
using namespace tools;
//参数名 | 默认值 | 说明文字
const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明，，，，，，，，}"
  "{@config-path   | ../configs/AutoAim.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  tools::Exiter exiter;
  tools::Plotter plotter;

  cv::CommandLineParser cli(argc, argv, keys);  //把上面那张 keys 表和命令行参数一起交给 OpenCV，让它帮忙解析。cv:: 前缀表示这是 OpenCV 命名空间里的东西。
  auto config_path = cli.get<std::string>(0);   // 取出第 0 个位置参数（也就是 @config-path），当成字符串
  if (cli.has("help") || config_path.empty())   //。如果用户敲了 --help，或者配置路径是空的，就打印那张参数说明表然后退出。
  {
    cli.printMessage();
    return 0;
  }

  const auto cfg = tools::load(config_path);
  if (cfg["rmuc_2027"] && cfg["rmuc_2027"].as<bool>())
  {
    tools::logger()->error("2027 目前只验证识别，请用 detect_test -y；尚未验证新板模型和尺寸。");
    return 1;
  }
  const auto source = cfg["time_source"] ? cfg["time_source"].as<std::string>() : "receipt";
  const bool mapped = source == "mapped";
  if (!mapped && source != "receipt")
  {
    tools::logger()->error("time_source 只能为 mapped 或 receipt");
    return 1;
  }
  const double offset_ms = mapped ? cfg["mapped_pose_offset_ms"].as<double>() :
    (cfg["camera_gimbal_offset_ms"] ? cfg["camera_gimbal_offset_ms"].as<double>() : 3.0);
  if (!std::isfinite(offset_ms) || (!mapped && offset_ms < 0) ||
      std::abs(offset_ms) >= frame_timing::max_age.count())
  {
    tools::logger()->error("[对时] {} 偏移无效：{} ms", source, offset_ms);
    return 1;
  }
  const auto offset = std::chrono::duration_cast<frame_timing::Clock::duration>(std::chrono::duration<double, std::milli>(offset_ms));
  const bool clock_debug = cfg["clock_sync_debug"].as<bool>(false);

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);  //打开相机。会自动探测是大恒还是海康，按 yaml 里的曝光、增益、gamma 去配置传感器。
  if (mapped)
  {
    // 用整串 SN 的校验值防止误用另一台相机的实验参数，不记录完整 SN。
    const auto sn = camera.get_camera_sn();
    if (sn.size() != 9 || sn.compare(5, 4, "2714") != 0 ||
        tools::get_crc16(reinterpret_cast<const uint8_t *>(sn.data()), sn.size()) != 4504)
    {
      tools::logger()->error("[对时] 相机不是本车实测设备，换车请重新验收");
      return 1;
    }
    camera.enable_clock_diagnostics();
    tools::logger()->info("[对时] mapped：跟踪用曝光事件中点估计，查 V2 姿态另加 {:.3f} ms，失锁丢帧", offset_ms);
  }
  else tools::logger()->info("[对时] receipt：姿态查询时间 = 图像接收时间 - {:.3f} ms", offset_ms);

  // yolo_debug: 是否打开 YOLO 检测框调试窗口(每帧克隆整张图再 imshow, 约 2~6ms)。
  // 默认关闭保帧率; 调识别时在 yaml 里加 yolo_debug: true 即可打开。
  const bool yolo_debug = cfg["yolo_debug"] ? cfg["yolo_debug"].as<bool>() : false;
  auto_aim::YOLO yolo(config_path, yolo_debug);  //true 通常是 "debug 模式"开关，会让它多画点东西/多打日志
  auto_aim::Detector detector(config_path, true);
  auto_aim::Solver solver(config_path);             //坐标解算器，这是视觉最核心也最难理解的一块。它干的事：
                                                    // 已知装甲板在图像上的 4 个角点（像素坐标），已知装甲板的真实物理尺寸（比如 135mm × 55mm），已知相机的内参矩阵和畸变系数（标定标出来的），就能反算出"这块装甲板在相机前方多远、偏左偏右多少、朝向如何"。这个过程叫 PnP（Perspective-n-Point）。
  auto_aim::Tracker tracker(config_path, &solver);  //创建跟踪器，并把 solver 的地址交给它（&solver 取地址，跟 C 一样），因为跟踪器需要用解算器把装甲板转成世界坐标。
                                                    // 跟踪器干什么：识别器每帧只告诉你"这一帧看到了几块板，各在哪"。跟踪器负责把连续多帧的观测串成"同一辆车的运动轨迹"，并用 EKF（扩展卡尔曼滤波） 估计出这辆车的完整状态：中心位置、速度、自转角度、自转角速度、半径。

  auto_aim::Planner planner(config_path);  //创建规划器。它干两件事：
                                           // 弹道解算：子弹飞行有时间、有重力下坠、有空气阻力。所以不能瞄"目标现在在哪"，要瞄"子弹飞到那儿时目标会在哪"。这里用 MPC（模型预测控制）解出一条云台运动轨迹。
                                           // 火控决策：判断当前枪口是不是对准了，对准了才置 fire = true。

  // 容量为 1 只保证读到最新值，不保证这个值还新鲜。
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);
  TargetPublication<> publication;

  // 反向信箱只传已完成的调试快照。先放空值，首帧绘图不用等规划线程。
  tools::ThreadSafeQueue<std::optional<Eigen::Vector4d>, true> debug_aim_queue(1);
  debug_aim_queue.push(std::nullopt);

  // ============================================================================
  // 【实机主程序的双线程结构】
  // 这里拆成两条独立的线程，靠上面那个容量为 1 的 target_queue 传递最新目标：
  //
  //   视觉线程（下面的 while(!exiter.exit()) 主循环）
  //     节奏 = 相机帧率，取到图才干活。做识别 -> 解算 -> 跟踪，把 Target 塞进队列。
  //
  //   plan_thread（规划线程）
  //     每轮计算、发送指令后休眠 5ms，实际周期还包括计算和通信耗时。
  //
  // 【为什么拆开】识别耗时会波动，规划线程不必等下一帧图像。
  // 如果规划跟着视觉走，一旦某帧识别慢了或丢帧，云台指令就会跟着卡顿，
  // 表现为准星一顿一顿。拆开后即使**没有新的一帧图像**，本线程也会用 EKF 把目标
  // 往前预测到当前时刻再重新规划；观测或姿态过期则不再请求控制。
  // 电控类比：视觉线程像"传感器采样任务"，plan_thread 像固定周期的控制中断，
  // 两者用一个共享变量解耦——只是这里的共享变量做了线程安全封装。
  // ============================================================================
  std::atomic<bool> quit = false;  //线程退出标志。用 atomic 因为主线程写它、plan_thread 读它。等于 volatile bool，但保证了原子性。
  auto plan_thread = std::thread([&]() {
    auto t0 = std::chrono::steady_clock::now();  // 调试曲线横轴的时间零点。
    auto next_probe = t0;
    auto next_clock_log = t0 + 2s;
    frame_timing::Time last_invalidation{};
    uint16_t last_bullet_count = 0;              //记住上一轮的子弹计数，用来检测"是不是刚打出去一发"

    while (!quit)
    {
      auto target = target_queue.front();  // 只读不弹出，同一观测可能用多轮。
      // 单格信箱可能跳过中间的空帧，不能因此跳过失效通知。
      const auto invalidation = publication.invalidated();
      if (invalidation != last_invalidation) planner.invalidate_track();
      last_invalidation = invalidation;
      const auto gs = gimbal.state();
      const auto usable = [&] {
        if (!target) return false;
        const auto latest = gimbal.state();
        const auto now = frame_timing::Clock::now();
        return (!mapped || (latest.mapped_pose_at && frame_timing::fresh(now, *latest.mapped_pose_at))) &&
          publication.usable(*target, now, latest.received_at);
      };
      if (!usable()) target.reset();

      //MPC预测以及+自家火控
      auto plan = planner.plan(target, gs.bullet_speed, gs.yaw);

      // 1. 设置默认值
      uint8_t name = 0;
      float tx = 0.0f;
      float ty = 0.0f;

      // 2. 只有在 target 有值时才去提取数据
      // if (target.has_value())
      // {
      //   name = static_cast<uint8_t>(target->name) + 1;
      //   tx = target->ekf_x()[0];
      //   ty = target->ekf_x()[2];

      //   // tools::logger()->info("{},{},{}", name,tx,ty);
      // }
      // ==================== pitch 坐标约定转换 + 行程限幅 ====================
      // 【为什么要取反】
      // 视觉 plan.pitch 来自弹道解算 asin(...)（tools/trajectory.cpp）, 抬枪补偿重力,
      // 约定【正 = 抬头】。电控 pitch->Target_Angle 与 GIMBAL_088.realAngle.roll 同系,
      // 实测标定为:
      //     最低 = 水平    roll = +0.05      <- 压不下去, 水平即下极限
      //     最高(抬起)     roll = -38.60     <- 越抬数值越小
      // 即电控【负 = 抬头】, 可用区间 [-38.6, +0.05]。两边符号相反。
      //
      // 未取反时发出的是 +8.11deg（见日志 "[Gimbal] mode ... pitch=8.11deg"）, 在电控看来
      // 是压低 8.11 度且超出 +0.05 上限 -> 云台顶死在水平位, 现象即【yaw 跟随、pitch 停在 0 度】。
      //
      // 【vel/acc 必须一起取反】电控 SMC 内 d_error = angle_vel - Target_angle_vel,
      // 只反位置会让前馈朝位置反方向推, 比不反更糟。三者必须同号。
      float tx_pitch = -plan.pitch;
      float tx_pitch_vel = -plan.pitch_vel;
      float tx_pitch_acc = -plan.pitch_acc;

      // 【行程限幅】按实测机械行程钳位(度 -> 弧度), 从源头杜绝越界指令。
      // 电控 stateNORMAL 有 LIMIT(Target_Angle, -38.5f, 1.2f), 但 stateAUTO_ZM 没有,
      // 所以这道保护必须在视觉侧做。上极限取 0.0 而非 +1.2: 实测水平就是下极限。
      constexpr float PITCH_MIN_RAD = -38.0f / 57.2958f;  // 抬头极限(留 0.6 度余量)
      constexpr float PITCH_MAX_RAD = 0.0f / 57.2958f;    // 下极限 = 水平
      if (tx_pitch < PITCH_MIN_RAD)
      {
        tx_pitch = PITCH_MIN_RAD;
        tx_pitch_vel = 0.0f;  // 钳位时清零前馈, 否则前馈继续推向限位外
        tx_pitch_acc = 0.0f;
      }
      if (tx_pitch > PITCH_MAX_RAD)
      {
        tx_pitch = PITCH_MAX_RAD;
        tx_pitch_vel = 0.0f;
        tx_pitch_acc = 0.0f;
      }

      // 限幅是否在生效。持续刷屏说明视觉要求的角度本身超出行程, 那是标定/pitch_offset
      // /目标高度解算的问题, 不是这段转换的问题。
      if (plan.control && (-plan.pitch < PITCH_MIN_RAD || -plan.pitch > PITCH_MAX_RAD))
        tools::logger()->warn("[pitch] 越界被限幅: 请求 {:.2f} deg, 实发 {:.2f} deg", -plan.pitch * 57.2958f, tx_pitch * 57.2958f);

      // 有效结果从复查到同步写返回都与换轨/失效互斥。无控制包不占发布锁。
      const auto send = [&] {
        gimbal.sb_send(plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, tx_pitch, tx_pitch_vel, tx_pitch_acc, tx, ty, name);
      };
      if (plan.control && !publication.commit(usable, send))
      {
        planner.invalidate_track();
        plan = {};
        tx_pitch = tx_pitch_vel = tx_pitch_acc = 0;
        target.reset();
      }
      if (!plan.control) send();
      if (plan.control)
        debug_aim_queue.push(planner.debug_xyza);
      else
        debug_aim_queue.push(std::nullopt);

      // ===== CMDPROBE (临时诊断, 可整段删除) =====
      // 50Hz 记录"发出去的指令"和"云台实际角度", 用来判断震动是视觉乱发还是电控跟不上。
      //   cmd_p  = 发给电控的 pitch(度, 电控约定 负=抬头)   gs_p = 云台实际 pitch(度, 视觉约定 正=抬头)
      //   两者应满足 gs_p ≈ -cmd_p。cmd_pv / cmd_pa 为速度/加速度前馈(度/s, 度/s^2)。
      {
        static int cmd_cnt = 0;
        if (plan.control && (++cmd_cnt % 4 == 0))
          tools::logger()->info(
            "CMDPROBE cmd_p={:.2f} cmd_pv={:.1f} cmd_pa={:.0f} cmd_y={:.2f} cmd_yv={:.1f} gs_p={:.2f} gs_y={:.2f} fire={}",
            tx_pitch * 57.2958f, tx_pitch_vel * 57.2958f, tx_pitch_acc * 57.2958f, plan.yaw * 57.2958f,
            plan.yaw_vel * 57.2958f, gs.pitch, gs.yaw, plan.fire ? 1 : 0);
      }
      // ===== /CMDPROBE =====
      // 边沿检测，跟你检测按键上升沿一个套路：子弹累计计数变大了，说明刚打出去一发。fired 只用于画曲线，方便你对比"下令开火"和"实际打出"之间的延迟。
      auto fired = gs.bullet_count > last_bullet_count;
      last_bullet_count = gs.bullet_count;

      // ===== FIREPROBE (临时诊断, 可整段删除) =====
      // 电控在 mode 从 1 变 2 的【上升沿】拨一发(Shoot.cpp UD_BP_FIRE), 所以这里在同一个上升沿记一条 CMD。
      // gs.bullet_count 增加时再记一条 SHOT(若电控/裁判系统不回传弹数, 就只有 CMD)。
      //   face      = 开火瞬间, 最接近正对我方的那块板偏离正对位置多少度(0 = 正对, 负 = 正在转来, 正 = 已转过)
      //   yaw_err   = 指令 yaw - 云台实际 yaw (度)
      //   pitch_err = 指令 pitch 与云台实际 pitch 之差 (度, 已换算到同一约定)
      // 不装弹也能用: 看 face 的分布判断开火时机, 看 yaw_err/pitch_err 判断开火时云台是否已到位。
      {
        static bool last_fire = false;
        const bool fire_now = plan.control && plan.fire;
        const bool fire_edge = fire_now && !last_fire;
        last_fire = fire_now;
        if ((fire_edge || fired) && target.has_value())
        {
          const auto ex = target->ekf_x();
          const double cazim = std::atan2(ex[2], ex[0]);
          const auto list = target->armor_xyza_list();
          double best = 1e9;
          int best_i = -1;
          for (int i = 0; i < static_cast<int>(list.size()); i++)
          {
            const double d = tools::limit_rad(list[i][3] - cazim);
            if (std::abs(d) < std::abs(best))
            {
              best = d;
              best_i = i;
            }
          }
          const double yaw_err = tools::limit_rad(plan.yaw - gs.yaw / 57.2958) * 57.2958;
          const double pitch_err = tx_pitch * 57.2958 + gs.pitch;
          tools::logger()->info(
            "FIREPROBE {} face={:.1f} pface={:.1f} id={} yaw_err={:.2f} pitch_err={:.2f} vyaw={:.2f} r={:.3f} bullets={} "
            "cx={:.3f} cy={:.3f} vx={:.3f} vy={:.3f} v={:.3f} d={:.2f}",
            fire_edge ? "CMD" : "SHOT", best * 57.2958, planner.debug_fire_pface_deg_, best_i, yaw_err, pitch_err,
            ex[7], ex[8], gs.bullet_count,
            ex[0], ex[2], ex[1], ex[3], std::hypot(ex[1], ex[3]), std::hypot(ex[0], ex[2]));
        }
      }
      // ===== /FIREPROBE =====

      robot_debug::plot_plan(plotter, tools::delta_time(std::chrono::steady_clock::now(), t0), gs, plan, target, tx_pitch, fired);

      if ((mapped || clock_debug) && !quit && frame_timing::Clock::now() >= next_probe)
      {
        // 电控按串口空闲分帧。把探测放在原有 5 ms 间隔里，不和控制帧连写。
        std::this_thread::sleep_for(2ms);
        if (!quit) gimbal.probe_clock();
        const auto now = frame_timing::Clock::now();
        next_probe = now + 250ms;
        if (now >= next_clock_log)
        {
          next_clock_log = now + 2s;
          if (!frame_timing::fresh(now, gs.received_at) || !gs.has_pose_time)
            tools::logger()->warn("[时钟对比] 没有新鲜的 V2 姿态");
          else if (!gs.mapped_pose_at)
            tools::logger()->info("[时钟对比] 暂无有效换算，等待足够的低延迟应答");
          else
            tools::logger()->info("[时钟对比] 序号 {}，收包比估算的读取时刻晚 {:.3f} ms，往返 {:.3f} ms，电控走时偏差 {:.1f} ppm",
              gs.pose_seq, tools::delta_time(gs.received_at, *gs.mapped_pose_at) * 1e3, gs.sync_rtt_us / 1e3, gs.sync_drift_ppm);
        }
        std::this_thread::sleep_for(3ms);
      }
      else
        std::this_thread::sleep_for(5ms);
    }
  });

  cv::Mat img;  //*cv::Mat 是 OpenCV 最核心的类型：一张图。*
  std::chrono::steady_clock::time_point t;
  std::chrono::steady_clock::time_point last_t;

  auto last_timing_log = frame_timing::Clock::now();
  frame_timing::Time previous_observation{};
  int dropped = 0;
  while (!exiter.exit())
  {
    io::CameraTiming timing;
    if (!camera.try_read(img, t, &timing))
    {
      std::this_thread::sleep_for(1ms);  // 无图也能响应 Ctrl+C，规划线程独立检查超时。
      continue;
    }
    const auto start = frame_timing::Clock::now();
    std::optional<Eigen::Quaterniond> pose;
    if (mapped)
    {
      const auto times = frame_timing::mapped_frame(timing, previous_observation, offset);
      if (times && img.size() == cv::Size(1440, 1080))
      {
        t = times->observation;
        pose = gimbal.try_mapped_q(times->pose_query, frame_timing::pose_wait);
      }
    }
    else pose = gimbal.try_q(t - offset, frame_timing::pose_wait);
    const auto aligned = frame_timing::Clock::now();
    if (!pose || !frame_timing::fresh(aligned, t))
    {
      publication.invalidate(aligned);
      target_queue.push(std::nullopt);
      ++dropped;
      if (aligned - last_timing_log >= 2s)
      {
        tools::logger()->warn("[对时] {} 对齐失败，丢弃 {} 帧。相机规格匹配={}，曝光={} us，帧映射={}，姿态可用={}",
          source, dropped, timing.matches_event_profile, timing.exposure_us.value_or(0), timing.mapped_at.has_value(), pose.has_value());
        dropped = 0;
        last_timing_log = aligned;
      }
      continue;
    }
    previous_observation = t;
    const auto & q = *pose;
    solver.set_R_gimbal2world(q);  // 仅姿态查询补偏移，跟踪仍用原图像时间 t。
    // ★2026-09-27: 由传统CV 切换为 YOLOv8 神经网络识别。
    //
    // 【为什么换】实测传统CV 在旋转的四块装甲板上识别率只有 30~40%,
    //   且从未出现 n>=2(四块板转动时几何上必然有角度能同时看到两块) ——
    //   28 个 2 秒统计窗口里"同时>=2块"全是 0%。更致命的是同一块板的 type
    //   在 big/small 之间乱跳(749 : 367), 而 solver 按 type 选 PnP 物点
    //   (BIG_ARMOR_WIDTH=230mm vs SMALL_ARMOR_WIDTH=135mm, 差 1.7 倍),
    //   于是解出的距离在 1.8 / 2.0 / 2.4m 之间跳变。
    //   识别每次断 20 帧远超 max_temp_lost_count=11, tracker 反复销毁重建
    //   (日志特征: vyaw=0.000 且 r=0.200 初值反复出现),
    //   EKF 拿不到连续观测 -> r/vyaw 乱跳 -> 瞄准点乱飞 -> 重投影红框飞出画面。
    //   上面这些都是识别率低的【下游症状】, 不修识别率, 调 tracker 参数没有意义。
    //
    // 【为什么保留 use_traditional: true】
    //   YOLO 路径内部仍会用传统 CV 精修角点（见 vision/detection/models/YoloV8.cpp），
    //   这对 PnP 精度很重要, 不要因为切到神经网络就把它关掉。
    //
    // 【模型选择】由 yaml 的 yolo_name 决定(当前 yolov8), 模型文件
    //   ../assets/yolov8.xml + .bin, 推理设备 device: CPU。
    //   模型选择见 vision/detection/YoloSelector.cpp，OPENVINO_MAKE 在 vision/CMakeLists.txt 定义。
    //
    auto armors = yolo.detect(img);            //识别装甲板。返回 std::list<Armor> —— 这一帧找到的所有装甲板的链表。

    const auto track_state = gimbal.state();
    auto targets = tracker.track(armors, t, auto_aim::TrackSample{track_state.enemy_color, track_state.mode});
    // 在绘图和日志前通知规划线程，发送前复查时拒绝上一条轨迹的结果。
    publication.track(targets.empty() ? 0 : targets.front().track_id());
    const auto tracked = frame_timing::Clock::now();
    if (tracked - last_timing_log >= 2s)
    {
      tools::logger()->info("[对时] {} 观测至取图 {:.2f} ms，等姿态 {:.2f} ms，观测至跟踪 {:.2f} ms，期间丢弃 {} 帧", source,
                            tools::delta_time(start, t) * 1e3, tools::delta_time(aligned, start) * 1e3,
                            tools::delta_time(tracked, t) * 1e3, dropped);
      dropped = 0;
      last_timing_log = tracked;
    }

    // ===== RAWPROBE (临时诊断, 可整段删除) =====
    // ★上一版把这段放在 detector.detect() 之前, 那时 solve() 还没跑,
    //   xyz_in_world / ypr_in_world 全是 0 —— 数据无效。必须放在 track() 之后。
    //
    // 打的是【tracker 之前】的原始识别结果, 每块板一行:
    //   n      = 本帧识别到的板数（关键指标: 应该经常 >=1, 转到某些角度能同时看到 2 块）
    //   d      = PnP 原始距离(m)
    //   xyz    = 世界坐标
    //   yaw    = optimize_yaw 之后的板面朝向(度)
    //   yawraw = PnP 原始 yaw(度), 与 yaw 差得多说明暴力搜索改动大
    //   name   = 数字分类结果(ArmorName 枚举下标), type = 大小板(0=small,1=big)
    //   conf   = 数字分类置信度, 对应 yaml 的 min_confidence
    //   cx,cy  = 图像内归一化中心
    {
      int n = static_cast<int>(armors.size());
      int i = 0;
      for (const auto & a : armors)
      {
        tools::logger()->info(
          "RAWPROBE n={} i={} d={:.4f} xyz=({:.4f},{:.4f},{:.4f}) yaw={:.2f} yawraw={:.2f} "
          "name={} type={} conf={:.3f} cx={:.3f} cy={:.3f}",
          n, i, a.xyz_in_world.norm(), a.xyz_in_world[0], a.xyz_in_world[1], a.xyz_in_world[2],
          a.ypr_in_world[0] * 57.2958, a.yaw_raw * 57.2958,
          static_cast<int>(a.name), static_cast<int>(a.type), a.confidence,
          a.center_norm.x, a.center_norm.y);
        i++;
      }
      if (n == 0) tools::logger()->info("RAWPROBE n=0");
      // 识别率统计: 每 2 秒报一次。识别率过低时 tracker 会,因超过
      // max_temp_lost_count 反复销毁重建(表现为 vyaw=0.000 / r=0.200 反复出现),
      // 那时 EKF 永远收敛不了, 上层所有瞄准逻辑都无意义。
      static int cnt_total = 0, cnt_hit = 0, cnt_multi = 0;
      static auto last_report = std::chrono::steady_clock::now();
      cnt_total++;
      if (n >= 1) cnt_hit++;
      if (n >= 2) cnt_multi++;
      auto now2 = std::chrono::steady_clock::now();
      if (now2 - last_report > std::chrono::seconds(2))
      {
        last_report = now2;
        tools::logger()->warn(
          "[识别率] 近2秒 {} 帧, 有目标 {} 帧 ({:.0f}%), 同时>=2块 {} 帧 ({:.0f}%)",
          cnt_total, cnt_hit, cnt_total ? 100.0 * cnt_hit / cnt_total : 0.0,
          cnt_multi, cnt_total ? 100.0 * cnt_multi / cnt_total : 0.0);
        cnt_total = cnt_hit = cnt_multi = 0;
      }
    }
    // ===== /RAWPROBE =====  //跟踪 + EKF 更新。输入这一帧的装甲板列表和时间戳，输出 std::list<Target> —— 当前正在跟踪的车。q
    // recor.record(img, q, t);

    auto now = std::chrono::steady_clock::now();
    double fps = 1. / tools::delta_time(now, last_t);
    // tools::draw_text(img, "fps: "+std::to_string(fps), cv::Point(40, 130));
    last_t = now;
    tools::logger()->info("fps:: {:.2f}", fps);  //并打印帧率。

    auto ypr = tools::eulers(q, 2, 1, 0);  //四元数转欧拉角

    float yaw_deg = ypr[0] * 180.0 / M_PI;  //弧度转度
    float pitch_deg = ypr[1] * 180.0 / M_PI;
    float roll_deg = ypr[2] * 180.0 / M_PI;
    // std::cout << "DK_Yaw: " << yaw_deg << std::endl;
    // std::cout << "DK_Pitch: " << pitch_deg << std::endl;
    if (yaw_deg == 0 || pitch_deg == 0) std::cout << "shit" << std::endl;
    //     在图上写字，方便你在窗口里直接看到云台角度。
    // fmt::format("rb_Yaw {:.2f}", yaw_deg)：生成字符串，比如 "rb_Yaw 12.35"。
    // {40, 40}：位置，图像坐标 (x=40, y=40)。图像坐标原点在左上角，x 往右，y 往下（不是数学里的左下原点，这点常搞错）。所以 (40,40) 是左上角附近。第二行 y=80，往下 40 像素。
    // {0, 128, 255}：颜色，BGR 顺序（不是 RGB）。B=0, G=128, R=255 → 橙色。下一行 {0,255,255} → B=0,G=255,R=255 → 黄色。
    tools::draw_text(img, fmt::format("rb_Yaw {:.2f}", yaw_deg), {40, 40}, {0, 128, 255});
    tools::draw_text(img, fmt::format("rb_Pitch {:.2f}", pitch_deg), {40, 80}, {0, 255, 255});

    if (!targets.empty())
    {
      target_queue.push(targets.front());
      robot_debug::draw_target(img, solver, targets.front(), q, debug_aim_queue.front());
    }
    else
    {
      // 丢失目标后清空信箱，避免规划线程继续使用上次的目标。
      target_queue.push(std::nullopt);
    }

    cv::resize(img, img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("reprojection", img);
    auto key = cv::waitKey(1);//这行有两个作用，第二个很多人不知道：
    // 等 1 毫秒看有没有按键，返回按键的 ASCII 码（没按返回 -1）
    // 它同时负责刷新窗口。OpenCV 的 imshow 只是提交图像，真正的绘制发生在 waitKey 里。没有 waitKey，窗口会一片空白或卡死。 这是 OpenCV 的固定套路：imshow 后面必须跟 waitKey。
    if (key == 'q') break;
    if (key == 'r') gimbal.toggle_debug_mode();
  }
  quit = true;
  if (plan_thread.joinable()) plan_thread.join();

  // 获取当前下位机发来的云台状态数据
  auto current_state = gimbal.state();

  // 最后发一包"停止控制"给电控。
  gimbal.sb_send(false, false, current_state.yaw / 57.3f, 0.0f, 0.0f, current_state.pitch / 57.3f, 0.0f, 0.0f, 0, 0, 0);

  return 0;
}
