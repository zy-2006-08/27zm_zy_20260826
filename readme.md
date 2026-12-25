# 步兵装甲板自瞄

日常调车先看 [Mac 通过 Remote-SSH 操作 Linux 小电脑](doc/怎么编译运行.md)。新装小电脑看第 3 节。

## 1. 这个仓库是什么

一份精简过的 RoboMaster 步兵**装甲板自瞄**代码。做的事情只有一条链路：

工业相机取图 → 神经网络找装甲板 → PnP 解算出位置 → 卡尔曼滤波跟踪 → 弹道解算 → 算出 yaw / pitch 和开火指令 → 串口发给电控 C 板。

主程序的**源码**是 `src/RobotMain.cpp`，编译出的**程序**仍叫 `rb_auto_aim_debug`。配置改名后要重新编译；外部脚本如果写死了配置路径，也要改成下表中的新文件名。Linux 区分大小写。

### 现在用哪个配置？

| 文件 | 谁在用 |
| --- | --- |
| [AutoAim.yaml](configs/AutoAim.yaml) | 步兵自瞄主程序和诊断工具。调车看这一份。 |
| [Calibration.yaml](configs/Calibration.yaml) | 采集、标定和相机调参。标定结果不会自动写进主配置。 |
| [DetectionTest.yaml](configs/DetectionTest.yaml) | `detect_test` 默认识别测试。 |
| [Detection2027.yaml](configs/Detection2027.yaml) | `detect_test -y` 手动指定的 2027 类别对照测试。 |

- `AutoAim.yaml` 是旧板调车配置，不是比赛配置。规划器只有一条计算路径，仍能产生开火请求；调试时必须物理断能。旧版配置不能和新版程序混用。
- YOLOv8 只用网络角点，缩放宽高取最近整数（1440×1080 → 416×312，再补黑至 416×416）。旧配置的 `use_traditional: true` 会报错。传统识别仍用 `DetectionTest.yaml`；`detect_test -y -m=yolov5` 沿用旧测试的灯条精修，其他旧模型仍需各自的配置，不能只修改 `AutoAim.yaml` 的模型名。
- 海康使用 `AutoAim.yaml` 时，每次打开和重连都请求 `camera_fps: 120`。没有该键则保留设备当前帧率，大恒忽略此键。设置失败会告警并继续取图；`ResultingFrameRate` 是设备估算值，不是算法实际 FPS。不写相机永久用户集。
- Jetson 编译支持 TensorRT 不代表实际启用。默认 `auto` 需要该机适用的 `assets/yolov8_fp16.engine`，缺文件会回退到 OpenVINO。引擎不进 Git，换设备后重新验证；以启动日志 `TensorRT (GPU)` 为准。
- `configs/Detection2027.yaml`：只做新规则的**类别对照**。先停掉其它占用相机的程序，再从仓库根目录执行 `cd build && ./detect_test -y ../configs/Detection2027.yaml`。不用接电控，终端每 50 帧打印累计命中和当前类别，Ctrl+C 退出。实机主程序会在开串口前拒绝此配置。

2027 对照仍使用旧权重，保留旧标签下标，排除 2、5 和未知类别，将 1、3、4、哨兵、前哨站和基地普通板按小板类别处理，关闭旧灯条精修。**不能据此证明新点阵板能被识别**，也不能区分飞镖模块。待取得实物图像、角点定义和尺寸后再验证模型、测距和跟踪。

### 断流时会怎样？

`AutoAim.yaml` 的 `time_source: mapped` 让 `RobotMain` 把相机帧头和 V2 电控读取陀螺仪的时间分别换算到小电脑的单调时钟。跟踪时间为帧头加 1.82042 ms（曝光事件中点估计），仅查姿态时再加 `mapped_pose_offset_ms: 4.125`。不再减 3 ms。预热、失锁、映射倒退或缺姿态时不混用收包历史。日志的“观测至跟踪”从估计中点算起。

这组参数只在本车横向记录上验证过，不是物理曝光和 IMU 采样的绝对时间。要求配套 V2 对时固件和原海康相机（尾号 2714，MV-CS016-10UC，固件 V4.5.3 251219 1723896，1440×1080，手动曝光 3500 µs，连续 120 FPS）。设备不匹配会拒绝启动或丢帧。换车、换设备或改设置要重新验证。旧配置没有 `time_source` 或手动改成 `receipt` 并重启时，才按原来的收图时间跟踪、减 `camera_gimbal_offset_ms`（默认 3 ms）查收包姿态。标定程序未切换。

**先升级视觉，再升级电控。** 视觉按帧头识别两种上行姿态包：旧版 `5A 53`（V1，29 字节）和新版 `5A 54`（V2，35 字节）。下行指令仍是 29 字节。半帧先保留，错位或 CRC 错误就找下一帧，重连时清掉残帧。

V2 在 CRC 前增加电控读取陀螺仪的时间 `pose_time_us`（32 位微秒）和有效姿态序号 `pose_seq`（16 位）。`GimbalState.has_pose_time` 为真才有这两个值，回绕到 0 也有效。原始时间不能直接和小电脑时间相减。先停止占用串口的程序，再在 Linux 仓库根目录运行 `python3 tools/serial_monitor.py --once`（需要 pyserial），可以不接相机查看最后一帧。

主程序最多等姿态 10 ms，不外推、不跨超过 10 ms 的空档插值。对齐失败清空目标。最后一次实际观测或有效姿态达到 100 ms 时，视觉只请求 `mode=0`；单纯预测不刷新观测时间。100 ms 沿用跟踪断帧界限，不是实测安全阈值。`capture` 和 `calibrate_input` 仍用原始图像时间；共用的 `q()` 查不到对应姿态时会报错，不再无限等。

**拔线不能靠视觉停控。** 配套 `twitch_gimbal` 的 `feat/gimbal-time-sync` 分支检查帧长和 CRC，连续 100 个 TIM7 周期没有有效控制指令就撤销自瞄和视觉拨盘目标。旧固件只有激光超时，先确认板上版本并断开发射机构再联调。新固件需静置校准完成才发姿态。V2 带的是电控读取陀螺仪的时间，不是传感器物理采样时间。自动颜色依赖上游 CAN2 `0x558` 的 bit0，当前 `track()` 对 0 留红、1 留蓝，红蓝定义仍需发送端确认。电控写入的 24.4 是固定值，计数未接实际发弹反馈。

### 怎么看电控时间和收包时间差多少？

1. `mapped` 自动发对时请求，不依赖 `clock_sync_debug`。`receipt` 只有设置 `clock_sync_debug: true` 才探测。主程序仍会发送控制指令，不是只读检查工具。
2. 从 `build/` 启动 `./rb_auto_aim_debug`，看 `[时钟对比]` 日志。收到新鲜的 V2 姿态后，约每 250 ms 探测一次，每约 2 秒报告一次。至少 5 个有效样本、跨度至少 1 秒才开始换算。断开重连或切回 V1 时清空结果；超过 2 秒没有可用应答就停止换算。
3. **收包时间减去换算后的读取时间**，是这帧从电控开始读陀螺仪到小电脑收完姿态的估算用时。往返时间扣除了电控等发送时隙的时间。走时偏差为正表示电控时钟较快，100 ppm 表示每秒约快 100 μs。这些都不是相机延迟，不要拿来直接替换 3 ms。
4. 对时占用一个姿态发送时隙，序号可能跳一次；USB 转接仍可能造成粘包。若电控 `Zm_rx_bad_count` 明显增加，或固件不支持对时应答，停止测试并检查链路。需要完全关闭对时时，改成 `receipt` 和 `clock_sync_debug: false` 后重启。

原理见 [ClockSync.hpp](hardware/gimbal/ClockSync.hpp)。小电脑记下发出请求和收到应答的时间 T1、T4，电控返回收到请求和准备应答的时间 T2、T3。用两边的时间中点配对，保留近 8 秒内最多 32 个低往返延迟样本，估计时钟偏移和走时速度。两个方向延迟不一样时，估计仍会偏约一半的差值。`mapped` 模式用 `mapped_pose_at` 建立姿态历史并检查新鲜度；收包时间仍单独记录。往返时间不能代替指令下行或机构响应时间。

### 主程序文件对照

| 旧文件名 | 现在打开哪个文件 | 主要看什么 |
| --- | --- | --- |
| `rb_auto_aim_debug.cpp` | [src/RobotMain.cpp](src/RobotMain.cpp) | 程序从哪开始，相机、串口和两个线程怎么配合 |
| 原主程序中的调试代码 | [src/RobotDebug.cpp](src/RobotDebug.cpp) | 画面上的方框、速度线和调试曲线从哪来 |
| `yolo.cpp` | [vision/detection/YoloSelector.cpp](vision/detection/YoloSelector.cpp) | 根据配置选哪个模型识别装甲板 |
| `armor.cpp` | [vision/detection/ArmorData.cpp](vision/detection/ArmorData.cpp) | 一块装甲板的角点、中心和尺寸怎么算 |
| `classifier.cpp` | [vision/detection/NumberClassifier.cpp](vision/detection/NumberClassifier.cpp) | 装甲板上是几号 |
| `detector.cpp` | [vision/detection/TraditionalDetector.cpp](vision/detection/TraditionalDetector.cpp) | 怎么找灯条、配对和修正角点 |
| `solver.cpp` | [vision/tracking/PoseSolver.cpp](vision/tracking/PoseSolver.cpp) | 把图像里的角点换算成三维位置和朝向 |
| `tracker.cpp` | [vision/tracking/ArmorTracker.cpp](vision/tracking/ArmorTracker.cpp) | 这一帧看到的装甲板是不是之前跟踪的目标 |
| `target.cpp` | [vision/tracking/TargetMotion.cpp](vision/tracking/TargetMotion.cpp) | 估计目标的位置、速度和转动状态 |
| `planner.cpp` | [vision/planning/AimPlanner.cpp](vision/planning/AimPlanner.cpp) | 根据目标状态计算云台指令和开火决策 |

我方步兵使用 `Tracker::track()`，离线工具保留 `test_track()`。移除的是我方哨兵运行入口，不是对方哨兵类别。前哨站和基地仍使用各自的模型。

`.hpp` 类似单片机项目里的 `.h`。`Planner` 的函数声明集中在 [AimPlanner.hpp](vision/planning/AimPlanner.hpp)，实现按工作分开，就像一个模块有多个 `.c` 文件。

板关联与 EKF 更新共用同一帧的观测噪声矩阵，不按转速分档。角度解算误差仍可传入 EKF，匀速旋转下估计可能比旧版更抖。换镜头保护、前哨站和基地的专用处理保留。

旧的 6 个 `ekf_angle_r_*` 调试项和丢帧后的转速限幅（`ekf_gap_vyaw_limit`、`ekf_gap_s`、`ekf_gap_max_dvyaw`）已退役。配置检查和跟踪器启动都会拒绝这些键；复现旧实验请配套使用旧程序。`ekf_trans_q` 和 `ekf_vyaw_q` 仍可覆盖普通分支的过程噪声，零值沿用默认值。

**看规划器先读 [AimPlanner.cpp](vision/planning/AimPlanner.cpp) 的 `plan()`**。主程序和仿真都只调用它。要查细节，再按问题打开对应文件：

| 想弄明白什么 | 打开 `vision/planning/` 下的文件 |
| --- | --- |
| 启动时读了哪些参数 | [PlannerConfig.cpp](vision/planning/PlannerConfig.cpp) |
| 平移速度从哪来 | [TargetMotion.cpp](vision/tracking/TargetMotion.cpp) 的 EKF；规划器不再单独拟合历史观测 |
| 选哪块板 | [AimPoint.cpp](vision/planning/AimPoint.cpp)，各采样时刻取水平距离最近的板；判定复用主参考点，不再按旧车距离表额外外推 |
| 怎样算两轴指令 | [GimbalMpc.cpp](vision/planning/GimbalMpc.cpp)，两轴分别求解，水平速度前馈单独限幅，位置不再叠加斜坡。前哨站未就绪时由 `plan()` 选择备用角度 |
| 哪些条件允许或阻止开火请求 | [FireDecision.cpp](vision/planning/FireDecision.cpp)，各转速共用确认流程，`plan()` 另做换轨保护 |

模型实现见 [vision/detection/models/](vision/detection/models/)。`AutoAim.yaml` 选择 `yolov8`。OpenVINO 和 TensorRT 只负责检测网络，数字分类统一由 OpenCV DNN 运行 `classify_model`。`yolo7` / `yolov7` 是沿用 v8 权重的旧对照，保留极角排序、截断缩放和 0.7 分数门槛，不是 YOLOv7 网络。`yolo11` 不加载数字分类器。只有 `yolov5` 和独立传统检测需要灯条参数。

范围界定，看清楚可以省很多时间：

- 只做装甲板自瞄，不含能量机关相关功能；
- 只做单目，不含双目；
- 不含哨兵全向感知，也不含英雄、无人机的专用逻辑；
- 不依赖任何机器人中间件框架，就是一个普通的 CMake 工程。

工程需要 OpenVINO，Jetson 上还可选用 TensorRT。权重在 `assets/` 下。

## 2. 只能在 Linux 上编译

x86_64（各种 NUC）或 aarch64（Jetson Orin Nano 之类）。完整工程依赖 Linux 环境：

1. **相机 SDK 链接 Linux 的 `.so`。** 海康的 `libMvCameraControl.so` 在 `hardware/hikrobot/lib/amd64` 和 `hardware/hikrobot/lib/arm64`；大恒的 `libgxiapi.so` 要装系统级 SDK。
2. **CPU 架构有检查。** 具体见 `hardware/CMakeLists.txt`。

另外 OpenVINO 默认按装在 `/opt/intel` 下找，这个路径也是 Linux 的习惯。

系统建议 Ubuntu 22.04。24.04 也能用，但第 3 节的 OpenVINO apt 源要注意。

## 3. 依赖安装

### 3.1 apt 能装的部分

先看一个坑：**Jetson 系列不要执行下面这条命令里的 `libopencv-dev`**。Jetson 的镜像自带了带 CUDA 的 OpenCV，apt 装一遍会把它覆盖掉。Jetson 上请把 `libopencv-dev` 从下面的列表里删掉再执行，用系统自带的 OpenCV，或者自己手动编译。

x86 小电脑直接整段复制：

```bash
sudo apt update
sudo apt install -y \
    git \
    g++ \
    cmake \
    gdb \
    libopencv-dev \
    libfmt-dev \
    libeigen3-dev \
    libspdlog-dev \
    libyaml-cpp-dev \
    nlohmann-json3-dev \
    libusb-1.0-0-dev \
    screen
```

每个包对应什么，别删着玩：

| 包 | 用途 |
| --- | --- |
| `git` | 拉代码 |
| `g++` | 编译器，需要支持 C++17 |
| `cmake` | 构建工具，版本要求 >= 3.16.3 |
| `gdb` | VS Code 按 F5 调试要用，`.vscode/launch.json` 指名了它 |
| `libopencv-dev` | 图像处理，全工程到处在用 |
| `libfmt-dev` | 字符串格式化 `fmt::format` |
| `libeigen3-dev` | 矩阵运算 `Eigen/Dense` |
| `libspdlog-dev` | 日志 |
| `libyaml-cpp-dev` | 读 `configs/*.yaml` |
| `nlohmann-json3-dev` | 曲线图工具发的 JSON 报文 |
| `libusb-1.0-0-dev` | 海康相机复位 USB 设备用 |
| `screen` | 上场时把程序挂在后台，断开 SSH 也不会被杀掉 |

### 3.2 大恒 Galaxy SDK（apt 装不了，必须手装）

链接库 `libgxiapi.so` **不在本仓库里**。`hardware/daheng/` 下只有源码和厂商头文件，没有 `lib/` 目录，所以这个 `.so` 只能靠系统级安装提供。

去大恒官网 <https://www.daheng-imaging.com/>，下载中心 -> 软件下载 -> `Galaxy_Linux_CN-EN_32bits/64bits`，解压 tar.gz，然后：

```bash
cd Galaxy_camera
sudo ./Galaxy_camera.run
```

（解压出来的目录名各版本略有不同，`cd` 到含 `Galaxy_camera.run` 的那一层就行。）

两点要记住：

- **不装的失败方式特别坑。** cmake 配置能过，每个 `.cpp` 都能编过，只有最后一步链接会报 `cannot find -lgxiapi`。也就是忙活十来分钟，在最后一秒才失败。
- **用海康相机也需要链接大恒 SDK。** 见 `hardware/CMakeLists.txt`。海康优先使用系统安装的 MVS，仓库也提供了主库。

### 3.3 OpenVINO 2024.6.0

装法二选一，版本号务必对上 `2024.6.0`。

**方式 A：apt 源（网络要给力）**

```bash
curl -fsSL https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB | sudo gpg --dearmor -o /usr/share/keyrings/intel-openvino-archive-keyring.gpg
echo "deb [signed-by=/usr/share/keyrings/intel-openvino-archive-keyring.gpg] https://apt.repos.intel.com/openvino ubuntu22 main" | sudo tee /etc/apt/sources.list.d/intel-openvino.list
sudo apt update
sudo apt install -y openvino-2024.6.0
```

注意上面那行 apt 源里写死了 `ubuntu22`。这是 Ubuntu 22.04 (jammy) 的源，你在 22.04 上用没问题。**如果你的系统是 24.04，这个源里没有对应的包，`apt install` 会告诉你找不到，等于什么都没装**，请改用方式 B。

apt 装完，cmake 配置文件落在 `/usr/lib/cmake/openvino2024.6.0`，所以要加两个环境变量（写进 `~/.bashrc` 免得每次都设）：

```bash
export OpenVINO_DIR=/usr/lib/cmake/openvino2024.6.0
export LD_LIBRARY_PATH=/usr/lib/openvino-2024.6.0:$LD_LIBRARY_PATH
```

**方式 B：官网压缩包**

按官方文档做：<https://docs.openvino.ai/2024/get-started/install-openvino/install-openvino-archive-linux.html>
解压到 `/opt/intel/openvino_2024.6.0`。这条路是本工程的**默认路径**，什么环境变量都不用设。

## 4. 编译

在仓库根目录：

```bash
bash make.sh
```

`make.sh` 会配置、编译并链接编译数据库。只想手动配置和编译时：

```bash
cmake -B build
make -C build/ -j$(nproc)
```

`-j$(nproc)` 是按 CPU 核数并行编译。小电脑内存小（4G 及以下）容易被 OOM killer 杀掉，那就换成 `-j2`。

默认构建类型是 Release。自瞄吃帧率，Debug 会慢好几倍，想调试再显式指定：

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Debug
```

**cmake 找不到 OpenVINO 就手动指路**，两种写法任选：

```bash
export OpenVINO_DIR=/usr/lib/cmake/openvino2024.6.0
cmake -B build
```

```bash
cmake -B build -DOpenVINO_DIR=/usr/lib/cmake/openvino2024.6.0
```

工程里做了 `if(NOT DEFINED ...)` 的保护，你设了就用你的，没设才回退到 `/opt/intel/openvino_2024.6.0/runtime/cmake`。

VS Code 默认只编译当前文件对应的目标。`rebuild` 任务会运行 `bash make.sh`。F5 调试前先确认选中的是标定工具还是实车程序。

## 5. 运行

### 先记住这一条

**所有程序都必须在 `build/` 目录里运行。**

配置和模型使用 `../configs/`、`../assets/` 这样的相对路径。下面的命令会启动实车程序，连接相机和 C 板：

```bash
cd build
./rb_auto_aim_debug ../configs/AutoAim.yaml
```

配置文件路径是位置参数，不写就用各程序自己的默认值（下面括号里标了）。

**小电脑没屏幕？** [在 Mac 浏览器看棋盘格、采集和独立验证](doc/无屏标定.md)。先用 `demo` 试页面，不接设备。网页模式不覆盖任何原配置。

### 10 个可执行文件

| 程序 | 干什么 |
| --- | --- |
| `rb_auto_aim_debug` | 上场 / 调试主程序：接相机 + 串口，跑完整自瞄链路并 imshow 显示（默认 `../configs/AutoAim.yaml`） |
| `detect_test` | 相机识别测试，不需要 C 板。默认读 `../configs/DetectionTest.yaml`。画面通过 Rerun 输出，未编入 SDK 时没有图像窗口。 |
| `camera_tuning` | 调相机曝光、增益等参数 |
| `hik_grab` | 海康相机采图检查 |
| `capture` | 标定数据采集：遥控云台拍照，同时存下每张图对应的四元数 |
| `calibrate_input` | 桌面标定原入口；无屏模式由 `calibration/preview.py` 启动，仅生成候选 |
| `calibrate_camera` | 相机内参标定，读采集好的图片输出内参和畸变系数 |
| `calibrate_handeye` | 手眼标定（标定板位姿固定），算出相机相对云台的安装偏角 |
| `calibrate_robotworld_handeye` | 手眼标定的另一种解法，同时把标定板位置也解出来 |
| `test_simple` | 单独测试相机：默认看画面、调焦；`--timing` 只输出时间信息，不开窗口 |

只看相机画面，不接 C 板（从仓库根目录开始）：

```bash
cd build
./test_simple
```

通过 SSH 看相机时间：先退出其它占用相机的程序，在 `build/` 下运行 `./test_simple --timing`，Ctrl+C 退出。只读 `../configs/Calibration.yaml`，不打开串口。`camera_name: auto` 且 `camera_sn` 留空时优先海康；指定了序列号就必须完整匹配。换相机不会自动切换内参和手眼标定。

`[相机时间]` 在每次连接的第一帧及之后约每秒打印一次：

- `session` 是本次连接编号，重连后重新探测，不能跨连接比较 `ticks`。`frame` 和 `ticks` 随图像一起出队，来自相机 SDK。`Hz` 是设备报告的频率；未知时仍可根据多次锁存估计换算关系，不假设刻度单位。
- `SDK接收us` 是小电脑在 SDK 返回图像后、转换前的单调时钟。`旧打点晚us` 是原打点比它晚多久，海康为 0，大恒还包含转换和复制时间。**不是 USB 延迟或曝光延迟**。
- `打开时曝光us` 是启动时读回的参数，不保证逐帧不变；海康的 `帧曝光原值` 可能缺失，单位和有效性要实测。
- `test_simple --timing` 与 `RobotMain` 的 `mapped` 模式都会约每 250 ms 让相机记下当前计数（锁存，不复位）。`锁存节点=可访问` 不保证命令成功。程序把命令发出至读回之间的中点与相机计数配对，至少积累 5 个样本、跨度达 1 秒后才尝试换算。重连会清空样本；尚未就绪、不支持、锁存超时或换算异常时诊断显示 `NA`。
- `mapped_us` 是把帧 `ticks` 换算到小电脑单调时钟的估计值，`lag_us` 是 `SDK接收us − mapped_us`。例如 `4000` 表示收图比这个估计时刻晚约 4 ms。锁存往返不对称会引入偏差；帧时间戳对应曝光开始、结束还是其它事件，须用实际型号确认。**不能直接把这个差值填到 3 ms 补偿里。**

标定程序默认读写 `../assets/img_with_q`，这个目录仓库里没有，第一次用先在仓库根目录建好：

```bash
mkdir -p assets/img_with_q
```

### 两个容易卡住新手的运行前提

**串口权限。** 云台通信走 `/dev/ttyACM*`（配置文件里的 `com_port`）。普通用户默认打不开，报 permission denied。把自己加进 `dialout` 组，然后**注销重登**才生效：

```bash
sudo usermod -aG dialout $USER
```

**用 PlotJuggler 看曲线。** `tools/plotter.hpp` 默认将 JSON 数据通过 UDP 发到 `100.94.91.114:9870`，不是本机回环地址。先核对接收端地址，再使用 PlotJuggler：

```bash
sudo apt install -y plotjuggler
```

打开 PlotJuggler，选 UDP Server，端口 9870，数据格式选 JSON，再启动自瞄程序就能看到曲线。不装也不影响程序跑，只是没图看。

## 6. 远程调车

在远端仓库根目录执行 `bash devTools/checkShortcuts.sh`，可以核对所有快捷键目标，不会启动程序。打开库文件按运行会启动实车程序。快捷键设置、运行目录和停止后台程序的方法见[编译运行速查](doc/怎么编译运行.md)。

## 7. 目录说明

| 目录 | 内容 |
| --- | --- |
| `src/` | 主程序入口 `RobotMain.cpp` |
| `vision/` | 原 `tasks/auto_aim/`，识别、解算、跟踪和规划 |
| `hardware/` | 原 `io/`，相机和串口；`gimbal/` 只放云台通信 |
| `devTools/` | 原 `scripts/`，编译、运行、后台管理和日志摘要 |
| `tools/` | 工具层，数学、卡尔曼滤波、弹道、日志、YAML 解析、曲线图 |
| `calibration/` | 标定程序，相机内参与手眼标定的完整流程 |
| `configs/` | 每台机器人一个 YAML，相机参数、串口、偏移量、滤波与火控参数都在这里 |
| `assets/` | 模型权重、标定数据等资源 |

`configs/` 中的默认配置：实车 `AutoAim.yaml`，相机识别测试 `DetectionTest.yaml`，采集和标定 `Calibration.yaml`。修改测试配置不会同步修改实车参数。

## 8. 常见报错

**`Could not find a package configuration file provided by "OpenVINO"`**
确认 OpenVINO 安装路径后，用第 4 节的 `-DOpenVINO_DIR=...` 重新配置。不要直接删 `build/`，里面可能有调车日志。

**`cannot find -lgxiapi`**
所有源文件都编过了，最后链接时挂掉。大恒 Galaxy SDK 没装，回到 3.2 节跑一遍 `./Galaxy_camera.run`。装完重新编译。

**`[YAML] xxx not found!` 然后程序立刻退出**
配置文件里缺了 `xxx` 这个 key。`tools/yaml.hpp` 读不到 key 时不抛异常，直接 `exit(1)`，所以看起来像莫名其妙地死掉。照报错里的名字去 YAML 里补上，可以对照 `configs/` 下另一个能跑的配置文件抄。

**yaml 加载失败 / 提示找不到配置文件或模型**
八成是没在 `build/` 目录下运行。所有路径都是 `../` 相对的，先 `cd build` 再跑，见第 5 节。

**`bash: ./make.sh: /bin/bash^M: bad interpreter`**
文件是 Windows 换行符（CRLF），行尾多了个 `\r`。修掉：

```bash
sed -i 's/\r$//' make.sh
```

别指望换个跑法绕过去：`bash make.sh` 不会报这个 interpreter 错，但行尾那个 `\r` 会被当成参数的一部分，于是 `cmake -B build` 变成建一个名字带回车的怪目录，错得更隐蔽。老老实实先 `sed` 一下。同类问题也会出现在其它从 Windows 拷过来的 `.sh` 上，同样办法处理。

**`Unsupported architecture: xxx!`**
cmake 直接报错停下。CPU 不是 x86_64 也不是 aarch64，本工程不支持，见第 2 节。

**相机打不开 / 找不到设备**
先确认相机线插稳、`lsusb` 能看到设备，再核对配置文件里的 `camera_name`（`daheng` 或 `hikrobot`）和 `camera_sn` 跟手上这台相机一致。序列号写错的表现就是找不到相机。

**串口 permission denied**
`dialout` 组没加，或者加了没重新登录，见第 5 节。
