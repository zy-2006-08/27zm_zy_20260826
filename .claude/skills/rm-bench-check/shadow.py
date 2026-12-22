"""从 Mac 工作树生成隔离构建包；绝不就地替换生产源文件。"""
import difflib
from pathlib import Path
import re
import subprocess
import tarfile

HERE = Path(__file__).resolve().parent


def bundle(out, sn, port):
    overlay = out / 'overlay'
    overlay.mkdir()
    diff = []

    def change(name, edits, forbidden=()):
        original = text = Path(name).read_text()
        for before, after in edits:
            if text.count(before) != 1:
                raise ValueError(f'{name} 与已审查版本不符，停止：{before}')
            text = text.replace(before, after)
        if any(token in text for token in forbidden):
            raise ValueError(f'{name} 仍存在未隔离的输出路径')
        dest = overlay / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(text)
        diff.extend(difflib.unified_diff(original.splitlines(True), text.splitlines(True), 'a/'+name, 'b/'+name))

    track = '''const auto track_state = gimbal.state();
    auto targets = tracker.track(armors, t, auto_aim::TrackSample{track_state.enemy_color, track_state.mode});'''
    change('src/RobotMain.cpp', [
        ('const bool clock_debug = cfg["clock_sync_debug"].as<bool>(false);', 'const bool clock_debug = false;'),
        ('if (!quit) gimbal.probe_clock();', 'std::abort();'),
        ('yolo(config_path, yolo_debug)', 'yolo(config_path, false)'),
        ('detector(config_path, true)', 'detector(config_path, false)'),
        ('while (!exiter.exit())', '''const auto until = frame_timing::Clock::now() + 30s;
  int aligned_count = 0, missed = 0, seen = 0, locked = 0;
  while (!exiter.exit() && frame_timing::Clock::now() < until)'''),
        ('++dropped;', '++dropped; ++missed;'),
        (track, f'''++aligned_count;
    if (!armors.empty()) ++seen;
    {track}
    if (!targets.empty() && tracker.state() == "tracking") ++locked;'''),
        ('cv::imshow("reprojection", img);', '// Headless bench.'), ('auto key = cv::waitKey(1);', 'const int key = -1;'),
        ('if (plan_thread.joinable()) plan_thread.join();', '''if (plan_thread.joinable()) plan_thread.join();
  if (frame_timing::Clock::now() < until) return 2;
  std::printf("\\nRM_SHADOW aligned=%d missed=%d seen=%d locked=%d\\n", aligned_count, missed, seen, locked);'''),
    ], ['cv::imshow(', 'cv::waitKey(', 'gimbal.probe_clock('])
    change('hardware/gimbal/gimbal.cpp', [
        ('#include <chrono>', '#include <chrono>\n#include <cstdio>\n#include <cstdlib>'),
        ('return serial_.write(reinterpret_cast<const uint8_t *>(&sb_tx_data_), sizeof(sb_tx_data_));',
         '''static auto * capture = std::fopen("shadow.bin", "wbx");
        if (!capture || std::fwrite(&sb_tx_data_, sizeof(sb_tx_data_), 1, capture) != 1 || std::fflush(capture)) std::abort();
        return sizeof(sb_tx_data_);'''),
        ('if (serial_.write(reinterpret_cast<const uint8_t *>(&request), sizeof(request)) == sizeof(request)) return;', 'std::abort();'),
        ('const bool v2 = frame.head[1] == 0x54;', 'const bool v2 = frame.head[1] == 0x54; if (!v2) std::abort();'),
    ], ['serial_.write', '::write('])
    change('hardware/serial/src/impl/unix.cc', [
        ('O_RDWR | O_NOCTTY', 'O_RDONLY | O_NOCTTY'),
        ('::write(fd_, data + bytes_written, length - bytes_written)', '(::abort(), -1)'),
    ], ['O_RDWR', 'O_WRONLY', '::write(fd_'])
    change('tools/plotter.cpp', [('::sendto(socket_, data.c_str(), data.length(), 0, reinterpret_cast<sockaddr *>(&destination_), sizeof(destination_));', 'return;')], ['::sendto('])
    config = 'configs/AutoAim.yaml'
    edits = []
    # 串口只读，不能发 V2 对时请求。影子程序明确走收包时间对照组。
    for key, value in [('camera_sn', sn), ('com_port', port), ('time_source', 'receipt')]:
        matches = re.findall('^' + key + ':.*$', Path(config).read_text(), re.M)
        if len(matches) != 1:
            raise ValueError('配置项缺失或重复：' + key)
        edits.append((matches[0], f'{key}: "{value}"'))
    change(config, edits)
    (out / 'shadow.diff').write_text(''.join(diff))
    files = subprocess.check_output(['git', 'ls-files', '-z', 'CMakeLists.txt', 'hardware', 'tools',
                                     'src', 'vision', 'calibration', config, 'assets/yolov8.xml',
                                     'assets/yolov8.bin', 'assets/tiny_resnet.onnx']).decode().split('\0')
    archive = out / 'snapshot.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        for name in files:
            if not name.endswith(('CMakeLists.txt', '.cpp', '.cc', '.hpp', '.h', '.so', '.xml', '.onnx', '.bin', '.yaml')):
                continue
            if not Path(name).is_file() or Path(name).resolve() != Path.cwd() / name:
                raise ValueError('非普通文件：' + name)
            tar.add(name)
        tar.add(overlay, 'overlay')
        tar.add(HERE / 'bench.sh', 'bench.sh')
    return archive
