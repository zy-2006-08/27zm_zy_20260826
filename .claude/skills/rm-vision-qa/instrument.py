"""仅给 shadow.bundle 生成的临时副本加逐帧记录。"""
from pathlib import Path
import shutil


def apply(overlay: Path):
    root = Path(__file__).resolve().parents[3]
    overlay = overlay.resolve()
    main = overlay / 'src/RobotMain.cpp'
    solver = Path('vision/tracking/PoseSolver.cpp')
    header = overlay / 'src/Metrics.hpp'
    if overlay.name != 'overlay' or any(p.resolve() != p for p in (main, overlay / solver, header)):
        raise ValueError('需要独立的 shadow overlay')

    def edit(path, edits):
        text = path.read_text()
        for before, after in edits:
            if text.count(before) != 1:
                raise ValueError(f'{path} 与已审查版本不符，停止：{before}')
            text = text.replace(before, after)
        return text

    detect = 'auto armors = yolo.detect(img);'
    track = '''const auto track_state = gimbal.state();
    auto targets = tracker.track(armors, t, auto_aim::TrackSample{track_state.enemy_color, track_state.mode});'''
    robot = edit(main, [
        ('#include <chrono>', '#include "Metrics.hpp"\n#include <chrono>'),
        ('io::Camera camera(config_path);', 'quality::Recorder recorder;\n  io::Camera camera(config_path);'),
        ('int aligned_count = 0,', 'int color_mismatch = 0;\n  int aligned_count = 0,'),
        ('++dropped; ++missed;', '++dropped; ++missed;\n      recorder.rejected(t, timing);'),
        (detect, f'''const auto detect_start = frame_timing::Clock::now();
    {detect}
    const auto detect_end = frame_timing::Clock::now();'''),
        (track, f'''const auto raw_count = armors.size();
    const auto match_count = std::count_if(armors.begin(), armors.end(), quality::expected);
    quality::sample = {{}};
    {track}
    const auto track_end = frame_timing::Clock::now();
    if ((track_state.enemy_color == 0 ? auto_aim::red : auto_aim::blue) != quality::color) ++color_mismatch;'''),
        ('if (plan_thread.joinable()) plan_thread.join();', '''if (plan_thread.joinable()) plan_thread.join();
  std::printf("\\nQA_COLOR checked=%d mismatch=%d\\n", aligned_count, color_mismatch);'''),
        ('const auto tracked = frame_timing::Clock::now();', '''const auto tracked = frame_timing::Clock::now();
    const bool expected_lock = !targets.empty() && tracker.state() == "tracking" &&
      targets.front().name == quality::name && quality::sample.selected;
    recorder.accepted(t, timing, track_end - t, detect_end - detect_start, raw_count, match_count, expected_lock);'''),
    ])
    valid = 'armor.pose_valid = std::isfinite(armor.ypr_in_world[0]);'
    pose = edit(root / solver, [
        ('#include "PoseSolver.hpp"', '#include "PoseSolver.hpp"\n#include "src/Metrics.hpp"'),
        (valid, valid + '''
    quality::sample.selected = armor.pose_valid && quality::expected(armor);
    if (quality::sample.selected)
      quality::measure(armor, object_points, rvec, tvec, camera_matrix_, distort_coeffs_);'''),
    ])
    (overlay / solver).parent.mkdir(parents=True, exist_ok=True)
    with (overlay / solver).open('x') as dest:
        dest.write(pose)
    shutil.copyfile(Path(__file__).with_name('Metrics.hpp'), header)
    main.write_text(robot)
