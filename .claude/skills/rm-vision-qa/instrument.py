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
    track = 'auto targets = tracker.track(armors, t);'
    robot = edit(main, [
        ('#include <chrono>', '#include "Metrics.hpp"\n#include <chrono>'),
        ('io::Camera camera(config_path);', 'quality::Recorder recorder;\n  io::Camera camera(config_path);'),
        ('if (!camera.try_read(img, t))', '''io::CameraTiming timing;
    if (!camera.try_read(img, t, &timing))'''),
        ('++dropped; ++missed;', '++dropped; ++missed;\n      recorder.rejected(t, timing);'),
        (detect, f'''const auto detect_start = frame_timing::Clock::now();
    {detect}
    const auto detect_end = frame_timing::Clock::now();'''),
        (track, f'''const auto raw_count = armors.size();
    const auto match_count = std::count_if(armors.begin(), armors.end(), quality::expected);
    quality::sample = {{}};
    {track}
    const auto track_end = frame_timing::Clock::now();'''),
        ('const auto tracked = frame_timing::Clock::now();', '''const auto tracked = frame_timing::Clock::now();
    const bool expected_lock = !targets.empty() && tracker.state() == "tracking" &&
      targets.front().name == quality::name && quality::sample.selected;
    recorder.accepted(t, timing, track_end - t, detect_end - detect_start, raw_count, match_count, expected_lock);'''),
    ])
    ippe = 'cv::solvePnP(object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false, cv::SOLVEPNP_IPPE);'
    pose = edit(root / solver, [
        ('#include "PoseSolver.hpp"', '#include "PoseSolver.hpp"\n#include "src/Metrics.hpp"'),
        (ippe + '\n\n    // 位置的两跳', 'const bool solved = ' + ippe + '\n\n    // 位置的两跳'),
        ('if (is_balance) return;', '''quality::sample.selected = quality::expected(armor);
    if (solved && quality::sample.selected)
      quality::measure(armor, object_points, rvec, tvec, camera_matrix_, distort_coeffs_);
    if (is_balance) return;'''),
    ])
    (overlay / solver).parent.mkdir(parents=True, exist_ok=True)
    with (overlay / solver).open('x') as dest:
        dest.write(pose)
    shutil.copyfile(Path(__file__).with_name('Metrics.hpp'), header)
    main.write_text(robot)
