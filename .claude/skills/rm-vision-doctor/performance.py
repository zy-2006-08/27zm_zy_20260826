"""Jet2 临时工程插桩；离线解析 126 秒无头测速记录。"""
from bisect import bisect_left, bisect_right
from collections import Counter
import math
import re
import statistics as st
import sys
from pathlib import Path

HIK = Path('hardware/hikrobot/hikrobot.cpp')
TRT = Path('vision/detection/models/YoloV8Trt.cpp')


def require(ok, message):
    if not ok:
        raise ValueError(message)


def once(text, anchor, replacement):
    require(text.count(anchor) == 1, f'插桩锚点缺失或重复: {anchor.splitlines()[0]}')
    return text.replace(anchor, replacement)


def instrument(root):
    require(not (root / '.git').exists() and not (root / 'build').exists(), '只允许在未构建的临时副本插桩')
    hik, trt = root / HIK, root / TRT
    for path in (hik, trt):
        require(path.resolve() == path.absolute() and path.stat().st_nlink == 1,
                f'拒绝修改链接: {path}')
    h = once(hik.read_text(), '#include "hikrobot.hpp"',
             '#include "hikrobot.hpp"\n#include <fstream>\n#include <cstdio>')
    h = once(h, '''if (capturing_) continue;

        const bool was_grabbing = capture_thread_.joinable();
        capture_stop();
        if (was_grabbing) reset_usb();
        capture_start();''', 'if (!capturing_) break;')
    start = '    set_enum_value("BalanceWhiteAuto",'
    stop = '    ret = MV_CC_StartGrabbing(handle_);'
    require(h.count(start) == h.count(stop) == 1 and h.index(start) < h.index(stop),
            '相机设置段锚点不匹配')
    h = h[:h.index(start)] + r'''    MVCC_FLOATVALUE fps{};
    bool enabled = false;
    if (MV_CC_GetBoolValue(handle_, "AcquisitionFrameRateEnable", &enabled) != MV_OK || !enabled ||
        MV_CC_GetFloatValue(handle_, "AcquisitionFrameRate", &fps) != MV_OK || fps.fCurValue != 120.f) {
      std::fprintf(stderr, "Expected enabled AcquisitionFrameRate = 120 FPS\n");
      return;
    }
''' + h[h.index(stop):]
    capture = re.sub(r'//.*', '', h.split('void HikRobot::set_float_value', 1)[0])
    require(not re.search(r'(reset_usb|apply_frame_rate|set_\w+_value)\s*\(|MV_CC_Set(?!CommandValue)',
                          capture), '存在额外设备设置或 USB 重置')
    h = once(h, 'if (capture_thread_.joinable()) capture_thread_.join();',
             'const bool started = capture_thread_.joinable();\n    if (started) capture_thread_.join();')
    h = once(h, 'ret = MV_CC_StopGrabbing(handle_);', 'ret = started ? MV_CC_StopGrabbing(handle_) : MV_OK;')
    h = once(h, 'CameraClock clock;', '''CameraClock clock;
      std::ofstream rawlog("converted.tsv");
      rawlog.exceptions(std::ios::failbit | std::ios::badbit);''')
    cv = 'cv::cvtColor(img, dst_image, type_map.at(pixel_type));'
    h = once(h, cv, 'const auto cv_start = std::chrono::steady_clock::now();\n        ' + cv +
             '\n        const auto cv_end = std::chrono::steady_clock::now();')
    h = once(h, 'queue_.push({img, timestamp, timing});', r'''const auto publish = std::chrono::steady_clock::now();
        queue_.push({img, timestamp, timing});
        auto us = [](auto t) {
          return std::chrono::duration_cast<std::chrono::microseconds>(t.time_since_epoch()).count();
        };
        rawlog << timing.frame_id << ' ' << timing.device_ticks << ' ' << us(timestamp) << ' '
               << us(cv_end) - us(cv_start) << ' ' << us(publish) << ' '
               << (timing.mapped_at ? us(*timing.mapped_at) : -1) << ' ' << frame_info.nLostPacket
               << ' ' << frame_info.nFrameLen << ' ' << int(pixel_type) << '\n';''')

    t = once(trt.read_text(), '#include "YoloV8Trt.hpp"', '''#include "YoloV8Trt.hpp"
#include <chrono>
long long backend_us = -1, transfer_sync_us = -1;''')
    infer = 'cv::Mat YOLOV8TRT::infer(const cv::Mat & input_416_bgr)\n  {'
    t = once(t, infer, infer + '\n    const auto start = std::chrono::steady_clock::now();')
    copy = 'cuda_check(cudaMemcpyAsync(d_input_, h_input_, in_bytes, cudaMemcpyHostToDevice, stream_), "H2D");'
    t = once(t, copy, 'const auto transfer = std::chrono::steady_clock::now();\n    ' + copy)
    sync = 'cuda_check(cudaStreamSynchronize(stream_), "sync");'
    t = once(t, sync, sync + '''
    const auto end = std::chrono::steady_clock::now();
    backend_us = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    transfer_sync_us = std::chrono::duration_cast<std::chrono::microseconds>(end - transfer).count();''')
    hik.write_text(h)
    trt.write_text(t)


def q(values, percent=95):
    return sorted(values)[math.ceil(len(values) * percent / 100) - 1]


def times(label, seq):
    x = list(seq)
    if x:
        print(f'{label} us: med {st.median(x)} p95 {q(x)} p99 {q(x, 99)} max {max(x)}, '
              f'>8.333ms {sum(t > 8333 for t in x)}')


def resources(log):
    patterns = {'ram_mb': r'RAM (\d+)/', 'swap_mb': r'SWAP (\d+)/', 'gpu_pct': r'GR3D_FREQ (\d+)%',
                'cpu_c': r'cpu@([.\d]+)C', 'gpu_c': r'gpu@([.\d]+)C', 'tj_c': r'tj@([.\d]+)C',
                'input_mw': r'VDD_IN (\d+)mW'}
    values = {key: list(map(float, re.findall(pattern, log))) for key, pattern in patterns.items()}
    values['cpu_pct'] = [st.mean(map(int, re.findall(r'(\d+)%', cores)))
                         for cores in re.findall(r'CPU \[([^]]+)\]', log) if '%' in cores]
    for key in ('cpu_pct', 'ram_mb', 'gpu_pct', 'cpu_c', 'gpu_c'):
        require(values[key], f'tegra.log 缺失 {key}')
    for key, v in values.items():
        if v:
            print(f'{key} n={len(v)} mean={st.mean(v):.2f} p95={q(v):.2f} max={max(v):.2f}')


def rows(path, numeric):
    return [tuple(map(int, fields[:numeric])) + tuple(fields[numeric:])
            for fields in map(str.split, path.read_text().splitlines())]


def queue_summary(raw, detected):
    # 两个打点分别在 push 前、try_read 返回后，不是锁内时间。
    publish = [x[4] for x in raw]
    require(all(x[2] <= x[4] for x in raw) and publish == sorted(publish), '相机提交时间异常')
    newer = sum(raw[bisect_left(publish, x[2])-1][0] > x[0] for x in detected
                if publish[0] < x[2])
    first = sum(raw[bisect_right(publish, prev[2])][0] == cur[0]
                for prev, cur in zip(detected, detected[1:]) if prev[2] < publish[-1])
    print(f'取图返回前已有更新帧尝试提交 {newer}/{len(detected)} ({newer/len(detected):.2%})；'
          '不代表该帧成功入队')
    if len(detected) > 1:
        print(f'取到上次取图返回后第一张提交帧 {first}/{len(detected)-1}；按调用边界估计，非锁内打点')


def report(root):
    log = (root / 'run.log').read_text().splitlines()
    require('TRT_done' in log and 'image_count 0' in log, 'run.log 缺失 TRT_done 或 image_count 0')
    raw, detect = rows(root / 'converted.tsv', 9), rows(root / 'detected.tsv', 7)
    require(raw and all(len(x) == 9 and x[7:] == (1555200, 17301513) for x in raw),
            'converted.tsv 无效或非 1440×1080 BayerRG8')
    require(detect and all(len(x) >= 7 and x[1] <= x[2] < x[3] and x[3]-x[2] >= x[4] >= x[5] > 0
                           and x[6] >= 0 and len(x) in (7, 7 + x[6])
                           and all(re.fullmatch(r'[a-z]+:[a-z_]+', label) for label in x[7:])
                           for x in detect), 'detected.tsv 无效')
    require(all(x[0] < y[0] and x[1] < y[1] and x[2] < y[2] for x, y in zip(raw, raw[1:])),
            '相机帧号或时间倒退')
    require(all(x[0] < y[0] and x[3] <= y[2] for x, y in zip(detect, detect[1:])), '检测顺序异常')
    index = {x[0]: x for x in raw}
    require(all(x[0] in index and index[x[0]][2] == x[1] and index[x[0]][4] <= x[2] for x in detect),
            '相机与检测帧不匹配')
    start = raw[0][2] + 5_000_000
    end = start + 120_000_000
    require(raw[-1][2] >= end and detect[-1][3] >= end, '日志未覆盖完整 120 秒窗口')
    r = [x for x in raw if start <= x[2] < end]
    d = [x for x in detect if start <= x[1] < end]
    finished = sum(start <= x[3] < end for x in detect)
    require(d, '窗口内无检测记录')
    print(f'120s (跳过首 5s): 相机 {len(r)/120:.3f} FPS，检测完成 {finished/120:.3f} FPS ({finished} 帧)')
    print(f'按接收时间: 转换 {len(r)}，检测 {len(d)}，跳帧 {len(r)-len(d)} ({1-len(d)/len(r):.2%})，'
          f'SDK 帧号缺口 {r[-1][0]-r[0][0]+1-len(r)}，丢包 {sum(x[6] for x in r)}')
    print(f'检测框 {sum(x[6] for x in d)}，有框帧 {sum(x[6]>0 for x in d)}；仅测速，不评估准确度')
    if any(x[6] and len(x) == 7 for x in d):
        print('有框帧缺少类别（旧版七列日志），无法统计类别占比')
    else:
        counts = Counter(label for x in d for label in set(x[7:]))
        for label, count in sorted(counts.items()):
            print(f'{label} 有框帧 {count}/{len(d)}，占检测帧 {count/len(d):.2%}（不是准确率）')
    print('相机映射缺失', sum(x[5] <= 0 for x in r), '倒退', sum(x[5] >= y[5] for x, y in zip(r, r[1:])))
    times('bayer cv', (x[3] for x in r))
    times('queue submit to pop', (x[2]-index[x[0]][4] for x in d))
    times('SDK rx to pop', (x[2]-x[1] for x in d))
    times('H2D+TRT+D2H sync', (x[5] for x in d))
    times('backend incl blob', (x[4] for x in d))
    times('detect', (x[3]-x[2] for x in d))
    times('SDK rx to done', (x[3]-x[1] for x in d))
    times('map to done', (x[3]-index[x[0]][5] for x in d if index[x[0]][5] > 0))
    times('done interval', (y[3]-x[3] for x, y in zip(d, d[1:])))
    resources((root / 'tegra.log').read_text())
    print('检测分段（逐帧相减，不用中位数相减）:')
    times('infer 内预处理(cvtColor+blob+memcpy) = backend-transfer_sync', (x[4]-x[5] for x in d))
    times('原有 GPU+传输(H2D+TRT+D2H sync) = transfer_sync', (x[5] for x in d))
    times('检测其余/外层开销(detect-backend: 外层ROI/缩放+clone+后处理/分类+调用开销)',
          (x[3]-x[2]-x[4] for x in d))
    print('旧日志限制: 检测其余无法再拆外层预处理/clone/后处理分类/调用开销，'
          'GPU+传输无法再拆纯GPU/传输/同步；旧记录没有这些独立时间戳，不能用中位数相减代替')
    queue_summary(raw, d)


if __name__ == '__main__':
    try:
        if sys.argv[1:] == ['instrument']:
            instrument(Path.cwd())
        elif len(sys.argv) == 3 and sys.argv[1] == 'report':
            report(Path(sys.argv[2]))
        else:
            sys.exit('usage: performance.py instrument | report LOGDIR')
    except (OSError, ValueError) as error:
        sys.exit(str(error))
