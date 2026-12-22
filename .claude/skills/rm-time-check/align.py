"""离线比较相机与姿态的旋转模长；所有时间均为 µs。"""
from bisect import bisect_left
from collections import Counter
from math import acos, isfinite, sqrt
import os
from statistics import median
import sys

MID = 1820.42  # 仅当前海康、3500 µs 曝光的候选中点
LIMIT = 100_000


def quality(lines):
    rows = [line.split() for line in lines if line.startswith('QUALITY ')]
    if not rows:
        return
    if any(len(row) not in (6, 8) for row in rows):
        raise ValueError('QUALITY 日志列数错误')
    print('光流判定:', dict(Counter(r[5] for r in rows)),
          '非连续帧对:', sum(int(r[2]) != 1 for r in rows),
          '耗时中位数:', median(int(r[4]) for r in rows), 'µs')
    if all(len(row) == 8 for row in rows):
        print('特征点中位数:', median(int(r[6]) for r in rows),
              '覆盖区域中位数:', median(int(r[7]) for r in rows), '/ 12')


def parse(lines):
    imu, flow = [], []
    for n, line in enumerate(lines, 1):
        fields = line.split()
        if not fields or fields[0] not in ('IMU', 'FLOW'):
            continue
        try:
            if fields[0] == 'IMU':
                rx, t, seq = map(int, fields[1:4])
                q = tuple(map(float, fields[4:]))
                norm = sqrt(sum(v*v for v in q))
                if len(q) != 4 or not 0.9 <= norm <= 1.1 or not 0 <= seq < 65536:
                    raise ValueError
                if not 0 <= rx < 2**63 or not -1 <= t < 2**63:
                    raise ValueError
                if imu and (rx <= imu[-1][0] or t <= imu[-1][1]):
                    raise ValueError
                if t >= 0:
                    imu.append((rx, t, seq, tuple(v/norm for v in q)))
            else:
                a, b, c, d = map(int, fields[1:5])
                angle, = map(float, fields[5:])
                if not isfinite(angle) or (angle < 0 and angle != -1):
                    raise ValueError
                if not 0 <= a < b < 2**63 or not -1 <= c <= d < 2**63 or (c >= 0 and d == c):
                    raise ValueError
                if flow and (a < flow[-1][1] or c < flow[-1][3]):
                    raise ValueError
                if c >= 0:
                    flow.append((a, b, c, d, angle))
        except ValueError:
            raise ValueError(f'第 {n} 行 {fields[0]} 数据异常或时间倒退') from None
    return imu, flow


def dot(p, q):
    return p[0]*q[0] + p[1]*q[1] + p[2]*q[2] + p[3]*q[3]


def pose(times, qs, t):
    # q 和 -q 是同一姿态；短弧线性插值后，在 speeds 的点积中一起归一化。
    i = bisect_left(times, t, 1)
    if times[i] == t:
        return qs[i]
    p, q = qs[i-1], qs[i]
    f = (t - times[i-1]) / (times[i] - times[i-1])
    g = 1 - f
    if dot(p, q) < 0:
        f = -f
    return (g*p[0]+f*q[0], g*p[1]+f*q[1], g*p[2]+f*q[2], g*p[3]+f*q[3])


def holes(times, seq):
    return [(times[i-1], times[i]) for i in range(1, len(times))
            if times[i]-times[i-1] > 2700 or (seq[i]-seq[i-1]) % 65536 not in (1, 2)]


def speeds(rows, times, qs, gaps, shift):
    # 帧对按时间排列；只排除当前候选与空洞有交集的帧对（含端点插值）。
    valid = {}
    j = 0
    for i, (a, b, rate) in enumerate(rows):
        a, b = a+shift, b+shift
        while j < len(gaps) and gaps[j][1] <= a:
            j += 1
        if a < times[0] or b > times[-1] or (j < len(gaps) and gaps[j][0] < b):
            continue
        p, q = pose(times, qs, a), pose(times, qs, b)
        valid[i] = 2 * acos(min(1.0, abs(dot(p, q)) / sqrt(dot(p, p)*dot(q, q)))) * rate
    return valid


def scores(flow, indices, minimum, *series):
    n = len(indices)
    if n < minimum:
        raise RuntimeError('候选共同有效帧对不足预期 120 FPS 的 70%')
    mean = sum(flow[i] for i in indices)/n
    centered = [flow[i]-mean for i in indices]
    norm = sqrt(sum(x*x for x in centered))
    if norm < sqrt(n)*0.03:
        raise RuntimeError('光流变化不足（静止或匀速）')
    # 少数尖峰也能产生很高的相关系数，不能由一个帧对贡献超过 10% 的方差。
    if max(map(abs, centered))**2 > 0.1*norm**2:
        raise RuntimeError('光流变化集中在少数异常帧')
    result = []
    for values in series:
        ys = [values[i] for i in indices]
        var = sum(y*y for y in ys) - sum(ys)**2/n
        cross = sum(x*y for x, y in zip(centered, ys))
        result.append(cross/(norm*sqrt(var)) if var > n*0.03**2 else 0.0)
    return result


def window(rows, rx, ts, qs, rx_gaps, gaps, minimum, *, mapped=True):
    flow = [r[-1] for r in rows]
    # 两种查询共用帧间隔，避免把 USB 收包抖动当成角速度变化。
    receipt = [(a, b, 1e6/(d-c)) for a, b, c, d, _ in rows]
    old = speeds(receipt, rx, qs, rx_gaps, -3000)
    if mapped:
        query = [(c+MID, d+MID, 1e6/(d-c)) for _, _, c, d, _ in rows]
    else:
        query, ts, gaps = receipt, rx, rx_gaps
    candidates = {}

    def scan(s):
        values = speeds(query, ts, qs, gaps, s)
        candidates[s] = values
        return scores(flow, values, minimum, values)[0]

    curve = {s: scan(s) for s in range(-LIMIT, LIMIT+1, 2000)}
    peak = max(curve, key=curve.get)
    for s in range(max(-LIMIT, peak-2000), min(LIMIT, peak+2000)+1, 250):
        if s not in curve:
            curve[s] = scan(s)
    best = max(curve, key=curve.get)
    if curve[best] < 0.8:
        raise RuntimeError('姿态变化不足或相关性弱')
    winner = candidates[best]
    common = old.keys() & candidates[0].keys() & winner.keys()
    baseline = scores(flow, common, minimum, old, candidates[0], winner)
    # 每个远峰都与最佳在相同样本上复算，取最小优势，不用各自缺测后的分数相减。
    gap = float('inf')
    for s, rival in candidates.items():
        if abs(s-best) >= 12000:
            shared = common.intersection(rival)
            top, other = scores(flow, shared, minimum, winner, rival)
            if top < 0.8:
                raise RuntimeError('共同帧对相关性弱')
            gap = min(gap, top-other)
    return baseline[0], baseline[1], best, baseline[2], gap, len(common)


def estimate(lines, *, mapped=True):
    imu, flow = parse(lines)
    if not imu or not flow:
        raise RuntimeError('缺少已映射的 IMU 或 FLOW')
    rx, ts, seq, qs = zip(*imu)
    # 不跨长空洞插值；允许 16 位回卷和偶尔跳一拍。
    gaps = holes(ts, seq)
    rx_gaps = holes(rx, seq)
    start, end = flow[0][2], flow[-1][3]
    span = end-start
    if span < 6_000_000 or ts[-1]-ts[0] > 1200*len(ts):
        raise RuntimeError('映射时长不足 6 秒或 IMU 样本太少')
    windows = [[], [], [], []]
    for a, b, c, d, angle in flow:
        if not (6000 <= d-c <= 11000 and 0 <= angle <= 0.25):
            continue
        windows[4*(c-start)//span].append((a, b, c, d, angle*1e6/(d-c)))
    counts = [len(w) for w in windows]
    print(f'已映射 IMU={len(imu)} FLOW={len(flow)} 时长={span/1e6:.2f}s 四窗有效光流={counts}')
    minimum = 0.70*120*span/4e6
    if min(counts) < minimum:
        raise RuntimeError('有窗口有效帧对不足预期 120 FPS 的 70%')
    offsets = []
    for i, rows in enumerate(windows, 1):
        old, zero, shift, best, gap, count = window(rows, rx, ts, qs, rx_gaps, gaps, minimum, mapped=mapped)
        # 主程序查 t - offset；映射诊断查 t + shift，二者符号相反。
        offset = shift if mapped else -shift
        label = '映射余量' if mapped else '收包补偿'
        print(f'窗{i} 共同帧对={count} 相关系数 原3ms={old:.5f} 零偏移={zero:.5f} 最佳={best:.5f} '
              f'{label}={offset:+d}µs 峰差={gap:.4f}')
        if best < 0.8:
            raise RuntimeError('姿态变化不足或相关性弱')
        if abs(shift) >= LIMIT-2000 or gap < 0.003:
            raise RuntimeError('峰值靠近搜索边界或不唯一（与相隔≥12ms的候选差距太小）')
        offsets.append(offset)
    spread = max(offsets)-min(offsets)
    if spread > 3000:
        raise RuntimeError(f'四窗不一致，极差 {spread}µs')
    result = median(offsets)
    print(f'单轮可估：{label}中位数 {result:+.0f}µs，四窗极差 {spread}µs')
    if not mapped and not 0 <= result < LIMIT:
        print('估计超出正式参数允许范围，不可写入配置。')
    return result


def main(paths):
    mapped = paths[:1] == ['--mapped']
    if mapped:
        paths = paths[1:]
    if len(paths) not in (1, 2):
        print('用法：python3 -B align.py [--mapped] log1 [log2]')
        return 2
    if mapped:
        print('限已测相机尾号 2714、3500µs、120 FPS。帧头+1820.42µs；正余量查更晚的映射 IMU。只复算，不写配置。')
    else:
        print('收包时间：图像收包时间减去补偿值，查姿态收包时间。只复算，不写配置。')
    try:
        if len(paths) == 2 and os.path.samefile(*paths):
            raise ValueError('两轮不能使用同一文件')
        logs = []
        for path in paths:
            with open(path, encoding='utf-8', errors='replace') as lines:
                rows = lines.readlines()
            if next((r.strip() for r in reversed(rows) if r.strip()), '') != 'RM_MOTION_DONE':
                raise ValueError(f'{path} 日志不完整，末行应为 RM_MOTION_DONE')
            logs.append(rows)
        results = []
        for path, rows in zip(paths, logs):
            print(path)
            quality(rows)
            results.append(estimate(rows, mapped=mapped))
        if len(results) == 2:
            diff = abs(results[0]-results[1])
            if diff > 2000:
                raise RuntimeError(f'两轮不一致，相差 {diff:.0f}µs')
            print(f'两轮一致，相差 {diff:.0f}µs，均值 {median(results):+.0f}µs')
    except RuntimeError as exc:
        print('证据不足：', exc)
        return 1
    except (ValueError, OSError) as exc:
        print('日志错误：', exc)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
