"""视觉 QA 暂定门槛，仅用于回归对比，不是官方验收标准。"""
import csv
import math
from collections import namedtuple
from pathlib import Path
from statistics import median


HEADER = 't_us,session,frame,aligned,latency_us,det_us,raw,match,locked,x,y,z,rms_px'
Frame = namedtuple('Frame', HEADER.split(','))
# 可见场景命中帧占比（不是召回率或精确率）、锁定占比、最长失锁 ms
LIMITS = {'static': (95, 95, 200), 'slide': (90, 90, 300),
          'slow': (85, 90, 300), 'fast': (70, 80, 500), 'combo': (65, 75, 600)}


def _read(path):
    rows = []
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.reader(stream, strict=True)
        if next(reader, None) != HEADER.split(','):
            raise ValueError('CSV 表头不符')
        for n, fields in enumerate(reader, 2):
            if len(fields) != 13 or not all(s.isascii() and s.isdigit() for s in fields[:9]):
                raise ValueError(f'第 {n} 行列数或非负整数字段错误')
            try:
                r = Frame(*map(int, fields[:9]), *(float(s) if s else None for s in fields[9:]))
            except ValueError as exc:
                raise ValueError(f'第 {n} 行数值错误：{exc}') from exc
            if r.aligned > 1 or r.locked > 1 or r.match > r.raw:
                raise ValueError(f'第 {n} 行标志或计数错误：{r[3:9]}')
            if r.locked and not r.match:
                raise ValueError(f'第 {n} 行无预期目标却锁定：match=0，locked=1')
            if (not r.aligned and any(r[4:9])) or (r.aligned and (not r.latency_us or r.det_us > r.latency_us)):
                raise ValueError(f'第 {n} 行对齐状态与检测负载不符：{r[3:9]}')
            # match 在筛选前计数；只有真正解算了预期目标才有观测。
            if any(v is not None for v in r[9:]):
                if not r.match or not all(v is not None and math.isfinite(v) for v in r[9:]) or r.rms_px < 0:
                    raise ValueError(f'第 {n} 行观测缺失或异常：{r[9:]}')
            if rows and (r.t_us <= rows[-1].t_us or r[1:3] <= rows[-1][1:3]):
                raise ValueError(f'第 {n} 行时间或会话/帧号未递增：{rows[-1][:3]} → {r[:3]}')
            rows.append(r)
    return rows


def _p95(values):
    data = sorted(values)
    return data[(95 * len(data) - 1) // 100] if data else None


def analyze(path: Path, case: str, reference=None, min_fps=60.0):
    failures, m = [], {}
    result = {'status': 'FAIL', 'failures': failures, 'metrics': m}
    try:
        if case != 'empty' and case not in LIMITS:
            raise ValueError(f'未知场景：{case}')
        if not math.isfinite(min_fps) or min_fps <= 0:
            raise ValueError(f'最低帧率无效：{min_fps}')
        if reference is not None and (case != 'static' or len(reference) != 3 or
                                      not all(map(math.isfinite, reference))):
            raise ValueError(f'仅静止场景可指定三个有限的云台坐标（米）：{reference}')
        rows = _read(path)
        if rows and rows[0].session != rows[-1].session:
            failures.append(f'采集期间相机重连：会话 {rows[0].session} → {rows[-1].session}')
        duration = rows[-1].t_us - rows[0].t_us if rows else 0
        m['duration_s'] = duration / 1e6
        if duration <= 27_000_000:
            raise ValueError(f'采集时长 {m["duration_s"]} 秒，要求 >27 秒')
        start, end = rows[0].t_us + 2_000_000, rows[-1].t_us
        rows = [r for r in rows if r.t_us >= start]
        aligned = [r for r in rows if r.aligned]
        m['frames'] = len(rows)
        m['aligned_frames'] = len(aligned)
        m['reject_pct'] = 100 * (len(rows) - len(aligned)) / len(rows)
        # SDK 帧号跳过量包含应用未消费的帧，不能当成链路丢包。
        m['skipped_ids'] = sum(b.frame - a.frame - 1 for a, b in zip(rows, rows[1:])
                               if a.session == b.session)
        times = [r.t_us for r in aligned]
        m['aligned_fps'] = sum(t > start for t in times) * 1e6 / (end - start)
        gaps = [(b - a) / 1000 for a, b in zip(times, times[1:])]
        m['cadence_p95_ms'] = _p95(gaps)
        m['max_gap_ms'] = max((b - a) / 1000 for a, b in zip([start] + times, times + [end]))
        m['det_p95_ms'] = _p95(r.det_us / 1000 for r in aligned)
        m['latency_p95_ms'] = _p95(r.latency_us / 1000 for r in aligned)
        if len(aligned) < 2:
            raise ValueError(f'有效检测帧不足：{len(aligned)}')

        def check(ok, key, label, limit):
            if not ok:
                failures.append(f'{label} {m[key]}，要求 {limit}')

        check(m['aligned_fps'] >= min_fps, 'aligned_fps', '有效帧率', f'>={min_fps} FPS')
        check(m['reject_pct'] <= 5, 'reject_pct', '对齐拒绝率(%)', '<=5')
        check(m['max_gap_ms'] < 100, 'max_gap_ms', '最大有效帧间隔(ms)', '<100')
        check(m['latency_p95_ms'] <= 40, 'latency_p95_ms', '总延迟 P95(ms)', '<=40')
        m['locked_pct'] = 100 * sum(r.locked for r in rows) / len(rows)
        if case == 'empty':
            m['false_positive_pct'] = 100 * sum(r.raw > 0 for r in aligned) / len(aligned)
            check(m['false_positive_pct'] <= 1, 'false_positive_pct', '空场误报帧占比(%)', '<=1')
            check(m['locked_pct'] == 0, 'locked_pct', '空场锁定占比(%)', '=0')
        else:
            hits = [r for r in aligned if r.match]
            m['hit_pct'] = 100 * len(hits) / len(aligned)
            unlocked_since = start
            longest = 0
            for r in rows:
                if r.locked:
                    if unlocked_since is not None:
                        longest = max(longest, r.t_us - unlocked_since)
                    unlocked_since = None
                elif unlocked_since is None:
                    unlocked_since = r.t_us
            if unlocked_since is not None:
                longest = max(longest, end - unlocked_since)
            m['max_lock_outage_ms'] = longest / 1000
            hit, lock, outage = LIMITS[case]
            check(m['hit_pct'] >= hit, 'hit_pct', '预期目标命中帧占比(%)', f'>={hit}')
            check(m['locked_pct'] >= lock, 'locked_pct', '锁定占比(%)', f'>={lock}')
            check(m['max_lock_outage_ms'] <= outage, 'max_lock_outage_ms', '最长失锁(ms)', f'<={outage}')
            if case == 'static':
                observed = [r for r in hits if r.rms_px is not None]
                m['observation_pct'] = 100 * len(observed) / len(aligned)
                check(m['observation_pct'] >= 80, 'observation_pct', '静止实测覆盖率(%)', '>=80')
                points = [r[9:12] for r in observed]
                center = tuple(map(median, zip(*points))) if points else (None,) * 3
                m['median_x_m'], m['median_y_m'], m['median_z_m'] = center
                m['rms_p95_px'] = _p95(r.rms_px for r in observed)
                m['jitter_p95_m'] = _p95(math.dist(p, center) for p in points)
                m['error_p95_m'] = None
                if points:
                    check(m['rms_p95_px'] <= 3, 'rms_p95_px', '重投影 RMS P95(px)', '<=3')
                    check(m['jitter_p95_m'] <= .05, 'jitter_p95_m', '三维抖动 P95(m)', '<=0.05')
                    if reference is not None:
                        m['error_p95_m'] = _p95(math.dist(p, reference) for p in points)
                        check(m['error_p95_m'] <= .10, 'error_p95_m', '位置误差 P95(m)', '<=0.10')
        for key, value in m.items():
            if isinstance(value, float) and not math.isfinite(value):
                m[key] = None
                failures.append(f'{key} 计算溢出：{value}')
        result['status'] = 'FAIL' if failures else 'PASS'
        if case == 'static' and reference is None:
            if not failures:
                result['status'] = 'INCOMPLETE'
            failures.append('缺少从云台转轴实测的 GIMBAL 坐标（米），无法判断位置误差')
    except (OSError, csv.Error, ValueError, TypeError, OverflowError) as exc:
        failures.append(f'输入异常：{exc}')
    return result
