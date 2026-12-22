import io
import math
import os
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

import align


def simulate(delay, mode='', seconds=8):
    def angle(us):
        t = us/1e6
        if mode == 'still':
            return 0
        if mode == 'uniform':
            return t
        if mode == 'periodic':
            return 0.02*math.sin(20*math.pi*t)
        return 0.28*math.sin(7*t) + 0.045*math.sin(23*t) + 0.012*math.cos(43*t)

    yield '普通日志'
    yield 'IMU 0 -1 65500 1 0 0 0'
    yield 'FLOW 0 1 -1 -1 -1'
    frame = 1
    for i in range(1, seconds*1000+1):
        t = i*1000
        missing = ((mode == 'holes' and i % 250 < 2 + (i//250) % 2)
                   or (mode == 'dense' and i % 30 < 3)
                   or (mode == 'missing' and 500 < i < 1800))
        if i % 113 and not missing:
            half = angle(t)/2
            sign = (-1)**i
            yield f'IMU {t+600} {t} {(65500+i)%65536} {sign*math.cos(half)} 0 0 {sign*math.sin(half)}'
        b = round(frame*1e6/120)
        if t >= b:
            a = round((frame-1)*1e6/120)
            lag = delay if mode != 'drift' or t < 4e6 else delay+9000
            shift = 1820.42+lag
            value = 1.4*abs(angle(b+shift)-angle(a+shift))
            if mode == 'noise':
                value = 0.01*(1+math.sin(frame*1.5))
            if mode == 'spike':
                value = 0.1 if frame % 240 == 120 else 0
            if frame % 59 == 0 or mode == 'failed':
                value = -1
            yield f'FLOW {a+10000} {b+10000} {a} {b} {value}'
            frame += 1


class AlignTest(unittest.TestCase):
    def test_receipt_offset(self):
        # 模拟图像收包晚 10ms、姿态收包晚 0.6ms。仅改变图像传输延迟。
        for extra in (0, 4000, -4000):
            def vehicle():
                for line in simulate(4579.58, 'holes'):
                    if line.startswith('FLOW ') and not line.startswith('FLOW 0 '):
                        _, a, b, rest = line.split(' ', 3)
                        line = f'FLOW {int(a)+extra} {int(b)+extra} {rest}'
                    yield line
            with patch('align.MID', None):
                self.assertAlmostEqual(align.estimate(vehicle(), mapped=False), 3000+extra, delta=250)

    def test_injection(self):
        for lag in (6250, -4750):
            with self.subTest(lag=lag):
                self.assertAlmostEqual(align.estimate(simulate(lag)), lag, delta=250)

    def test_regular_holes(self):
        self.assertAlmostEqual(align.estimate(simulate(-4750, 'holes')), -4750, delta=250)
        with self.assertRaisesRegex(RuntimeError, '70%'):
            align.estimate(simulate(1000, 'dense'))

    def test_gap_edges(self):
        times = [0, 1000, 4000, 5000]
        qs = [(1, 0, 0, 0)]*4
        rows = [(0, 1000, 1), (500, 2000, 1), (500, 4500, 1), (3500, 5000, 1), (4000, 5000, 1)]
        gaps = align.holes(times, [0, 1, 4, 5])
        self.assertEqual(set(align.speeds(rows, times, qs, gaps, 0)), {0, 4})
        self.assertEqual(set(align.speeds(rows, times, qs, gaps, 4000)), {0})

    def test_false_peak_from_missing_rows(self):
        # 最佳候选恰好缺掉竞争峰唯一出错的一段；共同样本上二者完全相同。
        rows = [(0, 1, 0, 1, i % 2) for i in range(100)]

        def candidate(rows, times, qs, gaps, shift):
            if shift == 20000:
                return {i: i % 2 for i in range(80)}
            return {i: i % 2 if i < 80 else 1-i % 2 for i in range(100)}

        with patch('align.speeds', side_effect=candidate):
            old, new, best, score, gap, n = align.window(rows, [], [], [], [], [], 70)
        self.assertEqual((best, n), (20000, 80))
        for value in (old, new, score):
            self.assertAlmostEqual(value, 1)
        self.assertAlmostEqual(gap, 0)

    def test_reject(self):
        for mode, reason in [('still', '变化不足'), ('uniform', '变化不足'),
                             ('periodic', '不唯一'), ('missing', '太少|不足'),
                             ('failed', '不足'), ('noise', '相关性弱'), ('spike', '异常帧'),
                             ('drift', '四窗不一致')]:
            with self.subTest(mode=mode), redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(RuntimeError, reason):
                    align.estimate(simulate(1000, mode))

    def test_invalid(self):
        for row in ['IMU 1 1 1 0 0 0 0', 'FLOW 1 2 1 2 nan', 'FLOW 1 2']:
            with self.assertRaises(ValueError):
                align.parse([row])
        with self.assertRaises(ValueError):
            align.parse(['IMU 5000 1000 1 1 0 0 0', 'IMU 5000 2000 2 1 0 0 0'])

    def test_normalized_interpolation(self):
        # 两段的半程分别转过 0.1、0.3 rad，第二段四元数取反。
        qs = [(1, 0, 0, 0), (math.cos(.1), 0, 0, math.sin(.1)),
              (-math.cos(.4), 0, 0, -math.sin(.4))]
        rows = [(0, 500, 1), (0, 1000, 1), (1000, 1500, 1)]
        speeds = align.speeds(rows, [0, 1000, 2000], qs, [], 0)
        for i, expected in enumerate((0.1, 0.2, 0.3)):
            self.assertAlmostEqual(speeds[i], expected)

    def test_incomplete(self):
        data = '\n'.join(simulate(1000)) + '\n'
        for tail in ['', '日志 RM_MOTION_DONE', 'RM_MOTION_DONE\n普通日志']:
            with patch('builtins.open', return_value=io.StringIO(data+tail)), redirect_stdout(io.StringIO()) as out:
                self.assertEqual(align.main(['horizontal']), 2)
                self.assertNotIn('单轮可估', out.getvalue())

    def test_same_file(self):
        for other in [__file__, os.path.join(os.path.dirname(__file__), '.', os.path.basename(__file__))]:
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(align.main([__file__, other]), 2)
                self.assertIn('同一文件', out.getvalue())

    def test_two_runs(self):
        for lag, status in [(1250, 0), (-4000, 1)]:
            logs = [io.StringIO('\n'.join(simulate(x))+'\nRM_MOTION_DONE\n \n') for x in (1000, lag)]
            with patch('builtins.open', side_effect=logs), patch('os.path.samefile', return_value=False), \
                    redirect_stdout(io.StringIO()):
                self.assertEqual(align.main(['--mapped', 'horizontal', 'vertical']), status)


if __name__ == '__main__':
    unittest.main()
