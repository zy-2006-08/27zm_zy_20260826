import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path

import performance as p


class ProbeTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        repo = Path(__file__).resolve().parents[3]
        for path in (p.HIK, p.TRT):
            (self.root / path).parent.mkdir(parents=True)
            (self.root / path).write_bytes((repo / path).read_bytes())

    def test_clone(self):
        subprocess.run([sys.executable, '-B', str(Path(p.__file__).resolve()), 'instrument'],
                       cwd=self.root, check=True)
        capture = (self.root / p.HIK).read_text().split('void HikRobot::set_float_value')[0]
        for call in ('reset_usb();', 'apply_frame_rate();', 'set_enum_value(', 'set_float_value('):
            self.assertNotIn(call, capture)
        for anchor in ('fps.fCurValue != 120.f', 'cv::cvtColor(', 'queue_.push(', 'converted.tsv'):
            self.assertIn(anchor, capture)
        self.assertIn('end - transfer', (self.root / p.TRT).read_text())

    def test_bad_anchor_writes_nothing(self):
        hik = self.root / p.HIK
        original = hik.read_bytes()
        (self.root / p.TRT).write_text('#include "YoloV8Trt.hpp"')
        with self.assertRaisesRegex(ValueError, '锚点'):
            p.instrument(self.root)
        self.assertEqual(original, hik.read_bytes())

    def test_class_frames(self):
        (self.root / 'run.log').write_text('TRT_done\nimage_count 0\n')
        (self.root / 'tegra.log').write_text('RAM 1/2MB CPU [1%] GR3D_FREQ 2% cpu@50C gpu@51C')
        stamps = [0, 5_000_000, 6_000_000, 7_000_000, 125_000_000]
        (self.root / 'converted.tsv').write_text(''.join(
            f'{i} {t} {t} 1 {t+1} -1 0 1555200 17301513\n' for i, t in enumerate(stamps)))

        def report(first):
            labels = ['1 blue:one', first, '1 red:three', '0', '1 blue:one']
            (self.root / 'detected.tsv').write_text(''.join(
                f'{i} {t} {t+2} {t+8} 5 4 {labels[i]}\n' for i, t in enumerate(stamps)))
            return subprocess.check_output([sys.executable, '-B', p.__file__, 'report', self.root], text=True)

        result = report('3 red:three blue:four red:three')
        self.assertIn('red:three 有框帧 2/3，占检测帧 66.67%（不是准确率）', result)
        self.assertIn('blue:four 有框帧 1/3，占检测帧 33.33%', result)
        self.assertNotIn('blue:one', result)
        self.assertIn('无法统计类别占比', report('3'))

    def test_full_queue_rejects_newer_frame(self):
        raw = [(i, 0, t-1, 1, t) for i, t in enumerate([10, 20, 30, 40, 50])]
        result = StringIO()
        with redirect_stdout(result):
            p.queue_summary(raw, [(0, 9, 11), (1, 19, 35), (3, 39, 50)])
        self.assertIn('尝试提交 1/3', result.getvalue())  # 同一微秒不算先提交
        self.assertIn('第一张提交帧 2/2', result.getvalue())
        with self.assertRaisesRegex(ValueError, '提交时间'):
            p.queue_summary(raw[::-1], [(0, 9, 11)])

    def test_segments_per_frame(self):
        (self.root / 'run.log').write_text('TRT_done\nimage_count 0\n')
        (self.root / 'tegra.log').write_text('RAM 1/2MB CPU [1%] GR3D_FREQ 2% cpu@50C gpu@51C')
        stamps = [0, 5_000_000, 6_000_000, 7_000_000, 125_000_000]
        (self.root / 'converted.tsv').write_text(''.join(
            f'{i} {t} {t} 1 {t+1} -1 0 1555200 17301513\n' for i, t in enumerate(stamps)))
        frames = [(1, 5_000_000, 100, 10), (2, 6_000_000, 100, 90),
                  (3, 7_000_000, 50, 20), (4, 125_000_000, 10, 5)]
        (self.root / 'detected.tsv').write_text(''.join(
            f'{i} {t} {t+2} {t+152} {backend} {transfer} 1 red:one\n'
            for i, t, backend, transfer in frames))
        result = subprocess.check_output(
            [sys.executable, '-B', p.__file__, 'report', self.root], text=True)
        line = lambda key: next(x for x in result.splitlines() if key in x)
        # 逐帧相减: 预处理 [90,10,30] 中位数 30，不是 med(backend)-med(gpu)=80
        self.assertIn('med 30 ', line('infer 内预处理'))
        self.assertIn('med 20 ', line('原有 GPU+传输'))
        self.assertIn('med 50 ', line('检测其余'))
        self.assertIn('不用中位数相减', result)
        self.assertIn('无法再拆', result)

    def test_incomplete_run(self):
        (self.root / 'run.log').write_text('TRT_done\nimage_count 01\n')
        with self.assertRaisesRegex(ValueError, 'image_count'):
            p.report(self.root)


if __name__ == '__main__':
    unittest.main()
