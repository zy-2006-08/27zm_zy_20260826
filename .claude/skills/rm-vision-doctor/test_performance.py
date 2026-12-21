import subprocess
import sys
import tempfile
import unittest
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

    def test_incomplete_run(self):
        (self.root / 'run.log').write_text('TRT_done\nimage_count 01\n')
        with self.assertRaisesRegex(ValueError, 'image_count'):
            p.report(self.root)


if __name__ == '__main__':
    unittest.main()
