from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
import tempfile
import unittest

import doctor


class ReplayTest(unittest.TestCase):
    def test_expired(self):
        row = ['244', '0'] + ['0', '1'] * 4 + ['-1', 'temp_lost'] + [''] * 4
        f = doctor.frame('\t'.join(['RM_FRAME'] + row + ['0', '5', '0'] + [''] * 4))
        self.assertEqual(f['tracked'], [0, 5])
        self.assertIsNone(f['aim'])
        self.assertIsNone(f['model'])
        self.assertIn('过期', f['reason'])

    def test_incomplete(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / 'run.log'
            output = log.with_suffix('.html')
            log.write_text('RM_END zero_tx\n')
            with self.assertRaises(ValueError):
                doctor.replay(log, output, 'test')
            self.assertFalse(output.exists())

    def test_stale_planning_is_flagged(self):
        rows = []
        for i in range(400):
            seen = not (140 <= i < 143 or 240 <= i < 260)
            state = 'tracking' if seen else 'temp_lost' if i < 251 else 'lost'
            boxes = '0' if seen and i % 25 == 0 else '-1'
            # 第 244 帧误用过期观测，其余帧按预期停止。
            plan = not 245 <= i < 260
            row = ['RM_FRAME', str(i), str(int(seen))] + ['1'] * 8 + [boxes, state]
            row += ['1' if seen else ''] * 4 + ['1' if state != 'lost' else ''] * 2
            row += [str(int(plan))] + ['1' if plan else ''] * 4
            rows.append('\t'.join(row))
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(StringIO()) as output:
            log = Path(tmp) / 'run.log'
            log.write_text('\n'.join(rows + ['RM_END zero_tx']))
            with self.assertRaisesRegex(SystemExit, '异常'):
                doctor.replay(log, log.with_suffix('.html'), 'test')
            self.assertIn('长遮挡与恢复 异常', output.getvalue())


if __name__ == '__main__':
    unittest.main()
