from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import sys

import doctor
sys.path.insert(0, str(doctor.SKILLS.parents[1] / 'devTools'))
from snapshot_files import snapshot


class AcceptanceTest(unittest.TestCase):
    def test_snapshot_only_skips_unreferenced_source_deletions(self):
        with patch('snapshot_files.subprocess.check_output', return_value=b'missing.cpp\0'), \
             patch('snapshot_files.subprocess.run') as grep:
            grep.return_value.returncode = 1
            self.assertEqual(snapshot(['tools']), [])
            for status in (0, 2):  # 仍被引用，或 grep 本身失败
                grep.return_value.returncode = status
                with self.assertRaises(ValueError):
                    snapshot(['tools'])

    def test_zero_tx_is_not_full_acceptance(self):
        lines = ['RM_PASS ' + step for step in ('config', 'build', 'ctest', 'preview', 'safety')]
        lines += ['RM_END zero_tx', 'spvision: Stopped']
        lines += [f'{i:2}/11 Test {"#" + str(i):>3}: {name} .... Passed    0.01 sec' for i, name in enumerate(
            ('ConfigValidation', 'WriteDiagnostics', 'Publication', 'PlannerState', 'ArmorIdentity'), 1)]
        def passes(rows):
            return all(ok for _, ok in doctor.linux_checks('\n'.join(rows)))
        self.assertTrue(passes(lines))
        self.assertTrue(passes([s.replace('Test  #', 'Test #') for s in lines]))
        self.assertFalse(passes([s.replace('Passed', 'Failed') for s in lines]))
        for i, line in enumerate(lines):
            with self.subTest(missing=line):
                self.assertFalse(passes(lines[:i] + lines[i + 1:]))
        self.assertFalse(passes(lines + ['RM_END zero_tx']))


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
