import contextlib
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import handeye
import qa


class TestQA(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name)
        self.session = dict(host='dummy', work='/tmp/rm-qa.1234567890', grid=[11, 8, 30], port=None,
                            backend='TensorRT (GPU)')
        qa.save(self.out / 'session.json', self.session)
        self.ids = []

    def add(self, xyz, bias=0., rms=.2, ref=True):
        token = '%010x' % len(self.ids)
        self.ids.append(token)
        run = self.out / token
        run.mkdir()
        qa.save(run / 'plan.json', dict(case='board', xyz=xyz if ref else None))
        path = run / 'data.csv'
        x, y, z = xyz
        text = 't_us,session,frame,x,y,z,rms_px\n'
        for i in range(100):
            text += f'{i*100000+len(self.ids)},1,{i},{x},{y+bias},{z},{rms}\n'
        path.write_text(text)
        qa.save(run / 'result.json', dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
        return path

    def test_capture_kernel_thread_only(self):
        script = Path(qa.__file__).with_name('qa.sh').read_text()
        guard = script[script.index('if matches=$(pgrep'):script.index('if [[ $1 == vision ]]')]
        guard = guard.replace('/proc/$pid/stat', '$pid.stat')
        def check(matches, status=0):
            stub = f'pgrep() {{ echo "{matches}"; return {status}; }}\n'
            return subprocess.run(['bash', '-euc', stub + guard], cwd=self.out, capture_output=True).returncode

        (self.out / '1.stat').write_text('1 (capture) S 2 0 0 0 -1 2097152 0\n')
        self.assertEqual(check('1'), 0)
        self.assertEqual(check('', 1), 0)
        self.assertEqual(check('', 2), 3)
        self.assertEqual(check('1 2'), 3)  # 进程信息不可读
        for name, parent, flags in [('capture', 2, 0), ('capture', 3, 2097152), ('rm_board', 2, 2097152)]:
            (self.out / '2.stat').write_text(f'2 ({name}) S {parent} 0 0 0 -1 {flags} 0\n')
            self.assertEqual(check('1 2'), 3)

    def test_held_out(self):
        for xyz in [(1.5,0,0),(2,.2,0),(2,-.2,0),(2,0,.15),(2,0,-.15)]:
            self.add(xyz)
        self.assertEqual(handeye.review(self.out, self.ids[:-1])['status'], 'INCOMPLETE')
        self.assertEqual(handeye.review(self.out, self.ids)['status'], 'PASS')
        with self.assertRaises(ValueError):
            handeye.review(self.out, self.ids * 2)
        self.add((3,0,0), ref=False)
        self.assertEqual(handeye.review(self.out, self.ids)['status'], 'INCOMPLETE')

    def test_bad_transform_with_perfect_pixels(self):
        for x in (1.5, 2):
            self.add((x,0,0), .05, 0)
        r = handeye.review(self.out, self.ids)
        self.assertEqual(r['status'], 'FAIL')
        self.assertIn('暂不判定', r['advice'])
        self.add((1.5,0,0), .05, 0)
        self.assertIn('建议重新手眼标定', handeye.review(self.out, self.ids)['advice'])
        self.add((2.5,0,0), .05, 1.5)
        self.assertIn('图像质量', handeye.review(self.out, self.ids)['advice'])

    def test_diagonal_only(self):
        for i in range(-2, 3):
            self.add((2+i*.25, i*.1, i*.1))
        self.assertEqual(handeye.review(self.out, self.ids)['status'], 'INCOMPLETE')

    def test_round_color_isolated(self):
        script = Path(qa.__file__).with_name('qa.sh').read_text()
        block = script[script.index('  [[ $4 == red'):script.index('  mv shadow.bin')]
        (self.out / 'configs').mkdir()
        base = self.out / 'configs/AutoAim.yaml'
        original = 'enemy_color: "auto"  # 来自串口\ntime_source: "receipt"\n'
        base.write_text(original)
        build = self.out / 'build'
        build.mkdir()
        stub = build / 'rm_shadow'
        stub.write_text('#!/bin/bash\ngrep -Fx "enemy_color: $RM_COLOR" "$1"\n')
        stub.chmod(0o700)
        for color in ('red', 'blue', 'auto'):
            (build / color).mkdir()
            ret = subprocess.run(['bash', '-euc', block, 'qa.sh', 'vision', color, 'sentry', color],
                                 cwd=build, capture_output=True)
            self.assertEqual(ret.returncode == 0, color != 'auto', ret.stderr)
        self.assertEqual(base.read_text(), original)

    def test_reject_cpu_fallback_and_missing_color(self):
        for i, backend in enumerate(('OpenVINO (CPU)', 'TensorRT (GPU)')):
            run = self.out / str(i)
            run.mkdir()
            text = f'[YOLO] yolov8 推理后端: {backend}\nRM_SHADOW aligned=1 missed=0 seen=1 locked=0\nQA_DONE\n'
            with patch.object(qa, 'ssh', return_value=text), self.assertRaisesRegex(ValueError, ('后端', '敌色')[i]):
                qa.collect(self.session, run, dict(case='static', name='sentry', color='red'))
            self.assertFalse((run / 'done').exists())

    def test_empty_other_id_lock(self):
        data = (qa.score.HEADER + '\n' + ''.join(
            f'{i*10000},1,{i},1,8000,6000,0,0,0,,,,\n' for i in range(3001))).encode()
        run = self.out / '1234567890'
        run.mkdir()
        p = dict(case='empty', name='three', color='red', xyz=None)
        def fake(host, cmd, log, timeout, binary=False):
            if binary:
                log.write_bytes(data)
                return
            text = ('[YOLO] yolov8 推理后端: TensorRT (GPU)\nQA_COLOR checked=3001 mismatch=20\n'
                    'RM_SHADOW aligned=3001 missed=0 seen=1 locked=1\n'
                    f'{hashlib.sha256(data).hexdigest()}  {run.name}/data.csv\nQA_DONE\n')
            log.write_text(text)
            return text
        with patch.object(qa, 'ssh', side_effect=fake), contextlib.redirect_stdout(io.StringIO()):
            qa.collect(self.session, run, p)
            self.assertFalse(qa.analyze(dict(self.session, fps=60), run, p))
            result = json.loads((run / 'result.json').read_text())
            self.assertEqual(result['metrics']['all_locked_frames'], 1)
            self.assertEqual(result['fixed_color'], 'red')
            self.assertEqual(result['color_mismatch_frames'], 20)
            self.assertTrue(any('电控敌色' in failure for failure in result['failures']))

    def test_invalid(self):
        path = self.add((2,0,0))
        path.write_text(path.read_text().replace('1,1,0,2,', '1,1,0,nan,'))
        with self.assertRaises(ValueError):
            handeye.point(path, [2,0,0])
        with self.assertRaises(ValueError):
            handeye.review(self.out, self.ids)

    def call(self, *args):
        with patch.object(sys, 'argv', ['qa.py',args[0],str(self.out),*args[1:]]):
            return qa.main()

    def test_operator_gate(self):
        with patch.object(qa, 'ssh', side_effect=TimeoutError) as ssh, contextlib.redirect_stdout(io.StringIO()) as buf:
            self.call('plan', 'board', '--note', '中心')
            token = (self.out / 'pending').read_text()
            with self.assertRaises(ValueError):
                self.call('plan', 'board', '--note', '下一个')
            ssh.assert_not_called()
            with self.assertRaises(TimeoutError):
                self.call('collect', token, '--ready')
            self.assertIn(qa.STOP, buf.getvalue())
            with self.assertRaises(FileExistsError):
                self.call('collect', token, '--ready')
            self.call('discard', token)
            ssh.assert_called_once()
            self.assertFalse((self.out / 'pending').exists())

    def test_collect_does_not_analyze(self):
        data = self.add((2,0,0)).read_bytes()
        def fake(host, cmd, log, timeout, binary=False):
            if binary:
                log.write_bytes(data)
                return
            text = f'{hashlib.sha256(data).hexdigest()}  {token}/data.csv\nQA_DONE\n'
            log.write_text(text)
            return text
        with patch.object(qa, 'ssh', side_effect=fake) as ssh, contextlib.redirect_stdout(io.StringIO()):
            self.call('plan', 'board', '--xyz', '2', '0', '0', '--note', '中心')
            token = (self.out / 'pending').read_text()
            self.call('collect', token, '--ready')
            ssh.assert_called_once()
            report = self.out / token / 'result.json'
            self.assertFalse(report.exists())
            self.assertEqual(self.call('stopped', token), 0)
            self.assertEqual(json.loads(report.read_text())['status'], 'PASS')


if __name__ == '__main__':
    unittest.main()
