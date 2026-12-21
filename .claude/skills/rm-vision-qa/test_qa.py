import contextlib
import hashlib
import io
import json
from pathlib import Path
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
        self.session = dict(host='dummy', work='/tmp/rm-qa.1234567890', grid=[11, 8, 30], port=None)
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
            text = ('RM_SHADOW aligned=3001 missed=0 seen=1 locked=1\n'
                    f'{hashlib.sha256(data).hexdigest()}  {run.name}/data.csv\nQA_DONE\n')
            log.write_text(text)
            return text
        with patch.object(qa, 'ssh', side_effect=fake), contextlib.redirect_stdout(io.StringIO()):
            qa.collect(self.session, run, p)
            self.assertFalse(qa.analyze(dict(self.session, fps=60), run, p))
            result = json.loads((run / 'result.json').read_text())
            self.assertEqual(result['metrics']['all_locked_frames'], 1)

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
