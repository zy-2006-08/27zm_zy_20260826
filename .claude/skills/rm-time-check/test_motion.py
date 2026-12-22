import io
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import run


class MotionTest(unittest.TestCase):
    def call(self, *args):
        with patch('sys.argv', ['run.py', 'bench', *args]), redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            run.main()

    @patch('subprocess.run')
    def test_guards(self, ssh):
        for args in [('--ready',), ('--motion', 'd', '--axis', 'pitch'), ('--axis', 'yaw'),
                     ('--prepare-motion',), ('--devices', '--prepare-motion'), ('--scene', 'd'),
                     ('--scene','d','--axis','yaw','--ready'), ('--scene','d','--motion','d','--ready')]:
            with self.assertRaises(SystemExit):
                self.call(*args)
        ssh.assert_not_called()

    def test_single_trial(self):
        with tempfile.TemporaryDirectory() as tmp, patch('subprocess.run') as ssh:
            session = Path(tmp) / 'motion.session'
            args = ('--motion', tmp, '--axis', 'yaw', '--ready')
            session.write_text('other\n/tmp/rm-clock.abcdefghij\n')
            with self.assertRaises(SystemExit):
                self.call(*args)
            ssh.assert_not_called()
            session.write_text('bench\n/tmp/rm-clock.abcdefghij\n')
            with self.assertRaises(SystemExit):
                self.call(*args)
            ssh.assert_not_called()
            (Path(tmp) / 'scene.ok').write_text('/tmp/rm-clock.abcdefghij')
            ssh.return_value.returncode = 0
            with self.assertRaisesRegex(SystemExit, '不完整'):
                self.call(*args)
            self.assertIn('bash remote.sh motion', ssh.call_args.args[0][-1])
            with self.assertRaises(FileExistsError):
                self.call(*args)
            ssh.assert_called_once()

    def test_scene_only(self):
        scene = b'QUALITY 1234 1 300 4500 ok 60 12\n'*239 + b'SCENE usable=239 pairs=239 expected=240\nRM_SCENE_DONE\n'
        for rc, output, passed in [(1,scene,False), (0,b'',False), (0,b'RM_SCENE_DONE\n',False),
                                    (0,scene.replace(b'usable=239',b'usable=203'),False), (0,scene,True)]:
            with tempfile.TemporaryDirectory() as tmp, patch('subprocess.run') as ssh:
                (Path(tmp)/'motion.session').write_text('bench\n/tmp/rm-clock.abcdefghij\n')
                def result(cmd, **kw):
                    self.assertTrue(cmd[-1].endswith('bash remote.sh scene'))
                    kw['stdout'].write(output)
                    return type('Result', (), {'returncode':rc})()
                ssh.side_effect = result
                if passed:
                    self.call('--scene',tmp,'--ready')
                else:
                    with self.assertRaises(SystemExit):
                        self.call('--scene',tmp,'--ready')
                self.assertEqual((Path(tmp)/'scene.ok').exists(), passed)
                ssh.assert_called_once()
