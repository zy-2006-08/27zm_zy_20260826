import tempfile
import unittest
from pathlib import Path

from run import assess, verify_board


class BenchTests(unittest.TestCase):
    def test_evidence(self):
        log = '[对时] receipt 观测至取图 1 ms\n' * 14 + 'RM_SHADOW aligned=100 missed=2 seen=70 locked=30\nRM_SHADOW_DONE\n'
        frames = 'FRAMES total=200 active=40\n'
        self.assertIn('稳定跟踪 30', assess(log, frames, 5800))
        for text, result, size in [(log, frames, 5799), (log, frames.replace('40', '0'), 5800),
                                   (log.replace('locked=30', 'locked=0'), frames, 5800),
                                   (log.replace('missed=2', 'missed=20'), frames, 5800),
                                   ('[error]\n'+log, frames, 5800), (log.replace('[对时]', ''), frames, 5800),
                                   (log.splitlines()[0], frames, 5800), (log+log, frames, 5800)]:
            with self.assertRaises(ValueError):
                assess(text, result, size)

    def test_board(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for mode in ('Debug', 'Release'):
                (root / mode).mkdir()
                (root / mode / 'twitch_gimbal.bin').write_bytes(mode.encode())
            board = root / 'board.bin'
            board.write_bytes(b'Release'.ljust(1048576, b'\xff'))
            self.assertIn('Release', verify_board(board, root))
            for data in [b'Release', bytes(1048576)]:
                board.write_bytes(data)
                with self.assertRaises(ValueError):
                    verify_board(board, root)


if __name__ == '__main__':
    unittest.main()
