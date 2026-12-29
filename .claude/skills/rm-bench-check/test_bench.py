import hashlib
import tempfile
import unittest
from pathlib import Path

from run import FW, assess, check_branch, verify_board

BASE = 0x08000000
SIZE = 1 << 20


def ihex_record(kind, addr, data=b'', size=None):
    raw = bytes([len(data) if size is None else size, addr >> 8 & 0xFF, addr & 0xFF, kind]) + data
    return ':' + (raw + bytes([-sum(raw) & 0xFF])).hex().upper()


def ihex(segments, start=0x08000101):
    lines, upper = [], None
    for addr, data in segments:
        for off in range(0, len(data), 16):
            at = addr + off
            high = at >> 16
            if high != upper:
                lines.append(ihex_record(4, 0, high.to_bytes(2, 'big')))
                upper = high
            lines.append(ihex_record(0, at & 0xFFFF, data[off:off + 16]))
    if start is not None:
        lines.append(ihex_record(5, 0, start.to_bytes(4, 'big')))
    lines.append(ihex_record(1, 0))
    return '\n'.join(lines) + '\n'


def pattern(seed, n):
    return bytes((seed + i * 37) & 0xFF for i in range(n))


def segments_for(seed):
    return [(BASE, pattern(seed, 512)),
            (BASE + 0xFFF0, pattern(seed + 1, 16)),
            (BASE + 0x10000, pattern(seed + 2, 64)),
            (BASE + 0x40000, pattern(seed + 3, 300))]


def board_for(segments, fill):
    board = bytearray([fill]) * SIZE
    for addr, data in segments:
        board[addr - BASE:addr - BASE + len(data)] = data
    return bytes(board)


class BenchTests(unittest.TestCase):
    def test_branch_roles(self):
        check_branch(FW, 'feat/gimbal-time-sync')
        for branch in ('refactor/aim-planner', 'refactor/vision-simplified'):
            check_branch(Path.cwd(), branch)
            with self.assertRaises(ValueError):
                check_branch(FW, branch)
        for branch in ('', 'main'):
            with self.assertRaises(ValueError):
                check_branch(Path.cwd(), branch)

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

class BoardHexTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.build = root / 'build'
        self.dump = root / 'board.bin'
        self.debug = segments_for(0)
        self.release = segments_for(100)
        self.hex = {'Debug': ihex(self.debug), 'Release': ihex(self.release)}
        for mode in self.hex:
            (self.build / mode).mkdir(parents=True)
        self.write_hex()

    def write_hex(self, debug=None, release=None):
        for mode, text in (('Debug', self.hex['Debug'] if debug is None else debug),
                           ('Release', self.hex['Release'] if release is None else release)):
            (self.build / mode / 'twitch_gimbal.hex').write_bytes(text.encode())

    def assert_match(self, result, mode, text):
        self.assertIn(mode, result)
        self.assertIn(hashlib.sha256(text.encode()).hexdigest(), result.lower())

    def test_hex_matches_modes_across_holes_and_64k_boundary(self):
        for fill in (0x00, 0xA5, 0xFF):
            self.dump.write_bytes(board_for(self.debug, fill))
            self.assert_match(verify_board(self.dump, self.build), 'Debug', self.hex['Debug'])
        for fill in (0x00, 0x5A):
            self.dump.write_bytes(board_for(self.release, fill))
            result = verify_board(self.dump, self.build)
            self.assert_match(result, 'Release', self.hex['Release'])
            self.assertNotIn('Debug', result)

    def test_single_data_byte_mismatch_rejected(self):
        base = board_for(self.debug, 0xA5)
        for addr in (BASE, BASE + 0xFFF0, BASE + 0xFFFF, BASE + 0x10000, BASE + 0x40000 + 299):
            board = bytearray(base)
            board[addr - BASE] ^= 0x01
            self.dump.write_bytes(board)
            with self.subTest(addr=hex(addr)), self.assertRaises(ValueError):
                verify_board(self.dump, self.build)

    def test_dump_size_mismatch_and_missing(self):
        good = board_for(self.debug, 0x00)
        for data in (good[:-1], good + b'\x00'):
            self.dump.write_bytes(data)
            with self.assertRaises(ValueError):
                verify_board(self.dump, self.build)
        self.dump.write_bytes(bytes(SIZE))
        with self.assertRaises(ValueError):
            verify_board(self.dump, self.build)
        self.dump.unlink()
        with self.assertRaises((ValueError, FileNotFoundError)):
            verify_board(self.dump, self.build)

    def test_bin_not_accepted_as_fallback(self):
        for mode, segments in (('Debug', self.debug), ('Release', self.release)):
            (self.build / mode / 'twitch_gimbal.hex').unlink()
            (self.build / mode / 'twitch_gimbal.bin').write_bytes(board_for(segments, 0))
        self.dump.write_bytes(board_for(self.debug, 0))
        with self.assertRaises((ValueError, FileNotFoundError)):
            verify_board(self.dump, self.build)
        self.write_hex(debug=self.hex['Debug'])
        (self.build / 'Release' / 'twitch_gimbal.hex').unlink()
        self.dump.write_bytes(board_for(self.release, 0))
        with self.assertRaises((ValueError, FileNotFoundError)):
            verify_board(self.dump, self.build)

    def test_malformed_or_incomplete_hex_rejected(self):
        good = self.hex['Debug']
        lines = good.splitlines()
        data_index = next(i for i, line in enumerate(lines) if line[7:9] == '00')
        start_index = next(i for i, line in enumerate(lines) if line[7:9] == '05')

        def corrupt(line):
            return line[:-1] + ('0' if line[-1] != '0' else '1')

        def replace(index, line):
            return '\n'.join(lines[:index] + [line] + lines[index + 1:]) + '\n'

        cases = {
            'bad-checksum-data': replace(data_index, corrupt(lines[data_index])),
            'bad-checksum-base': replace(0, corrupt(lines[0])),
            'bad-checksum-start': replace(start_index, corrupt(lines[start_index])),
            'odd-line': replace(data_index, lines[data_index][:-1]),
            'truncated': '\n'.join(lines[:data_index] + [lines[data_index][:9]]) + '\n',
            'empty': '',
            'no-data': ihex([]),
            'below-base': ihex([(BASE - 16, pattern(7, 16))] + self.debug),
            'above-end': ihex(self.debug + [(BASE + SIZE, pattern(7, 4))]),
            'cross-end': ihex(self.debug + [(BASE + SIZE - 8, pattern(7, 16))]),
            'conflicting-duplicate': ihex(self.debug + [(BASE, b'\xAA' * 16)]),
            'identical-duplicate': ihex(self.debug + [(BASE, self.debug[0][1][:16])]),
            'missing-eof': '\n'.join(lines[:-1]) + '\n',
            'after-eof': good + ihex_record(0, 0, b'\x00') + '\n',
            'length-mismatch': replace(data_index, ihex_record(0, 0, self.debug[0][1][:16], size=15)),
        }
        self.dump.write_bytes(board_for(self.debug, 0xA5))
        for name, text in cases.items():
            self.write_hex(debug=text)
            with self.subTest(case=name), self.assertRaises(ValueError):
                verify_board(self.dump, self.build)


if __name__ == '__main__':
    unittest.main()
