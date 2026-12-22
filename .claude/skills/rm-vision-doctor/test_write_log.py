from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'devTools'))
from log_summary import read_log, render
sys.path.pop(0)


class WriteLogTest(unittest.TestCase):
    def summary(self, *messages):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'sample.log'
            path.write_text(''.join(
                f'[2026-01-01 00:00:0{i}.000] [warning] [Gimbal] {msg}\n'
                for i, msg in enumerate(messages)), encoding='utf-8')
            report = read_log(path)
            self.assertFalse(report.startup or report.warnings)
            return '\n'.join(render(report, path)).split('【最后 5 行】')[0]

    def test_old(self):
        text = self.summary('近2秒发出 8 帧, 其中 mode!=0 占 50% (4 帧)',
                            '近2秒发出 2 帧, mode 全为 0 -> 视觉没锁定目标, 云台不会动')
        self.assertIn('尝试写 10 帧，mode!=0 占 40%', text)
        self.assertIn('结果未知 10 帧', text)
        self.assertNotIn('完整写入', text)

    def test_mixed(self):
        text = self.summary('近2秒发出 5 帧, 其中 mode!=0 占 40% (2 帧)',
                            '本周期尝试写 5 帧, mode!=0 占 0% (0 帧), 主机完整写入 2, 非零短写 1, '
                            '零字节 1, 异常 1 (是否超时未知), 电控是否接收未知')
        self.assertIn('尝试写 10 帧，mode!=0 占 20%；mode 全为 0 的周期有 1 次', text)
        self.assertIn('完整写入 2，非零短写 1，零字节 1，异常 1，结果未知 5 帧', text)
        self.assertIn('是否超时、电控是否接收或采用均未知', text)
        self.assertIn('主机写入异常或不完整', text)

    def test_inconsistent_counts(self):
        text = self.summary('本周期尝试写 1 帧, mode!=0 占 100% (1 帧), 主机完整写入 1, 非零短写 0, 零字节 0, 异常 1')
        self.assertIn('结果未知 1 帧', text)
        self.assertNotIn('完整写入', text)
