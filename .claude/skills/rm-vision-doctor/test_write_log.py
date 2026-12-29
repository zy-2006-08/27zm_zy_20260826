from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'devTools'))
import fireprobe_stats
from log_summary import read_log, render
sys.path.pop(0)


class WriteLogTest(unittest.TestCase):
    def summary(self, *messages):
        return self.render_messages(*(f'[Gimbal] {msg}' for msg in messages))

    def render_messages(self, *messages):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'sample.log'
            periodic = ('[Gimbal]', '[识别率]', '[观测]')
            path.write_text(''.join(
                f'[2026-01-01 00:00:{i:02d}.000] [{"warning" if msg.startswith(periodic) else "info"}] {msg}\n'
                for i, msg in enumerate(messages)), encoding='utf-8')
            report = read_log(path)
            self.assertFalse(report.startup or report.warnings)
            return '\n'.join(render(report, path)).split('【最后 5 行】')[0]

    old = '[识别率] 近2秒 50 帧, 有目标 20 帧 (40%), 同时>=2块 1 帧 (2%)'
    new = '[观测] 近2秒 100 帧, 检测非空 85 帧, 筛后非空 70 帧, 解算成功 60 帧'
    raw = 'RAWPROBE n=2 i=0 d=99.0000 xyz=(99,0,0)'
    pose = 'POSEPROBE i=1 d=3.1000 xyz=(3.1,0,0)'

    def test_first_check_observations(self):
        for counts, hint in [((0, 0, 0), '先查图像和检测'), ((5, 0, 0), '先查筛选'),
                             ((5, 3, 0), '先查位置解算'), ((5, 3, 2), '不足以判断跟随'),
                             ((0, 3, 2), '观测统计不齐')]:
            with self.subTest(counts=counts):
                msg = '[观测] 近2秒 10 帧, 检测非空 %d 帧, 筛后非空 %d 帧, 解算成功 %d 帧' % counts
                self.assertIn(hint, self.render_messages(msg).split('【整体】')[0])
        self.assertIn('观测统计不齐', self.render_messages(self.old, self.new))

    def test_fit_counts(self):
        fmt = '[观测拟合] 有目标调用 %d, 执行 %d, 通过 %d, 写入副本 %d'
        text = self.render_messages(fmt % (10, 4, 3, 1), fmt % (5, 0, 0, 2), fmt % (1, 2, 1, 1))
        self.assertIn('有目标调用 15，执行 4，通过 3，写入副本 3', text)
        self.assertIn('有目标调用 0，执行 0，通过 0，写入副本 0', self.render_messages(fmt % (0, 0, 0, 0)))
        self.assertNotIn('观测拟合', self.render_messages(self.old))

    def test_first_check_priority(self):
        clamp = '[pitch] 越界被限幅'
        self.assertIn('先查行程', self.render_messages(clamp))
        text = self.render_messages(clamp, '[对时] 相机 对齐失败，丢弃 2 帧。', '[对时] 相机 期间丢弃 3 帧')
        self.assertIn('先查对时：日志记录丢弃 5 帧', text)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'sample.log'
            lines = ('[2026-01-01 00:00:01.000] [warning] [对时] 相机 期间丢弃 3 帧\n'
                     '[2026-01-01 00:00:02.000] [warning] [Gimbal] Failed to write serial: test\n')
            path.write_text(lines, encoding='utf-8')
            self.assertIn('先查通信', '\n'.join(render(read_log(path), path)))
            path.write_text(lines + '[2026-01-01 00:00:03.000] [error] first\n'
                            '[2026-01-01 00:00:04.000] [critical] later\n', encoding='utf-8')
            self.assertIn('先查第一条错误：00:00:03 first', '\n'.join(render(read_log(path), path)))

    def test_old_observations(self):
        text = self.render_messages(self.old, self.raw)
        self.assertRegex(text, r'筛后非空 +20/50 帧（40%）')
        for label in ('检测非空', '解算成功', 'PnP 单板距离'):
            self.assertRegex(text, label + r' +-\n')
        self.assertRegex(text, r'00:00:00 +- +- +40% +- ')

    def test_new_observations(self):
        text = self.render_messages(self.new, self.pose, 'PROBE gp=1 vyaw=-2.5 v=1.3',
                                    'FIREPROBE CMD face=1', 'FIREPROBE SHOT face=2 bullets=15',
                                    'FIREPROBE CMD face=3')
        self.assertRegex(text, r'00:00:00 +- +85% +70% +60% +- +2 +3\.1 +2\.5 +1\.3 ')
        self.assertIn('CMD 请求上升沿记录 2 条', text)
        self.assertIn('SHOT 计数字段增加记录 1 条', text)
        self.assertIn('非实际发数', text)

    def test_probe_frame_tags(self):
        probe = 'PROBE gp=1 vyaw=-2.5 v=1.3'
        text = self.render_messages(self.new, self.pose + ' frame=8',
                                    'CMDPROBE cmd_p=0 cmd_y=0 frame=7 cmd_seq=12',
                                    probe + ' frame=8 aim_frame=7 cmd_seq=12 same_frame=0')
        self.assertRegex(text, r'00:00:00 +- +85% +70% +60% +- +0 +3\.1 +2\.5 +1\.3 ')

    def test_no_shot_feedback(self):
        text = self.render_messages('FIREPROBE CMD face=1 pface=2 id=0 bullets=0')
        self.assertIn('SHOT 计数字段增加记录 0 条', text)
        self.assertIn('计数固定为 0，缺少 SHOT 不代表 0 发', text)

    def test_fireprobe_mixed_formats_use_face_not_pface(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'sample.log'
            path.write_text(
                'FIREPROBE CMD face=1 id=0 yaw_err=0 pitch_err=0 vyaw=2 r=0.2\n'
                'FIREPROBE CMD face=3.0 pface=-9.0 id=1 yaw_err=0 pitch_err=0 vyaw=2 r=0.2 bullets=0\n'
                'FIREPROBE SHOT face=5.0 pface=8.0 id=1 yaw_err=0 pitch_err=0 vyaw=2 r=0.2\n')
            with redirect_stdout(StringIO()) as output:
                fireprobe_stats.main(path)
        text = output.getvalue()
        self.assertIn('CMD 请求上升沿记录 2 条', text)
        self.assertIn('队列目标的估计角度', text)
        self.assertIn('拟合系数 tau = -17.5 ms', text)
        self.assertNotIn('开火偏', text)

    def test_mixed_observations(self):
        text = self.render_messages(self.old, self.new, self.raw, self.pose)
        self.assertRegex(text, r'检测非空 +85/100 帧（85%）')
        self.assertRegex(text, r'筛后非空 +90/150 帧（60%）')
        self.assertRegex(text, r'解算成功 +60/100 帧（60%）')
        self.assertRegex(text, r'PnP 单板距离 +平均 3\.1 米')
        self.assertIn('最低 2 秒 40%', text)

    def test_no_pose(self):
        text = self.render_messages(self.new.replace('成功 60', '成功 0'), 'fps:: 50', '[Tracker] Large dt: 0.150s')
        self.assertRegex(text, r'解算成功 +0/100 帧（0%）')
        self.assertRegex(text, r'PnP 单板距离 +-\n')
        self.assertIn('处理间隔过长 1 次', text)
        self.assertNotIn('相机卡顿', text)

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
        self.assertIn('先查通信：主机有 3 次', text)

    def test_inconsistent_counts(self):
        text = self.summary('本周期尝试写 1 帧, mode!=0 占 100% (1 帧), 主机完整写入 1, 非零短写 0, 零字节 0, 异常 1')
        self.assertIn('结果未知 1 帧', text)
        self.assertNotIn('完整写入', text)
