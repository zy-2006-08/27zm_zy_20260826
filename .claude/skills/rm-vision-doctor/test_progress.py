from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from progress import record, summary
sys.path.pop(0)

V = {'branch': 'b', 'commit': 'abc', 'digest': 'abc123'}


class ProgressTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.report = self.root / 'report.txt'
        self.report.write_text('离线自测全部通过\n', encoding='utf-8')
        self.folder = self.root / 'state'

    def test_new_folder_untested(self):
        text = summary(self.folder, V)
        self.assertIsInstance(text, str)
        self.assertIn('未测', text)

    def test_pass_persists_in_folder_across_calls(self):
        note = '离线流程自测通过，未连接设备'
        record(self.folder, V, 'offline', 'pass', self.report, note)
        self.assertTrue(any(p.is_file() for p in self.folder.rglob('*')))
        text = summary(self.folder, V)
        self.assertIn('通过', text)
        self.assertIn(note, text)

    def test_digest_change_needs_retest(self):
        record(self.folder, V, 'offline', 'pass', self.report, '当前摘要下通过')
        self.assertIn('通过', summary(self.folder, V))
        text = summary(self.folder, {**V, 'digest': 'def456'})
        self.assertIn('需复测', text)

    def test_modified_evidence_needs_retest(self):
        record(self.folder, V, 'offline', 'pass', self.report, '原证据通过')
        self.assertIn('通过', summary(self.folder, V))
        self.report.write_text('报告内容被改写\n', encoding='utf-8')
        self.assertIn('需复测', summary(self.folder, V))

    def test_missing_evidence_needs_retest(self):
        record(self.folder, V, 'offline', 'pass', self.report, '证据齐全通过')
        self.assertIn('通过', summary(self.folder, V))
        self.report.unlink()
        self.assertIn('需复测', summary(self.folder, V))

    def test_rig_isolation(self):
        note_a = '右设备实拍已校准'
        report_b = self.root / 'report_b.txt'
        report_b.write_text('左设备实拍报告\n', encoding='utf-8')
        note_b = '左设备实拍已校准'
        record(self.folder, V, 'camera', 'pass', self.report, note_a, rig='rigA')
        record(self.folder, V, 'camera', 'pass', report_b, note_b, rig='rigB')

        text_a = summary(self.folder, V, rig='rigA')
        self.assertIn('通过', text_a)
        self.assertIn(note_a, text_a)
        self.assertNotIn(note_b, text_a)

        text_b = summary(self.folder, V, rig='rigB')
        self.assertIn('通过', text_b)
        self.assertIn(note_b, text_b)
        self.assertNotIn(note_a, text_b)

    def test_other_rig_sees_untested(self):
        note = '右设备实拍通过'
        record(self.folder, V, 'camera', 'pass', self.report, note, rig='rigA')
        other = summary(self.folder, V, rig='rigB')
        self.assertNotIn(note, other)
        self.assertIn('未测', other)

    def test_fail_shown(self):
        note = '右设备曝光异常未通过'
        record(self.folder, V, 'camera', 'fail', self.report, note, rig='rigA')
        text = summary(self.folder, V, rig='rigA')
        self.assertIn('失败', text)
        self.assertIn(note, text)

    def test_uncertain_shown(self):
        note = '光照不足无法判定'
        record(self.folder, V, 'camera', 'uncertain', self.report, note, rig='rigA')
        text = summary(self.folder, V, rig='rigA')
        self.assertIn('证据不足', text)
        self.assertIn(note, text)

    def test_rejects_missing_evidence_or_rig(self):
        bad = self.root / 'bad'
        bad.mkdir()
        cases = [
            ('offline', self.root / 'missing.txt', ''),
            ('camera', self.root / 'missing.txt', 'rigA'),
            ('camera', self.report, ''),
        ]
        for item, evidence, rig in cases:
            for status in ('pass', 'fail', 'uncertain'):
                with self.subTest(item=item, evidence=evidence.name, rig=rig, status=status):
                    with self.assertRaises(ValueError):
                        record(bad, V, item, status, evidence, '无效的人工记录', rig=rig)
        self.assertIn('未测', summary(bad, V))


if __name__ == '__main__':
    unittest.main()
