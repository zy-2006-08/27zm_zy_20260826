import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import score


HIT = '1,20000,8000,1,1,1,3,0,0,1.2'
MISS = '1,20000,8000,0,0,0,,,,'
REJECT = '0,0,0,0,0,0,,,,'


class ScoreTest(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / 'frames.csv'

    def sample(self, case='static', ref=None, default=HIT, changes=None, count=3001, **kwargs):
        changes = changes or {}
        with self.path.open('w') as stream:
            print(score.HEADER, file=stream)
            for i in range(count):
                print(f'{i * 10000},1,{i},{changes.get(i, default)}', file=stream)
        result = score.analyze(self.path, case, ref, **kwargs)
        json.dumps(result, allow_nan=False)
        return result

    def test_static_warmup_and_geometry(self):
        changes = dict.fromkeys(range(200), REJECT)
        changes.update(dict.fromkeys(range(200, 400), '1,40000,15000,2,1,1,3,.03,.04,2'))
        result = self.sample(ref=(3, 0, 0), changes=changes)
        self.assertEqual(result['status'], 'PASS', result)
        m = result['metrics']
        self.assertEqual((m['aligned_fps'], m['reject_pct'], m['hit_pct']), (100, 0, 100))
        self.assertEqual((m['cadence_p95_ms'], m['det_p95_ms'], m['latency_p95_ms']), (10, 15, 40))
        self.assertEqual((m['median_x_m'], m['rms_p95_px']), (3, 2))
        self.assertAlmostEqual(m['jitter_p95_m'], .05)
        self.assertAlmostEqual(m['error_p95_m'], .05)

    def test_static_reference_and_failure_priority(self):
        result = self.sample()
        self.assertEqual(result['status'], 'INCOMPLETE')
        self.assertIsNone(result['metrics']['error_p95_m'])
        self.assertEqual(self.sample(ref=(3, .2, 0))['status'], 'FAIL')
        self.assertEqual(self.sample(default=MISS)['status'], 'FAIL')
        self.assertEqual(self.sample(default=HIT.replace('1.2', '4'))['status'], 'FAIL')

    def test_empty_requires_detection(self):
        self.assertEqual(self.sample('empty', default=MISS)['status'], 'PASS')
        self.assertEqual(self.sample('empty', default=MISS.replace('8000', '0'))['status'], 'PASS')
        for row in (REJECT, '1,0,0,0,0,0,,,,', '1,20000,8000,1,0,0,,,,', HIT):
            self.assertEqual(self.sample('empty', default=row)['status'], 'FAIL')

    def test_prefilter_hits_are_not_observations(self):
        filtered = '1,20000,8000,1,1,1,,,,'
        self.assertEqual(self.sample('slide', default=filtered)['status'], 'PASS')
        for missing, status in [(560, 'PASS'), (561, 'FAIL')]:
            result = self.sample(ref=(3, 0, 0), changes=dict.fromkeys(range(200, 200 + missing), filtered))
            self.assertEqual(result['status'], status, result)
            self.assertEqual(result['metrics']['hit_pct'], 100)
            self.assertAlmostEqual(result['metrics']['observation_pct'], 100 * (2801 - missing) / 2801)

    def test_motion_and_outage(self):
        changes = dict.fromkeys(range(2960, 3001), MISS)
        result = self.sample('fast', changes=changes)
        self.assertEqual(result['status'], 'PASS')
        self.assertNotIn('error_p95_m', result['metrics'])
        self.assertEqual(result['metrics']['max_lock_outage_ms'], 400)
        self.assertEqual(self.sample('slide', changes=changes)['status'], 'FAIL')
        self.assertEqual(self.sample('slow', default=HIT.replace('20000', '40001'))['status'], 'FAIL')

    def test_gap_and_coverage(self):
        result = self.sample('combo', changes=dict.fromkeys(range(500, 509), REJECT))
        self.assertEqual(result['status'], 'FAIL')
        self.assertEqual(result['metrics']['max_gap_ms'], 100)
        self.assertEqual(self.sample('combo', count=2701)['status'], 'FAIL')
        self.assertEqual(self.sample('combo', min_fps=101)['status'], 'FAIL')

    def test_session_reset_and_skipped_ids(self):
        self.sample('slide')
        lines = self.path.read_text().splitlines()
        for session, frame in [(1, 2999), (2, 0), (0, 3000)]:
            lines[-1] = f'30000000,{session},{frame},{HIT}'
            self.path.write_text('\n'.join(lines))
            result = score.analyze(self.path, 'slide')
            self.assertEqual(result['status'], 'FAIL')
            if session == 2:
                self.assertEqual(result['metrics']['skipped_ids'], 0)
        lines[-1] = f'30000000,1,4000,{HIT}'
        self.path.write_text('\n'.join(lines))
        result = score.analyze(self.path, 'slide')
        self.assertEqual(result['status'], 'PASS', result)
        self.assertEqual(result['metrics']['skipped_ids'], 1000)
        lines[1] = f'0,0,500,{HIT}'
        self.path.write_text('\n'.join(lines))
        result = score.analyze(self.path, 'slide')
        self.assertEqual(result['status'], 'FAIL')
        self.assertIn('相机重连', result['failures'][0])
        self.assertEqual(result['metrics']['skipped_ids'], 1000)

    def test_locked_requires_expected_match(self):
        result = self.sample('slide', changes={500: '1,20000,8000,1,0,1,,,,'})
        self.assertEqual(result['status'], 'FAIL')
        self.assertIn('match=0', result['failures'][0])

    def test_malformed(self):
        for bad in ('', '1,2', HIT.replace('1.2', 'nan'), HIT.replace('1.2', ''),
                    HIT.replace('1.2', 'inf'), HIT.replace('1,1,1', '0,1,1'), '0' + HIT[1:]):
            with self.subTest(row=bad):
                self.assertEqual(self.sample('fast', changes={0: bad})['status'], 'FAIL')
        self.path.write_text('wrong,header\n')
        self.assertEqual(score.analyze(self.path, 'empty')['status'], 'FAIL')


if __name__ == '__main__':
    unittest.main()
