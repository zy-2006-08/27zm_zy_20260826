import unittest

from check import check


def log():
    lines = []
    for i in range(100):
        now = 10000000 + i * 100000
        lines.append(f'RM t_ms={i*100} now_us={now} cam_session=1 cam_frame={i} '
                     f'cam_ticks={i*12500000} cam_rx_us={now-500} cam_map_us={now-4500} '
                     f'imu_v2=1 imu_seq={(60000+i*100)%65536} imu_ticks={(4290000000+i*100000)%2**32} '
                     f'imu_rx_us={now-100} imu_map_us={now-900} rtt_us=1800')
    return '\n'.join(lines + ['RM_DONE'])


class CheckLog(unittest.TestCase):
    def test_good_wrap(self):
        for mode in ('camera', 'listen', 'sync', 'both'):
            self.assertIn(mode, check(log(), mode, 10))

    def test_failure(self):
        good = log()
        for bad in (good[:-3], good.replace('cam_session=1', 'cam_session=2', 2),
                    good.replace('imu_v2=1', 'imu_v2=0'), good.replace('cam_frame=70 ', 'cam_frame=69 '),
                    good.replace('imu_rx_us=16999900', 'imu_rx_us=16000000'),
                    good.replace('imu_map_us=16999100', 'imu_map_us=-1'),
                    good.replace('rtt_us=1800', 'rtt_us=-1'), 'RM_DONE'):
            self.assertNotEqual(good, bad)
            with self.assertRaises(ValueError):
                check(bad, 'both', 10)


if __name__ == '__main__':
    unittest.main()
