import unittest
from unittest.mock import Mock, patch

import fps


class CameraTest(unittest.TestCase):
    def test_rate(self):
        rows = [(i * 10_000_000, (i - 100) % 2**32, 1 + i * 1000) for i in range(1001)]
        self.assertTrue(fps.summarize(rows, 100)['stable'])
        self.assertFalse(fps.summarize(rows, 120)['stable'])
        del rows[500]
        self.assertFalse(fps.summarize(rows, 100)['stable'])
        rows[500] = (*rows[500][:2], rows[499][2])
        with self.assertRaises(RuntimeError):
            fps.summarize(rows, 100)

    def test_restore_on_failure(self):
        original = dict(AcquisitionFrameRateEnable=True, AcquisitionFrameRate=30, ResultingFrameRate=30,
                        AcquisitionMode=2, TriggerMode=0, ExposureAuto=0, GainAuto=0,
                        PixelFormat=1, Width=1440, Height=1080)
        sdk, cam = Mock(PixelType_Gvsp_BayerRG8=1), Mock()
        cam.MV_CC_SetFloatValue.return_value = 0
        at60 = dict(original, AcquisitionFrameRate=60)
        with patch.object(fps, 'settings', side_effect=[original, original, at60, original]), \
             patch.object(fps, 'capture', side_effect=[{'stable': True}, TimeoutError()]), \
             patch('builtins.print'), self.assertRaises(TimeoutError):
            fps.sweep(cam, sdk, original)
        self.assertEqual([c.args for c in cam.MV_CC_SetFloatValue.call_args_list],
                         [('AcquisitionFrameRate', 60), ('AcquisitionFrameRate', 30)])
