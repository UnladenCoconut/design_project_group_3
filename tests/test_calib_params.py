"""RGBD_calibration parameters, archived intrinsics and the hand-eye deployment guard."""
from pathlib import Path
import json
import tempfile
import unittest

import numpy as np

import RGBD_calibration as calib
from RGBD_calibration._zstd import decode


class CalibrationParamsTests(unittest.TestCase):
    def test_params_resolve_existing_files_and_board(self):
        params = calib.load_params()
        self.assertEqual(calib.FINAL_CAMERA_SERIAL, '134322071576')
        self.assertEqual(params['checkerboard_pattern'], (9, 6))
        self.assertAlmostEqual(params['checkerboard_square_m'], 0.025)
        for key in ('intrinsics_file', 'handeye_file'):
            self.assertTrue(params[key].is_absolute() and params[key].is_file(), key)

    def test_archived_d435_intrinsics_load_with_the_shared_loader(self):
        cal = calib.load_calibration(calib.FINAL_CAMERA_CALIBRATION)
        self.assertEqual((cal['color']['width'], cal['color']['height']), (640, 480))
        self.assertEqual((cal['depth']['width'], cal['depth']['height']), (848, 480))
        self.assertAlmostEqual(cal['color']['fx'], 604.205078)
        self.assertAlmostEqual(cal['scale'], 0.001)
        archived = json.loads(calib.FINAL_CAMERA_CALIBRATION.read_text())
        np.testing.assert_allclose(cal['rotation'], archived['rotation'], atol=1e-6)

    def test_undeployed_handeye_is_refused_unless_explicitly_allowed(self):
        self.assertFalse(calib.load_params()['handeye_deployed'])
        with self.assertRaisesRegex(RuntimeError, 'not deployed'):
            calib.load_deployed_handeye()
        with self.assertRaisesRegex(RuntimeError, 'not deployed'):
            calib.load_handeye()
        transform, info = calib.load_handeye(allow_undeployed=True)
        self.assertEqual((transform.target_frame, transform.source_frame), ('joint6_flange', 'color_optical'))
        self.assertFalse(info['deployed'])
        self.assertEqual(info['holdout'], [9, 10, 11])

    def test_uncompressed_messages_pass_through_zstd_decoder(self):
        self.assertEqual(decode(b'\x00\x01cdr'), b'\x00\x01cdr')


if __name__ == '__main__':
    unittest.main()
