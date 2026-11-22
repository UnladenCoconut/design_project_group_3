"""ROS message conversion helpers, using plain test doubles (no ROS needed)."""
from types import SimpleNamespace as NS
import unittest

import numpy as np

from HSV_blob_grab.ros_io import (bgr_image_fields, calibration_from_camera_info, color_to_bgr,
                                  depth_to_uint16, stamp_seconds)


def image(array, encoding, pad=0, bigendian=False):
    array = np.ascontiguousarray(array)
    row = array.reshape(array.shape[0], -1).view(np.uint8)
    if bigendian:
        row = array.byteswap().reshape(array.shape[0], -1).view(np.uint8)
    row = np.hstack([row, np.zeros((row.shape[0], pad), np.uint8)])
    return NS(height=array.shape[0], width=array.shape[1], encoding=encoding, step=row.shape[1],
              is_bigendian=int(bigendian), data=row.tobytes())


class RosIOTests(unittest.TestCase):
    def test_colour_encodings_and_row_padding(self):
        bgr = np.arange(2*3*3, dtype=np.uint8).reshape(2, 3, 3)
        np.testing.assert_array_equal(color_to_bgr(image(bgr, 'bgr8', pad=5)), bgr)
        np.testing.assert_array_equal(color_to_bgr(image(bgr[:, :, ::-1].copy(), 'rgb8')), bgr)
        rgba = np.dstack([bgr[:, :, ::-1], np.full((2, 3), 255, np.uint8)])
        np.testing.assert_array_equal(color_to_bgr(image(rgba, 'rgba8')), bgr)
        with self.assertRaises(ValueError):
            color_to_bgr(image(bgr, 'yuv422'))
        short = image(bgr, 'bgr8'); short.data = short.data[:-1]
        with self.assertRaises(ValueError):
            color_to_bgr(short)

    def test_depth_mm_metres_and_endianness(self):
        mm = np.array([[0, 500], [1234, 65535]], np.uint16)
        np.testing.assert_array_equal(depth_to_uint16(image(mm, '16UC1', pad=2)), mm)
        np.testing.assert_array_equal(depth_to_uint16(image(mm, '16UC1', bigendian=True)), mm)
        metres = np.array([[0., .5], [np.nan, 1.2345]], np.float32)
        np.testing.assert_array_equal(depth_to_uint16(image(metres, '32FC1')), [[0, 500], [0, 1234]])
        with self.assertRaises(ValueError):
            depth_to_uint16(image(mm, '8UC1'))

    def test_camera_info_to_aligned_calibration(self):
        info = NS(width=640, height=480, k=[604.2, 0, 323.1, 0, 603.2, 252.5, 0, 0, 1],
                  d=[0., 0., 0., 0., 0.], distortion_model='plumb_bob')
        cal = calibration_from_camera_info(info)
        self.assertEqual(cal['color'], cal['depth'])
        self.assertEqual((cal['color']['fx'], cal['color']['ppy']), (604.2, 252.5))
        np.testing.assert_array_equal(cal['rotation'], np.eye(3))
        self.assertEqual(cal['scale'], 0.001)
        from HSV_blob_grab.depth import validate_calibration
        validate_calibration(cal, (480, 640))
        for bad in (NS(**{**vars(info), 'd': [0.1, 0, 0, 0, 0]}), NS(**{**vars(info), 'k': [0]*9})):
            with self.assertRaises(ValueError):
                calibration_from_camera_info(bad)
        with self.assertRaises(ValueError):
            calibration_from_camera_info(info, depth_scale=0)

    def test_stamp_and_output_image_fields(self):
        self.assertAlmostEqual(stamp_seconds(NS(sec=10, nanosec=500_000_000)), 10.5)
        fields = bgr_image_fields(np.zeros((4, 5, 3), np.uint8))
        self.assertEqual((fields['height'], fields['width'], fields['step'], fields['encoding']), (4, 5, 15, 'bgr8'))
        self.assertEqual(len(fields['data']), 60)


if __name__ == '__main__':
    unittest.main()
