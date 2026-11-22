"""Scaffolding must never advertise an uncomputed grasp as executable."""
import importlib
import importlib.util
import json
import unittest

import numpy as np


class GraspTests(unittest.TestCase):
    def test_empty_and_malformed_input(self):
        from YOLO_object_detection.grasp import GraspEstimator
        estimator = GraspEstimator()
        result = estimator.estimate(np.empty((0, 3)), frame_id='custom_camera')
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'no_supported_surface_points')
        self.assertEqual(result['frame_id'], 'custom_camera')
        for points in ([1, 2, 3], [[1, 2]], [[0, 0, float('nan')]]):
            with self.subTest(points=points), self.assertRaises(ValueError):
                estimator.estimate(points)
        for frame in ('', ' ', None):
            with self.subTest(frame=frame), self.assertRaises(ValueError):
                estimator.estimate(np.zeros((1, 3)), frame_id=frame)

    def test_framework_returns_explicit_invalid_result_without_fake_pose(self):
        self.assertIsNotNone(importlib.util.find_spec('YOLO_object_detection.grasp'))
        module = importlib.import_module('YOLO_object_detection.grasp')
        estimator = module.GraspEstimator()
        result = estimator.estimate(np.array([[.1, .2, .5]]))
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'], 'grasp_estimation_not_implemented')
        self.assertEqual(result['frame_id'], 'color_optical')
        self.assertEqual(result['grasp_frame_id'], 'grasp')
        self.assertEqual(result['method'], 'parallel_jaw_tabletop_vertical')
        self.assertEqual(result['units'], 'm')
        for name in ('position_m', 'orientation_xyzw', 'pregrasp_position_m', 'opening_width_m'):
            self.assertIsNone(result[name])
        json.dumps(result, allow_nan=False)
