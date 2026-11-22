"""Synthetic rigid-transform tests, not hand-eye calibration evidence."""
import importlib
import importlib.util
import unittest

import numpy as np


class TransformTests(unittest.TestCase):
    def test_inverse_round_trip(self):
        from RGBD_calibration.transforms import RigidTransform
        matrix = np.array([[0., -1., 0., 1.], [1., 0., 0., 2.],
                           [0., 0., 1., 3.], [0., 0., 0., 1.]])
        forward = RigidTransform('base', 'camera', matrix)
        self.assertTrue(callable(getattr(forward, 'inverse', None)), 'Missing inverse')
        backward = forward.inverse()
        self.assertEqual((backward.target_frame, backward.source_frame), ('camera', 'base'))
        np.testing.assert_allclose(forward.compose(backward).matrix, np.eye(4), atol=1e-12)
        np.testing.assert_allclose(backward.compose(forward).matrix, np.eye(4), atol=1e-12)

    def test_rejects_invalid_matrices_and_frame_mismatches(self):
        from RGBD_calibration.transforms import RigidTransform
        reflection = np.eye(4)
        reflection[0, 0] = -1
        scaled = np.eye(4)
        scaled[0, 0] = 2
        nonfinite = np.eye(4)
        nonfinite[0, 3] = float('nan')
        bad_bottom = np.eye(4)
        bad_bottom[3, 0] = 1e-3
        for matrix in (np.eye(3), reflection, scaled, nonfinite, bad_bottom):
            with self.subTest(matrix=matrix), self.assertRaises(ValueError):
                RigidTransform('base', 'camera', matrix)
        for frame in ('', ' ', None):
            with self.subTest(frame=frame), self.assertRaises(ValueError):
                RigidTransform(frame, 'camera', np.eye(4))
        transform = RigidTransform('base', 'camera', np.eye(4))
        with self.assertRaisesRegex(ValueError, 'frame mismatch'):
            transform.compose(RigidTransform('wrong_camera', 'grasp', np.eye(4)))
        with self.assertRaises(TypeError):
            transform.compose(np.eye(4))

    def test_input_matrix_is_copied_and_read_only(self):
        from RGBD_calibration.transforms import RigidTransform
        matrix = np.eye(4)
        transform = RigidTransform('base', 'camera', matrix)
        matrix[0, 3] = 100
        self.assertEqual(transform.matrix[0, 3], 0)
        with self.assertRaises(ValueError):
            transform.matrix[0, 3] = 100

    def test_compose_base_camera_and_camera_grasp(self):
        self.assertIsNotNone(importlib.util.find_spec('RGBD_calibration.transforms'))
        transform = importlib.import_module('RGBD_calibration.transforms').RigidTransform
        base_camera = np.array([[0., -1., 0., 1.], [1., 0., 0., 2.],
                                [0., 0., 1., 3.], [0., 0., 0., 1.]])
        camera_grasp = np.eye(4)
        camera_grasp[:3, 3] = [.1, .2, .5]
        result = transform('base', 'color_optical', base_camera).compose(
            transform('color_optical', 'grasp', camera_grasp))
        self.assertEqual((result.target_frame, result.source_frame), ('base', 'grasp'))
        np.testing.assert_allclose(result.matrix[:3, 3], [.8, 2.1, 3.5])
        np.testing.assert_allclose(result.matrix[:3, :3], base_camera[:3, :3])
