"""Node pipeline offline: estimator + 5 s stabilizer + JSON/PoseArray content."""
import json
from pathlib import Path
import unittest

import cv2
import numpy as np

from HSV_blob_grab.pipeline import BlobGrabPipeline
from RGBD_calibration.recording import calibration_from_strings
from test_hsv_blob_depth import scene

ROOT = Path(__file__).resolve().parents[1]
HSV = ROOT / 'HSV_blob_grab/config/hsv.yaml'


class PipelineTests(unittest.TestCase):
    def test_real_blue_rgbd_locks_after_the_window_and_reports_depth(self):
        bgr = cv2.imread(str(ROOT/'samples/blue/rgb.png'))
        depth = cv2.imread(str(ROOT/'samples/blue/depth.png'), -1)
        cal = calibration_from_strings(json.loads((ROOT/'samples/blue/calibration.json').read_text())['recorded_strings'])
        pipeline = BlobGrabPipeline(HSV, colors=['blue', 'red'], window_s=5., min_samples=15)
        statuses = []
        for k in range(30):
            out = pipeline.step(bgr, depth, cal, k/5., 'camera_color_optical_frame')
            detections = json.loads(out['detections_json'])
            statuses.append(detections['objects'][0]['status'])
        self.assertEqual(statuses[0], 'COLLECTING')
        self.assertEqual(statuses[-1], 'LOCKED')
        self.assertEqual(detections['frame_id'], 'camera_color_optical_frame')
        self.assertEqual(detections['target_classes'], ['red', 'blue'])
        blue = detections['objects'][0]
        self.assertEqual(blue['label'], 'blue')
        self.assertTrue(blue['stable']['valid'])
        self.assertAlmostEqual(blue['stable']['depth_m'], blue['stable']['position_m'][2], places=4)
        self.assertTrue(0.2 < blue['stable']['depth_m'] < 0.35)
        self.assertEqual(detections['stable_order'], [blue['track_id']])
        (tid, label, position, quaternion), = out['stable']
        self.assertEqual((tid, label), (blue['track_id'], 'blue'))
        self.assertAlmostEqual(float(np.linalg.norm(quaternion)), 1., places=6)
        self.assertEqual(out['overlay'].shape, bgr.shape)

    def test_unselected_colours_produce_no_objects(self):
        bgr, depth, cal = scene()   # a red bar
        pipeline = BlobGrabPipeline(HSV, colors=['green_cylinder'])
        out = pipeline.step(bgr, depth, cal, 0., 'cam')
        self.assertEqual(json.loads(out['detections_json'])['objects'], [])
        self.assertEqual(out['stable'], [])

    def test_bad_settings_fail_at_start_up(self):
        with self.assertRaises(ValueError):
            BlobGrabPipeline(HSV, colors=['black'])
        with self.assertRaises(ValueError):
            BlobGrabPipeline(HSV, typo_setting=1)
        with self.assertRaises(ValueError):
            BlobGrabPipeline(HSV, window_s=0)


if __name__ == '__main__':
    unittest.main()
