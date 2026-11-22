"""Integration tests always use bundled real recordings and real YOLO inference."""
import importlib
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


class OfflineTests(unittest.TestCase):
    def test_missing_depth_has_a_clear_validation_error(self):
        module = importlib.import_module('YOLO_object_detection')
        runner = module.Segmenter(ROOT/'YOLO_object_detection/models/best.pt')
        bgr = cv2.imread(str(ROOT/'samples/blue/rgb.png'))
        calibration = module.load_calibration(ROOT/'samples/blue/calibration.json')
        with self.assertRaises(Exception) as caught:
            runner.process(bgr,None,calibration)
        self.assertIsInstance(caught.exception,ValueError)
        self.assertIn('depth',str(caught.exception))

    def test_nonpositive_or_nonfinite_calibration_is_rejected(self):
        module = importlib.import_module('YOLO_object_detection')
        runner = module.Segmenter(ROOT/'YOLO_object_detection/models/best.pt')
        bgr = cv2.imread(str(ROOT/'samples/blue/rgb.png'))
        depth = cv2.imread(str(ROOT/'samples/blue/depth.png'),-1)
        for field, value in [('scale',0.),('scale',-1.),('scale',float('nan')),('fx',0.)]:
            with self.subTest(field=field,value=value):
                calibration = module.load_calibration(ROOT/'samples/blue/calibration.json')
                if field == 'scale': calibration[field] = value
                else: calibration['depth'][field] = value
                with self.assertRaisesRegex(ValueError,'calibration'):
                    runner.process(bgr,depth,calibration)

    def test_real_red_sample_suppresses_postmerge_duplicate_masks(self):
        module = importlib.import_module('YOLO_object_detection')
        runner = module.OfflineSegmenter(ROOT / 'YOLO_object_detection/models/best.pt')
        with tempfile.TemporaryDirectory() as tmp:
            report = runner.run(ROOT / 'samples/red_2/rgb.png',
                                ROOT / 'samples/red_2/depth.png',
                                ROOT / 'samples/red_2/calibration.json', Path(tmp) / 'red')
            self.assertEqual(report['duplicate_policy'], 'merged_class_mask_iou_nms')
            self.assertEqual(report['raw_instance_count'], 2)
            self.assertEqual(len(report['instances']), 1)
            self.assertEqual(len(report['suppressed_instances']), 1)
            self.assertGreater(report['suppressed_instances'][0]['mask_iou'], .5)
            self.assertEqual(report['instances'][0]['label'], 'red')
            self.assertEqual(report['instances'][0]['class_id'], 5)
            self.assertTrue(report['instances'][0]['localization']['valid'])

    def test_real_sample_api_exports_masks_and_native_depth_xyz(self):
        module = importlib.import_module('YOLO_object_detection')
        self.assertTrue(callable(getattr(module, 'OfflineSegmenter', None)),
                        'Missing callable OfflineSegmenter API')
        runner = module.OfflineSegmenter(ROOT / 'YOLO_object_detection/models/best.pt')
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'result'
            report = runner.run(ROOT / 'samples/blue/rgb.png',
                                ROOT / 'samples/blue/depth.png',
                                ROOT / 'samples/blue/calibration.json', out)
            self.assertEqual(report, json.loads((out / 'result.json').read_text()))
            self.assertIn('depth_alignment',report)
            self.assertEqual(report['depth_alignment'],'native_depth_to_color_projection')
            self.assertEqual(report['camera_frame'], 'color_optical')
            self.assertEqual(report['units'], 'm')
            self.assertEqual(report['axes'], 'x right; y down; z forward')
            self.assertEqual(report['model_architecture_classes'], 8)
            self.assertEqual(report['output_classes'],
                             ['blue', 'green_1', 'green_cylinder', 'pink', 'purple', 'red', 'yellow'])
            self.assertEqual(report['duplicate_policy'], 'merged_class_mask_iou_nms')
            self.assertEqual(cv2.imread(str(out / 'overlay.png')).shape, (720, 1280, 3))
            self.assertGreater(len(report['instances']), 0)
            depth = cv2.imread(str(ROOT / 'samples/blue/depth.png'), -1)
            calibration = module.load_calibration(ROOT / 'samples/blue/calibration.json')
            for instance in report['instances']:
                mask = cv2.imread(str(out / instance['mask_path']), -1)
                self.assertEqual(mask.shape, (720, 1280))
                self.assertTrue(set(np.unique(mask)) <= {0, 255})
                self.assertGreater(np.count_nonzero(mask), 0)
                grasp = instance['grasp']
                self.assertFalse(grasp['valid'])
                self.assertEqual(grasp['reason'], 'grasp_estimation_not_implemented')
                self.assertEqual(grasp['frame_id'], report['camera_frame'])
                self.assertIsNone(grasp['position_m'])
                self.assertIsNone(grasp['orientation_xyzw'])
                loc = instance['localization']
                self.assertTrue(loc['valid'], loc)
                u, v = loc['representative_native_depth_uv']
                raw = int(depth[v, u])
                self.assertEqual(raw, loc['representative_raw_depth'])
                d = calibration['depth']
                z = raw * calibration['scale']
                native = np.array([(u-d['ppx'])*z/d['fx'], (v-d['ppy'])*z/d['fy'], z])
                expected = calibration['rotation'] @ native + calibration['translation']
                np.testing.assert_allclose(loc['xyz_m'], expected, atol=1e-12)


if __name__ == '__main__':
    unittest.main()
