"""HSVSegmenter (2D colour blobs) tests; moved from test_hsv.py.

The RGB-D process()/run()/overlay tests were removed together with the full-frame
HSV + localization mode; geometry with depth is covered by test_hsv_blob_depth.py.
"""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np
import yaml

V1_CONFIG = Path(__file__).resolve().parent / 'fixtures' / 'hsv_v1_before_20261028.yaml'
LABELS = ['blue', 'green_1', 'green_cylinder', 'pink', 'purple', 'red', 'yellow']


def config():
    return dict(version=1, opencv_hsv=True, min_area_px=20, morphology_kernel=1,
                classes=[dict(id=i, label=name, ranges=[dict(lower=[i*20, 120, 80],
                                                            upper=[i*20+10, 255, 255])])
                         for i, name in enumerate(LABELS)])


class HSVTests(unittest.TestCase):
    def test_component_size_filter_scales_with_frame_and_same_colour_largest(self):
        from HSV_blob_grab.hsv import HSVSegmenter, DEFAULT_HSV_CONFIG
        runner = HSVSegmenter(DEFAULT_HSV_CONFIG)
        hsv = np.zeros((400,600,3), np.uint8)
        hsv[80:110,80:110] = [101,255,114]  # 900 px, keep.
        hsv[150:170,150:170] = [101,255,114]  # 400 px, below 0.2% frame.
        items = runner._segment(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR))
        self.assertEqual([i['area_px'] for i in items],[900])
        # A tiny same-colour cluster relative to a large object is also noise.
        hsv = np.zeros((200,200,3), np.uint8)
        hsv[10:110,10:110] = [101,255,114]
        hsv[150:160,150:165] = [101,255,114]
        items = runner._segment(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR))
        self.assertEqual([i['area_px'] for i in items],[10000])
        unfiltered = HSVSegmenter(DEFAULT_HSV_CONFIG, min_area_fraction=0, min_component_ratio=0)
        self.assertEqual(len(unfiltered._segment(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR))),2)

    def test_green_family_is_one_component_not_two_colour_fragments(self):
        from HSV_blob_grab.hsv import HSVSegmenter, DEFAULT_HSV_CONFIG
        hsv = np.zeros((120, 160, 3), np.uint8)
        # Synthetic reproduction: one object has two green shades that used to
        # become separate green_1/green_cylinder instances and differently coloured overlays.
        hsv[20:80,20:40] = [60,180,160]
        hsv[20:80,40:60] = [90,180,100]
        hsv[20:80,100:120] = [60,180,160]
        hsv[20:80,120:140] = [90,180,100]
        # Frozen v1 config tests historical green-family read compatibility.
        runner = HSVSegmenter(V1_CONFIG)
        items = runner._segment(cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR))
        green = [i for i in items if i['class_id'] in (1,2)]
        self.assertEqual(len(green),2, 'Each physical green region must have one centroid')
        self.assertEqual([i['area_px'] for i in green],[2400,2400])
        self.assertEqual([i['pixel_center_uv'] for i in green],[[39.5,49.5],[119.5,49.5]])
        self.assertTrue(all(i['class_ambiguous'] for i in green))
        self.assertEqual(green[0]['class_candidates'],['green_1','green_cylinder'])

    def test_invalid_filter_ratios_are_rejected(self):
        from HSV_blob_grab.hsv import HSVSegmenter, DEFAULT_HSV_CONFIG
        for name in ('min_area_fraction','min_component_ratio'):
            for value in (-1,1.1,float('nan'),True,'0.1'):
                with self.subTest(name=name,value=value),self.assertRaises(ValueError):
                    HSVSegmenter(DEFAULT_HSV_CONFIG,**{name:value})

    def test_fitted_config_on_genuine_rgb_samples(self):
        from HSV_blob_grab.hsv import HSVSegmenter, DEFAULT_HSV_CONFIG
        root = Path(__file__).resolve().parents[1]
        runner = HSVSegmenter(DEFAULT_HSV_CONFIG)
        self.assertEqual(len(runner.config_sha256), 64)
        for sample, expected in (('blue', 'blue'), ('red_2', 'red')):
            with self.subTest(sample=sample):
                items = runner._segment(cv2.imread(str(root/'samples'/sample/'rgb.png')))
                self.assertIn(expected, [i['label'] for i in items])
                for item in items:
                    self.assertIsNone(item['confidence'])
                    self.assertEqual(set(np.unique(item['mask'])), {0, 1})

    def test_hue_wrap_overlap_small_noise_and_empty_frames(self):
        from HSV_blob_grab.hsv import HSVSegmenter
        settings = config()
        # Red wraps the OpenCV hue boundary. Remove competing synthetic blue hue.
        settings['classes'][0]['ranges'] = [dict(lower=[100,120,80], upper=[110,255,255])]
        settings['classes'][5]['ranges'] = [dict(lower=[0,120,80], upper=[5,255,255]),
                                            dict(lower=[175,120,80], upper=[179,255,255])]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'hsv.yaml'
            path.write_text(yaml.safe_dump(settings))
            runner = HSVSegmenter(path)
            hsv = np.zeros((60,100,3), np.uint8)
            hsv[5:20,5:20] = [2,220,180]
            hsv[30:45,30:45] = [178,220,180]
            hsv[50:52,50:52] = [2,220,180]
            items = runner._segment(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))
            self.assertEqual([i['label'] for i in items], ['red', 'red'])
            self.assertEqual(runner._segment(np.zeros_like(hsv)), [])
            settings['classes'][1]['ranges'] = settings['classes'][0]['ranges']
            path.write_text(yaml.safe_dump(settings))
            runner = HSVSegmenter(path)
            hsv[:] = [105,220,180]
            items = runner._segment(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))
            self.assertEqual([i['label'] for i in items], ['blue'])

    def test_invalid_configuration_fails_without_silent_fallback(self):
        from HSV_blob_grab.hsv import HSVSegmenter
        import copy
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'hsv.yaml'
            for key, value in [('version',2), ('min_area_px',0), ('morphology_kernel',2),
                               ('classes',[]), ('opencv_hsv',False)]:
                settings = config()
                settings[key] = value
                path.write_text(yaml.safe_dump(settings))
                with self.subTest(key=key), self.assertRaises(ValueError):
                    HSVSegmenter(path)
            for lower, upper in (([170,0,0],[5,255,255]), ([0,0,0],[180,255,255]),
                                 ([0.,0,0],[10,255,255])):
                settings = copy.deepcopy(config())
                settings['classes'][0]['ranges'] = [dict(lower=lower,upper=upper)]
                path.write_text(yaml.safe_dump(settings))
                with self.subTest(lower=lower,upper=upper), self.assertRaises(ValueError):
                    HSVSegmenter(path)

    def test_hsv_import_does_not_import_torch_or_ultralytics(self):
        import subprocess
        import sys
        result = subprocess.run([sys.executable, '-c',
            'import sys; from HSV_blob_grab.hsv import HSVSegmenter; '
            'assert "torch" not in sys.modules; assert "ultralytics" not in sys.modules'],
            capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_components_have_centroids_bboxes_and_null_confidence(self):
        self.assertIsNotNone(importlib.util.find_spec('HSV_blob_grab.hsv'))
        from HSV_blob_grab.hsv import HSVSegmenter
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'hsv.yaml'
            path.write_text(yaml.safe_dump(config()))
            runner = HSVSegmenter(path)
            hsv = np.zeros((80, 100, 3), dtype=np.uint8)
            hsv[10:30, 10:30] = [5, 220, 180]
            hsv[40:60, 60:80] = [5, 220, 180]
            items = runner._segment(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR))
            self.assertEqual(len(items), 2)
            self.assertEqual([i['pixel_center_uv'] for i in items], [[19.5, 19.5], [69.5, 49.5]])
            self.assertEqual([i['bbox_xyxy'] for i in items], [[10, 10, 30, 30], [60, 40, 80, 60]])
            for item in items:
                self.assertEqual(item['label'], 'blue')
                self.assertIsNone(item['confidence'])
                self.assertEqual(item['mask'].shape, (80, 100))
