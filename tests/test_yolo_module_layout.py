"""Public YOLO entry points and package independence."""
import importlib
import importlib.util
import unittest


class ModuleLayoutTests(unittest.TestCase):
    def test_segment_is_the_canonical_module(self):
        self.assertIsNotNone(importlib.util.find_spec('YOLO_object_detection.segment'))
        segment = importlib.import_module('YOLO_object_detection.segment')
        package = importlib.import_module('YOLO_object_detection')
        cli = importlib.import_module('YOLO_object_detection.cli')
        self.assertIs(package.Segmenter, segment.Segmenter)
        self.assertIs(package.OfflineSegmenter, segment.Segmenter)
        self.assertIs(cli.Segmenter, segment.Segmenter)
        self.assertEqual(segment.Segmenter.__module__, 'YOLO_object_detection.segment')


class IndependenceTests(unittest.TestCase):
    def test_yolo_import_does_not_pull_in_hsv_or_torch(self):
        import subprocess, sys
        from pathlib import Path
        code = ('import sys, YOLO_object_detection; '
                'assert "HSV_blob_grab" not in sys.modules; '
                'assert "torch" not in sys.modules and "ultralytics" not in sys.modules')
        done = subprocess.run([sys.executable, '-c', code], cwd=Path(__file__).resolve().parents[1],
                              capture_output=True, text=True)
        self.assertEqual(done.returncode, 0, done.stderr)

    def test_hsv_import_does_not_pull_in_yolo_or_torch(self):
        import subprocess, sys
        from pathlib import Path
        code = ('import sys, HSV_blob_grab; '
                'assert "YOLO_object_detection" not in sys.modules; '
                'assert "torch" not in sys.modules and "ultralytics" not in sys.modules')
        done = subprocess.run([sys.executable, '-c', code], cwd=Path(__file__).resolve().parents[1],
                              capture_output=True, text=True)
        self.assertEqual(done.returncode, 0, done.stderr)


if __name__ == '__main__':
    unittest.main()
