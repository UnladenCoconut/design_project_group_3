"""CLI regression tests; inference uses the real bundled checkpoint and images.

The former --hsv tests were removed with the HSV mode (HSV now lives in HSV_blob_grab).
"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import io
from contextlib import redirect_stdout
from unittest.mock import patch

import cv2
from RGBD_calibration import RGBDFrame, load_calibration

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT/'YOLO_object_detection/models/best.pt'


class CLITests(unittest.TestCase):
    def test_default_live_loop_exports_frame_using_real_recorded_inference(self):
        # Camera I/O double only: this test does NOT establish live camera support.
        import YOLO_object_detection.cli as cli
        events = []
        fixture = RGBDFrame(cv2.imread(str(ROOT/'samples/blue/rgb.png')),
                            cv2.imread(str(ROOT/'samples/blue/depth.png'),-1),
                            load_calibration(ROOT/'samples/blue/calibration.json'),
                            {'source':'recorded_native_fixture_not_live'})
        class Camera:
            def __init__(self, **kwargs): events.append(('config',kwargs))
            def __enter__(self): events.append('open'); return self
            def read(self): events.append('read'); return fixture
            def __exit__(self,*args): events.append('stop')
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)/'stream'
            with patch.object(cli, 'RealSenseCamera', Camera, create=True), redirect_stdout(io.StringIO()) as stdout:
                try:
                    code = cli.main(['--model',str(MODEL),'--frames','1','--output',str(output)])
                except SystemExit as error:
                    self.fail(f'Live command is not implemented: exit {error.code}')
            self.assertEqual(code,0)
            report = json.loads(stdout.getvalue())
            self.assertEqual(report['frame_index'],0)
            self.assertEqual(report['capture']['source'],'recorded_native_fixture_not_live')
            self.assertGreater(report['pipeline_ms'],0)
            self.assertTrue((output/'000000/result.json').is_file())
            self.assertTrue((output/'000000/masks/000.png').is_file())
            self.assertEqual(events[-1],'stop')

    def test_hsv_flag_is_rejected(self):
        command = [sys.executable, '-m', 'YOLO_object_detection', 'replay', '--hsv']
        result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)

    def test_replay_cli_exports_real_inference(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'blue'
            command = [sys.executable, '-m', 'YOLO_object_detection', 'replay',
                       '--model', str(MODEL), '--rgb',str(ROOT/'samples/blue/rgb.png'),
                       '--depth',str(ROOT/'samples/blue/depth.png'),
                       '--calibration',str(ROOT/'samples/blue/calibration.json'), '--output',str(out)]
            result = subprocess.run(command,cwd=ROOT,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertTrue((out/'result.json').is_file())
            self.assertTrue(json.loads((out/'result.json').read_text())['instances'])
            self.assertIn('instances',json.loads(result.stdout))


if __name__ == '__main__': unittest.main()
