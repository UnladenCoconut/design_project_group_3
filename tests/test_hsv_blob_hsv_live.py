"""Live-loop protocol uses recorded frames and a camera double, not hardware."""
from contextlib import redirect_stdout, redirect_stderr
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2

from RGBD_calibration.camera import RGBDFrame
from RGBD_calibration.geometry import load_calibration

ROOT = Path(__file__).resolve().parents[1]


class GripperLiveTests(unittest.TestCase):
    def test_single_image_rejects_nonpinhole_model_even_zero_coefficients(self):
        import HSV_blob_grab.__main__ as cli
        calibration=json.loads((ROOT/'samples/blue/calibration.json').read_text())
        for key,values in calibration['recorded_strings'].items():
            if key.endswith('/Color_0/camera_info'):
                values[0]=values[0].replace('model=Inverse Brown Conrady','model=F-Theta')
        with tempfile.TemporaryDirectory() as directory,redirect_stdout(io.StringIO()),redirect_stderr(io.StringIO()):
            path=Path(directory)/'cal.json'; path.write_text(json.dumps(calibration))
            with self.assertRaises(SystemExit):
                cli.main(['--rgb',str(ROOT/'samples/blue/rgb.png'),'--depth',
                    '--depth-image',str(ROOT/'samples/blue/depth.png'),'--calibration',str(path),
                    '--output',str(Path(directory)/'result')])

    def test_offline_native_depth_candidate_is_not_temporally_confirmed(self):
        import HSV_blob_grab.__main__ as cli
        with tempfile.TemporaryDirectory() as directory,redirect_stdout(io.StringIO()) as stdout:
            output=Path(directory)/'depth'
            self.assertEqual(cli.main(['--rgb',str(ROOT/'samples/blue/rgb.png'),'--label','blue',
                '--depth','--depth-image',str(ROOT/'samples/blue/depth.png'),
                '--calibration',str(ROOT/'samples/blue/calibration.json'),'--output',str(output)]),0)
            report=json.loads(stdout.getvalue())
            self.assertTrue(report['depth_enabled'])
            self.assertFalse(any(i['stable_pose']['valid'] for i in report['instances']))
            self.assertTrue(any(i['candidate_pose']['valid'] for i in report['instances']),report)

    def test_live_preview_defaults_on_and_q_closes_without_output(self):
        import HSV_blob_grab.__main__ as cli
        frame = RGBDFrame(cv2.imread(str(ROOT/'samples/blue/rgb.png')),
                          None,None,{'source':'recorded_rgb_preview_fixture'})
        events = []
        class Camera:
            def __init__(self,**kwargs): pass
            def __enter__(self): return self
            def read(self): events.append('read'); return frame
            def __exit__(self,*args): events.append('close')
        with patch.object(cli,'RealSenseCamera',Camera), \
                patch.object(cli.cv2,'imshow') as show, \
                patch.object(cli.cv2,'waitKey',return_value=ord('q')), \
                patch.object(cli.cv2,'destroyAllWindows') as destroy, \
                redirect_stdout(io.StringIO()) as stdout,redirect_stderr(io.StringIO()):
            self.assertEqual(cli.main(['--live','--label','blue']),0)
        self.assertEqual(events,['read','close'])
        show.assert_called_once()
        destroy.assert_called_once()
        summary = json.loads(stdout.getvalue())
        self.assertIsNone(summary['output'])
        self.assertEqual(summary['frames_processed'],1)

    def test_camera_failure_is_reported_and_context_is_closed(self):
        import HSV_blob_grab.__main__ as cli
        events = []
        class Camera:
            def __init__(self,**kwargs): pass
            def __enter__(self): return self
            def read(self): raise RuntimeError('test_camera_read_failed')
            def __exit__(self,*args): events.append('close')
        with patch.object(cli,'RealSenseCamera',Camera),redirect_stderr(io.StringIO()) as stderr:
            with self.assertRaises(SystemExit) as caught:
                cli.main(['--live','--label','blue','--frames','1','--no-preview'])
        self.assertEqual(caught.exception.code,2)
        self.assertEqual(events,['close'])
        self.assertIn('test_camera_read_failed',stderr.getvalue())

    def test_invalid_arguments_do_not_open_camera(self):
        import HSV_blob_grab.__main__ as cli
        for args in (['--live','--label','yellow','--frames','-1'],
                     ['--rgb','missing.png','--label','yellow'],
                     ['--live','--rgb','missing.png','--label','yellow']):
            with self.subTest(args=args),patch.object(cli,'RealSenseCamera') as camera, \
                    redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
                cli.main(args)
            camera.assert_not_called()

    def test_live_cli_exports_frames_and_closes_camera(self):
        import HSV_blob_grab.__main__ as cli
        frame = RGBDFrame(cv2.imread(str(ROOT/'samples/blue/rgb.png')),
                          cv2.imread(str(ROOT/'samples/blue/depth.png'),-1),
                          load_calibration(ROOT/'samples/blue/calibration.json'),
                          {'source':'recorded_fixture_not_live_hardware'})
        events = []
        class Camera:
            def __init__(self,**kwargs): events.append(('config',kwargs))
            def __enter__(self): events.append('open'); return self
            def read(self): events.append('read'); return frame
            def __exit__(self,*args): events.append('close')
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)/'live'
            with patch.object(cli,'RealSenseCamera',Camera,create=True), \
                    redirect_stdout(io.StringIO()) as stdout, redirect_stderr(io.StringIO()):
                result = cli.main(['--live','--label','blue','--frames','2',
                                   '--no-preview','--output',str(output)])
            self.assertEqual(result,0)
            self.assertEqual(events.count('read'),2)
            self.assertEqual(events[-1],'close')
            summary = json.loads(stdout.getvalue())
            self.assertEqual(summary['frames_processed'],2)
            for i in range(2):
                path = output/f'{i:06d}'
                report = json.loads((path/'result.json').read_text())
                self.assertEqual(report['frame_index'],i)
                self.assertEqual(report['capture']['source'],'recorded_fixture_not_live_hardware')
                self.assertEqual(report['segmentation_backend'],'HSV_blob_grab')
                self.assertIsNotNone(cv2.imread(str(path/'overlay.png')))
