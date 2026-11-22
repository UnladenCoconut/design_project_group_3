"""SDK adapter protocol tests use explicit doubles, NOT hardware acceptance."""
import importlib
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np


class CameraTests(unittest.TestCase):
    def sdk_fixture(self):
        events = []
        intr = NS(width=6, height=4, fx=9., fy=10., ppx=2., ppy=1., coeffs=[0.]*5)
        bgr = np.zeros((4, 6, 3), np.uint8)
        depth = np.full((4, 6), 450, np.uint16)
        class Profile:
            def as_video_stream_profile(self): return self
            def get_intrinsics(self): return intr
        class Frame:
            profile = Profile()
            def __init__(self, data): self.data = data
            def get_data(self): return self.data
            def get_timestamp(self): return 1234.5
            def get_frame_number(self): return 7
        frames = NS(get_color_frame=lambda: Frame(bgr), get_depth_frame=lambda: Frame(depth))
        device = NS(get_info=lambda key: 'TEST-SERIAL',
                    first_depth_sensor=lambda: NS(get_depth_scale=lambda: .002))
        class Pipeline:
            def start(self, config): events.append('start'); return NS(get_device=lambda: device)
            def wait_for_frames(self, timeout): events.append(('wait',timeout)); return 'synchronized-set'
            def stop(self): events.append('stop')
        class Config:
            def enable_stream(self, *args): events.append(('stream',args))
            def enable_device(self, serial): events.append(('serial',serial))
        class Align:
            def process(self, value):
                assert value == 'synchronized-set'
                events.append('align'); return frames
        sdk = NS(pipeline=Pipeline, config=Config, stream=NS(color='color',depth='depth'),
                 format=NS(bgr8='bgr8',z16='z16'), camera_info=NS(serial_number='serial'),
                 context=lambda: NS(query_devices=lambda: [device]),
                 align=lambda target: (events.append(('align_to',target)) or Align()))
        return sdk, intr, events, bgr, depth

    def test_color_only_does_not_enable_or_align_depth(self):
        from RGBD_calibration.camera import RealSenseCamera
        sdk,intr,events,bgr,_=self.sdk_fixture()
        frames=sdk.align('color').process('synchronized-set')
        Pipeline=sdk.pipeline
        class RawPipeline(Pipeline):
            def wait_for_frames(self,timeout): return frames
        sdk.pipeline=RawPipeline; events.clear()
        with patch('RGBD_calibration.camera.camera_owners',return_value=[]):
            with RealSenseCamera(sdk=sdk,depth=False) as camera:
                frame=camera.read()
        self.assertIsNone(frame.depth); self.assertIsNone(frame.calibration)
        np.testing.assert_array_equal(frame.bgr,bgr)
        self.assertNotIn('align',events)
        self.assertFalse(any(e[0]=='stream' and e[1][0]=='depth' for e in events if isinstance(e,tuple)))

    def test_zero_coefficients_do_not_make_ftheta_pinhole(self):
        from RGBD_calibration.camera import RealSenseCamera
        sdk,intr,_,_,_=self.sdk_fixture(); intr.model='ftheta'
        with patch('RGBD_calibration.camera.camera_owners',return_value=[]):
            with RealSenseCamera(sdk=sdk) as camera:
                with self.assertRaisesRegex(ValueError,'distortion'): camera.read()

    def test_owner_preflight_prevents_pipeline_start(self):
        package = importlib.import_module('RGBD_calibration')
        sdk, _, events, _, _ = self.sdk_fixture()
        with patch('RGBD_calibration.camera.camera_owners', return_value=[{'pid':999,'device':'/dev/video-test'}]):
            with self.assertRaisesRegex(RuntimeError,'already open'):
                with package.RealSenseCamera(sdk=sdk): pass
        self.assertNotIn('start',events)

    def test_absent_device_prevents_pipeline_start(self):
        package = importlib.import_module('RGBD_calibration')
        sdk, _, events, _, _ = self.sdk_fixture()
        sdk.context = lambda: NS(query_devices=lambda: [])
        with patch('RGBD_calibration.camera.camera_owners', return_value=[]):
            with self.assertRaisesRegex(RuntimeError,'No RealSense'):
                with package.RealSenseCamera(sdk=sdk): pass
        self.assertNotIn('start',events)

    def test_read_failure_stops_camera(self):
        package = importlib.import_module('RGBD_calibration')
        sdk, _, events, _, _ = self.sdk_fixture()
        with patch('RGBD_calibration.camera.camera_owners', return_value=[]):
            with self.assertRaisesRegex(RuntimeError,'test failure'):
                with package.RealSenseCamera(sdk=sdk) as camera:
                    camera.align.process = lambda frames: (_ for _ in ()).throw(RuntimeError('test failure'))
                    camera.read()
        self.assertEqual(events[-1],'stop')

    def test_rejects_unsupported_distortion_in_actual_aligned_profile(self):
        package = importlib.import_module('RGBD_calibration')
        sdk, intr, events, _, _ = self.sdk_fixture()
        intr.coeffs[0] = .1
        with patch('RGBD_calibration.camera.camera_owners', return_value=[]):
            with package.RealSenseCamera(sdk=sdk) as camera:
                with self.assertRaisesRegex(ValueError, 'distortion'):
                    camera.read()
        self.assertEqual(events[-1], 'stop')

    def test_adapter_aligns_synchronized_frames_uses_returned_profile_and_stops(self):
        package = importlib.import_module('RGBD_calibration')
        sdk, intr, events, bgr, depth = self.sdk_fixture()
        with patch('RGBD_calibration.camera.camera_owners', return_value=[]):
            with package.RealSenseCamera(width=640,height=480,fps=30,serial='TEST-SERIAL',sdk=sdk) as camera:
                frame = camera.read()
                np.testing.assert_array_equal(frame.bgr, bgr)
                np.testing.assert_array_equal(frame.depth, depth)
                self.assertEqual(frame.calibration['color']['width'], 6)
                self.assertEqual(frame.calibration['depth']['width'], 6)
                self.assertEqual(frame.calibration['color']['fx'], 9.)
                self.assertEqual(frame.calibration['scale'], .002)
                self.assertEqual(frame.calibration['alignment'], 'sdk_depth_to_color')
                np.testing.assert_array_equal(frame.calibration['rotation'],np.eye(3))
                np.testing.assert_array_equal(frame.calibration['translation'],np.zeros(3))
                self.assertEqual(frame.metadata['color_frame_number'], 7)
                self.assertEqual(frame.metadata['depth_timestamp_ms'], 1234.5)
        self.assertIn(('align_to','color'), events)
        self.assertIn(('stream',('depth',640,480,'z16',30)), events)
        self.assertLess(events.index(('wait',5000)),events.index('align'))
        self.assertEqual(events[-1], 'stop')


if __name__ == '__main__': unittest.main()
