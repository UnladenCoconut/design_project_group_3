"""Real recorded SDK RGB-D sequence, read-only: no depth resize or invented timestamps."""
import unittest
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
DOCUMENTS=Path('/home/student/Documents')
try:
    import rclpy  # noqa: F401
    ROS_AVAILABLE=True
except ImportError:
    ROS_AVAILABLE=False
RECORDINGS_AVAILABLE=all((DOCUMENTS/name).is_file() for name in ('pink.db3','blue.db3','20261028_142847.db3'))

@unittest.skipUnless(ROS_AVAILABLE and RECORDINGS_AVAILABLE,'Needs sourced ROS 2 and the lab recordings in ~/Documents')
class RecordingTests(unittest.TestCase):
    def test_recording_cli_exports_calibration_and_decodes_video(self):
        import tempfile,json,io
        from contextlib import redirect_stdout
        from HSV_blob_grab.__main__ import main
        with tempfile.TemporaryDirectory() as directory,redirect_stdout(io.StringIO()) as stdout:
            output=Path(directory)/'recording'
            self.assertEqual(main(['--recording','/home/student/Documents/pink.db3','--depth',
                '--start-frame','30','--replay-frames','3','--label','pink','--video','--output',str(output)]),0)
            summary=json.loads(stdout.getvalue())
            self.assertEqual(summary['video_decoded_frames'],3)
            self.assertEqual(summary['frames_processed'],3)
            self.assertTrue((output/'calibration_used.json').is_file())
            reports=[json.loads((output/f'{i:06d}/result.json').read_text()) for i in range(3)]
            self.assertFalse(reports[0]['instances'][0]['stable_pose']['valid'])

    def test_native_rgbd_sequence_preserves_geometry_and_time(self):
        from RGBD_calibration.recording import frames
        from HSV_blob_grab import GripperHSV
        sequence=list(frames('/home/student/Documents/blue.db3',depth=True,start=30,limit=4))
        self.assertEqual(len(sequence),4)
        times=[]; ids=[]
        for frame in sequence:
            self.assertEqual(frame.depth.shape,(480,848))
            self.assertEqual(frame.bgr.shape,(720,1280,3))
            self.assertLessEqual(abs(frame.metadata['depth_delta_ns']),20_000_000)
            times.append(frame.metadata['color_timestamp_ms']); ids.append(frame.metadata['color_message_id'])
            self.assertEqual(frame.calibration['color']['model'],'inverse_brown_conrady')
            report=GripperHSV().process(frame.bgr,label='blue',depth=frame.depth,calibration=frame.calibration)[0]
            self.assertGreater(len(report['instances']),0)
        self.assertTrue(np.all(np.diff(times)>0)); self.assertEqual(len(set(ids)),4)
        with self.assertRaisesRegex(ValueError,'depth'):
            list(frames('/home/student/Documents/20261028_142847.db3',depth=True,limit=1))

if __name__=='__main__': unittest.main()
