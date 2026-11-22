"""Synthetic temporal protocol tests; repeated synthetic images are NOT real temporal evidence."""
import copy
import unittest
import numpy as np
from HSV_blob_grab import GripperHSV
from test_hsv_blob_depth import scene

class TrackingTests(unittest.TestCase):
    def test_confirm_smooth_and_lose_without_stale_valid_pose(self):
        from HSV_blob_grab.tracking import CandidateTracker
        runner=GripperHSV(); tracker=CandidateTracker(confirm_frames=3,window=5)
        raw=[]; smooth=[]; ids=[]
        for i,dx in enumerate([0,2,-2,2,-2,1,0]):
            bgr,depth,cal=scene(); bgr=np.roll(bgr,dx,axis=1)
            report=runner.process(bgr,depth=depth,calibration=cal)[0]
            tracker.update(report,timestamp_s=i/30)
            item=report['instances'][0]; ids.append(item['track_id'])
            self.assertEqual(item['stable_pose']['valid'],i>=2)
            if i>=2:
                raw.append(item['candidate_pose']['position_m'][0]); smooth.append(item['stable_pose']['position_m'][0])
        self.assertEqual(len(set(ids)),1)
        self.assertLess(np.std(smooth),np.std(raw))
        empty=runner.process(np.zeros_like(bgr))[0]
        tracker.update(empty,timestamp_s=7/30)
        self.assertFalse(empty['lost_tracks'][0]['stable_pose']['valid'])
        self.assertIsNone(empty['lost_tracks'][0]['stable_pose']['position_m'])
        returning=runner.process(bgr,depth=depth,calibration=cal)[0]
        tracker.update(returning,timestamp_s=8/30)
        self.assertFalse(returning['instances'][0]['stable_pose']['valid'])

    def test_reused_depth_message_cannot_confirm_independent_rgbd(self):
        from HSV_blob_grab.tracking import CandidateTracker
        tracker=CandidateTracker(); bgr,depth,cal=scene(); runner=GripperHSV()
        for i in range(4):
            report=runner.process(bgr,depth=depth,calibration=cal)[0]
            report['capture']=dict(color_message_id=i,depth_message_id=9)
            tracker.update(report,timestamp_s=i/30)
            self.assertFalse(report['instances'][0]['stable_pose']['valid'])

    def test_overlay_distinguishes_smoothed_projection_from_raw_mask_geometry(self):
        from HSV_blob_grab.tracking import CandidateTracker
        from HSV_blob_grab.selection import render
        runner=GripperHSV(); tracker=CandidateTracker()
        for i,dx in enumerate([0,1,4]):
            bgr,depth,cal=scene(); bgr=np.roll(bgr,dx,axis=1)
            report,masks,_=runner.process(bgr,depth=depth,calibration=cal)
            before=masks[0].copy(); raw=copy.deepcopy(report['instances'][0]['minimum_rectangle'])
            tracker.update(report,timestamp_s=i/30)
            overlay=render(bgr,report)
            magenta=np.all(overlay==(255,0,255),axis=2)
            self.assertEqual(bool(magenta.any()),i>=2)
            np.testing.assert_array_equal(before,masks[0])
            self.assertEqual(raw,report['instances'][0]['minimum_rectangle'])

    def test_modulo180_sign_continuity_jump_gap_and_color_change(self):
        from HSV_blob_grab.tracking import CandidateTracker
        from scipy.spatial.transform import Rotation
        tracker=CandidateTracker(); bgr,depth,cal=scene(); runner=GripperHSV()
        previous=None
        for i,angle in enumerate([179,1,179,1,179]):
            report=runner.process(bgr,depth=depth,calibration=cal)[0]
            pose=report['instances'][0]['candidate_pose']; a=np.deg2rad(angle)
            x=np.array([np.cos(a),np.sin(a),0]); z=np.array([0,0,-1]); y=np.cross(z,x)
            pose['axes_camera']=[x.tolist(),y.tolist(),z.tolist()]
            pose['quaternion_xyzw']=Rotation.from_matrix(np.array(pose['axes_camera']).T).as_quat().tolist()
            tracker.update(report,timestamp_s=i/30)
            stable=report['instances'][0]['stable_pose']
            if i>=2:
                self.assertTrue(stable['valid']); q=np.array(stable['quaternion_xyzw'])
                if previous is not None: self.assertGreater(q@previous,0)
                previous=q
        report=runner.process(bgr,depth=depth,calibration=cal)[0]
        report['instances'][0]['candidate_pose']['position_m'][0]+=.1
        tracker.update(report,timestamp_s=5/30)
        self.assertFalse(report['instances'][0]['stable_pose']['valid'])
        tracker.update(copy.deepcopy(report),timestamp_s=5/30)
        tracker.update(report,timestamp_s=1.)
        self.assertFalse(report['instances'][0]['stable_pose']['valid'])
        report=runner.process(bgr,depth=depth,calibration=cal)[0]
        report['instances'][0]['label']='pink'
        tracker.update(report,timestamp_s=1.03)
        self.assertFalse(report['instances'][0]['stable_pose']['valid'])
        self.assertEqual(len(report['lost_tracks']),1)

if __name__=='__main__': unittest.main()
