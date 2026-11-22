"""Synthetic known-plane maths; not real camera or physical grasp acceptance."""
import unittest
import cv2
import numpy as np
from HSV_blob_grab import GripperHSV


def scene():
    bgr = np.zeros((160,240,3),np.uint8)
    bgr[45:115,50:190] = (0,0,220)
    depth = np.full((160,240),500,np.uint16)
    intr = dict(width=240,height=160,fx=300.,fy=300.,ppx=120.,ppy=80.,model='none',coeffs=[0.]*5)
    cal = dict(depth=intr.copy(),color=intr.copy(),rotation=np.eye(3),
               translation=np.zeros(3),scale=.001,frame='color_optical')
    return bgr,depth,cal


class DepthTests(unittest.TestCase):
    def test_surface_pose_closes_short_dimension_in_camera_metres(self):
        bgr,depth,cal = scene()
        report,_,_ = GripperHSV().process(bgr,label='red',depth=depth,calibration=cal)
        item = report['instances'][0]
        pose = item['candidate_pose']
        self.assertTrue(pose['valid'],pose)
        self.assertFalse(report['grasp_pose_valid'])
        self.assertEqual(pose['frame_id'],'color_optical')
        np.testing.assert_allclose(pose['position_m'],[-.000833333,-.000833333,.5],atol=1e-6)
        axes=np.array(pose['axes_camera']).T
        np.testing.assert_allclose(axes.T@axes,np.eye(3),atol=1e-7)
        self.assertAlmostEqual(np.linalg.det(axes),1.)
        self.assertLess(axes[2,2],0)
        self.assertGreater(abs(axes[1,0]),.99)
        self.assertAlmostEqual(np.linalg.norm(pose['quaternion_xyzw']),1.)
        self.assertAlmostEqual(pose['jaw_opening_m'],69*.5/300,places=6)
        self.assertIsNone(item['confidence'])
        self.assertTrue(0 <= item['quality']['score'] <= 1)
        self.assertFalse(item['stable_pose']['valid'])
        support=pose['depth_support']
        self.assertEqual(support['representative_raw_depth'],500)
        self.assertEqual(len(support['representative_native_depth_uv']),2)

    def test_calibration_validation_and_depth_refusals(self):
        import copy
        bgr,depth,cal=scene()
        for field,value in [('scale',0),('rotation',np.ones((3,3))),('frame','arm_base')]:
            broken=copy.deepcopy(cal); broken[field]=value
            with self.subTest(field=field),self.assertRaises(ValueError):
                GripperHSV().process(bgr,depth=depth,calibration=broken)
        for model,coeffs in [('ftheta',[0]*5),('brown_conrady',[.1,0,0,0,0])]:
            broken=copy.deepcopy(cal); broken['color'].update(model=model,coeffs=coeffs)
            with self.assertRaisesRegex(ValueError,'distortion'):
                GripperHSV().process(bgr,depth=depth,calibration=broken)
        for d,c in [(None,None),(depth,None),(np.zeros_like(depth),cal)]:
            item=GripperHSV().process(bgr,depth=d,calibration=c)[0]['instances'][0]
            self.assertFalse(item['candidate_pose']['valid'])
            self.assertIsNone(item['candidate_pose']['position_m'])
        broken=copy.deepcopy(cal); del broken['color']['model']
        with self.assertRaises(ValueError): GripperHSV().process(bgr,depth=depth,calibration=broken)
        with self.assertRaises(ValueError):
            GripperHSV().process(np.zeros((80,120,3),np.uint8),depth=depth,calibration=cal)

    def test_sparse_local_patch_does_not_support_rectangle_pose(self):
        bgr,depth,cal=scene(); depth[:]=0; depth[47:58,55:75]=500
        pose=GripperHSV(min_quality=0).process(bgr,depth=depth,calibration=cal)[0]['instances'][0]['candidate_pose']
        self.assertFalse(pose['valid'],pose)

    def test_depth_hole_at_center_is_not_extrapolated_to_pose(self):
        bgr,depth,cal=scene(); depth[62:98,102:138]=0
        pose=GripperHSV(min_quality=0).process(bgr,depth=depth,calibration=cal)[0]['instances'][0]['candidate_pose']
        self.assertFalse(pose['valid'],pose)
        self.assertIn('center',pose['reason'])

    def test_quality_options_validate(self):
        for value in [-1,1.1,float('nan'),True]:
            with self.assertRaises(ValueError): GripperHSV(min_quality=value)

    def test_oriented_rectangles_do_not_overlap_even_for_disjoint_color_masks(self):
        bgr=np.zeros((160,240,3),np.uint8)
        bgr[30:130,30:48]=(0,220,0); bgr[30:48,30:210]=(0,220,0); bgr[112:130,30:210]=(0,220,0)
        bgr[62:98,75:185]=(0,0,220)
        report,masks,_=GripperHSV().process(bgr)
        self.assertEqual(report['overlap_filter']['input_count'],2)
        self.assertEqual(len(masks),1)
        self.assertEqual(report['instances'][0]['label'],'red')
        self.assertEqual(len(report['suppressed']),1)
        self.assertGreater(report['suppressed'][0]['rectangle_iou'],0)
        self.assertEqual(report['suppressed'][0]['mask_iou'],0)
        relaxed=GripperHSV(overlap_iou=1).process(bgr)[0]
        self.assertEqual(len(relaxed['instances']),2)

if __name__ == '__main__': unittest.main()
