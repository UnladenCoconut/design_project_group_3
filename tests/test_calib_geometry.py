"""Numeric regression for reused geometry; unit arrays are not camera evidence."""
import unittest
import numpy as np
from RGBD_calibration.geometry import project_depth,localize_mask


class GeometryTests(unittest.TestCase):
    def test_aligned_grid_deprojection_uses_its_own_intrinsics_and_depth_units(self):
        intr = dict(width=3,height=2,fx=2.,fy=4.,ppx=1.,ppy=0.)
        calibration = dict(depth=intr,color=intr,rotation=np.eye(3),translation=np.zeros(3),scale=.002)
        depth = np.array([[0,500,65535],[20,750,1500]],np.uint16)
        cloud = project_depth(depth,calibration)
        np.testing.assert_array_equal(cloud['depth_uv'],[[1,0],[1,1]])
        np.testing.assert_allclose(cloud['xyz'],[[0.,0.,1.],[0.,.375,1.5]])
        self.assertEqual(cloud['counts']['zero'],1)
        self.assertEqual(cloud['counts']['sentinel'],1)
        with self.assertRaises(ValueError): project_depth(depth.astype(np.float32),calibration)
        with self.assertRaises(ValueError): project_depth(depth[:1],calibration)

    def test_surface_holes_and_depth_spread_produce_invalid_xyz(self):
        mask = np.ones((40,40),np.uint8)
        uv = np.array([(x,y) for y in range(10,20) for x in range(10,20)],dtype=float)
        xyz = np.column_stack([uv[:,0]/100.,uv[:,1]/100.,np.linspace(.965,1.035,100)])
        cloud = dict(xyz=xyz,color_uv_float=uv)
        result,_ = localize_mask(mask,cloud)
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'],'excessive_depth_spread')
        self.assertIsNone(result['xyz_m'])
        result,_ = localize_mask(mask,dict(xyz=xyz[:3],color_uv_float=uv[:3]))
        self.assertFalse(result['valid'])
        self.assertEqual(result['reason'],'insufficient_visible_native_depth')
        result,_ = localize_mask(np.zeros_like(mask),cloud)
        self.assertEqual(result['reason'],'mask_empty_after_erosion')

    def test_surface_rejects_outliers_and_returns_a_real_sample(self):
        mask = np.ones((40,40),np.uint8)
        uv = np.array([(x,y) for y in range(10,20) for x in range(10,20)],dtype=float)
        xyz = np.column_stack([uv[:,0]/100.,uv[:,1]/100.,np.ones(100)])
        xyz[:10,2] = 1.5
        result,indices = localize_mask(mask,dict(xyz=xyz,color_uv_float=uv))
        self.assertTrue(result['valid'])
        self.assertEqual(result['inlier_points'],90)
        self.assertTrue(any(np.array_equal(result['xyz_m'],p) for p in xyz[indices]))


if __name__ == '__main__': unittest.main()
