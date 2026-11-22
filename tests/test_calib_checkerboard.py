import unittest
import numpy as np
import cv2
import RGBD_calibration.checkerboard as m

class CheckerPoseTest(unittest.TestCase):
    def test_all_54_points_recover_known_metric_pose(self):
        xy=np.mgrid[0:9,0:6].T.reshape(-1,2).astype(float)
        xy=(xy-[4,2.5])*.025
        obj=np.column_stack((xy,np.zeros(54)))
        K=np.array([[911.,0,640],[0,910.,372],[0,0,1.]])
        rv=np.array([.2,-.3,.1]);tv=np.array([.01,-.02,.4])
        uv=cv2.projectPoints(obj,rv,tv,K,np.zeros(5))[0].reshape(-1,2)
        p=m.checker_pose(uv,K,(9,6),.025)
        np.testing.assert_allclose(p['tvec'],tv,atol=1e-7)
        self.assertLess(p['rmse_px'],1e-5)
        self.assertEqual(len(p['object_points']),54)

if __name__=='__main__':unittest.main()
