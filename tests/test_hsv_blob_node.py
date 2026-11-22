"""ROS 2 node with real message types; run after `source /opt/ros/jazzy/setup.bash`.

Frames are injected through the synchronizer callback and publishers are captured,
so no camera or running driver is needed.
"""
import json
import unittest

import numpy as np

try:
    import rclpy
    from sensor_msgs.msg import CameraInfo, Image
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False

from test_hsv_blob_depth import scene


def messages(stamp_s):
    bgr, depth, cal = scene()
    color = Image(height=bgr.shape[0], width=bgr.shape[1], encoding='bgr8', step=bgr.shape[1]*3,
                  data=bgr.tobytes())
    color.header.frame_id = 'camera_color_optical_frame'
    color.header.stamp.sec, color.header.stamp.nanosec = int(stamp_s), int(round((stamp_s % 1)*1e9))
    d = Image(height=depth.shape[0], width=depth.shape[1], encoding='16UC1', step=depth.shape[1]*2,
              data=depth.astype('<u2').tobytes())
    d.header = color.header
    c = cal['color']
    info = CameraInfo(width=c['width'], height=c['height'], distortion_model='plumb_bob', d=[0.]*5,
                      k=[c['fx'], 0., c['ppx'], 0., c['fy'], c['ppy'], 0., 0., 1.])
    info.header = color.header
    return color, d, info


@unittest.skipUnless(ROS_AVAILABLE, 'Needs ROS 2 Python (source /opt/ros/jazzy/setup.bash)')
class NodeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=['--ros-args', '-p', 'colors:=[red]', '-p', 'window_s:=5', '-p', 'min_samples:=15'])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_injected_frames_lock_and_publish_all_outputs(self):
        from HSV_blob_grab.node import HSVBlobGrabNode
        node = HSVBlobGrabNode()
        published = {name: [] for name in ('detections', 'stable', 'candidates', 'overlay')}
        node.pub_detections.publish = published['detections'].append
        node.pub_stable.publish = published['stable'].append
        node.pub_candidates.publish = published['candidates'].append
        node.pub_overlay.publish = published['overlay'].append
        try:
            self.assertEqual(node.pipeline.targets, ['red'])
            node.on_timer()  # No frames yet: nothing published, no crash.
            self.assertEqual(published['detections'], [])
            for k in range(30):
                node.on_frames(*messages(100 + k/5))
                node.on_timer()
                node.on_timer()  # Same frame twice must not be processed twice.
            self.assertEqual(len(published['detections']), 30)
            last = json.loads(published['detections'][-1].data)
            self.assertEqual(last['objects'][0]['status'], 'LOCKED')
            self.assertEqual(last['frame_id'], 'camera_color_optical_frame')
            poses = published['stable'][-1]
            self.assertEqual(poses.header.frame_id, 'camera_color_optical_frame')
            self.assertEqual(len(poses.poses), 1)
            self.assertAlmostEqual(poses.poses[0].position.z, 0.5, places=3)
            self.assertEqual(published['overlay'][-1].encoding, 'bgr8')
            self.assertEqual(len(published['stable'][0].poses), 0)  # Not locked on the first frame.
        finally:
            node.destroy_node()

    def test_unaligned_depth_is_reported_not_crashing(self):
        from HSV_blob_grab.node import HSVBlobGrabNode
        node = HSVBlobGrabNode()
        published = []
        node.pub_detections.publish = published.append
        try:
            color, depth, info = messages(1.)
            depth.width, depth.step = depth.width//2, depth.step//2
            depth.data = bytes(depth.height*depth.step)
            node.on_frames(color, depth, info)
            node.on_timer()
            self.assertEqual(published, [])
        finally:
            node.destroy_node()


if __name__ == '__main__':
    unittest.main()
