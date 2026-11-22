"""ROS 2 node: subscribe to the RealSense driver, publish stabilized grasp candidates.

Start the camera first (it stays shared with other nodes):

    ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true

then this node (normally through launch/HSV_blob_grab_node.launch.py):

    python3 -m HSV_blob_grab.node --ros-args -p colors:="[red, green_cylinder]"

Subscribes (synchronised, approximate time):
    color_topic        sensor_msgs/Image        colour image
    depth_topic        sensor_msgs/Image        depth ALIGNED to colour (16UC1 mm or 32FC1 m)
    camera_info_topic  sensor_msgs/CameraInfo   intrinsics of the aligned depth (= colour)

Publishes at ``rate_hz`` (processing the newest frame, dropping the rest):
    ~/detections       std_msgs/String (JSON)  every object: label, status, stable & current pose, depth
    ~/stable_poses     geometry_msgs/PoseArray LOCKED poses only (order = JSON stable_order)
    ~/candidate_poses  geometry_msgs/PoseArray this frame's raw valid poses (order = JSON candidate_order)
    ~/overlay          sensor_msgs/Image       annotated image (if publish_overlay)

All poses use the colour image's frame_id (camera optical frame) and its capture stamp.
Converting them to the robot base is a separate step (RGBD_calibration service, later).
"""
from pathlib import Path
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Pose, PoseArray
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
import message_filters

from .pipeline import BlobGrabPipeline, ESTIMATOR_KEYS, STABILIZER_KEYS
from .ros_io import bgr_image_fields, calibration_from_camera_info, color_to_bgr, depth_to_uint16, stamp_seconds

WORKSPACE = Path(__file__).resolve().parents[1]
DEFAULTS = dict(
    color_topic='/camera/camera/color/image_raw',
    depth_topic='/camera/camera/aligned_depth_to_color/image_raw',
    camera_info_topic='/camera/camera/aligned_depth_to_color/camera_info',
    rate_hz=5.0, sync_slop_s=0.05, depth_scale=0.001, publish_overlay=True,
    colors=['all'], roi='', hsv_config='HSV_blob_grab/config/hsv.yaml',
    min_aspect_ratio=1.1, square_fill_ratio=0.88, min_quality=0.5, overlap_iou=0.0,
    window_s=5.0, min_samples=15, min_span_ratio=0.8, max_gap_s=1.0, association_px=60.0,
    max_position_std_m=0.003, max_angle_std_deg=3.0, outlier_position_m=0.01,
    outlier_angle_deg=10.0, min_inlier_ratio=0.7,
)
INT_KEYS = {'min_samples'}


def _pose(position, quaternion):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in quaternion)
    return pose


class HSVBlobGrabNode(Node):
    def __init__(self):
        super().__init__('hsv_blob_grab')
        # dynamic_typing: YAML "5" and "5.0" are both accepted; values are cast below.
        any_type = ParameterDescriptor(dynamic_typing=True)
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value, any_type)
        p = {name: self.get_parameter(name).value for name in DEFAULTS}
        for name in ESTIMATOR_KEYS + STABILIZER_KEYS + ('rate_hz', 'sync_slop_s', 'depth_scale'):
            p[name] = int(p[name]) if name in INT_KEYS else float(p[name])
        colors = p['colors']
        colors = [colors] if isinstance(colors, str) else list(colors)
        roi = [int(v) for v in str(p['roi']).split()] or None
        if roi is not None and len(roi) != 4:
            raise ValueError('roi must be "" or "x0 y0 x1 y1"')
        hsv_config = Path(p['hsv_config']).expanduser()
        hsv_config = hsv_config if hsv_config.is_absolute() else WORKSPACE/hsv_config
        self.pipeline = BlobGrabPipeline(hsv_config, colors=colors, roi=roi,
                                         **{k: p[k] for k in ESTIMATOR_KEYS + STABILIZER_KEYS})
        self.depth_scale = p['depth_scale']
        self.publish_overlay = bool(p['publish_overlay'])

        self.lock = threading.Lock()
        self.latest = None
        self.processed_stamp = None
        subscribers = [message_filters.Subscriber(self, Image, p['color_topic'], qos_profile=qos_profile_sensor_data),
                       message_filters.Subscriber(self, Image, p['depth_topic'], qos_profile=qos_profile_sensor_data),
                       message_filters.Subscriber(self, CameraInfo, p['camera_info_topic'],
                                                  qos_profile=qos_profile_sensor_data)]
        self.sync = message_filters.ApproximateTimeSynchronizer(subscribers, queue_size=10, slop=p['sync_slop_s'])
        self.sync.registerCallback(self.on_frames)

        self.pub_detections = self.create_publisher(String, '~/detections', 10)
        self.pub_stable = self.create_publisher(PoseArray, '~/stable_poses', 10)
        self.pub_candidates = self.create_publisher(PoseArray, '~/candidate_poses', 10)
        self.pub_overlay = self.create_publisher(Image, '~/overlay', 2) if self.publish_overlay else None
        self.timer = self.create_timer(1.0/p['rate_hz'], self.on_timer)
        self.frames_in = 0
        self.frames_done = 0
        self.last_report = time.monotonic()
        self.get_logger().info(
            f"targets={self.pipeline.targets} rate={p['rate_hz']} Hz window={p['window_s']} s; "
            f"waiting for {p['color_topic']}, {p['depth_topic']}, {p['camera_info_topic']}")

    def on_frames(self, color, depth, info):
        with self.lock:
            self.latest = (color, depth, info)
            self.frames_in += 1

    def on_timer(self):
        with self.lock:
            frames = self.latest
        if frames is None:
            if time.monotonic() - self.last_report > 5:
                self.get_logger().warn('No synchronised colour/depth/camera_info yet; is the camera running '
                                       'with align_depth.enable:=true?')
                self.last_report = time.monotonic()
            return
        color, depth, info = frames
        stamp = color.header.stamp
        if self.processed_stamp == (stamp.sec, stamp.nanosec):
            return  # No new frame since the last tick.
        self.processed_stamp = (stamp.sec, stamp.nanosec)
        try:
            bgr = color_to_bgr(color)
            raw_depth = depth_to_uint16(depth, self.depth_scale)
            calibration = calibration_from_camera_info(info, self.depth_scale)
            if raw_depth.shape != bgr.shape[:2]:
                raise ValueError(f'Depth {raw_depth.shape} is not aligned to colour {bgr.shape[:2]}; '
                                 'enable align_depth on the camera driver')
            out = self.pipeline.step(bgr, raw_depth, calibration, stamp_seconds(stamp), color.header.frame_id)
        except Exception as error:  # Keep the node alive; report and wait for the next frame.
            self.get_logger().error(f'frame skipped: {error}', throttle_duration_sec=2.0)
            return
        header = color.header
        self.pub_detections.publish(String(data=out['detections_json']))
        for publisher, entries in ((self.pub_stable, out['stable']), (self.pub_candidates, out['candidates'])):
            message = PoseArray()
            message.header = header
            message.poses = [_pose(position, quaternion) for _, _, position, quaternion in entries]
            publisher.publish(message)
        if self.pub_overlay is not None:
            image = Image(**bgr_image_fields(out['overlay']))
            image.header = header
            self.pub_overlay.publish(image)
        self.frames_done += 1
        if time.monotonic() - self.last_report > 10:
            locked = len(out['stable'])
            self.get_logger().info(f'processed {self.frames_done} frames ({self.frames_in} received); '
                                   f'{locked} locked, {len(out["candidates"])} current candidates')
            self.last_report = time.monotonic()


def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = None
    try:
        node = HSVBlobGrabNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
