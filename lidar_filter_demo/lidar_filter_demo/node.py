"""ROS adapter. Historical scan headers remain unchanged; markers use display time."""
import copy
from dataclasses import asdict
import json
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from .core import Config, filter_ranges, inflate


class DemoNode(Node):
    def __init__(self):
        super().__init__('lidar_filter_demo')
        values = {k: self.declare_parameter(k, v).value for k, v in asdict(Config()).items()}
        self.config = Config(**values)
        self.add_on_set_parameters_callback(lambda params: SetParametersResult(successful=False, reason='Static demo configuration: restart with YAML'))
        self.output = self.create_publisher(LaserScan, '/scan_filtered', qos_profile_sensor_data)
        self.markers = self.create_publisher(MarkerArray, '/lidar_demo/markers', 2)
        self.diag = self.create_publisher(String, '/lidar_demo/diagnostics', 2)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.input = self.create_subscription(LaserScan, '/scan', self.process, qos)
        self.last = None
        self.total = 0
        self.frame = 'laser'
        self.create_timer(.2, self.check_stale)

    def publish_status(self, status, **kwargs):
        self.diag.publish(String(data=json.dumps(dict(status=status, processed=self.total,
            body_filter='unsupported; disabled; no measured geometry/TF', configuration=asdict(self.config), **kwargs))))

    def clear(self, status):
        self.markers.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL), self.text(status)]))
        self.publish_status(status)

    def text(self, text):
        m = Marker(); m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'status'; m.id = 0; m.type = Marker.TEXT_VIEW_FACING
        m.pose.orientation.w = 1.; m.pose.position.y = 3.25; m.pose.position.z = .2
        m.scale.z = .17; m.color.r = m.color.g = m.color.b = m.color.a = 1.
        m.text = text; m.lifetime.sec = 1
        return m

    def check_stale(self):
        if self.last is None:
            self.clear('no_data')
        elif time.monotonic()-self.last > self.config.timeout:
            self.clear('stale')

    def process(self, msg):
        start = time.monotonic(); self.last = start; self.total += 1
        self.frame = msg.header.frame_id or 'laser'
        if not msg.header.frame_id:
            self.clear('invalid_frame'); return
        if len(msg.ranges) > 20000 or not np.isfinite([msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max]).all() or msg.range_min > msg.range_max or (len(msg.ranges)>1 and msg.angle_increment==0):
            self.clear('invalid_scan'); return
        result = filter_ranges(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, self.config)
        output = copy.deepcopy(msg); output.ranges = result.ranges.astype(np.float32).tolist(); self.output.publish(output)
        angles = msg.angle_min+np.arange(len(msg.ranges))*msg.angle_increment
        raw = np.asarray(msg.ranges)
        def points(mask):
            r = raw[mask]; a = angles[mask]
            return np.column_stack((r*np.cos(a), r*np.sin(a)))
        valid = np.isfinite(raw) & (raw>=msg.range_min) & (raw<=msg.range_max)
        retained = np.isfinite(result.ranges) & valid
        occupied, ring = inflate(points(retained), self.config)
        layers = [('inflation',ring,(1.,.45,0.,.65), self.config.resolution),
                  ('external_obstacles',occupied,(0.,1.,1.,1.),self.config.resolution)]
        if self.config.show_raw:
            layers.append(('raw',points(valid),(.55,.55,.55,.45),.015))
        if self.config.show_rejected:
            layers.extend([('near_candidates',points(result.near_mask),(.7,.2,1.,1.),.025),
                           ('rejected_candidates',points(result.noise_mask),(1.,.1,.1,1.),.025)])
        array = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for name, xy, color, size in layers:
            m=Marker(); m.header.frame_id=self.frame; m.header.stamp=self.get_clock().now().to_msg()
            m.ns=name; m.id=0; m.type=Marker.CUBE_LIST if name in ('inflation','external_obstacles') else Marker.POINTS
            m.pose.orientation.w=1.; m.scale.x=m.scale.y=size; m.scale.z=.012
            m.color.r,m.color.g,m.color.b,m.color.a=color
            m.lifetime.sec=int(self.config.timeout); m.lifetime.nanosec=int((self.config.timeout%1)*1e9)
            xy=xy[(abs(xy)<=self.config.extent).all(axis=1)]
            m.points=[Point(x=float(x), y=float(y), z=0.) for x,y in xy]
            array.markers.append(m)
        duration=(time.monotonic()-start)*1000
        status='ok' if retained.any() else 'empty'
        text=f"{status}: external obstacle returns | kept {result.counts['retained']}/{len(raw)}\nnear {result.counts['near']} | rejected candidates {result.counts['rejected_candidates']} | {duration:.1f} ms\nDEMO: unknown background, NOT free space\nBody exclusion unsupported / disabled"
        array.markers.append(self.text(text)); self.markers.publish(array)
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.publish_status(status, **result.counts, processing_ms=duration, scan_age_s=self.get_clock().now().nanoseconds/1e9-stamp,
                            source_stamp=dict(sec=msg.header.stamp.sec,nanosec=msg.header.stamp.nanosec), frame=self.frame,
                            occupied_cells=len(occupied),inflation_cells=len(ring))


def main(args=None):
    rclpy.init(args=args); node=DemoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node(); rclpy.try_shutdown()
