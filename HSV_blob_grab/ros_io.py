"""ROS message <-> numpy/dict conversion with NO rclpy import (unit-testable without ROS).

Message objects are only read through attributes (height, width, encoding, step,
is_bigendian, data, k, d, distortion_model, header.stamp), so test doubles work.
"""
import numpy as np

COLOR_ENCODINGS = ('rgb8', 'bgr8', 'rgba8', 'bgra8')
DEPTH_ENCODINGS = ('16UC1', 'mono16', '32FC1')


def _rows(msg, bytes_per_pixel):
    if msg.step < msg.width*bytes_per_pixel or len(msg.data) < msg.height*msg.step:
        raise ValueError(f'Image data/step too small for {msg.width}x{msg.height} {msg.encoding}')
    packed = np.frombuffer(bytes(msg.data), np.uint8, count=msg.height*msg.step).reshape(msg.height, msg.step)
    return packed[:, :msg.width*bytes_per_pixel]


def color_to_bgr(msg):
    if msg.encoding not in COLOR_ENCODINGS:
        raise ValueError(f'Unsupported colour encoding {msg.encoding!r}; expected one of {COLOR_ENCODINGS}')
    channels = 4 if msg.encoding.endswith('a8') else 3
    image = _rows(msg, channels).reshape(msg.height, msg.width, channels)
    if msg.encoding.startswith('rgb'):
        image = image[:, :, [2, 1, 0]]
    else:
        image = image[:, :, :3]
    return np.ascontiguousarray(image)


def depth_to_uint16(msg, depth_scale=0.001):
    """Return raw uint16 depth in units of ``depth_scale`` metres (RealSense: millimetres)."""
    if msg.encoding not in DEPTH_ENCODINGS:
        raise ValueError(f'Unsupported depth encoding {msg.encoding!r}; expected one of {DEPTH_ENCODINGS}')
    if msg.encoding == '32FC1':
        values = _rows(msg, 4).copy().view('>f4' if msg.is_bigendian else '<f4').reshape(msg.height, msg.width)
        metres = np.where(np.isfinite(values) & (values > 0), values, 0.)
        return np.clip(np.rint(metres/depth_scale), 0, 65534).astype(np.uint16)
    values = _rows(msg, 2).copy().view('>u2' if msg.is_bigendian else '<u2').reshape(msg.height, msg.width)
    return values.astype(np.uint16)


def calibration_from_camera_info(info, depth_scale=0.001):
    """Calibration dict for depth ALREADY aligned to colour (same intrinsics, identity extrinsic)."""
    k = [float(v) for v in info.k]
    coeffs = [float(v) for v in info.d]
    if len(k) != 9 or k[0] <= 0 or k[4] <= 0:
        raise ValueError('CameraInfo.k must hold a valid 3x3 intrinsic matrix')
    if any(c != 0 for c in coeffs):
        raise ValueError(f'Nonzero distortion {coeffs} ({info.distortion_model}) is not supported; '
                         'use the aligned/rectified RealSense stream')
    if not 0 < depth_scale < 1:
        raise ValueError('depth_scale must be in metres per unit, e.g. 0.001')
    fields = dict(width=int(info.width), height=int(info.height), fx=k[0], fy=k[4], ppx=k[2], ppy=k[5],
                  model='none', coeffs=[0.]*5)
    return dict(depth=dict(fields), color=dict(fields), scale=float(depth_scale),
                rotation=np.eye(3), translation=np.zeros(3), frame='color_optical',
                alignment='ros_aligned_depth_to_color')


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec)*1e-9


def bgr_image_fields(bgr):
    """Fields for a sensor_msgs/Image (caller sets header)."""
    bgr = np.ascontiguousarray(bgr, dtype=np.uint8)
    return dict(height=bgr.shape[0], width=bgr.shape[1], encoding='bgr8', is_bigendian=0,
                step=bgr.shape[1]*3, data=bgr.tobytes())
