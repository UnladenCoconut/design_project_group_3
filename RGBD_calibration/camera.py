"""Optional pyrealsense2 adapter. Importing this module never opens a camera."""
from dataclasses import dataclass
from pathlib import Path
import importlib

import numpy as np


@dataclass
class RGBDFrame:
    bgr: np.ndarray
    depth: np.ndarray
    calibration: dict
    metadata: dict


def camera_owners():
    """Best-effort Linux preflight; conservatively includes all video nodes."""
    usb_nodes = set()
    for device in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if 'realsense' in (device / 'product').read_text().lower():
                bus, dev = int((device/'busnum').read_text()), int((device/'devnum').read_text())
                usb_nodes.add(f'/dev/bus/usb/{bus:03d}/{dev:03d}')
        except (OSError, ValueError):
            continue
    owners = []
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            for fd in (proc / 'fd').iterdir():
                target = str(fd.resolve())
                if target.startswith('/dev/video') or target in usb_nodes:
                    owners.append(dict(pid=int(proc.name), device=target))
        except (OSError, PermissionError):
            continue
    return owners


class RealSenseCamera:
    """Context-managed synchronized frames, aligned through the SDK to color."""

    def __init__(self, width=640, height=480, fps=30, serial=None, timeout_ms=5000, sdk=None, depth=True):
        self.width, self.height, self.fps = width, height, fps
        self.serial, self.timeout_ms = serial, timeout_ms
        self.sdk, self.pipeline = sdk, None
        self.depth_enabled=depth

    def __enter__(self):
        owners = camera_owners()
        if owners:
            raise RuntimeError(f'Camera device already open; close its owner first: {owners}')
        if self.sdk is None:
            try:
                self.sdk = importlib.import_module('pyrealsense2')
            except ImportError as error:
                raise RuntimeError('pyrealsense2 is not available in this Python environment') from error
        rs = self.sdk
        devices = list(rs.context().query_devices())
        if not devices:
            raise RuntimeError('No RealSense device detected')
        config = rs.config()
        if self.serial:
            config.enable_device(self.serial)
        if self.depth_enabled:
            config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
        config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        self.pipeline = rs.pipeline()
        profile = self.pipeline.start(config)
        try:
            self.scale = profile.get_device().first_depth_sensor().get_depth_scale() if self.depth_enabled else None
            self.device_serial = profile.get_device().get_info(rs.camera_info.serial_number)
            self.align = rs.align(rs.stream.color) if self.depth_enabled else None
        except Exception:
            self.pipeline.stop()
            self.pipeline = None
            raise
        return self

    def read(self):
        if self.pipeline is None:
            raise RuntimeError('Open RealSenseCamera with a with-block before read()')
        frames = self.pipeline.wait_for_frames(self.timeout_ms)
        if not self.depth_enabled:
            color=frames.get_color_frame()
            if not color: raise RuntimeError('SDK returned no color frame')
            return RGBDFrame(np.asanyarray(color.get_data()).copy(),None,None,
                dict(device_serial=self.device_serial,color_frame_number=color.get_frame_number(),
                     color_timestamp_ms=color.get_timestamp(),depth_enabled=False))
        frames = self.align.process(frames)
        color, depth = frames.get_color_frame(), frames.get_depth_frame()
        if not color or not depth:
            raise RuntimeError('SDK returned an incomplete aligned frameset')
        # Always use the RETURNED aligned-depth profile, not requested dimensions
        # or the native depth profile captured before rs.align.
        intr = depth.profile.as_video_stream_profile().get_intrinsics()
        model=str(getattr(intr,'model','none')).split('.')[-1]
        if (model not in ('none','brown_conrady','inverse_brown_conrady','modified_brown_conrady')
                or any(float(value) != 0 for value in intr.coeffs)):
            raise ValueError('Nonzero aligned-profile distortion is not supported by the pinhole core')
        fields = dict(width=intr.width, height=intr.height, fx=intr.fx, fy=intr.fy,
                      ppx=intr.ppx, ppy=intr.ppy,model=model,coeffs=list(intr.coeffs))
        calibration = dict(depth=fields.copy(), color=fields.copy(), scale=float(self.scale),
                           rotation=np.eye(3), translation=np.zeros(3), frame='color_optical',
                           alignment='sdk_depth_to_color')
        return RGBDFrame(np.asanyarray(color.get_data()).copy(), np.asanyarray(depth.get_data()).copy(),
                         calibration, dict(device_serial=self.device_serial,
                         color_frame_number=color.get_frame_number(), depth_frame_number=depth.get_frame_number(),
                         color_timestamp_ms=color.get_timestamp(), depth_timestamp_ms=depth.get_timestamp()))

    def __exit__(self, exc_type, exc, tb):
        if self.pipeline is not None:
            self.pipeline.stop()
            self.pipeline = None
