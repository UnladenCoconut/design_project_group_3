"""Legacy target source: one fixed pixel + SDK-aligned depth (opens the camera itself)."""
import numpy as np

from utils.transforms import backproject


def point_from_depth(depth, cal, pixel, radius_px):
    """SDK-aligned uint16 depth + fixed pixel -> colour optical point (m)."""
    if cal.get('alignment') != 'sdk_depth_to_color' or depth.dtype != np.uint16:
        raise ValueError('requires SDK-aligned uint16 depth')
    intr = cal['depth']
    u, v = pixel
    r = radius_px
    if depth.shape != (intr['height'], intr['width']) or not (r <= u < depth.shape[1] - r and r <= v < depth.shape[0] - r):
        raise ValueError('invalid image/pixel')
    patch = depth[v - r:v + r + 1, u - r:u + r + 1]
    valid = patch[(patch > 0) & (patch < 65535)]
    if len(valid) < patch.size * .5:
        raise ValueError('insufficient valid target depth')
    z = float(np.median(valid)) * float(cal['scale'])
    if not .1 < z < .7 or np.ptp(valid) * cal['scale'] > .03:
        raise ValueError('invalid or discontinuous target depth')
    return backproject(u, v, z, intr['fx'], intr['fy'], intr['ppx'], intr['ppy']), dict(depth_m=z, valid_pixels=int(len(valid)))


def capture_point(visual_root, camera_cfg, target_cfg, out_dir=None):
    """Open the D435 via RGBD_calibration, return (point_camera_m, info). Camera driver must be stopped."""
    import sys
    import time
    import cv2
    sys.path.insert(0, visual_root)
    from RGBD_calibration.camera import RealSenseCamera
    with RealSenseCamera(serial=camera_cfg['serial']) as camera:
        for _ in range(45):
            camera.read()
        frame = camera.read()
    if frame.metadata['device_serial'] != camera_cfg['serial']:
        raise ValueError('wrong camera')
    point, info = point_from_depth(frame.depth, frame.calibration, target_cfg['fixed_pixel'], camera_cfg['depth_radius_px'])
    info.update(camera_metadata=frame.metadata, capture_local_ns=time.time_ns())
    if out_dir is not None:
        u, v = target_cfg['fixed_pixel']
        view = frame.bgr.copy()
        cv2.rectangle(view, (u - 4, v - 4), (u + 4, v + 4), (0, 255, 255), 1)
        cv2.imwrite(str(out_dir / 'rgb.png'), frame.bgr)
        cv2.imwrite(str(out_dir / 'depth.png'), frame.depth)
        cv2.imwrite(str(out_dir / 'selected.png'), view)
    return point, info
