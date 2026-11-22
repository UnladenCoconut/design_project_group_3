"""Camera access, intrinsics/extrinsics and calibration tools for visual_component.

This package is the single owner of camera geometry:
- camera:       RealSense SDK capture, depth aligned to colour (no window, no saving)
- geometry:     calibration JSON loading, native depth -> colour projection, mask surface point
- recording:    read-only SDK .db3 playback paired <= 20 ms (optional Zstd)
- checkerboard: 9x6 / 25 mm checkerboard PnP pose
- transforms:   frame-labelled rigid transforms
- handeye:      archived T_flange_color (offline candidate, refused unless explicitly allowed)
- config/params.yaml: camera identity, intrinsics file, board size, hand-eye file + deployed flag

Importing this package never opens a camera and never imports torch/ultralytics.
"""
from pathlib import Path

import yaml

from .camera import RealSenseCamera, RGBDFrame
from .geometry import load_calibration, project_depth, localize_mask
from .transforms import RigidTransform
from .handeye import load_handeye

PACKAGE_DIR = Path(__file__).resolve().parent
WORKSPACE = PACKAGE_DIR.parent
DATA = PACKAGE_DIR / 'data'
PARAMS_FILE = PACKAGE_DIR / 'config' / 'params.yaml'


def load_params(path=PARAMS_FILE):
    """Return RGBD_calibration parameters with *_file entries as absolute Paths."""
    document = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    values = dict(document['RGBD_calibration'])
    for key, value in values.items():
        if key.endswith('_file'):
            value = Path(value).expanduser()
            values[key] = value if value.is_absolute() else WORKSPACE / value
    values['checkerboard_pattern'] = (int(values['checkerboard_cols']), int(values['checkerboard_rows']))
    return values


def load_deployed_handeye(params=None):
    """Return the hand-eye transform only if params.yaml marks it deployed."""
    params = load_params() if params is None else params
    return load_handeye(params['handeye_file'], allow_undeployed=bool(params['handeye_deployed']))


_PARAMS = load_params()
FINAL_CAMERA_SERIAL = str(_PARAMS['camera_serial'])
FINAL_CAMERA_CALIBRATION = _PARAMS['intrinsics_file']

__all__ = ['RealSenseCamera', 'RGBDFrame', 'load_calibration', 'project_depth', 'localize_mask',
           'RigidTransform', 'load_handeye', 'load_params', 'load_deployed_handeye',
           'DATA', 'FINAL_CAMERA_SERIAL', 'FINAL_CAMERA_CALIBRATION']
