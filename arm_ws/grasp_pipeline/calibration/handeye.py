"""Load the pinned hand-eye result, nominal TCP and base-frame compensation."""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import numpy as np

from utils.transforms import rigid


@dataclass(frozen=True)
class Calibration:
    T_flange_color: np.ndarray      # metres; colour optical -> controller flange (assumed, see README)
    T_flange_tcp: np.ndarray        # metres; nominal CAD TCP -> flange
    compensation_m: np.ndarray      # base-frame offset added to detected points

    def camera_point_to_base(self, point_camera_m, T_base_flange):
        """Colour optical point (m) seen at flange pose T_base_flange -> base point (m)."""
        p = np.r_[np.asarray(point_camera_m, float), 1.0]
        return (rigid(T_base_flange) @ self.T_flange_color @ p)[:3] + self.compensation_m


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_calibration(cal_cfg, check_hashes=True):
    """cal_cfg is the `calibration` section of config/default.yaml."""
    if check_hashes:
        for key in ('handeye', 'cad'):
            if _sha256(cal_cfg[key + '_source']) != cal_cfg[key + '_sha256']:
                raise ValueError(f'{key} calibration source changed: {cal_cfg[key + "_source"]}')
    hand = json.loads(Path(cal_cfg['handeye_source']).read_text())
    comp = cal_cfg.get('hand_eye_compensation_mm') or {}
    return Calibration(
        T_flange_color=rigid(hand['T_flange_color_m']),
        T_flange_tcp=rigid(cal_cfg['T_flange_tcp_m']),
        compensation_m=np.array([float(comp.get(k, 0.0)) for k in 'xyz']) / 1000,
    )
