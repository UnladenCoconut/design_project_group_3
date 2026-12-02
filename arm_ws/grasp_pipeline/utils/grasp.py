"""Grasp pose planning from one base-frame surface point. Pure maths, no I/O.

Pose ladder (all TCP positions in base, vertical_down orientation):
    hover    = surface + hover_clearance           inspection pose, camera looks down
    pregrasp = grasp   + pregrasp_offset
    grasp    = surface - insertion_depth           below the detected top surface
    retreat  = grasp   + retreat_offset
"""
import numpy as np

from utils.transforms import coords_to_mat, numeric, rigid, rot_xyz

POSE_NAMES = ('hover', 'pregrasp', 'grasp', 'retreat')


def tcp_to_flange_coords(tcp_base_m, rz_deg, T_flange_tcp, orientation=None):
    """TCP position (m) -> controller flange coords (mm, deg).

    orientation=None means vertical_down: flange rx=180, ry=0 (flange +Z and TCP approach
    axis point along base -Z), keeping rz. Otherwise orientation is [rx, ry, rz] to keep."""
    angles = np.array([180.0, 0.0, float(rz_deg)]) if orientation is None else numeric(orientation, (3,))
    flange = np.asarray(tcp_base_m, float) - rot_xyz(*angles) @ rigid(T_flange_tcp)[:3, 3]
    return np.r_[flange * 1000, angles]


def closing_axis_yaw_deg(quaternion_xyzw, T_base_color):
    """Detected closing axis (stable pose x, colour optical) -> its yaw in the base XY plane.
    Reported only: which TCP axis the jaws close along is not yet measured on the gripper."""
    from scipy.spatial.transform import Rotation
    x_cam = Rotation.from_quat(quaternion_xyzw).as_matrix()[:, 0]
    x_base = rigid(T_base_color)[:3, :3] @ x_cam
    if np.hypot(*x_base[:2]) < 1e-6:
        return None
    return float(np.degrees(np.arctan2(x_base[1], x_base[0])))


def plan_grasp(surface_base_m, current_coords, calibration, grasp_cfg):
    """Return all four TCP poses and the flange coords to command for each."""
    surface = numeric(surface_base_m, (3,))
    current = numeric(current_coords, (6,))
    up = np.array([0.0, 0.0, 1.0])
    grasp = surface - float(grasp_cfg['insertion_depth_m']) * up
    tcp = dict(
        hover=surface + float(grasp_cfg['hover_clearance_m']) * up,
        pregrasp=grasp + float(grasp_cfg['pregrasp_offset_m']) * up,
        grasp=grasp,
        retreat=grasp + float(grasp_cfg['retreat_offset_m']) * up,
    )
    min_z = grasp_cfg.get('min_tcp_z_mm')
    mode = grasp_cfg.get('orientation_mode', 'vertical_down')
    if mode not in ('vertical_down', 'preserve_current'):
        raise ValueError('orientation_mode must be vertical_down or preserve_current')
    orientation = None if mode == 'vertical_down' else current[3:]
    poses = {}
    for name in POSE_NAMES:
        p = tcp[name]
        if min_z is not None and p[2] * 1000 < float(min_z):
            raise ValueError(f'{name} TCP z {p[2]*1000:.1f} mm below min_tcp_z_mm {min_z}')
        flange = tcp_to_flange_coords(p, current[5], calibration.T_flange_tcp, orientation)
        poses[name] = dict(tcp_base_mm=(p * 1000).tolist(), target_flange_mm_deg=flange.tolist(),
                           travel_from_current_mm=float(np.linalg.norm(flange[:3] - current[:3])))
    return dict(surface_base_mm=(surface * 1000).tolist(), orientation_mode=mode, poses=poses,
                approach_axis='flange +Z / CAD TCP +Y along base -Z' if mode == 'vertical_down' else 'current')


def plan_from_camera_point(point_camera_m, current_coords, calibration, grasp_cfg):
    """Camera optical point seen at current_coords -> plan_grasp(...)."""
    surface = calibration.camera_point_to_base(numeric(point_camera_m, (3,)), coords_to_mat(current_coords))
    plan = plan_grasp(surface, current_coords, calibration, grasp_cfg)
    plan['point_camera_mm'] = (np.asarray(point_camera_m, float) * 1000).tolist()
    return plan


def check_travel(pose, max_translation_mm):
    if pose['travel_from_current_mm'] > max_translation_mm:
        raise ValueError(f"target travel {pose['travel_from_current_mm']:.1f} mm exceeds max_translation_mm {max_translation_mm}")
    return pose
