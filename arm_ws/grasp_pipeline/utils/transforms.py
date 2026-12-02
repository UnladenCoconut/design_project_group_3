"""Frame helpers. Controller coords are pymycobot [x,y,z mm, rx,ry,rz deg], R = Rz @ Ry @ Rx."""
import numpy as np
from scipy.spatial.transform import Rotation


def numeric(value, shape):
    a = np.asarray(value)
    if a.shape != shape or a.dtype.kind not in 'fiu' or not np.isfinite(a).all():
        raise ValueError(f'expected finite numeric shape {shape}')
    return a.astype(float)


def rigid(value):
    a = numeric(value, (4, 4))
    r = a[:3, :3]
    if not (np.allclose(a[3], [0, 0, 0, 1], atol=1e-10, rtol=0)
            and np.allclose(r.T @ r, np.eye(3), atol=1e-7, rtol=0) and abs(np.linalg.det(r) - 1) < 1e-7):
        raise ValueError('expected rigid transform')
    return a


def rot_xyz(rx, ry, rz):
    """Controller orientation (deg) -> 3x3 rotation."""
    return Rotation.from_euler('xyz', [rx, ry, rz], degrees=True).as_matrix()


def coords_to_mat(coords):
    """Controller coords (mm, deg) -> T_base_flange in metres."""
    c = numeric(coords, (6,))
    t = np.eye(4)
    t[:3, :3] = rot_xyz(*c[3:])
    t[:3, 3] = c[:3] / 1000
    return t


def mat_to_coords(t):
    """T_base_flange in metres -> controller coords (mm, deg)."""
    t = rigid(t)
    return np.r_[t[:3, 3] * 1000, Rotation.from_matrix(t[:3, :3]).as_euler('xyz', degrees=True)]


def backproject(u, v, depth_m, fx, fy, cx, cy):
    """Pixel + depth -> point in the colour optical frame (m)."""
    if not np.isfinite([u, v, depth_m, fx, fy, cx, cy]).all() or depth_m <= 0 or min(fx, fy) <= 0:
        raise ValueError('expected positive depth/focal lengths and finite pixel/intrinsics')
    return np.array([(u - cx) * depth_m / fx, (v - cy) * depth_m / fy, depth_m])
