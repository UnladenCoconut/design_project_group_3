"""Camera-frame parallel-jaw, table-normal grasp estimation extension point.

No grasp algorithm is implemented yet. Never substitute a visible-surface
localization point or the camera Z axis for a computed grasp pose.
Future grasp axes: +Z approach (toward object), +X jaw closing, +Y = Z cross X.
The grasp origin is a configured finger reference, not necessarily the arm TCP.
"""
import numpy as np


class GraspEstimator:
    """Independent of YOLO, camera I/O, ROS and arm control.

    Input points_m: retained object surface points, shape (N, 3), in frame_id.
    Future implementation needs table normal in this same frame, gripper
    dimensions, insertion depth, clearance and a pregrasp offset. These are
    intentionally not guessed or assigned hardware defaults in this scaffold.
    """

    def estimate(self, points_m, *, frame_id='color_optical'):
        """Return a JSON-safe candidate schema; currently always invalid.

        orientation_xyzw will rotate vectors from grasp_frame_id into frame_id.
        Position and pregrasp position use metres in frame_id. A future valid
        candidate still requires separate collision and reachability checks.
        """
        points = np.asarray(points_m, dtype=float)
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            raise ValueError('Expected finite (N, 3) points_m')
        if not isinstance(frame_id, str) or not frame_id.strip():
            raise ValueError('Expected nonempty frame_id')
        return dict(valid=False,
                    reason='no_supported_surface_points' if len(points) == 0 else 'grasp_estimation_not_implemented',
                    frame_id=frame_id, grasp_frame_id='grasp', units='m',
                    method='parallel_jaw_tabletop_vertical',
                    position_m=None, orientation_xyzw=None,
                    pregrasp_position_m=None, opening_width_m=None)
