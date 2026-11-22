"""Frame-labelled rigid-transform utilities; no calibration or arm execution.

T_target_source maps source coordinates into target coordinates using column
vectors and metre translations. Compose T_base_camera with T_camera_grasp to
obtain T_base_grasp. Extrinsics must be provided, never inferred as identity.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True, eq=False)
class RigidTransform:
    """A finite proper 4x4 rigid transform with explicit frame direction."""

    target_frame: str
    source_frame: str
    matrix: np.ndarray

    def __post_init__(self):
        for frame in (self.target_frame, self.source_frame):
            if not isinstance(frame, str) or not frame.strip():
                raise ValueError('Expected nonempty frame names')
        matrix = np.array(self.matrix, dtype=float, copy=True)
        if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
            raise ValueError('Expected finite 4x4 transform')
        rotation = matrix[:3, :3]
        if (not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-8, rtol=0)
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
                or not np.isclose(np.linalg.det(rotation), 1., atol=1e-6, rtol=0)):
            raise ValueError('Expected proper rigid transform (rotation in SO(3))')
        matrix.setflags(write=False)
        object.__setattr__(self, 'matrix', matrix)

    def inverse(self):
        """Return T_source_target without changing the original transform."""
        matrix = np.eye(4)
        matrix[:3, :3] = self.matrix[:3, :3].T
        matrix[:3, 3] = -matrix[:3, :3] @ self.matrix[:3, 3]
        return RigidTransform(self.source_frame, self.target_frame, matrix)

    def compose(self, other):
        """Return self @ other, requiring the intermediate frames to match."""
        if not isinstance(other, RigidTransform):
            raise TypeError('Expected RigidTransform')
        if self.source_frame != other.target_frame:
            raise ValueError('Cannot compose transforms: intermediate frame mismatch')
        return RigidTransform(self.target_frame, other.source_frame,
                              self.matrix @ other.matrix)
