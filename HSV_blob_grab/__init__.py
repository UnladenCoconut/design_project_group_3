"""HSV blob grasp candidates: colour blob -> min-area rectangle -> closing direction (+ optional RGB-D pose).

Renamed from gripper_HSV. Outputs are VISUAL CANDIDATES in color_optical:
``grasp_pose_valid`` is always false; STABLE only means the candidate was
consistent over frames, not that the arm can execute it.
"""
from .geometry import minimum_rectangle
from .estimator import GripperHSV, TARGET_CLASSES
from .hsv import HSVSegmenter, HSV_CLASSES, HSV_PALETTE, DEFAULT_HSV_CONFIG

HSVBlobGrab = GripperHSV  # Preferred new name; GripperHSV kept for existing callers.
__all__ = ['minimum_rectangle', 'GripperHSV', 'HSVBlobGrab', 'HSVSegmenter', 'TARGET_CLASSES',
           'HSV_CLASSES', 'HSV_PALETTE', 'DEFAULT_HSV_CONFIG']
