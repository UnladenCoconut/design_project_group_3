"""YOLO block instance segmentation and camera-frame visible-surface XYZ.

Output frame is color_optical (metres; x right, y down, z forward).
``localization.xyz_m`` is a supported visible-surface point, NOT the object
centre and NOT a grasp pose; ``grasp`` is a placeholder that is always invalid.
"""
from .segment import Segmenter, CLASSES, RAW_CLASSES
from RGBD_calibration import RealSenseCamera, RGBDFrame, load_calibration

OfflineSegmenter = Segmenter  # Native recorded-PNG regression entry point.
__all__ = ['Segmenter', 'OfflineSegmenter', 'CLASSES', 'RAW_CLASSES',
           'RealSenseCamera', 'RGBDFrame', 'load_calibration']
