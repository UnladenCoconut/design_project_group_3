"""Colour-only HSV blob segmentation used by HSV_blob_grab; independent of YOLO classes.

Moved from bins_detection/hsv.py. It no longer inherits the YOLO Segmenter: only the
2D colour segmentation (thresholds, morphology, connected components, area filter) is kept.
The old full-frame HSV + RGB-D localization mode (realsenseseg hsv:=true) was removed.
"""
import hashlib
from pathlib import Path
import time

import cv2
import numpy as np
import yaml

DEFAULT_HSV_CONFIG = Path(__file__).resolve().parent / 'config/hsv.yaml'
HSV_CLASSES = ['pink', 'purple', 'green', 'blue', 'red', 'orange', 'yellow']
# Explicit read compatibility for historical HSV configs, not a YOLO import.
LEGACY_HSV_CLASSES = ['blue', 'green_1', 'green_cylinder', 'pink', 'purple', 'red', 'yellow']
HSV_PALETTE = dict(pink=(180,105,255), purple=(200,65,160), green=(70,210,70),
                   blue=(255,100,30), red=(35,35,240), orange=(0,145,255), yellow=(0,235,255))
MIN_AREA_FRACTION = 0.002
MIN_COMPONENT_RATIO = 0.02


class HSVSegmenter:
    """HSV threshold + connected-component segmentation of a BGR image.

    v2 uses seven colours; v1 reads historical configs with a green-family union.
    Same-colour touching objects can merge. Confidence is always null.
    """

    def __init__(self, config=DEFAULT_HSV_CONFIG, *,
                 min_area_fraction=MIN_AREA_FRACTION, min_component_ratio=MIN_COMPONENT_RATIO):
        for name, value in (('min_area_fraction', min_area_fraction),
                            ('min_component_ratio', min_component_ratio)):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not np.isfinite(value) or not 0 <= value <= 1):
                raise ValueError(f'{name} must be finite and between 0 and 1')
        self.min_area_fraction = float(min_area_fraction)
        self.min_component_ratio = float(min_component_ratio)
        self.filter_report = {}
        self.config_path = Path(config).expanduser().resolve()
        content = self.config_path.read_bytes()
        self.config_sha256 = hashlib.sha256(content).hexdigest()
        settings = yaml.safe_load(content)
        if (not isinstance(settings, dict) or type(settings.get('version')) is not int
                or settings['version'] not in (1, 2) or settings.get('opencv_hsv') is not True):
            raise ValueError('Expected HSV config version 1 or 2 with opencv_hsv: true')
        self.schema_version = settings['version']
        self.class_labels = list(HSV_CLASSES if self.schema_version == 2 else LEGACY_HSV_CLASSES)
        self.groups = tuple((i,) for i in range(7)) if self.schema_version == 2 else ((0,), (1, 2), (3,), (4,), (5,), (6,))
        self.min_area = settings.get('min_area_px')
        kernel = settings.get('morphology_kernel')
        if type(self.min_area) is not int or self.min_area <= 0:
            raise ValueError('min_area_px must be a positive integer')
        if type(kernel) is not int or kernel < 1 or kernel > 31 or kernel % 2 != 1:
            raise ValueError('morphology_kernel must be odd, between 1 and 31')
        classes = settings.get('classes')
        if not isinstance(classes, list) or len(classes) != len(self.class_labels):
            raise ValueError('Expected seven HSV classes')
        self.classes = []
        for i, entry in enumerate(classes):
            if not isinstance(entry, dict) or type(entry.get('id')) is not int or entry['id'] != i or entry.get('label') != self.class_labels[i]:
                raise ValueError('HSV class IDs/labels must match the selected HSV schema order')
            ranges = entry.get('ranges')
            if not isinstance(ranges, list) or not ranges:
                raise ValueError('Each HSV class needs nonempty ranges')
            bounds = []
            for interval in ranges:
                if not isinstance(interval, dict):
                    raise ValueError('Expected HSV lower/upper mappings')
                low, high = interval.get('lower'), interval.get('upper')
                for value in (low, high):
                    if (not isinstance(value, list) or len(value) != 3
                            or any(type(v) is not int for v in value)):
                        raise ValueError('HSV bounds must be integer [H,S,V] triples')
                lo, hi = np.array(low), np.array(high)
                if np.any(lo < 0) or np.any(hi > [179, 255, 255]) or np.any(lo > hi):
                    raise ValueError('Invalid HSV bounds; split wrapped hue into two intervals')
                bounds.append((lo.astype(np.uint8), hi.astype(np.uint8)))
            self.classes.append(bounds)
        self.kernel = np.ones((kernel, kernel), np.uint8)

    def segment(self, bgr, colors=None):
        """Segment only the given HSV colour names (None = every colour in the config)."""
        return self._segment(bgr, colors)

    def _segment(self, bgr, colors=None):
        if colors is not None:
            unknown = set(colors) - set(self.class_labels)
            if unknown:
                raise ValueError(f'Unknown HSV colours {sorted(unknown)}; config has {self.class_labels}')
        if (bgr is None or bgr.dtype != np.uint8 or bgr.ndim != 3
                or bgr.shape[2] != 3 or min(bgr.shape[:2]) == 0):
            raise ValueError('Expected nonempty uint8 BGR image')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        occupied = np.zeros(bgr.shape[:2], dtype=bool)
        candidates = []
        minimum = max(self.min_area, int(np.ceil(occupied.size*self.min_area_fraction)))
        self.filter_report = dict(min_area_fraction=self.min_area_fraction,
                                  min_component_ratio=self.min_component_ratio,
                                  frame_min_area_px=minimum, rejected_components=0,
                                  group_min_area_px={})
        for group in self.groups:
            if colors is not None and not any(self.class_labels[c] in colors for c in group):
                continue  # Unselected colours are not computed and cannot claim pixels.
            member_masks = []
            for cls in group:
                member = np.zeros(bgr.shape[:2], dtype=np.uint8)
                for low, high in self.classes[cls]:
                    member |= cv2.inRange(hsv, low, high)
                member_masks.append(member)
            mask = np.bitwise_or.reduce(member_masks)
            mask[occupied] = 0
            if self.kernel.shape[0] > 1:
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
            mask[occupied] = 0
            occupied |= mask.astype(bool)
            count, labels, stats, centers = cv2.connectedComponentsWithStats(mask, connectivity=8)
            largest = int(stats[1:, cv2.CC_STAT_AREA].max()) if count > 1 else 0
            group_minimum = max(minimum, int(np.ceil(largest*self.min_component_ratio)))
            self.filter_report['group_min_area_px'][self.class_labels[group[0]]] = group_minimum
            for component in range(1, count):
                x, y, width, height, area = (int(v) for v in stats[component])
                if area < group_minimum:
                    self.filter_report['rejected_components'] += 1
                    continue
                component_mask = labels == component
                votes = [int(np.count_nonzero(member[component_mask])) for member in member_masks]
                cls = group[int(np.argmax(votes))]
                item = dict(instance_index=len(candidates), raw_class_id=cls,
                    raw_class_name=self.class_labels[cls], class_id=cls, label=self.class_labels[cls],
                    confidence=None, pixel_center_uv=centers[component].tolist(),
                    bbox_xyxy=[x, y, x+width, y+height], area_px=area,
                    mask=component_mask.astype(np.uint8))
                if len(group) > 1:
                    item.update(color_group='green', class_ambiguous=True,
                                class_candidates=[self.class_labels[c] for c in group])
                candidates.append(item)
        return candidates
