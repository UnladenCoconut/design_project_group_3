"""Colour blob -> minimum rectangle -> closing direction (+ optional RGB-D candidate pose).

Target classes (what the YAML ``colors`` list selects):

    red, pink, orange, blue, purple      one HSV colour each
    green_cylinder, green_cuboid         same HSV green; split by top-view shape

Shape is decided per blob from the minimum-area rectangle:

    bar     long/short >= min_aspect_ratio      close across the short side  (180 deg symmetric)
    square  otherwise, fill >= square_fill      close across either side    (90 deg symmetric)
    round   otherwise                           any diameter                 (no preferred angle)

fill = blob area / rectangle area: about 1.0 for a square top, pi/4 = 0.785 for a circle.
Green bar/square -> green_cuboid, green round -> green_cylinder. This needs a near top-down
view; from an oblique view both green objects look like an upright rectangle.

Outputs are camera-frame VISUAL CANDIDATES; grasp_pose_valid is always false.
"""
import time

import numpy as np

from .hsv import HSVSegmenter, DEFAULT_HSV_CONFIG, HSV_CLASSES
from .geometry import minimum_rectangle
from .depth import enrich
from .selection import suppress, render

TARGET_CLASSES = ['red', 'pink', 'orange', 'blue', 'purple', 'green_cylinder', 'green_cuboid']
TARGET_COLOR = {name: name for name in TARGET_CLASSES}
TARGET_COLOR.update(green_cylinder='green', green_cuboid='green')
# Accepted but not part of 'all': yellow (axis unresolved) and old green names.
EXTRA_TARGETS = {'yellow': 'yellow', 'green': 'green', 'green_1': 'green'}
SHAPE_SYMMETRY_DEG = dict(bar=180., square=90., round=0.)


def resolve_targets(colors=None, label=None):
    """Return (sorted target names, HSV colour names to segment, label echo for the report)."""
    if label is not None:
        echo = label
    elif colors is None or list(colors) == ['all'] or colors == 'all':
        echo = 'all'
    else:
        echo = 'custom'
    if colors is None:
        colors = ['all'] if label in (None, 'all') else [label]
    if isinstance(colors, str):
        colors = [colors]
    colors = [str(c) for c in colors]
    if not colors:
        raise ValueError('colors must name at least one target, or [all]')
    targets = []
    for name in colors:
        if name == 'all':
            targets.extend(TARGET_CLASSES)
        elif name in EXTRA_TARGETS:
            targets.extend(['green_cylinder', 'green_cuboid'] if EXTRA_TARGETS[name] == 'green'
                           and name != 'yellow' else [name])
        elif name in TARGET_COLOR:
            targets.append(name)
        else:
            raise ValueError(f'Unknown colour/target {name!r}; use {TARGET_CLASSES + ["all"]}')
    targets = [t for t in TARGET_CLASSES + ['yellow'] if t in set(targets)]
    hsv_colors = sorted({TARGET_COLOR.get(t, t) for t in targets})
    return targets, hsv_colors, echo


def classify_shape(mask, rectangle, min_aspect_ratio, square_fill_ratio):
    area = float(np.count_nonzero(mask))
    fill = min(1., area / max(1., rectangle['short_side_px'] * rectangle['long_side_px']))
    if rectangle['aspect_ratio'] >= min_aspect_ratio:
        shape = 'bar'
    elif fill >= square_fill_ratio:
        shape = 'square'
    else:
        shape = 'round'
    return shape, fill


class GripperHSV:
    """HSV blob grasp-candidate estimator (no camera or arm I/O).

    process() expects an original BGR image, not a coloured overlay. ROI bounds use
    full-image [x0,y0,x1,y1] with exclusive upper bounds. All matching blobs are
    returned; nothing is silently chosen as "the" target.
    """

    def __init__(self, config=DEFAULT_HSV_CONFIG, *, min_aspect_ratio=1.1, square_fill_ratio=0.88,
                 min_area_fraction=0.002, min_component_ratio=0.02, min_quality=0.5, overlap_iou=0.):
        if (isinstance(min_aspect_ratio, bool) or not isinstance(min_aspect_ratio, (int, float))
                or not np.isfinite(min_aspect_ratio) or min_aspect_ratio <= 1):
            raise ValueError('min_aspect_ratio must be finite and greater than 1')
        self.min_aspect_ratio = float(min_aspect_ratio)
        if (isinstance(square_fill_ratio, bool) or not np.isfinite(square_fill_ratio)
                or not np.pi/4 < square_fill_ratio < 1):
            raise ValueError('square_fill_ratio must be between pi/4 (circle) and 1 (square)')
        self.square_fill_ratio = float(square_fill_ratio)
        if isinstance(min_quality, bool) or not np.isfinite(min_quality) or not 0 <= min_quality <= 1:
            raise ValueError('min_quality must be finite in [0,1]')
        self.min_quality = min_quality
        if isinstance(overlap_iou, bool) or not np.isfinite(overlap_iou) or not 0 <= overlap_iou <= 1:
            raise ValueError('overlap_iou must be finite in [0,1]')
        self.overlap_iou = overlap_iou
        self.segmenter = HSVSegmenter(config, min_area_fraction=min_area_fraction,
                                      min_component_ratio=min_component_ratio)
        missing = {TARGET_COLOR[t] for t in TARGET_CLASSES} - set(self.segmenter.class_labels)
        if missing:
            raise ValueError(f'HSV config lacks colours {sorted(missing)}')

    def process(self, bgr, *, colors=None, label=None, roi=None, depth=None, calibration=None):
        """Return (JSON-safe report, full-size masks, overlay).

        ``colors`` is a list of target classes (or ['all']); ``label`` is the older
        single-name form kept for existing callers.
        """
        started = time.perf_counter()
        if bgr is None or bgr.dtype != np.uint8 or bgr.ndim != 3 or bgr.shape[2] != 3 or min(bgr.shape[:2]) == 0:
            raise ValueError('Expected nonempty uint8 BGR image')
        if label is not None and label != 'all' and label not in TARGET_COLOR and label not in EXTRA_TARGETS:
            raise ValueError('label must be all or a target class')
        targets, hsv_colors, echo = resolve_targets(colors, label)
        height, width = bgr.shape[:2]
        if roi is None:
            roi = [0, 0, width, height]
        if (not isinstance(roi, (list, tuple)) or len(roi) != 4
                or any(type(v) is not int for v in roi)):
            raise ValueError('ROI must contain four integers [x0,y0,x1,y1]')
        x0, y0, x1, y1 = roi
        if not (0 <= x0 < x1 <= width and 0 <= y0 < y1 <= height):
            raise ValueError('ROI must be nonempty and inside the image')
        raw = self.segmenter.segment(bgr[y0:y1, x0:x1], hsv_colors)
        report = dict(schema_version=2, segmentation_backend='HSV_blob_grab',
                      hsv_config=str(self.segmenter.config_path),
                      hsv_config_sha256=self.segmenter.config_sha256,
                      target_label=echo, target_classes=targets, hsv_colors=hsv_colors,
                      canonical_target_label=echo, roi_xyxy=list(roi), units='px',
                      coordinate_frame='full_image_uv', axes='u right; v down',
                      angle_convention='clockwise from image +u; modulo the shape symmetry',
                      observation_assumption='near_top_down_not_verified',
                      min_aspect_ratio=self.min_aspect_ratio, square_fill_ratio=self.square_fill_ratio,
                      grasp_pose_valid=False,
                      hsv_component_filter=dict(self.segmenter.filter_report), instances=[])
        masks = []
        for candidate in raw:
            color = 'green' if candidate['label'] in ('green_1', 'green_cylinder') else candidate['label']
            local_mask = candidate['mask']
            mask = np.zeros((height, width), np.uint8)
            mask[y0:y1, x0:x1] = local_mask*255
            rectangle = minimum_rectangle(mask)
            if not rectangle['valid']:
                continue
            shape, fill = classify_shape(mask, rectangle, self.min_aspect_ratio, self.square_fill_ratio)
            target = (('green_cuboid' if shape in ('bar', 'square') else 'green_cylinder')
                      if color == 'green' else color)
            if target not in targets:
                continue
            bx0, by0, bx1, by1 = candidate['bbox_xyxy']
            touches = bx0 == 0 or by0 == 0 or bx1 == x1-x0 or by1 == y1-y0
            rectangle.update(short_axis_stable=shape == 'bar', touches_roi_border=touches)
            reasons = []
            if touches:
                reasons.append('component_touches_roi_border')
            if target == 'yellow':
                reasons.append('yellow_cylinder_axis_unresolved')
            item = {key: value for key, value in candidate.items() if key != 'mask'}
            item.update(instance_index=len(masks), label=target, color=color,
                        target_label=target if echo in ('all', 'custom') else echo,
                        shape=shape, fill_ratio=fill, symmetry_deg=SHAPE_SYMMETRY_DEG[shape],
                        mask_path=f'masks/{len(masks):03d}.png',
                        pixel_center_uv=[candidate['pixel_center_uv'][0]+x0,
                                         candidate['pixel_center_uv'][1]+y0],
                        bbox_xyxy=[bx0+x0, by0+y0, bx1+x0, by1+y0],
                        minimum_rectangle=rectangle,
                        closing_direction=dict(available=not reasons, candidate_only=True,
                            reasons=reasons, symmetry_deg=SHAPE_SYMMETRY_DEG[shape],
                            angle_deg=None if reasons else rectangle['short_axis_angle_deg'],
                            unit_uv=None if reasons else rectangle['short_axis_unit_uv']))
            item.pop('class_ambiguous', None); item.pop('class_candidates', None); item.pop('color_group', None)
            report['instances'].append(item)
            masks.append(mask)

        report.update(candidate_count=len(masks), selection_required=len(masks) > 1,
                      reason=None if masks else 'no_matching_hsv_component',
                      processing_ms=(time.perf_counter()-started)*1000)
        enrich(report, masks, depth, calibration, self.min_quality, bgr.shape[:2])
        masks = suppress(report, masks, self.overlap_iou)
        report.update(candidate_count=len(masks), selection_required=len(masks) > 1,
                      candidate_pose_count=sum(i['candidate_pose']['valid'] for i in report['instances']),
                      processing_ms=(time.perf_counter()-started)*1000)
        overlay = render(bgr, report)
        return report, masks, overlay
