"""One frame in, poses out: estimator + stabilizer + output message content (no ROS).

The ROS node only converts messages and publishes what ``BlobGrabPipeline.step``
returns, so the behaviour can be tested offline with recorded RGB-D frames.
"""
import json

from .estimator import GripperHSV
from .stabilizer import GraspStabilizer

ESTIMATOR_KEYS = ('min_aspect_ratio', 'square_fill_ratio', 'min_quality', 'overlap_iou')
STABILIZER_KEYS = ('window_s', 'min_samples', 'min_span_ratio', 'max_gap_s', 'association_px',
                   'max_position_std_m', 'max_angle_std_deg', 'outlier_position_m',
                   'outlier_angle_deg', 'min_inlier_ratio')


def _round(values, digits=5):
    return None if values is None else [round(float(v), digits) for v in values]


class BlobGrabPipeline:
    def __init__(self, hsv_config, colors=('all',), roi=None, **settings):
        unknown = set(settings) - set(ESTIMATOR_KEYS) - set(STABILIZER_KEYS)
        if unknown:
            raise ValueError(f'Unknown pipeline settings {sorted(unknown)}')
        self.colors = list(colors)
        self.roi = roi
        self.estimator = GripperHSV(hsv_config, **{k: settings[k] for k in ESTIMATOR_KEYS if k in settings})
        self.stabilizer = GraspStabilizer(**{k: settings[k] for k in STABILIZER_KEYS if k in settings})
        # Validate the colour list once at start-up, not on the first frame.
        from .estimator import resolve_targets
        self.targets = resolve_targets(self.colors)[0]

    def step(self, bgr, depth, calibration, stamp_s, frame_id):
        """Return dict(report, overlay, candidates, stable, detections_json)."""
        report, _, _ = self.estimator.process(bgr, colors=self.colors, roi=self.roi,
                                              depth=depth, calibration=calibration)
        self.stabilizer.update(report, timestamp_s=stamp_s)
        from .selection import render
        overlay = render(bgr, report)  # Re-render so labels show the stabilized state.
        objects, candidates, stable = [], [], []
        for item in report['instances']:
            raw, locked, temporal = item['candidate_pose'], item['stable_pose'], item['temporal']
            if raw['valid']:
                candidates.append((item['track_id'], item['label'], raw['position_m'], raw['quaternion_xyzw']))
            if locked['valid']:
                stable.append((item['track_id'], temporal['label'], locked['position_m'], locked['quaternion_xyzw']))
            objects.append(dict(
                track_id=item['track_id'], label=temporal['label'], frame_label=item['label'],
                color=item.get('color'), shape=temporal['shape'], symmetry_deg=temporal['symmetry_deg'],
                status=temporal['status'], reason=temporal['reason'],
                samples=temporal['samples'], span_s=round(temporal['span_s'], 3),
                position_std_m=temporal.get('position_std_m'), angle_std_deg=temporal.get('angle_std_deg'),
                stable=dict(valid=locked['valid'], position_m=_round(locked['position_m']),
                            quaternion_xyzw=_round(locked['quaternion_xyzw']),
                            depth_m=locked['depth_m'], distance_m=locked['distance_m'],
                            jaw_opening_m=locked['jaw_opening_m']),
                current=dict(valid=raw['valid'], reason=raw['reason'], position_m=_round(raw['position_m']),
                             quaternion_xyzw=_round(raw['quaternion_xyzw']),
                             depth_m=None if raw['position_m'] is None else round(float(raw['position_m'][2]), 5),
                             jaw_opening_m=raw['jaw_opening_m'], quality=round(item['quality']['score'], 3)),
                pixel_center_uv=_round(item['minimum_rectangle']['center_uv'], 1),
                bbox_xyxy=item['bbox_xyxy'],
                closing_angle_deg=item['closing_direction']['angle_deg'],
                closing_available=item['closing_direction']['available'],
                closing_reasons=item['closing_direction']['reasons']))
        detections = dict(stamp_s=stamp_s, frame_id=frame_id, units='m',
                          axes='x=closing along drawn mid-line; z=surface normal toward camera',
                          note='camera optical frame visual candidates; not robot commands',
                          target_classes=self.targets, objects=objects,
                          stable_order=[t for t, *_ in stable], candidate_order=[t for t, *_ in candidates])
        return dict(report=report, overlay=overlay, candidates=candidates, stable=stable,
                    detections_json=json.dumps(detections, allow_nan=False))
