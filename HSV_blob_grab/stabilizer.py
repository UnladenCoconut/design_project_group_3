"""Time-window grasp-pose stabilizer for the ROS node (works at low rates such as 5 Hz).

Each blob is tracked by colour and image position. For every track the last
``window_s`` seconds of valid camera-frame candidates are kept, and the track
becomes LOCKED only when

    * the samples span at least ``min_span_ratio * window_s`` seconds,
    * there are at least ``min_samples`` of them,
    * after rejecting outliers, position spread <= ``max_position_std_m`` and
      closing-axis spread <= ``max_angle_std_deg``, with >= ``min_inlier_ratio`` inliers,
    * and the latest valid sample is not older than ``max_gap_s``.

The LOCKED pose is a robust average: median position, mean surface normal, and a
circular mean of the closing axis that respects the shape symmetry
(bar 180 deg, square 90 deg, round = no preferred axis). The closing axis therefore
stays along the drawn mid-line instead of flipping between equivalent edges.
If the object moves, the spread grows (UNSTABLE) until old samples age out.

All poses stay in the camera optical frame; nothing here is a robot command.
"""
from collections import Counter, deque

import numpy as np

from .depth import matrix_quaternion

STATUSES = ('COLLECTING', 'LOCKED', 'UNSTABLE', 'NO_POSE')


def _positive_finite(name, value):
    if isinstance(value, bool) or not np.isfinite(value) or value <= 0:
        raise ValueError(f'{name} must be positive and finite')
    return float(value)


def _basis(normal):
    """Two in-plane unit vectors; e1 follows the camera +x axis where possible."""
    reference = np.array([1., 0., 0.])
    e1 = reference - normal*(reference @ normal)
    if np.linalg.norm(e1) < 1e-6:
        reference = np.array([0., 1., 0.])
        e1 = reference - normal*(reference @ normal)
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(normal, e1)


def _wrap(angle):
    return (angle + np.pi) % (2*np.pi) - np.pi


class GraspStabilizer:
    def __init__(self, window_s=5.0, min_samples=15, min_span_ratio=0.8, max_gap_s=1.0,
                 association_px=60., max_position_std_m=0.003, max_angle_std_deg=3.0,
                 outlier_position_m=0.01, outlier_angle_deg=10., min_inlier_ratio=0.7):
        self.window_s = _positive_finite('window_s', window_s)
        if type(min_samples) is not int or min_samples < 3:
            raise ValueError('min_samples must be an integer >= 3')
        self.min_samples = min_samples
        if isinstance(min_span_ratio, bool) or not 0 < min_span_ratio <= 1:
            raise ValueError('min_span_ratio must be in (0, 1]')
        self.min_span_ratio = float(min_span_ratio)
        self.max_gap_s = _positive_finite('max_gap_s', max_gap_s)
        self.association_px = _positive_finite('association_px', association_px)
        self.max_position_std_m = _positive_finite('max_position_std_m', max_position_std_m)
        self.max_angle_std_rad = np.radians(_positive_finite('max_angle_std_deg', max_angle_std_deg))
        self.outlier_position_m = _positive_finite('outlier_position_m', outlier_position_m)
        self.outlier_angle_rad = np.radians(_positive_finite('outlier_angle_deg', outlier_angle_deg))
        if isinstance(min_inlier_ratio, bool) or not 0 < min_inlier_ratio <= 1:
            raise ValueError('min_inlier_ratio must be in (0, 1]')
        self.min_inlier_ratio = float(min_inlier_ratio)
        self.tracks = {}
        self.next_id = 1
        self.last_time = None

    def reset(self):
        self.tracks.clear()
        self.last_time = None

    # ------------------------------------------------------------------ update
    def update(self, report, *, timestamp_s):
        """Annotate report instances with track_id/stable_pose/temporal; return track summaries."""
        if not np.isfinite(timestamp_s):
            raise ValueError('Finite timestamp required')
        if self.last_time is not None and timestamp_s < self.last_time:
            self.reset()  # Time went backwards (e.g. bag restarted): start over.
        self.last_time = timestamp_s
        for tid in [t for t, track in self.tracks.items() if timestamp_s - track['last_seen'] > self.max_gap_s]:
            del self.tracks[tid]
        instances = report['instances']
        pairs = []
        for i, item in enumerate(instances):
            center = np.array(item['minimum_rectangle']['center_uv'])
            for tid, track in self.tracks.items():
                if track['color'] != item.get('color', item['label']):
                    continue
                distance = float(np.linalg.norm(center - track['center']))
                if distance <= self.association_px:
                    pairs.append((distance, tid, i))
        assigned, used = {}, set()
        for _, tid, i in sorted(pairs):
            if tid not in used and i not in assigned:
                assigned[i] = tid
                used.add(tid)
        for i, item in enumerate(instances):
            tid = assigned.get(i)
            if tid is None:
                tid = self.next_id
                self.next_id += 1
                self.tracks[tid] = dict(color=item.get('color', item['label']), samples=deque(),
                                        labels=deque(), center=None, last_seen=timestamp_s, last_pose=None)
            track = self.tracks[tid]
            track.update(center=np.array(item['minimum_rectangle']['center_uv']), last_seen=timestamp_s)
            track['labels'].append((timestamp_s, item['label'], item.get('shape', 'bar')))
            pose = item.get('candidate_pose', {})
            if pose.get('valid'):
                axes = np.array(pose['axes_camera'], float)
                track['samples'].append(dict(t=timestamp_s, position=np.array(pose['position_m'], float),
                                             x=axes[0], normal=axes[2], width=float(pose['jaw_opening_m'])))
                track['last_pose'] = timestamp_s
            for queue in (track['samples'], track['labels']):
                while queue and timestamp_s - (queue[0]['t'] if isinstance(queue[0], dict) else queue[0][0]) > self.window_s:
                    queue.popleft()
            summary = self._evaluate(tid, track, timestamp_s)
            item['track_id'] = tid
            item['stable_pose'] = summary['pose']
            item['temporal'] = {k: v for k, v in summary.items() if k != 'pose'}
        return [self._evaluate(tid, track, timestamp_s) for tid, track in sorted(self.tracks.items())]

    # -------------------------------------------------------------- evaluation
    def _evaluate(self, tid, track, now):
        votes = Counter(label for _, label, _ in track['labels'])
        label = votes.most_common(1)[0][0] if votes else None
        shapes = Counter(shape for _, _, shape in track['labels'])
        shape = shapes.most_common(1)[0][0] if shapes else 'bar'
        symmetry = {'bar': 2, 'square': 4, 'round': 0}[shape]
        samples = list(track['samples'])
        span = samples[-1]['t'] - samples[0]['t'] if samples else 0.
        base = dict(track_id=tid, label=label, label_votes=dict(votes), shape=shape,
                    symmetry_deg={2: 180., 4: 90., 0: 0.}[symmetry], samples=len(samples),
                    span_s=span, window_s=self.window_s, required_samples=self.min_samples,
                    required_span_s=self.min_span_ratio*self.window_s,
                    # Names used by the overlay renderer ("CONFIRMING n/N").
                    confirmation_count=len(samples), required_frames=self.min_samples)

        def result(status, reason, pose=None, **extra):
            stable = dict(valid=pose is not None, candidate_only=True, status=status, reason=reason,
                          frame_id='color_optical', position_m=None, quaternion_xyzw=None,
                          axes_camera=None, jaw_opening_m=None, depth_m=None, distance_m=None)
            if pose is not None:
                stable.update(pose)
            base.update(status=status, reason=reason, pose=stable, **extra)
            return dict(base)

        if not samples:
            return result('NO_POSE', 'no_valid_depth_candidate_in_window')
        if now - samples[-1]['t'] > self.max_gap_s:
            return result('NO_POSE', 'latest_valid_candidate_too_old')
        if len(samples) < self.min_samples or span < self.min_span_ratio*self.window_s:
            return result('COLLECTING', 'collecting_samples')

        positions = np.stack([s['position'] for s in samples])
        median = np.median(positions, axis=0)
        near = np.linalg.norm(positions - median, axis=1) <= self.outlier_position_m
        normals = np.stack([s['normal'] for s in samples])
        normal = normals[near].mean(axis=0) if near.any() else normals.mean(axis=0)
        normal /= np.linalg.norm(normal)
        e1, e2 = _basis(normal)
        angles = np.array([np.arctan2(s['x'] @ e2, s['x'] @ e1) for s in samples])
        if symmetry:
            folded = symmetry*angles
            weights = near.astype(float) if near.any() else np.ones(len(samples))
            mean_folded = np.arctan2((weights*np.sin(folded)).sum(), (weights*np.cos(folded)).sum())
            deviation = np.abs(_wrap(folded - mean_folded))/symmetry
            theta = mean_folded/symmetry  # Representative closest to camera +x.
        else:
            deviation = np.zeros(len(samples))
            theta = 0.
        inliers = near & (deviation <= self.outlier_angle_rad)
        ratio = float(inliers.mean())
        if inliers.sum() < 3:
            return result('UNSTABLE', 'too_few_inliers', inlier_ratio=ratio)
        position = positions[inliers].mean(axis=0)
        position_std = float(np.sqrt(np.mean(np.sum((positions[inliers] - position)**2, axis=1))))
        angle_std = float(np.sqrt(np.mean(deviation[inliers]**2)))
        extra = dict(inlier_ratio=ratio, position_std_m=position_std, angle_std_deg=float(np.degrees(angle_std)))
        if ratio < self.min_inlier_ratio:
            return result('UNSTABLE', 'too_many_outliers', **extra)
        if position_std > self.max_position_std_m:
            return result('UNSTABLE', 'position_spread_too_large', **extra)
        if angle_std > self.max_angle_std_rad:
            return result('UNSTABLE', 'axis_spread_too_large', **extra)
        x = np.cos(theta)*e1 + np.sin(theta)*e2
        y = np.cross(normal, x)
        matrix = np.column_stack([x, y, normal])
        width = float(np.median([s['width'] for s, keep in zip(samples, inliers) if keep]))
        pose = dict(position_m=position.tolist(), quaternion_xyzw=matrix_quaternion(matrix).tolist(),
                    axes_camera=matrix.T.tolist(), jaw_opening_m=width,
                    depth_m=float(position[2]), distance_m=float(np.linalg.norm(position)),
                    axis_convention='x=closing (along drawn mid-line); z=surface normal toward camera; y=z cross x')
        return result('LOCKED', 'stable_over_window', pose=pose, **extra)
