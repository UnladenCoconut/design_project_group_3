#!/usr/bin/env python3
"""Native SDK depth -> color-optical visible surface localization, metres.

The SDK v2.58.4 writer stores device::get_extrinsics (reference -> stream),
with rs2_extrinsics column-major rotation. SDK playback independently verified
Depth -> Color for these recordings. No world/base pose is inferred.
"""
import json
import pathlib
import numpy as np


def load_calibration(path):
    strings = json.loads(pathlib.Path(path).read_text())['recorded_strings']
    def single(suffix):
        matches = [v for k, v in strings.items() if k.endswith(suffix)]
        if len(matches) != 1 or len(matches[0]) != 1:
            raise ValueError('Missing or ambiguous calibration: ' + suffix)
        return matches[0][0]
    def fields(text):
        return dict(x.split('=', 1) for x in text.split(';'))
    def intrinsics(stream):
        f = fields(single('/' + stream + '/camera_info'))
        if any(float(x) != 0 for x in f['coeffs'].split(',')):
            raise ValueError('Nonzero distortion requires an SDK distortion implementation')
        return {k: int(f[k]) if k in ('width', 'height') else float(f[k]) for k in ('width', 'height', 'fx', 'fy', 'ppx', 'ppy')}
    ext = fields(single('/Color_0/tf/ref_0'))
    depth_ext = fields(single('/Depth_0/tf/ref_0'))
    if not np.allclose(np.fromstring(depth_ext['rotation'], sep=','), np.eye(3).ravel()) or not np.allclose(np.fromstring(depth_ext['translation'], sep=','), 0):
        raise ValueError('Depth is not the identity reference; compose transforms first')
    return dict(depth=intrinsics('Depth_0'), color=intrinsics('Color_0'),
                rotation=np.fromstring(ext['rotation'], sep=',').reshape(3, 3, order='F'),
                translation=np.fromstring(ext['translation'], sep=','),
                scale=float(single('/Depth_Units/value')), frame='color_optical')


def project_depth(depth, calibration, min_m=.15, max_m=2.0):
    """Project native samples without resizing. One closest Z per RGB pixel.

    Uses pixel-centre nearest-neighbour splats, not hole-filling/interpolation.
    Retains native UV and raw depth for independent provenance verification.
    """
    d, c = calibration['depth'], calibration['color']
    if depth.shape != (d['height'], d['width']) or depth.dtype != np.uint16:
        raise ValueError('Expected calibrated native uint16 depth shape')
    v, u = np.indices(depth.shape)
    z = depth.astype(np.float64) * calibration['scale']
    keep = (depth != 0) & (depth != 65535) & (z >= min_m) & (z <= max_m)
    u, v, z = u[keep], v[keep], z[keep]
    xyz = np.column_stack(((u - d['ppx']) * z / d['fx'], (v - d['ppy']) * z / d['fy'], z))
    xyz = xyz @ calibration['rotation'].T + calibration['translation']
    px = xyz[:, 0] * c['fx'] / xyz[:, 2] + c['ppx']
    py = xyz[:, 1] * c['fy'] / xyz[:, 2] + c['ppy']
    ix, iy = np.floor(px + .5).astype(int), np.floor(py + .5).astype(int)
    inside = (xyz[:, 2] > 0) & (ix >= 0) & (iy >= 0) & (ix < c['width']) & (iy < c['height'])
    indices = np.flatnonzero(inside)
    order = np.argsort(xyz[indices, 2], kind='stable')
    sorted_indices = indices[order]
    _, first = np.unique(iy[sorted_indices] * c['width'] + ix[sorted_indices], return_index=True)
    chosen = sorted_indices[first]
    return dict(xyz=xyz[chosen], color_uv=np.column_stack((ix[chosen], iy[chosen])),
                color_uv_float=np.column_stack((px[chosen], py[chosen])),
                depth_uv=np.column_stack((u[chosen], v[chosen])), raw_depth=depth[v[chosen], u[chosen]],
                counts=dict(total=depth.size, zero=int((depth == 0).sum()), sentinel=int((depth == 65535).sum()),
                            valid_depth=int(keep.sum()), in_color=int(inside.sum()), visible=len(chosen)))


def localize_mask(mask, cloud, erosion_px=3, min_points=30):
    """Return one real robust visible-surface sample and retained indices.

    Reliability describes geometric support only, not accuracy or semantics.
    Uses all four enclosing pixel centres inside an eroded predicted mask.
    """
    import cv2
    mask = np.asarray(mask, dtype=np.uint8)
    core = cv2.erode(mask, np.ones((2 * erosion_px + 1,) * 2, np.uint8))
    report = dict(valid=False, xyz_m=None, reason=None, reliability='invalid',
                  mask_pixels=int(mask.sum()), core_pixels=int(core.sum()), candidate_points=0,
                  inlier_points=0, representative_cloud_index=None, estimator='real_sample_nearest_coordinate_median')
    empty = np.array([], dtype=int)
    if not core.any():
        report['reason'] = 'mask_empty_after_erosion'
        return report, empty
    xy = cloud['color_uv_float']
    lo, hi = np.floor(xy).astype(int), np.ceil(xy).astype(int)
    height, width = mask.shape
    safe = (lo[:, 0] >= 0) & (lo[:, 1] >= 0) & (hi[:, 0] < width) & (hi[:, 1] < height)
    candidates = np.flatnonzero(safe)
    a, b = lo[candidates], hi[candidates]
    membership = core[a[:, 1], a[:, 0]] & core[b[:, 1], a[:, 0]] & core[a[:, 1], b[:, 0]] & core[b[:, 1], b[:, 0]]
    candidates = candidates[membership.astype(bool)]
    report['candidate_points'] = len(candidates)
    report['projected_core_support_fraction'] = len(candidates) / max(1, int(core.sum()))
    if len(candidates) < min_points:
        report['reason'] = 'insufficient_visible_native_depth'
        return report, empty
    xyz = cloud['xyz'][candidates]
    median_z = np.median(xyz[:, 2])
    mad_z = np.median(np.abs(xyz[:, 2] - median_z))
    threshold = min(.05, max(.01, 3 * 1.4826 * mad_z))
    indices = candidates[np.abs(xyz[:, 2] - median_z) <= threshold]
    report.update(inlier_points=len(indices), depth_mad_m=float(mad_z), rejection_threshold_m=float(threshold),
                  inlier_fraction=len(indices) / len(candidates))
    if len(indices) < min_points or len(indices) / len(candidates) < .6:
        report['reason'] = 'insufficient_robust_depth_consensus'
        return report, empty
    xyz = cloud['xyz'][indices]
    spread = float(np.quantile(xyz[:, 2], .95) - np.quantile(xyz[:, 2], .05))
    report['z_p95_minus_p05_m'] = spread
    if spread > .06:
        report['reason'] = 'excessive_depth_spread'
        return report, empty
    median = np.median(xyz, axis=0)
    chosen = int(indices[np.argmin(np.linalg.norm(xyz - median, axis=1))])
    report.update(valid=True, xyz_m=cloud['xyz'][chosen].tolist(), reason='visible_surface_only_no_accuracy_ground_truth',
                  reliability='supported_not_accuracy_validated', representative_cloud_index=chosen)
    return report, indices
