#!/usr/bin/python3
"""本次真实TCP记录的离线分析；不连接设备、不更改运动配置。

运行前先把整理后的原始表导出为本目录/records.json。
所有输出拒绝覆盖；改用新的--output目录可再次分析。
分组来自终端粘贴位置，尚未由用户确认；结果仅为待核验的笔尖平移。
"""
import argparse
import csv
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

PROJECT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(PROJECT))
from calibration import gripper_TCP_calibration as tcp


def fit_centered(poses):
    """消除各固定点的未知位置后，独立拟合3维工具平移。"""
    if not poses:
        raise ValueError('no observations')
    keys = sorted(poses)
    groups = sorted({k[:2] for k in keys})
    design, target = [], []
    for group in groups:
        transforms = np.array([poses[k] for k in keys if k[:2] == group])
        if not np.isfinite(transforms).all() or transforms.shape[1:] != (4, 4):
            raise ValueError('invalid transform')
        r, p = transforms[:, :3, :3], transforms[:, :3, 3]
        if not np.allclose(r.transpose(0, 2, 1) @ r, np.eye(3), atol=1e-7) or not np.allclose(np.linalg.det(r), 1, atol=1e-7):
            raise ValueError('rotation is not SO(3)')
        design.append((r - r.mean(axis=0)).reshape(-1, 3))
        target.append(-(p - p.mean(axis=0)).reshape(-1))
    a, b = np.vstack(design), np.concatenate(target)
    tip, _, rank, sv = np.linalg.lstsq(a, b, rcond=None)
    if rank != 3 or sv[-1] / sv[0] < 1e-4:
        raise ValueError('unobservable or severely ill-conditioned TCP translation')
    points = {g: np.mean([poses[k][:3, :3] @ tip + poses[k][:3, 3] for k in keys if k[:2] == g], axis=0) for g in groups}
    errors = np.array([np.linalg.norm(poses[k][:3, :3] @ tip + poses[k][:3, 3] - points[k[:2]]) for k in keys])
    result = dict(tip_flange_mm=tip.tolist(), norm_mm=float(np.linalg.norm(tip)),
                  rms_mm=float(np.sqrt(np.mean(errors**2))), median_mm=float(np.median(errors)),
                  p95_mm=float(np.percentile(errors, 95)), max_mm=float(errors.max()),
                  rank=int(rank), centered_singular_values=sv.tolist(), condition_number=float(sv[0]/sv[-1]),
                  samples=len(keys), corners=len(groups),
                  residuals=[dict(index=list(k), residual_mm=float(e)) for k, e in zip(keys, errors)],
                  fixed_points=[dict(row=g[0], col=g[1], xyz_mm=points[g].tolist()) for g in groups])
    return result


def board_check(points, pitch):
    """棋盘几何仅作诊断，不把25mm网格约束加入pivot拟合。"""
    p = {(x['row'], x['col']): np.array(x['xyz_mm']) for x in points}
    keys = sorted(p)
    xyz = np.array([p[k] for k in keys])
    board = np.array([[(k[1]-1)*pitch, (k[0]-1)*pitch, 0.] for k in keys])
    x, y = board-board.mean(0), xyz-xyz.mean(0)
    u, _, vt = np.linalg.svd(x.T @ y)
    diag = np.diag([1., 1., np.linalg.det(vt.T @ u.T)])
    r = vt.T @ diag @ u.T
    t = xyz.mean(0) - r @ board.mean(0)
    dist = np.linalg.norm(board @ r.T + t - xyz, axis=1)
    normal = np.linalg.svd(y, full_matrices=False)[2][-1]
    plane_errors = y @ normal
    edges = []
    for k in keys:
        for delta, label in [((1, 0), 'row'), ((0, 1), 'col')]:
            nxt = (k[0]+delta[0], k[1]+delta[1])
            if nxt in p:
                d = float(np.linalg.norm(p[nxt]-p[k]))
                edges.append(dict(start=list(k), end=list(nxt), axis=label, distance_mm=d, error_from_25_mm=d-pitch))
    return dict(nominal_pitch_mm=pitch, rigid_grid_rms_mm=float(np.sqrt(np.mean(dist**2))),
                rigid_grid_max_mm=float(dist.max()), plane_rms_mm=float(np.sqrt(np.mean(plane_errors**2))),
                plane_max_mm=float(np.abs(plane_errors).max()),
                rigid_grid_fit_is_independent_physical_validation=False,
                row_edges_summary=stats([e['distance_mm'] for e in edges if e['axis']=='row']),
                col_edges_summary=stats([e['distance_mm'] for e in edges if e['axis']=='col']),
                edges=edges)


def stats(v):
    return dict(count=len(v), mean_mm=float(np.mean(v)), min_mm=float(np.min(v)), max_mm=float(np.max(v)))


def selfcheck():
    """确定性合成数据：只验证数学实现，绝非实物精度证据。"""
    rng = np.random.default_rng(18)
    truth = np.array([7., -4., 122.])
    poses = {}
    for row in range(1, 3):
        for col in range(1, 3):
            fixed = np.array([row*25., col*25., -80.])
            for pose in range(1, 6):
                t = np.eye(4)
                t[:3, :3] = Rotation.random(random_state=rng).as_matrix()
                t[:3, 3] = fixed-t[:3, :3] @ truth
                poses[(row, col, pose)] = t
    fit = fit_centered(poses)
    np.testing.assert_allclose(fit['tip_flange_mm'], truth, atol=1e-9)
    assert fit['rms_mm'] < 1e-9 and fit['rank'] == 3
    assert board_check(fit['fixed_points'], 25.)['rigid_grid_rms_mm'] < 1e-9
    # 最大转角虽大但只绕单轴，不应给出貌似精确的TCP。
    single_axis = {}
    for i, angle in enumerate([0., 60., 120., 180.], 1):
        t = np.eye(4)
        t[:3, :3] = Rotation.from_euler('z', angle, degrees=True).as_matrix()
        t[:3, 3] = np.array([10., 20., 30.])-t[:3, :3] @ truth
        single_axis[(1, 1, i)] = t
    try:
        fit_centered(single_axis)
    except ValueError as e:
        assert 'unobservable' in str(e)
    else:
        raise AssertionError('single-axis degeneracy not rejected')
    invalid = {k: t.copy() for k, t in poses.items()}
    invalid[next(iter(invalid))][:3, :3] *= -1
    try:
        fit_centered(invalid)
    except ValueError as e:
        assert 'SO(3)' in str(e)
    else:
        raise AssertionError('improper rotation not rejected')
    return ['synthetic exact recovery', 'synthetic rigid-grid recovery', 'single-axis degeneracy refusal', 'reflection refusal']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, default=Path(__file__).with_name('records.json'))
    parser.add_argument('--output', type=Path, default=Path(__file__).parent)
    args = parser.parse_args()
    checks = selfcheck()
    raw = json.loads(args.input.read_text())
    paired = [s for s in raw['samples'] if s['status'] == 'paired']
    assert len(paired) == raw['summary']['paired_samples']
    assert len({tuple(s['index']) for s in raw['samples']}) == len(raw['samples'])
    source = {}
    for s in paired:
        key = tuple(s['index'])
        assert key == (s['row'], s['col'], s['pose'])
        source[key] = s
    paths = {
        'controller_get_coords_xyz_assumption': {k: tcp.coords_to_T(s['coords_mm_deg']) for k, s in source.items()},
        'nominal_urdf_fk': {k: tcp.fk_urdf(s['angles_deg']) for k, s in source.items()},
    }
    results = {}
    for name, poses in paths.items():
        fit = fit_centered(poses)
        # 与原来的包含每个固定点未知量的稠密线性方程独立交叉核对。
        old = tcp.pivot({(k[:2], k[2]): t for k, t in poses.items()})
        np.testing.assert_allclose(fit['tip_flange_mm'], old['tip_flange_mm'], atol=1e-8)
        np.testing.assert_allclose(fit['rms_mm'], old['rms_mm'], atol=1e-8)
        fit['dense_original_solver_agreement'] = True
        fit['board_diagnostics'] = board_check(fit['fixed_points'], raw['board']['square_size_mm'])
        # 不改动原数据、不剔除异常；单独报告去掉整个不完整粘贴块的敏感性。
        without = {k: t for k, t in poses.items() if not (k[0] == 5 and k[1] >= 4)}
        reduced = fit_centered(without)
        fit['sensitivity_excluding_incomplete_block'] = dict(
            samples=len(without), tip_flange_mm=reduced['tip_flange_mm'], rms_mm=reduced['rms_mm'],
            delta_tip_norm_mm=float(np.linalg.norm(np.array(reduced['tip_flange_mm'])-fit['tip_flange_mm'])))
        fit['worst_10'] = sorted(fit['residuals'], key=lambda s: s['residual_mm'], reverse=True)[:10]
        results[name] = fit
        print(name, json.dumps({k: fit[k] for k in ['tip_flange_mm', 'norm_mm', 'rms_mm', 'max_mm', 'rank', 'condition_number']}, ensure_ascii=False))
    out = dict(status='provisional_not_accepted_for_runtime', accepted=False, tool_point='pencil_tip_not_grasp_center',
               input_file=str(args.input.resolve()), input_sha256=hashlib.sha256(args.input.read_bytes()).hexdigest(),
               source_script_sha256=hashlib.sha256(Path(tcp.__file__).read_bytes()).hexdigest(),
               summary=raw['summary'], session_info=raw['session_info'],
               assumptions=['Same (row,col) means same physical contact point for each of five consecutive poses.',
                            'Indices provisionally assigned from paste-block positions; 14-output block assumes tail missing.',
                            'Controller xyz Euler uses extrinsic xyz; reference_frame/end_type are unrecorded, flange/base not established.',
                            'Tool is rigid, pen seating and board/base relation unchanged during collection.'],
               limitations=['All 269 valid numeric pairs retained; no outlier rejection or numeric editing.',
                            'No TCP orientation or gripper closing axis is estimated.',
                            '3.5 cm is grip-center to pen-tip distance, not a flange-to-tip vector; direction unknown, no grasp-center conversion.',
                            'Fitting residuals are internal consistency, not independent physical accuracy.',
                            'No robot connection, motion, runtime configuration or hardware state changes.'],
               numerical_selfchecks=checks, results=results)
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output/'result.json').open('x') as f:
        json.dump(out, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')
    with (args.output/'samples_and_residuals.csv').open('x', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['row','col','pose']+[f'J{i}' for i in range(1,7)]+['x','y','z','rx','ry','rz','coords_residual_mm','urdf_residual_mm'])
        a, b = [dict((tuple(s['index']), s['residual_mm']) for s in fit['residuals']) for fit in results.values()]
        for s in raw['samples']:
            k = tuple(s['index'])
            writer.writerow(list(k)+(s['angles_deg'] or ['']*6)+(s['coords_mm_deg'] or ['']*6)+[a.get(k,''),b.get(k,'')])
    print('Numerical selfchecks:', '; '.join(checks))
    print('Saved:', args.output/'result.json')


if __name__ == '__main__':
    main()
