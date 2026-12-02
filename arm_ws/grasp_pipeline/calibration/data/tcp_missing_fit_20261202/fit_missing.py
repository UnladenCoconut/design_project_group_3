#!/usr/bin/python3
"""枚举单个缺失记录位置，离线计算TCP；绝不连接硬件或更新运行配置。"""
import csv
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PREVIOUS = HERE.parent / 'tcp_20261202_161821'
spec = importlib.util.spec_from_file_location('previous_tcp_calculation', PREVIOUS/'calculate.py')
calc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(calc)


def evaluate_candidates(anchor, block):
    """逐个尝试15个空槽；相同角点内的姿态序号对pivot不可辨识。"""
    slots = [(5, col, pose) for col in range(4, 7) for pose in range(1, 6)]
    if len(block) != 14:
        raise ValueError('expected exactly 14 readbacks from the incomplete block')
    if any(k[0] == 5 and k[1] >= 4 for k in anchor):
        raise ValueError('anchor must exclude the entire uncertain block')
    base = calc.fit_centered(anchor)
    base_tip = np.array(base['tip_flange_mm'])
    # 棋盘模型仅从其余51角点拟合，不看当前14条，以免候选自我解释。
    pts = base['fixed_points']
    q = np.array([[(p['col']-1)*25., (p['row']-1)*25., 0.] for p in pts])
    p = np.array([p['xyz_mm'] for p in pts])
    u, _, vt = np.linalg.svd((q-q.mean(0)).T @ (p-p.mean(0)))
    rot = vt.T @ np.diag([1., 1., np.linalg.det(vt.T @ u.T)]) @ u.T
    trans = p.mean(0)-rot @ q.mean(0)
    out = []
    for gap in range(15):
        kept = slots[:gap] + slots[gap+1:]
        assigned = dict(zip(kept, block))
        full = calc.fit_centered({**anchor, **assigned})
        scattered, predicted_errors = [], []
        for col in range(4, 7):
            keys = [k for k in kept if k[1] == col]
            transformed = np.array([assigned[k][:3, :3]@base_tip+assigned[k][:3, 3] for k in keys])
            scattered.extend(np.linalg.norm(transformed-transformed.mean(0), axis=1))
            expected = rot @ np.array([(col-1)*25., 100., 0.]) + trans
            predicted_errors.extend(np.linalg.norm(transformed-expected, axis=1))
        out.append(dict(missing_index=list(slots[gap]),
                        tip_flange_mm=full['tip_flange_mm'],
                        all_rms_mm=full['rms_mm'], all_max_mm=full['max_mm'],
                        block_rms_frozen_tip_mm=float(np.sqrt(np.mean(np.square(scattered)))),
                        block_grid_prediction_rms_mm=float(np.sqrt(np.mean(np.square(predicted_errors))))))
    return out


def main():
    raw_path = PREVIOUS/'records.json'
    provenance_path = PREVIOUS/'mapping_provenance.json'
    protected = [raw_path, provenance_path, PREVIOUS/'result.json',
                 Path(calc.tcp.__file__), HERE.parents[2]/'config'/'default.yaml']
    before = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
    raw = json.loads(raw_path.read_text())
    provenance = json.loads(provenance_path.read_text())
    block = [p for p in provenance['samples'] if p['block'] == 10]
    other = [s for s in raw['samples'] if s['status'] == 'paired' and not (s['row'] == 5 and s['col'] >= 4)]
    assert len(block) == 14 and len(other) == 255
    slots = [(5,c,k) for c in range(4,7) for k in range(1,6)]
    routes = [('controller_get_coords_xyz_assumption', calc.tcp.coords_to_T, 'coords_mm_deg', 'coords'),
              ('nominal_urdf_fk', calc.tcp.fk_urdf, 'angles_deg', 'joints')]
    results, rows = {}, []
    for name, fn, field, blockfield in routes:
        anchor = {tuple(s['index']): fn(s[field]) for s in other}
        transforms = [fn(b[blockfield]) for b in block]
        candidates = evaluate_candidates(anchor, transforms)
        for col in range(4,7):
            same_corner = [x for x in candidates if x['missing_index'][1] == col]
            for x in same_corner[1:]:
                np.testing.assert_allclose(x['tip_flange_mm'], same_corner[0]['tip_flange_mm'], atol=1e-10)
                np.testing.assert_allclose(x['all_rms_mm'], same_corner[0]['all_rms_mm'], atol=1e-10)
        # 主候选仍是(5,6)少一姿态；存储空槽放末尾只是容器约定，并非断定第五姿态缺失。
        selected = calc.fit_centered({**anchor, **dict(zip(slots[:-1], transforms))})
        dense = calc.tcp.pivot({(k[:2], k[2]): t for k,t in {**anchor, **dict(zip(slots[:-1],transforms))}.items()})
        np.testing.assert_allclose(selected['tip_flange_mm'], dense['tip_flange_mm'], atol=1e-8)
        selected['missing_corner_preference'] = [5,6]
        selected['missing_corner_not_uniquely_identified'] = True
        selected['missing_pose_within_corner_identifiable'] = False
        selected['empty_fifth_slot_is_storage_convention_only'] = True
        selected['all_15_candidates'] = candidates
        selected['worst_10'] = sorted(selected['residuals'],key=lambda x:x['residual_mm'],reverse=True)[:10]
        selected['conditional_grip_center_if_pen_outward_is_flange_positive_z_mm'] = (np.array(selected['tip_flange_mm'])-np.array([0.,0.,35.])).tolist()
        selected['grip_center_condition_confirmed'] = False
        selected['grip_center_direction_general_formula'] = 't_grip = t_pen - 35*u; u is the unit vector from grip centre to pen tip in the flange frame.'
        selected['tip_variation_missing_corner_5_vs_6_mm'] = float(np.linalg.norm(np.array(candidates[5]['tip_flange_mm'])-candidates[10]['tip_flange_mm']))
        results[name] = selected
        for x in candidates:
            rows.append(dict(route=name,missing_row=x['missing_index'][0],missing_col=x['missing_index'][1],missing_pose=x['missing_index'][2],
                             all_rms_mm=x['all_rms_mm'],block_rms_frozen_tip_mm=x['block_rms_frozen_tip_mm'],
                             block_grid_prediction_rms_mm=x['block_grid_prediction_rms_mm']))
        print(name)
        for col in range(4,7):
            x=candidates[(col-4)*5]
            print(' missing corner', (5,col), 'all_RMS',round(x['all_rms_mm'],6),
                  'block_RMS_fixed_tip',round(x['block_rms_frozen_tip_mm'],6),
                  'heldout_grid_prediction_RMS',round(x['block_grid_prediction_rms_mm'],6))
        print(' pen_tip',selected['tip_flange_mm'],'RMS',selected['rms_mm'],'max',selected['max_mm'])
        print(' conditional_grip_center_+Z_ONLY',selected['conditional_grip_center_if_pen_outward_is_flange_positive_z_mm'])
        print(' alternate_5_vs_6_tip_difference_mm',selected['tip_variation_missing_corner_5_vs_6_mm'])
    # 数值每条一致，仍留空一条；不合成缺失姿态。
    paired = {tuple(s['index']):s for s in raw['samples'] if s['status']=='paired'}
    assert len(paired) == 269
    for sample in provenance['samples']:
        old=paired[tuple(sample['index'])]
        assert old['angles_deg']==sample['joints'] and old['coords_mm_deg']==sample['coords']
    after = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
    assert before == after
    result = dict(status='offline_estimate_not_physically_validated', accepted_for_runtime=False,
                  user_confirmed='Every consecutive five observations were acquired at one physical corner.',
                  inference='Missing corner (5,6) is weakly preferred by controller and held-out grid diagnostics; (5,5) remains plausible. URDF pivot-only RMS slightly favours (5,5). Do not claim a unique missing pose.',
                  sample_count=269, candidate_count_per_route=15, unique_groupings_per_route=3,
                  unknowns=['controller reference_frame/end_type', 'physical flange axes and Euler validation', 'pen direction relative to flange', 'TCP tool orientation'],
                  pen_length_from_grip_center_mm=35., pen_direction_unknown=True,
                  preserved_file_sha256=before, all_269_numeric_pairs_preserved=True,
                  results=results)
    with (HERE/'result.json').open('x') as f:
        json.dump(result,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')
    with (HERE/'all_candidates.csv').open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print('All 15 positions checked per route; three equivalence classes. Protected source/config/prior results unchanged.')
    print('Saved',HERE/'result.json')


if __name__=='__main__':
    main()
