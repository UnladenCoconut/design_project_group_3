#!/usr/bin/python3
"""Run the existing solver unchanged, adapting only captured filenames/CSV and output directories."""
from pathlib import Path
from contextlib import redirect_stdout, redirect_stderr
from datetime import datetime
from zoneinfo import ZoneInfo
import csv, hashlib, importlib.util, json, shutil, traceback
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

src=Path(__file__).resolve().parents[2]/'grasp_pipeline/calibration'
folder=src/'data/handeye_capture'
stamp=datetime.now(ZoneInfo('Europe/London')).strftime('%Y%m%d_%H%M%S')
out=src.parents[1]/'results'/('handeye_original_solver_'+stamp)
out.mkdir(exist_ok=False)
(out/'input_images').mkdir(); (out/'data').mkdir()
protected=sorted(p for p in folder.iterdir() if p.is_file())+[src/'camera_handeye_calibration.py',src/'gripper_TCP_calibration.py',src.parent/'config/default.yaml']
def hashes():return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
before=hashes()
shutil.copy2(src/'camera_handeye_calibration.py',out/'original_solver.py.txt')
shutil.copy2(__file__,out/'run_captured_handeye.py')
spec=importlib.util.spec_from_file_location('handeye_original',src/'camera_handeye_calibration.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
rows=list(csv.DictReader((folder/'poses.csv').open()))
assert len(rows)==100
assert len({r['image'] for r in rows})==100
m.COORDS={}
for row in rows:
    p=folder/row['image'];number=int(p.stem.removeprefix('calibration'))
    vals=[float(row[k]) for k in ['j1','j2','j3','j4','j5','j6','x','y','z','rx','ry','rz']]
    raw=json.loads(p.with_suffix('.json').read_text())
    assert np.isfinite(vals).all() and vals==raw['robot']['angles']+raw['robot']['coords']
    assert raw['image']==p.name
    m.COORDS[number]=vals[6:]
    (out/'input_images'/f'view_{number:02d}.png').symlink_to(p)
assert sorted(m.COORDS)==list(range(1,101))
m.HERE=out;m.IMAGE_DIR=out/'input_images';m.ANNOTATED_DIR=out/'annotated'
cv2.setNumThreads(2)
print('Output:',out,flush=True)
error=None
with (out/'solver.log').open('w') as log,redirect_stdout(log),redirect_stderr(log):
    try:m.solve()
    except Exception as e:
        error=str(e);traceback.print_exc()
after=hashes()
assert before==after,'Protected input changed'
(out/'protected_hashes.json').write_text(json.dumps({'before':before,'after':after},indent=2))
files=sorted((out/'data').glob('handeye_result_*.json'))
summary={'output':str(out),'original_solver_sha256':before[str(src/'camera_handeye_calibration.py')],
         'solver_exception':error,'protected_files':len(before),'protected_hashes_unchanged':True,
         'runtime_config_changed':False,'hardware_accessed':False,'accepted_for_runtime':False,
         'adaptation':'Original solve() unchanged; populate COORDS from CSV, symlink original images as view_NN, redirect outputs only.',
         'assumptions':['Fixed board across this capture batch','9x6 inner corners; 25mm pitch','Archived 640x480 K and zero distortion','get_coords is base/flange, scipy xyz Euler; reference/end settings unknown'],
         'holdout_role':'Last 3 views select method, not an independent final test.'}
if files:
    assert len(files)==1
    raw=json.loads(files[0].read_text())
    summary.update(result_file=str(files[0]),selected_method=raw['selected_method'],train_count=len(raw['train_views']),holdout_views=raw['holdout_views'],flipped_views=raw['flipped_views'])
    diagnostics={}
    for name,v in raw['methods'].items():
        X=np.array(v['T_flange_color_m'])
        proper=bool(np.isfinite(X).all() and np.linalg.norm(X[:3,:3].T@X[:3,:3]-np.eye(3))<1e-6 and abs(np.linalg.det(X[:3,:3])-1)<1e-6)
        d={'proper_rigid_transform':proper,'det_R':float(np.linalg.det(X[:3,:3])),
           'translation_mm':(X[:3,3]*1000).tolist(),'train':v['train'],
           'holdout_px':v['holdout_px'],'holdout_mean_px':float(np.mean(list(v['holdout_px'].values())))}
        d['passes_original_printed_rule_of_thumb']=bool(proper and v['train']['max_mm']<3 and max(v['holdout_px'].values())<3)
        if proper:d['euler_xyz_deg']=Rotation.from_matrix(X[:3,:3]).as_euler('xyz',degrees=True).tolist()
        diagnostics[name]=d
    summary['methods']=diagnostics
    X=np.array(raw['T_flange_color_m']);summary['T_flange_color_m']=X.tolist()
    # Translation-system rank for all training-pose pairs: singularity exposes single-axis degeneracy.
    rots=[m.coords_to_T(m.COORDS[k])[:3,:3] for k in raw['train_views']]
    A=np.vstack([a.T@b-np.eye(3) for i,a in enumerate(rots) for b in rots[i+1:]])
    s=np.linalg.svd(A,compute_uv=False)
    summary['training_relative_rotation_translation_system']={'singular_values':s.tolist(),'rank':int(np.linalg.matrix_rank(A)),'condition_number':float(s[0]/s[-1]) if s[-1]>0 else None}
    summary['selected_numeric_valid']=diagnostics[raw['selected_method']]['proper_rigid_transform']
(out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False))
print((out/'solver.log').read_text())
print(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False))
