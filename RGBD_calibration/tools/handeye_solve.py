"""Solve T_flange_color (Park) from robot.json + vision.json; groups 2-8 fit, 9-11 hold out.

Run from the workspace root:
    /usr/bin/python3.12 RGBD_calibration/tools/handeye_solve.py [--data DIR]
Overwrites DIR/result.json. Algorithm unchanged from verification/handeye_20261118/solve_available.py.
"""
import argparse
from pathlib import Path
import json, numpy as np, cv2
from scipy.spatial.transform import Rotation as R
D=Path(__file__).resolve().parents[1]/'data'/'handeye_20261118'
_parser=argparse.ArgumentParser(description='Solve archived hand-eye extrinsic')
_parser.add_argument('--data',type=Path,default=D)
D=_parser.parse_args().data
load=lambda n: json.loads((D/n).read_text())
def mat(rot,t):
 m=np.eye(4);m[:3,:3]=rot;m[:3,3]=np.ravel(t);return m
def mean(ms):return mat(R.from_matrix(np.stack([m[:3,:3] for m in ms])).mean().as_matrix(),np.mean([m[:3,3] for m in ms],0))
def err(a,b):return [float(np.linalg.norm(a[:3,3]-b[:3,3])*1000),float(np.rad2deg(R.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude()))]
A={s['index']:np.array(s['T_base_flange']) for s in load('robot.json')['samples']}; B={};quality={}
for s in load('vision.json'):
 rows=[r for r in s['rows'] if r['detected']]; i=s['index']; quality[i]={'detected':len(rows),'sampled':len(s['rows'])}
 if rows:
  ms=[np.array(r['T_cam_board']) for r in rows];B[i]=mean(ms);quality[i].update(max_within_clip_mm_deg=np.max([err(m,B[i]) for m in ms],0).tolist(),median_reproj_px=float(np.median([r['rmse_px'] for r in rows])))
train=[i for i in range(1,9) if i in B];test=[9,10,11];assert all(i in B for i in test)
vec=np.stack([R.from_matrix(A[i][:3,:3].T@A[j][:3,:3]).as_rotvec() for i in train for j in train if i<j]);print('rotation singular values',np.linalg.svd(vec,compute_uv=False));
def parts(d):return ([d[i][:3,:3] for i in train],[d[i][:3,3] for i in train])
x,t=cv2.calibrateHandEye(*parts(A),*parts(B),method=cv2.CALIB_HAND_EYE_PARK);X=mat(x,t);assert np.linalg.det(x)>0.99999
Y={i:A[i]@X@B[i] for i in B};ref=mean([Y[i] for i in train]);res={i:err(y,ref) for i,y in Y.items()};out=dict(method='Park; equal-weight mean pose per recording',train=train,holdout=test,T_flange_color_m=X.tolist(),T_base_board_train_mean_m=ref.tolist(),residuals_mm_deg=res,quality=quality,relative_rotation_singular_values_rad=np.linalg.svd(vec,compute_uv=False).tolist(),status='offline candidate only; not deployed');(D/'result.json').write_text(json.dumps(out,indent=2,allow_nan=False));print(X,res,quality)
