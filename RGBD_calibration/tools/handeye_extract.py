"""Extract checkerboard poses from the hand-eye recordings ~/Documents/1..11.db3.

Run from the workspace root:
    source /opt/ros/jazzy/setup.bash
    /usr/bin/python3.12 RGBD_calibration/tools/handeye_extract.py [--recordings DIR] [--output DIR]
Writes vision.json (and bag1_middle.jpg) to --output; default is the archived data folder.
Algorithm unchanged from verification/handeye_20261118/extract.py; only paths/imports changed.
"""
from pathlib import Path
import sqlite3,json,sys,hashlib
import numpy as np,cv2
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
import argparse
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from RGBD_calibration._zstd import decode
from RGBD_calibration.checkerboard import checker_pose
D=Path(__file__).resolve().parents[1]/'data'/'handeye_20261118'
RECORDINGS=Path.home()/'Documents'

def sha(p):
 with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()

def extract(i):
 p=RECORDINGS/f'{i}.db3'
 with sqlite3.connect(p.as_uri()+'?mode=ro',uri=True) as db:
  topics=dict(db.execute('select name,id from topics'))
  def tid(s):
   a=[v for k,v in topics.items() if k.endswith(s)];assert len(a)==1;return a[0]
  def strings(s):return [deserialize_message(decode(r[0]),String).data for r in db.execute('select data from messages where topic_id=? order by id',(tid(s),))]
  info,=set(strings('/Color_0/camera_info'));dev=strings('/device_0/info');ids=db.execute('select id,timestamp from messages where topic_id=? order by timestamp,id',(tid('/Color_0/image/data/compressed'),)).fetchall();n=len(ids)
 fields=dict(x.split('=',1) for x in info.split(';'));fx,fy,cx,cy=map(float,[fields[k] for k in ('fx','fy','ppx','ppy')]);K=np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]])
 assert not any(map(float,fields['coeffs'].split(',')))
 rows=[];grid=np.mgrid[:9,:6].T.reshape(-1,2).astype(float)
 for j in np.unique(np.round(np.linspace(0,n-1,9)).astype(int)):
  from sensor_msgs.msg import CompressedImage
  mid,ts=ids[j]
  with sqlite3.connect(p.as_uri()+'?mode=ro',uri=True) as db:blob=db.execute('select data from messages where id=?',(mid,)).fetchone()[0]
  msg=deserialize_message(decode(blob),CompressedImage);g=cv2.imdecode(np.frombuffer(msg.data,np.uint8),cv2.IMREAD_GRAYSCALE);assert g.shape==(int(fields['height']),int(fields['width']))
  if i==1 and j==n//2:cv2.imwrite(str(D/'bag1_middle.jpg'),g)
  ok,c=cv2.findChessboardCornersSB(g,(9,6),cv2.CALIB_CB_NORMALIZE_IMAGE);r=dict(frame_index=int(j),color_message_id=mid,timestamp_ns=ts,format=msg.format,detected=bool(ok));rows.append(r)
  if not ok:continue
  c=c.reshape(6,9,2);v=c[0,-1]-c[0,0];w=c[-1,0]-c[0,0];mirror=bool(np.cross(v,w)<0)
  if mirror:c=c[::-1]
  H=cv2.findHomography(grid,c.reshape(-1,2))[0]
  # With positive image winding, require the exterior diagonal square at origin black.
  def lum(x,y):
   pts=np.array([(x+a,y+b) for a in [-.12,0,.12] for b in [-.12,0,.12]],float);uv=np.rint(cv2.perspectiveTransform(pts[None],H)[0]).astype(int);assert np.all((uv>=0)&(uv<[g.shape[1],g.shape[0]]));return float(np.median(g[uv[:,1],uv[:,0]]))
  # Interior diagonal squares adjacent to endpoint corners have opposite polarity.
  a,b=lum(.5,.5),lum(7.5,4.5); assert abs(a-b)>25,(i,j,a,b);flip=a>b
  if flip:c=c[::-1,::-1]
  pose=checker_pose(c,K);T=np.eye(4);T[:3,:3]=pose['rotation'];T[:3,3]=pose['tvec'];r.update(row_reversed=mirror,reversed_180=flip,endpoint_luma=[a,b],corners=c.reshape(-1,2).tolist(),T_cam_board=T.tolist(),rmse_px=pose['rmse_px'])
 print(i,n,sum(r['detected'] for r in rows),flush=True);return dict(index=i,path=str(p),sha256=sha(p),device=dev,intrinsics=info,rgb_frames=n,rows=rows)
if __name__=='__main__':
 parser=argparse.ArgumentParser(description=__doc__.splitlines()[0])
 parser.add_argument('--recordings',type=Path,default=RECORDINGS)
 parser.add_argument('--output',type=Path,default=D)
 args=parser.parse_args();RECORDINGS=args.recordings;D=args.output;D.mkdir(parents=True,exist_ok=True)
 cv2.setNumThreads(2);records=[extract(i) for i in range(1,12)];(D/'vision.json').write_text(json.dumps(records,allow_nan=False))
