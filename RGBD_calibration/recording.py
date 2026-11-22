"""Read-only native SDK SQLite/CDR playback, paired <=20ms. No hardware access.

Merged from gripper_HSV/recording.py and verification/checker_range_*/analysis_recording.py;
the only difference was Zstd support, which passes uncompressed messages through unchanged.
"""
from bisect import bisect_left
from pathlib import Path
import sqlite3
import cv2
import numpy as np
from ._zstd import decode
from .camera import RGBDFrame


def calibration_from_strings(strings):
    def one(suffix):
        found=[v for k,v in strings.items() if k.endswith(suffix)]
        if len(found)!=1 or len(found[0])!=1: raise ValueError('Missing/ambiguous calibration '+suffix)
        return found[0][0]
    def fields(text): return dict(s.split('=',1) for s in text.split(';'))
    def intr(stream):
        f=fields(one('/'+stream+'/camera_info'))
        result={k:int(f[k]) if k in ('width','height') else float(f[k])
                for k in ('width','height','fx','fy','ppx','ppy')}
        result.update(model=f['model'].lower().replace(' ','_'),coeffs=list(map(float,f['coeffs'].split(','))))
        return result
    d=fields(one('/Depth_0/tf/ref_0')); c=fields(one('/Color_0/tf/ref_0'))
    if not np.allclose(np.fromstring(d['rotation'],sep=','),np.eye(3).ravel()) or not np.allclose(np.fromstring(d['translation'],sep=','),0):
        raise ValueError('Depth must be SDK reference stream; composition required')
    return dict(depth=intr('Depth_0'),color=intr('Color_0'),scale=float(one('/Depth_Units/value')),
        rotation=np.fromstring(c['rotation'],sep=',').reshape(3,3,order='F'),
        translation=np.fromstring(c['translation'],sep=','),frame='color_optical',alignment='native_projected_not_resized')


def frames(recording,*,depth=False,start=0,limit=0):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    if start<0 or limit<0: raise ValueError('start/limit must be nonnegative')
    path=Path(recording).expanduser().resolve()
    with sqlite3.connect(path.as_uri()+'?mode=ro',uri=True) as conn:
        topics=conn.execute('SELECT id,name,type FROM topics').fetchall()
        def topic(stream):
            matches=[i for i,n,t in topics if t=='sensor_msgs/msg/Image' and n.endswith('/'+stream+'_0/image/data')]
            if len(matches)!=1: raise ValueError('Expected one recorded '+stream.lower()+' topic')
            return matches[0]
        def rows(tid): return conn.execute('SELECT id,timestamp FROM messages WHERE topic_id=? ORDER BY timestamp,id',(tid,)).fetchall()
        colors=rows(topic('Color'))
        depths=rows(topic('Depth')) if depth else []
        times=[t for _,t in depths]
        calibration=None
        if depth:
            strings={n:[deserialize_message(decode(b),String).data for b, in conn.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY id',(i,))]
                for i,n,t in topics if t=='std_msgs/msg/String' and (n.endswith('/camera_info') or n.endswith('/tf/ref_0') or n.endswith('/Depth_Units/value'))}
            calibration=calibration_from_strings(strings)
        selected=colors[start:start+limit] if limit else colors[start:]
        if not selected: raise ValueError('No recorded RGB frames selected')
        def image(mid):
            blob=conn.execute('SELECT data FROM messages WHERE id=?',(mid,)).fetchone()[0]
            msg=deserialize_message(decode(blob),Image)
            if len(msg.data)!=msg.height*msg.step: raise ValueError('Invalid recorded Image stride')
            packed=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
            if msg.encoding in ('rgb8','bgr8'):
                result=packed[:,:msg.width*3].reshape(msg.height,msg.width,3)
                return cv2.cvtColor(result,cv2.COLOR_RGB2BGR) if msg.encoding=='rgb8' else result.copy()
            if msg.encoding in ('16UC1','mono16'):
                return packed[:,:msg.width*2].copy().view('>u2' if msg.is_bigendian else '<u2').reshape(msg.height,msg.width).astype(np.uint16)
            raise ValueError('Unsupported recorded encoding '+msg.encoding)
        for index,(mid,ts) in enumerate(selected,start):
            z=None; dmid=None; delta=None
            if depth:
                j=bisect_left(times,ts)
                possible=[k for k in (j-1,j) if 0<=k<len(depths)]
                if not possible: raise ValueError('No paired native depth')
                k=min(possible,key=lambda k:(abs(times[k]-ts),k))
                dmid,dts=depths[k]; delta=dts-ts
                # An unpaired RGB frame is retained as INVALID, never paired outside tolerance.
                if abs(delta)<=20_000_000: z=image(dmid)
            yield RGBDFrame(image(mid),z,calibration,dict(recording=str(path),
                color_message_id=mid,depth_message_id=dmid,depth_delta_ns=delta,frame_index=index,
                color_timestamp_ms=ts/1e6,color_timestamp_ns=ts,
                depth_pair_valid=z is not None if depth else False,depth_requested=depth))
