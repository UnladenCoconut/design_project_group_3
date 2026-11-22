"""Bounded-window camera candidates. Lost/invalid observations NEVER retain a valid pose."""
from collections import deque
import copy
import numpy as np
from .depth import invalid, matrix_quaternion
from .selection import rectangle_iou


class CandidateTracker:
    def __init__(self,confirm_frames=3,window=5,max_gap_s=.15,association_px=50.,
                 max_jump_m=.02,max_angle_deg=25.):
        if type(confirm_frames) is not int or type(window) is not int or not 2<=confirm_frames<=window<=30:
            raise ValueError('Require 2 <= confirm_frames <= window <= 30')
        for value in (max_gap_s,association_px,max_jump_m,max_angle_deg):
            if isinstance(value,bool) or not np.isfinite(value) or value<=0:
                raise ValueError('Tracking gates must be positive finite')
        self.confirm_frames=confirm_frames; self.window=window; self.max_gap_s=max_gap_s
        self.association_px=association_px; self.max_jump_m=max_jump_m; self.max_angle_deg=max_angle_deg
        self.tracks={}; self.next_id=1; self.last_time=None; self.context=None
        self.last_depth_key=None

    def update(self,report,*,timestamp_s,context_key=None):
        if not np.isfinite(timestamp_s): raise ValueError('Finite source timestamp required')
        if self.context!=context_key:
            self.tracks.clear(); self.context=context_key; self.last_time=None; self.last_depth_key=None
        dt=None if self.last_time is None else timestamp_s-self.last_time
        fresh=dt is None or 0<dt<=self.max_gap_s
        capture=report.get('capture',{})
        depth_key=capture.get('depth_message_id',capture.get('depth_frame_number'))
        if depth_key is not None:
            if depth_key==self.last_depth_key: fresh=False
            self.last_depth_key=depth_key
        if not fresh:
            for track in self.tracks.values(): track['history'].clear()
        self.last_time=timestamp_s
        available=set(self.tracks); used=set()
        # Greedy global pair ordering is deterministic; same colour, displacement AND IoU gates.
        pairs=[]
        for i,item in enumerate(report['instances']):
            rect=item['minimum_rectangle']; center=np.array(rect['center_uv'])
            for tid in available:
                track=self.tracks[tid]; distance=float(np.linalg.norm(center-track['center']))
                iou=rectangle_iou(rect['box_uv'],track['box'])
                if track['label']==item['label'] and distance<=self.association_px and iou>=.1:
                    pairs.append((distance+10*(1-iou),tid,i))
        assignments={}
        for _,tid,i in sorted(pairs):
            if tid not in used and i not in assignments: assignments[i]=tid; used.add(tid)
        for i,item in enumerate(report['instances']):
            tid=assignments.get(i)
            if tid is None:
                tid=self.next_id; self.next_id+=1
                self.tracks[tid]=dict(label=item['label'],history=deque(maxlen=self.window),last=timestamp_s,
                    previous_q=None)
            track=self.tracks[tid]; used.add(tid)
            rect=item['minimum_rectangle']; pose=item['candidate_pose']; history=track['history']
            track.update(center=np.array(rect['center_uv']),box=rect['box_uv'],last=timestamp_s)
            item['track_id']=tid
            stable=invalid('confirming_independent_frames')
            if not fresh:
                stable=invalid('nonmonotonic_duplicate_or_gapped_source_timestamp')
            elif not pose['valid'] or not item['quality']['passed']:
                history.clear(); stable=invalid('current_observation_invalid')
            else:
                measurement=copy.deepcopy(pose)
                axes=np.array(measurement['axes_camera'])
                if history:
                    previous=history[-1][1]; prev_axes=np.array(previous['axes_camera'])
                    if axes[0]@prev_axes[0]<0: axes[:2]*=-1
                    angle=np.rad2deg(np.arccos(np.clip(axes[0]@prev_axes[0],-1,1)))
                    normal_angle=np.rad2deg(np.arccos(np.clip(axes[2]@prev_axes[2],-1,1)))
                    jump=np.linalg.norm(np.array(measurement['position_m'])-previous['position_m'])
                    if jump>self.max_jump_m or max(angle,normal_angle)>self.max_angle_deg:
                        history.clear(); stable=invalid('pose_jump_rejected_reconfirm_required')
                        measurement=None
                if measurement is not None:
                    measurement['axes_camera']=axes.tolist()
                    history.append((timestamp_s,measurement))
                    while history and timestamp_s-history[0][0]>self.max_gap_s*(self.window-1): history.popleft()
                    if len(history)>=self.confirm_frames:
                        samples=[v for _,v in history]
                        averaged_axes=np.median([v['axes_camera'] for v in samples],axis=0)
                        z=averaged_axes[2]; z=z/np.linalg.norm(z)
                        x=averaged_axes[0]-z*(averaged_axes[0]@z); x/=np.linalg.norm(x)
                        y=np.cross(z,x); matrix=np.column_stack([x,y,z])
                        quaternion=matrix_quaternion(matrix)
                        if track['previous_q'] is not None and quaternion@track['previous_q']<0: quaternion=-quaternion
                        track['previous_q']=quaternion
                        stable=dict(valid=True,candidate_only=True,frame_id=pose['frame_id'],
                            position_m=np.median([v['position_m'] for v in samples],axis=0).tolist(),
                            quaternion_xyzw=quaternion.tolist(),axes_camera=matrix.T.tolist(),
                            jaw_opening_m=float(np.median([v['jaw_opening_m'] for v in samples])),
                            reason='confirmed_visible_surface_candidate_not_TCP',
                            estimator='rolling_coordinate_median_and_sign_aligned_axis_median',
                            window_frames=len(history),history_span_s=timestamp_s-history[0][0])
            item['stable_pose']=stable
            item['temporal']=dict(confirmation_count=len(history),required_frames=self.confirm_frames,
                quality=float(min(1.,len(history)/self.confirm_frames)),raw_measurement_preserved=True)
        lost=[]
        for tid in sorted(set(self.tracks)-used):
            track=self.tracks[tid]; track['history'].clear()
            lost.append(dict(track_id=tid,label=track['label'],stable_pose=invalid('lost_or_occluded_now')))
            if timestamp_s-track['last']>self.max_gap_s*2: del self.tracks[tid]
        report.update(lost_tracks=lost,stable_candidate_count=sum(i['stable_pose']['valid'] for i in report['instances']),
            tracking=dict(timestamp_s=timestamp_s,confirm_frames=self.confirm_frames,window=self.window,
                max_gap_s=self.max_gap_s,association_px=self.association_px,max_jump_m=self.max_jump_m,
                max_angle_deg=self.max_angle_deg,display_geometry='current_raw_pixels_not_smoothed'))
        return report
