"""Runs ON the arm Pi (sent over ssh as `python3 -c`). Must stay self-contained: stdlib + pymycobot.
One snapshot -> vendor IK for one target -> optional single move with vendor arrival check.
Imported locally without connecting or moving anything."""
import json
import math
import os
from pathlib import Path
import select
import signal
import sys
import time


def six(a):
    if not isinstance(a,(list,tuple)) or len(a)!=6 or any(type(x) not in (int,float) or not math.isfinite(x) for x in a):
        raise ValueError('missing/nonfinite six-axis data')
    return list(a)


def joints(q,c,initial=False):
    q=six(q)
    if any(not lo<=v<=hi for v,lo,hi in zip(q,c['joint_min_deg'],c['joint_max_deg'])):
        raise ValueError('joint limit')
    if not -90<=q[5]<=180:raise ValueError('J6 target range')
    # 45 +/- 5 only for a run that must start from the initial pose (config flag, default off).
    # After a camera-above move J6 legitimately differs, and the next run must still start.
    if initial and c.get('require_initial_j6_45',False) and not 40<=q[5]<=50:
        raise ValueError('initial J6 outside 45 +/- 5')
    return q


def move_once(m,c,goal,target,expected,emit,clock=time.monotonic,sleep=time.sleep,ack_reader=None):
    goal=joints(goal,c);target=six(target);expected=joints(expected,c,initial=True)
    if type(c['speed']) is not int or not 1<=c['speed']<=10:raise ValueError('speed outside 1..10')
    if not 0<c['timeout_s']<=60:raise ValueError('invalid timeout')
    current=joints(m.get_angles(),c,initial=True)
    if max(abs(a-b) for a,b in zip(current,expected))>.5 or m.is_moving()!=0:
        raise ValueError('robot moved since camera snapshot')
    if max(abs(a-b) for a,b in zip(current,goal))>c['max_joint_change_deg']:
        raise ValueError('unexpected inverse-kinematics branch')
    issued=False;stable=0;deadline=clock()+c['timeout_s']
    try:
        issued=True
        if c.get('motion_interface','angles')=='coords_linear':
            m.send_coords(target,c['speed'],mode=1,_async=True)
        else:
            m.send_angles(goal,c['speed'],_async=True)  # exactly one command, no retry
        emit(dict(event='command_sent',motion_sent=True,goal_deg=goal,speed=c['speed']))
        if ack_reader is not None:
            # Consume the pending send response, without issuing SEND_ANGLES again.
            # The installed SDK's serial reader accepts the first framed packet.
            ack=ack_reader()
            emit(dict(event='motion_ack',raw_hex=ack.hex() if ack else None))
        coords_mode=c.get('motion_interface','angles')=='coords_linear'
        while clock()<deadline:
            q=joints(m.get_angles(),c);coords=six(m.get_coords());moving=m.is_moving();error=m.get_error_information()
            if error not in (0,-1,None):raise RuntimeError('controller error '+str(error))
            if moving not in (0,1):raise RuntimeError('invalid moving feedback')
            # Arrival is decided by the vendor SDK (firmware tolerance), against what was actually sent:
            # the Cartesian target in coords mode (id=1), the joint goal in angles mode (id=0).
            in_position=m.is_in_position(target if coords_mode else goal,1 if coords_mode else 0)
            # Errors below are logged for the record only; they no longer decide arrival.
            qe=max(abs(a-b) for a,b in zip(q,goal));pe=math.dist(coords[:3],target[:3])
            re=max(abs((a-b+180)%360-180) for a,b in zip(coords[3:],target[3:]))
            row=dict(event='feedback',angles=q,coords=coords,moving=moving,error=error,in_position=in_position,
                     joint_error_deg=qe,position_error_mm=pe,orientation_error_deg=re)
            emit(row)
            reached=moving==0 and in_position==1
            stable=stable+1 if reached else 0
            if stable>=3:return dict(row,event='complete',reached=True,motion_sent=True)
            sleep(.15)
        raise TimeoutError('motion timeout')
    except BaseException:
        if issued:
            m.stop()
            try:emit(dict(event='stop_sent',motion_sent=True))
            except (BrokenPipeError,OSError):pass
        raise


def snapshot(m):
    data=dict(angles=six(m.get_angles()),coords=six(m.get_coords()),moving=m.is_moving(),
              reference=m.get_reference_frame(),end_type=m.get_end_type(),tool=m.get_tool_reference(),world=m.get_world_reference())
    if data['moving']!=0 or data['reference']!=0 or data['end_type']!=0:
        raise ValueError('requires stationary base/flange mode')
    if any(abs(v)>1e-6 for key in ['tool','world'] for v in six(data[key])):
        raise ValueError('nonzero controller tool/world offset')
    return data


def main():
    import fcntl
    from pymycobot.mycobot280 import MyCobot280
    from pymycobot.error import RobotLimit
    from pymycobot.common import ProtocolCode
    def timeout(signum,frame):raise TimeoutError('worker timeout/interruption')
    for sig in [signal.SIGALRM,signal.SIGTERM,signal.SIGHUP,signal.SIGINT]:signal.signal(sig,timeout)
    signal.alarm(75)
    def receive(seconds=30):
        if not select.select([sys.stdin],[],[],seconds)[0]:raise TimeoutError('no client command')
        line=sys.stdin.readline()
        if not line:raise EOFError('client disconnected')
        return json.loads(line)
    hello=receive();c=hello['config'];run_id=hello['id']
    if len(run_id)!=32 or any(x not in '0123456789abcdef' for x in run_id):raise ValueError('bad run id')
    root=Path.home()/'arm_hover_mvp';root.mkdir(exist_ok=True)
    lock=open(root/'serial.lock','a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    # Refuse another visible user process owning the robot serial device.
    for proc in Path('/proc').glob('[0-9]*'):
        if int(proc.name)==os.getpid():continue
        try:
            if any(str(fd.resolve())=='/dev/ttyAMA0' for fd in (proc/'fd').iterdir()):
                raise RuntimeError('robot serial already owned by '+proc.name)
        except (PermissionError,FileNotFoundError,ProcessLookupError):pass
    log=open(root/(run_id+'.jsonl'),'x',buffering=1)
    def emit(row):
        row=dict(row,remote_log=str(root/(run_id+'.jsonl')),time_ns=time.time_ns())
        line=json.dumps(row,allow_nan=False);log.write(line+'\n');print(line,flush=True)
    m=MyCobot280('/dev/ttyAMA0',1000000);time.sleep(.2)
    limits=RobotLimit.robot_limit['MyCobot280']
    c['joint_min_deg']=[max(a,b) for a,b in zip(c['joint_min_deg'],limits['angles_min'])]
    c['joint_max_deg']=[min(a,b) for a,b in zip(c['joint_max_deg'],limits['angles_max'])]
    try:
        before=snapshot(m);joints(before['angles'],c,initial=True);emit(dict(event='snapshot',**before))
        request=receive();target=six(request['target_flange_mm_deg'])
        if math.dist(before['coords'][:3],target[:3])>c['max_translation_mm']:raise ValueError('target travel too large')
        if any(not lo<=v<=hi for v,lo,hi in zip(target,limits['coords_min'],limits['coords_max'])):
            raise ValueError('controller coordinate range')
        after=snapshot(m)
        if max(abs(a-b) for a,b in zip(before['angles'],after['angles']))>.5:raise ValueError('moved during camera capture')
        goal=joints(m.solve_inv_kinematics(target,after['angles']),c)
        emit(dict(event='plan',goal_deg=goal,target_flange_mm_deg=target,current_angles=after['angles'],motion_sent=False))
        action=receive(10)
        if action!={'action':'execute','id':run_id}:
            emit(dict(event='complete',reached=False,motion_sent=False));return
        signal.alarm(int(c['timeout_s'])+3)
        opcode=ProtocolCode.SEND_COORDS if c.get('motion_interface')=='coords_linear' else ProtocolCode.SEND_ANGLES
        emit(move_once(m,c,goal,target,after['angles'],emit,ack_reader=lambda:m._read(opcode)))
    except BaseException as exc:
        try:emit(dict(event='error',error=type(exc).__name__+': '+str(exc)))
        except (BrokenPipeError,OSError):pass
        raise
    finally:
        signal.alarm(0);log.close();m._serial_port.close();lock.close()

if __name__=='__main__':main()
