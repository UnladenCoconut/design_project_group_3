"""Self-contained read-only helper executed ON the arm Pi over SSH.

Only pymycobot plus stdlib; no motion, homing, servo or frame-setting calls.
Importing this file never connects to the robot.
"""
import json
import math
import time


def six(value):
    if (not isinstance(value, (list, tuple)) or len(value) != 6
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError('机器人未返回6个有限数值')
    return list(value)


def read_six(query):
    # Retry only failed readbacks, never movement or an entire capture automatically.
    for attempt in range(3):
        try:
            return six(query())
        except ValueError:
            if attempt == 2:
                raise
            time.sleep(0.08)


def snapshot(robot):
    started = time.time_ns()
    if robot.is_moving() != 0:
        raise ValueError('机械臂未停稳，未保存')
    angles = read_six(robot.get_angles)
    coords = read_six(robot.get_coords)
    check = read_six(robot.get_angles)
    if robot.is_moving() != 0 or max(abs(a - b) for a, b in zip(angles, check)) > 0.5:
        raise ValueError('读取期间机械臂发生移动，未保存')
    return dict(angles=angles, coords=coords, moving=0, reference_frame=None,
                end_type=None, started_ns=started, finished_ns=time.time_ns())


def main():
    import fcntl
    from pathlib import Path
    import signal
    from pymycobot.mycobot280 import MyCobot280

    def timeout(signum, frame):
        raise TimeoutError('机器人读取超时')

    signal.signal(signal.SIGALRM, timeout)
    signal.alarm(8)
    robot = None
    lock = None
    try:
        root = Path.home() / 'arm_hover_mvp'
        root.mkdir(exist_ok=True)
        lock = (root / 'serial.lock').open('a')
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        # Also refuse an existing interactive mc session or other visible serial user.
        import os
        for proc in Path('/proc').glob('[0-9]*'):
            if int(proc.name) == os.getpid():
                continue
            try:
                for fd in (proc / 'fd').iterdir():
                    if str(fd.resolve()) == '/dev/ttyAMA0':
                        raise RuntimeError('串口被进程' + proc.name + '占用；请先关闭已有mc会话')
            except (PermissionError, FileNotFoundError, ProcessLookupError):
                continue
        robot = MyCobot280('/dev/ttyAMA0', 1000000)
        time.sleep(0.2)
        print(json.dumps(snapshot(robot), allow_nan=False), flush=True)
    except Exception as exc:
        print(json.dumps({'error': type(exc).__name__ + ': ' + str(exc)}), flush=True)
        raise SystemExit(1)
    finally:
        signal.alarm(0)
        if robot is not None:
            robot._serial_port.close()
        if lock is not None:
            lock.close()


if __name__ == '__main__':
    main()
