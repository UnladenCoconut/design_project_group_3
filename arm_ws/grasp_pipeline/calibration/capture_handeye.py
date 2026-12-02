#!/usr/bin/python3
"""空格自动保存照片 + joints + coords；不检测棋盘、不求解、不发送运动。

运行：/usr/bin/python3 capture_handeye.py
空格：通过SSH只读获取机械臂参数，保存原始彩色图 calibration001.png ... calibration100.png。
Q / Esc：退出；拍满100张也会退出。预览窗口需要获得键盘焦点。
同目录 poses.csv：按照片编号自动写入 J1..J6 和 x,y,z,rx,ry,rz，共12个值。
前6项单位为度；后6项依次为 mm,mm,mm,度,度,度。
同名JSON保留原始机器人读数及读取时间；不是硬件同步，拍照期间请保持机械臂静止。

只打开D435彩色流640×480；先关闭正在占用相机的ROS驱动或Viewer。
先关闭占用机械臂串口的mc/Python会话。默认SSH别名arm，Pi串口/dev/ttyAMA0，1000000波特。
密码登录先在你自己的终端建立复用连接（密码只在SSH提示中输入）：
ssh -o ControlMaster=auto -o ControlPersist=1h -S ~/.hermes/cache/scratch/arm-interactive.sock -fN arm
再次运行会接着已有照片编号拍摄，保留已填CSV；不会给旧照片补写当前读数。
读取失败/未停稳/保存失败时不推进编号，请看终端错误后再按空格。
"""
import argparse
import csv
import io
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import time

import cv2
import numpy as np

SERIAL = '134322071576'
TOTAL = 100
DEFAULT_OUTPUT = Path(__file__).resolve().parent / 'data' / 'handeye_capture'
COLUMNS = ['image', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'x', 'y', 'z', 'rx', 'ry', 'rz']
DEFAULT_SOCKET = str(Path.home() / '.hermes/cache/scratch/arm-interactive.sock')


def read_robot_pose(host='arm', socket=DEFAULT_SOCKET):
    worker = Path(__file__).with_name('handeye_robot_readback.py').read_text(encoding='utf-8')
    command = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5',
               '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=1']
    if socket:
        command += ['-S', str(socket)]
    command += [host, 'python3 -u -c ' + shlex.quote(worker)]
    try:
        result = subprocess.run(command, capture_output=True, text=True,
                                stdin=subprocess.DEVNULL, timeout=15)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError('SSH/机器人读取超时；本次未保存') from exc
    try:
        data = json.loads(result.stdout)
    except (ValueError, TypeError) as exc:
        raise RuntimeError('无法读取机械臂：' + result.stderr.strip()
                           + '\n请先建立SSH复用连接，或关闭占用串口的mc会话。') from exc
    if not isinstance(data, dict):
        raise RuntimeError('机器人返回格式错误，本次未保存')
    if result.returncode or data.get('error'):
        raise RuntimeError(data.get('error') or result.stderr.strip() or 'SSH读取失败')
    return data


class CaptureSession:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        existing = [int(p.stem[len('calibration'):])
                    for p in self.folder.glob('calibration[0-9][0-9][0-9].png')]
        self.next_number = max(existing, default=0) + 1
        table = self.folder / 'poses.csv'
        if not table.exists():
            with table.open('x', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(COLUMNS)
                writer.writerows([[f'calibration{i:03d}.png'] + [''] * 12 for i in range(1, TOTAL + 1)])

    def save(self, frame, pose):
        if not isinstance(pose, dict):
            raise ValueError("缺少机器人读数，未保存")
        path = self.folder / f'calibration{self.next_number:03d}.png'
        if not 1 <= self.next_number <= TOTAL:
            raise ValueError('已拍满100张')
        values = []
        for key in ['angles', 'coords']:
            part = pose.get(key)
            if (not isinstance(part, (list, tuple)) or len(part) != 6
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in part)):
                raise ValueError('机器人' + key + '未返回6个有限数值；未保存')
            values.extend(part)
        ok, encoded = cv2.imencode('.png', frame)
        if not ok:
            raise OSError(f'照片保存失败：{path}')
        created, temporary = [], None
        try:
            if pose is not None:
                table = self.folder / 'poses.csv'
                original = table.read_bytes()
                reader = csv.DictReader(io.StringIO(original.decode('utf-8')))
                if reader.fieldnames != COLUMNS:
                    raise ValueError('poses.csv表头不匹配，未改动原文件')
                rows = list(reader)
                if any(set(row) != set(COLUMNS) or None in row.values() for row in rows):
                    raise ValueError('poses.csv行格式错误，未改动原文件')
                names = [r['image'] for r in rows]
                if len(set(names)) != len(names):
                    raise ValueError('poses.csv有重复照片名，未改动原文件')
                row = next((r for r in rows if r['image'] == path.name), None)
                if row is None:
                    row = dict.fromkeys(COLUMNS, '')
                    row['image'] = path.name
                    rows.append(row)
                if any(row[k].strip() for k in COLUMNS[1:]):
                    raise ValueError('同编号已有位姿，拒绝覆盖：' + path.name)
                row.update(zip(COLUMNS[1:], values))
                with tempfile.NamedTemporaryFile(mode='w', newline='', encoding='utf-8',
                                                 prefix='.poses-', suffix='.tmp',
                                                 dir=self.folder, delete=False) as stream:
                    temporary = Path(stream.name)
                    writer = csv.DictWriter(stream, fieldnames=COLUMNS)
                    writer.writeheader()
                    writer.writerows(rows)
                    stream.flush()
                    os.fsync(stream.fileno())
                metadata = dict(image=path.name, robot=pose, saved_local_ns=time.time_ns(),
                                hardware_synchronized=False,
                                units='J1..J6 deg; x/y/z mm; rx/ry/rz deg')
                raw = (json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False) + '\n').encode('utf-8')
                sidecar = path.with_suffix('.json')
                with sidecar.open('xb') as stream:
                    created.append(sidecar)
                    stream.write(raw)
            with path.open('xb') as stream:
                created.append(path)
                stream.write(encoded.tobytes())
            if table.read_bytes() != original:
                raise RuntimeError('poses.csv被其他程序修改，本次未保存；请勿同时编辑CSV')
            os.replace(temporary, table)
        except BaseException:
            for item in created:
                item.unlink(missing_ok=True)
            raise
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        self.next_number += 1
        print(f'Saved: {path.name}  joints + coords 已写入 poses.csv', flush=True)
        return path


def capture_loop(read_frame, session, read_pose):
    """One space saves the unannotated frame plus a fresh robot readback."""
    while session.next_number <= TOTAL:
        frame = read_frame()
        if frame is None:
            continue
        preview = frame.copy()
        cv2.putText(preview, f'Next: calibration{session.next_number:03d} / {TOTAL}  SPACE=save  Q=quit',
                    (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 0), 1)
        cv2.imshow('Hand-eye capture', preview)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), ord('Q'), 27):
            break
        if key == ord(' '):
            try:
                pose = read_pose()
                session.save(frame, pose)
            except (OSError, RuntimeError, ValueError) as exc:
                print(f'未保存，不推进编号：{exc}', flush=True)
    if session.next_number > TOTAL:
        print('100张已拍完。', flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT, help='照片和 poses.csv 的保存目录')
    parser.add_argument('--ssh-host', default='arm', help='机械臂SSH主机（默认arm）')
    parser.add_argument('--ssh-socket', default=DEFAULT_SOCKET, help='已登录SSH复用socket；空字符串不用复用')
    args = parser.parse_args(argv)
    session = CaptureSession(args.output)
    print(f'保存目录：{session.folder.resolve()}\n空格保存图片 + joints + coords；Q/Esc退出。\n'
          '请先停稳机械臂，关闭其他串口和相机用户。失败不推进编号。', flush=True)
    if session.next_number > TOTAL:
        print('这个目录已经拍到100张；另一次采集可用 --output 指定新目录。')
        return
    import pyrealsense2 as rs
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device(SERIAL)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    pipeline.start(config)
    try:
        def read_frame():
            color = pipeline.wait_for_frames().get_color_frame()
            return np.asanyarray(color.get_data()) if color else None
        capture_loop(read_frame, session,
                     read_pose=lambda: read_robot_pose(args.ssh_host, args.ssh_socket))
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
