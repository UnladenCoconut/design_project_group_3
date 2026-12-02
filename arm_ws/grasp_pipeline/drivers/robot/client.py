"""PC side of the arm link: starts mycobot_worker.py on the Pi over ssh and speaks its JSON-lines protocol.

Protocol (one run):  hello(config) -> snapshot  |  target -> plan(vendor IK)  |  execute/cancel -> feedback... complete
"""
import json
from pathlib import Path
import shlex
import subprocess

WORKER = Path(__file__).with_name('mycobot_worker.py')

WORKER_KEYS = ('speed', 'timeout_s', 'max_translation_mm', 'max_joint_change_deg', 'require_initial_j6_45',
               'joint_min_deg', 'joint_max_deg')


def worker_config(robot_cfg, orientation_mode):
    c = {k: robot_cfg[k] for k in WORKER_KEYS}
    # Vertical poses must stay vertical along the path: vendor linear Cartesian interpolation.
    c['motion_interface'] = 'coords_linear' if orientation_mode == 'vertical_down' else 'angles'
    return c


class RemoteArm:
    """Context manager around one worker process. Every received line is appended to events_file."""

    def __init__(self, robot_cfg, run_id, worker_cfg, events_file, stderr_path):
        self.cfg, self.run_id, self.worker_cfg = robot_cfg, run_id, worker_cfg
        self.events, self.stderr_path = events_file, stderr_path
        self.process = None

    def __enter__(self):
        cmd = ['ssh', '-S', self.cfg['ssh_socket'], '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', self.cfg['ssh_host'],
               'python3 -u -c ' + shlex.quote(WORKER.read_text())]
        self.process = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=open(self.stderr_path, 'w'), text=True)
        return self

    def __exit__(self, *exc):
        p = self.process
        if p is None:
            return False
        try:
            p.stdin.close()
            p.stdout.close()
        except (BrokenPipeError, OSError):
            pass
        try:
            p.wait(timeout=8)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(timeout=5)
        return False

    def _send(self, data):
        self.process.stdin.write(json.dumps(data, allow_nan=False) + '\n')
        self.process.stdin.flush()

    def _receive(self):
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError('remote worker closed; see remote.stderr, no command replay')
        self.events.write(line)
        data = json.loads(line)
        if data['event'] == 'error':
            raise RuntimeError(data['error'])
        return data

    def snapshot(self):
        self._send(dict(id=self.run_id, config=self.worker_cfg))
        data = self._receive()
        if data['event'] != 'snapshot':
            raise RuntimeError('no initial robot snapshot')
        return data

    def solve(self, target_flange_mm_deg):
        """Vendor IK for the target; the worker re-checks the arm did not move since the snapshot."""
        self._send(dict(target_flange_mm_deg=list(map(float, target_flange_mm_deg))))
        data = self._receive()
        if data['event'] != 'plan':
            raise RuntimeError('no vendor inverse result')
        return data

    def finish(self, execute):
        """Send execute (exactly one motion) or cancel; return (final_event, motion_sent)."""
        self._send(dict(action='execute' if execute else 'cancel', id=self.run_id))
        sent = None if execute else False
        while True:
            event = self._receive()
            if event['event'] == 'command_sent':
                sent = True
            if event['event'] == 'complete':
                break
        rc = self.process.wait(timeout=5)
        if rc != 0:
            raise RuntimeError('worker exit ' + str(rc))
        return event, sent
