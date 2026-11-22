"""Launch command building WITHOUT ROS (stand-in `launch` module in a subprocess).

The real-ROS launch tests (test_*_launch.py) are skipped when ROS is not sourced;
these always run, so a broken launch file is caught on any machine.
"""
import json
from pathlib import Path
import subprocess
import sys
import unittest

TESTS = Path(__file__).resolve().parent
ROOT = TESTS.parent


def run(name, **overrides):
    done = subprocess.run([sys.executable, str(TESTS / '_launch_stub_runner.py'), name,
                           *[f'{k}={v}' for k, v in overrides.items()]],
                          cwd=TESTS, capture_output=True, text=True)
    if done.returncode == 3:
        raise ValueError(done.stdout.strip())
    if done.returncode != 0:
        raise AssertionError(done.stderr)
    return json.loads(done.stdout)


class StubbedLaunchTests(unittest.TestCase):
    def test_yolo(self):
        cmd = run('YOLO_object_detection')['cmd']
        self.assertEqual(cmd[1:4], ['-m', 'YOLO_object_detection', 'live'])
        self.assertIn('--preview', cmd)
        with self.assertRaises(ValueError):
            run('YOLO_object_detection', mode='bad')

    def test_hsv_cli(self):
        cmd = run('HSV_blob_grab', colors='[red, green_cylinder]', depth='true', video='false')['cmd']
        index = cmd.index('--colors')
        self.assertEqual(cmd[index + 1:index + 3], ['red', 'green_cylinder'])
        self.assertIn('--depth', cmd)
        self.assertNotIn('--video', cmd)
        self.assertIn('--live', cmd)
        for overrides in (dict(depth='maybe'), dict(colors='[]'), dict(roi='1 2 3')):
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                run('HSV_blob_grab', **overrides)

    def test_hsv_node(self):
        result = run('HSV_blob_grab_node', colors='[red]', window_s='8')
        cmd = result['cmd']
        self.assertEqual(cmd[1:6], ['-m', 'HSV_blob_grab.node', '--ros-args', '-r', '__node:=hsv_blob_grab'])
        params = dict(cmd[i + 1].split(':=', 1) for i, arg in enumerate(cmd) if arg == '-p')
        self.assertEqual((params['colors'], params['window_s'], params['roi']), ('[red]', '8', "''"))
        self.assertEqual(params['hsv_config'], str(ROOT / 'HSV_blob_grab/config/hsv.yaml'))
        self.assertEqual(result['env']['OPENBLAS_NUM_THREADS'], '1')
        for overrides in (dict(rate_hz='0'), dict(roi='a b c d'), dict(publish_overlay='maybe')):
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                run('HSV_blob_grab_node', **overrides)


if __name__ == '__main__':
    unittest.main()
