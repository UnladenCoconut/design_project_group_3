"""Simple hand-eye capture tests. Images are synthetic, never hardware samples."""
import contextlib
import csv
import importlib
import importlib.util
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np


# Deliberately synthetic robot values; not measurements or movement targets.
POSE = {'angles': [1, 2, 3, 4, 5, 6], 'coords': [101, 102, 103, 104, 105, 106]}


class HandeyeCaptureTests(unittest.TestCase):
    def test_space_automatically_pairs_png_and_robot_readback(self):
        capture = importlib.import_module('calibration.capture_handeye')
        frame = np.arange(8 * 12 * 3, dtype=np.uint8).reshape(8, 12, 3)
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(cv2, 'imshow'), \
                patch.object(cv2, 'waitKey', side_effect=[ord(' '), ord('q')]), \
                contextlib.redirect_stdout(io.StringIO()):
            session = capture.CaptureSession(tmp)
            capture.capture_loop(lambda: frame, session, read_pose=lambda: dict(POSE))
            with (Path(tmp) / 'poses.csv').open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            np.testing.assert_array_equal(cv2.imread(str(Path(tmp) / rows[0]['image'])), frame)
            self.assertEqual([float(rows[0][k]) for k in capture.COLUMNS[1:]],
                             POSE['angles'] + POSE['coords'])
            self.assertTrue(all(v == '' for row in rows[1:] for k, v in row.items() if k != 'image'))
            self.assertEqual(session.next_number, 2)

    def test_remote_reader_queries_only_and_returns_paired_six_values(self):
        spec = importlib.util.find_spec('calibration.handeye_robot_readback')
        self.assertIsNotNone(spec, 'read-only robot worker is missing')
        worker = importlib.import_module('calibration.handeye_robot_readback')
        calls = []

        class Robot:
            def get_angles(self):
                calls.append('angles')
                return POSE['angles']

            def get_coords(self):
                calls.append('coords')
                return POSE['coords']

            def is_moving(self):
                calls.append('moving')
                return 0

        result = worker.snapshot(Robot())
        self.assertEqual(result['angles'], POSE['angles'])
        self.assertEqual(result['coords'], POSE['coords'])
        self.assertEqual(result['moving'], 0)
        self.assertIsNone(result['reference_frame'])
        self.assertIsNone(result['end_type'])
        self.assertLessEqual(result['started_ns'], result['finished_ns'])
        self.assertEqual(calls, ['moving', 'angles', 'coords', 'angles', 'moving'])

    def test_ssh_readback_uses_bounded_readonly_helper(self):
        import json
        import subprocess
        capture = importlib.import_module('calibration.capture_handeye')
        self.assertTrue(callable(getattr(capture, 'read_robot_pose', None)),
                        'SSH readback is not connected')
        result = subprocess.CompletedProcess([], 0, json.dumps(POSE), '')
        with patch('subprocess.run', return_value=result) as run:
            actual = capture.read_robot_pose('arm', '/example/control.sock')
        self.assertEqual(actual['angles'], POSE['angles'])
        command = run.call_args.args[0]
        self.assertEqual(command[0], 'ssh')
        self.assertIn('BatchMode=yes', command)
        self.assertIn('/example/control.sock', command)
        self.assertIn('arm', command)
        self.assertEqual(run.call_args.kwargs['timeout'], 15)
        self.assertIn('MyCobot280', command[-1])

    def test_main_default_connects_space_to_robot_reader(self):
        import pyrealsense2 as rs
        capture = importlib.import_module('calibration.capture_handeye')
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(rs, 'pipeline'), patch.object(rs, 'config'), \
                patch.object(cv2, 'destroyAllWindows'), \
                patch.object(capture, 'capture_loop') as loop, \
                patch.object(capture, 'read_robot_pose', create=True, return_value=POSE) as read, \
                contextlib.redirect_stdout(io.StringIO()):
            capture.main(['--output', tmp])
            self.assertIn('read_pose', loop.call_args.kwargs, 'main still uses manual poses')
            loop.call_args.kwargs['read_pose']()
            read.assert_called_once()

    def test_failed_robot_read_does_not_advance_and_next_space_can_retry(self):
        capture = importlib.import_module('calibration.capture_handeye')
        frame = np.full((8, 12, 3), 42, np.uint8)
        from unittest.mock import Mock
        reader = Mock(side_effect=[RuntimeError('synthetic read failure'), dict(POSE)])
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(cv2, 'imshow'), \
                patch.object(cv2, 'waitKey', side_effect=[32, 32, ord('q')]), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            session = capture.CaptureSession(tmp)
            capture.capture_loop(lambda: frame, session, read_pose=reader)
            self.assertEqual(session.next_number, 2)
            self.assertEqual(len(list(Path(tmp).glob('*.png'))), 1)
            self.assertIn('synthetic read failure', output.getvalue())

    def test_invalid_robot_values_never_write_or_advance(self):
        capture = importlib.import_module('calibration.capture_handeye')
        frame = np.zeros((8, 12, 3), np.uint8)
        bad_values = [-1, [], [1] * 5, [1] * 7, [True] * 6, [float('nan')] * 6,
                      [float('inf')] * 6, ['1'] * 6]
        with tempfile.TemporaryDirectory() as tmp:
            session = capture.CaptureSession(tmp)
            original = (Path(tmp) / 'poses.csv').read_bytes()
            for bad in bad_values:
                for key in ['angles', 'coords']:
                    pose = dict(POSE, **{key: bad})
                    with self.subTest(key=key, value=bad), self.assertRaises(ValueError):
                        session.save(frame, pose)
                    self.assertEqual(session.next_number, 1)
                    self.assertEqual((Path(tmp) / 'poses.csv').read_bytes(), original)
                    self.assertFalse(list(Path(tmp).glob('*.png')))

    def test_image_failure_rolls_back_pose_and_number(self):
        capture = importlib.import_module('calibration.capture_handeye')
        with tempfile.TemporaryDirectory() as tmp:
            session = capture.CaptureSession(tmp)
            original = (Path(tmp) / 'poses.csv').read_bytes()
            with patch.object(cv2, 'imencode', return_value=(False, None)), \
                    patch.object(cv2, 'imwrite', return_value=False), self.assertRaises(OSError):
                session.save(np.zeros((8, 12, 3), np.uint8), dict(POSE))
            self.assertEqual((Path(tmp) / 'poses.csv').read_bytes(), original)
            self.assertEqual(session.next_number, 1)
            self.assertEqual(sorted(p.name for p in Path(tmp).iterdir()), ['poses.csv'])

    def test_saved_sidecar_keeps_readback_and_timing(self):
        import json
        capture = importlib.import_module('calibration.capture_handeye')
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            session = capture.CaptureSession(tmp)
            pose = dict(POSE, started_ns=100, finished_ns=200, reference_frame=None, end_type=None)
            session.save(np.zeros((8, 12, 3), np.uint8), pose)
            sidecar = Path(tmp) / 'calibration001.json'
            self.assertTrue(sidecar.exists(), 'paired raw readback metadata is missing')
            saved = json.loads(sidecar.read_text())
            self.assertEqual(saved['robot'], pose)
            self.assertEqual(saved['image'], 'calibration001.png')
            self.assertFalse(saved['hardware_synchronized'])

    def test_space_saves_image_and_prepares_matching_twelve_value_rows(self):
        spec = importlib.util.find_spec('calibration.capture_handeye')
        self.assertIsNotNone(spec, 'simple space-to-save capture script is missing')
        capture = importlib.import_module('calibration.capture_handeye')
        frame = np.arange(12 * 16 * 3, dtype=np.uint8).reshape(12, 16, 3)
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(cv2, 'imshow'), patch.object(cv2, 'waitKey', side_effect=[ord(' '), ord('q')]), \
                contextlib.redirect_stdout(io.StringIO()):
            session = capture.CaptureSession(Path(tmp))
            capture.capture_loop(lambda: frame, session, read_pose=lambda: dict(POSE))
            files = sorted(Path(tmp).glob('calibration*.png'))
            self.assertEqual([p.name for p in files], ['calibration001.png'])
            np.testing.assert_array_equal(cv2.imread(str(files[0])), frame)
            with (Path(tmp) / 'poses.csv').open(newline='') as stream:
                rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 100)
        self.assertEqual(rows[0]['image'], 'calibration001.png')
        self.assertEqual(rows[-1]['image'], 'calibration100.png')
        self.assertEqual(list(rows[0]), ['image', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'x', 'y', 'z', 'rx', 'ry', 'rz'])
        self.assertEqual([float(rows[0][k]) for k in capture.COLUMNS[1:]], POSE['angles'] + POSE['coords'])
        self.assertTrue(all(v == '' for row in rows[1:] for k, v in row.items() if k != 'image'))

    def test_one_hundred_space_presses_save_exactly_001_through_100(self):
        capture = importlib.import_module('calibration.capture_handeye')
        frame = np.full((16, 24, 3), 127, dtype=np.uint8)  # Synthetic image, no board required.
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(cv2, 'imshow'), patch.object(cv2, 'waitKey', return_value=ord(' ')) as keys, \
                contextlib.redirect_stdout(io.StringIO()):
            session = capture.CaptureSession(Path(tmp))
            def read_pose():
                i = session.next_number
                return {'angles': [i] * 6, 'coords': [1000 + i] * 6}
            capture.capture_loop(lambda: frame, session, read_pose=read_pose)
            names = sorted(p.name for p in Path(tmp).glob('calibration*.png'))
            self.assertEqual(names, [f'calibration{i:03d}.png' for i in range(1, 101)])
            np.testing.assert_array_equal(cv2.imread(str(Path(tmp) / names[-1])), frame)
            self.assertEqual(keys.call_count, 100)
            self.assertEqual(session.next_number, 101)
            with (Path(tmp) / 'poses.csv').open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 100)
            self.assertEqual(len(list(Path(tmp).glob('calibration*.json'))), 100)
            for i, row in enumerate(rows, 1):
                self.assertEqual([float(row[k]) for k in capture.COLUMNS[1:]], [i] * 6 + [1000 + i] * 6)

    def test_restart_continues_numbering_and_preserves_filled_pose_table(self):
        capture = importlib.import_module('calibration.capture_handeye')
        frame = np.full((8, 8, 3), 42, dtype=np.uint8)
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            folder = Path(tmp)
            first = capture.CaptureSession(folder)
            first.save(frame, dict(POSE))
            table = folder / 'poses.csv'
            table.write_text('image,j1,j2,j3,j4,j5,j6,x,y,z,rx,ry,rz\ncalibration001.png,1,2,3,4,5,6,7,8,9,10,11,12\n')
            original = table.read_bytes()
            resumed = capture.CaptureSession(folder)
            self.assertEqual(resumed.next_number, 2)
            self.assertEqual(table.read_bytes(), original)
            self.assertEqual(resumed.save(frame, dict(POSE)).name, 'calibration002.png')
            with table.open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual([rows[0][k] for k in capture.COLUMNS[1:]], [str(i) for i in range(1, 13)])
            self.assertEqual([float(rows[1][k]) for k in capture.COLUMNS[1:]], POSE['angles'] + POSE['coords'])

    def test_worker_retries_transient_invalid_readback_but_has_a_limit(self):
        worker = importlib.import_module('calibration.handeye_robot_readback')
        from unittest.mock import Mock
        robot = Mock()
        robot.is_moving.return_value = 0
        robot.get_angles.side_effect = [-1, POSE['angles'], POSE['angles']]
        robot.get_coords.return_value = POSE['coords']
        with patch.object(worker.time, 'sleep'):
            result = worker.snapshot(robot)
        self.assertEqual(result['angles'], POSE['angles'])
        self.assertEqual(robot.get_angles.call_count, 3)
        robot.get_angles.side_effect = None
        robot.get_angles.return_value = -1
        robot.get_angles.reset_mock()
        with patch.object(worker.time, 'sleep'), self.assertRaises(ValueError):
            worker.snapshot(robot)
        self.assertEqual(robot.get_angles.call_count, 3)

    def test_worker_rejects_movement_during_readback(self):
        worker = importlib.import_module('calibration.handeye_robot_readback')
        from unittest.mock import Mock
        robot = Mock()
        robot.is_moving.return_value = 0
        robot.get_angles.side_effect = [POSE['angles'], [20] * 6]
        robot.get_coords.return_value = POSE['coords']
        with self.assertRaises(ValueError):
            worker.snapshot(robot)
        robot.is_moving.return_value = -1
        with self.assertRaises(ValueError):
            worker.snapshot(robot)

    def test_csv_commit_failure_rolls_back_new_files(self):
        capture = importlib.import_module('calibration.capture_handeye')
        with tempfile.TemporaryDirectory() as tmp:
            session = capture.CaptureSession(tmp)
            original = (Path(tmp) / 'poses.csv').read_bytes()
            with patch.object(capture.os, 'replace', side_effect=OSError('synthetic disk failure')), \
                    self.assertRaises(OSError):
                session.save(np.zeros((8, 8, 3), np.uint8), dict(POSE))
            self.assertEqual((Path(tmp) / 'poses.csv').read_bytes(), original)
            self.assertEqual(session.next_number, 1)
            self.assertEqual(sorted(p.name for p in Path(tmp).iterdir()), ['poses.csv'])

    def test_existing_image_and_pose_are_never_overwritten(self):
        capture = importlib.import_module('calibration.capture_handeye')
        frame = np.zeros((8, 8, 3), np.uint8)
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            session = capture.CaptureSession(tmp)
            session.save(frame, dict(POSE))
            original = {p.name: p.read_bytes() for p in Path(tmp).iterdir()}
            session.next_number = 1
            with self.assertRaises((ValueError, FileExistsError)):
                session.save(frame + 1, dict(POSE))
            self.assertEqual({p.name: p.read_bytes() for p in Path(tmp).iterdir()}, original)

    def test_ssh_malformed_json_and_timeout_fail_cleanly(self):
        import subprocess
        capture = importlib.import_module('calibration.capture_handeye')
        cases = ['null', '[]', '1', '{"error":"serial busy"}', 'not-json']
        for text in cases:
            result = subprocess.CompletedProcess([], 0, text, '')
            with self.subTest(text=text), patch('subprocess.run', return_value=result), \
                    self.assertRaises(RuntimeError):
                capture.read_robot_pose()
        with patch('subprocess.run', side_effect=subprocess.TimeoutExpired('ssh', 15)), \
                self.assertRaises(RuntimeError):
            capture.read_robot_pose()

    def test_real_worker_subprocess_to_space_save_with_synthetic_robot(self):
        """Actual python -c worker + JSON + PNG/CSV; only transport/robot/camera are fixtures."""
        import json
        import os
        import shlex
        import subprocess
        import sys
        capture = importlib.import_module('calibration.capture_handeye')
        real_run = subprocess.run
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            root = Path(tmp)
            sdk = root / 'fixture_sdk' / 'pymycobot'
            sdk.mkdir(parents=True)
            (sdk / '__init__.py').write_text('')
            (sdk / 'mycobot280.py').write_text(
                'from pathlib import Path\n'
                'class Port:\n'
                '    def close(self): Path.home().joinpath("port_closed").touch()\n'
                'class MyCobot280:\n'
                '    def __init__(self, port, baud):\n'
                '        assert port == "/dev/ttyAMA0" and baud == 1000000\n'
                '        self._serial_port = Port()\n'
                '    def is_moving(self): return 0\n'
                '    def get_angles(self): return [1,2,3,4,5,6]\n'
                '    def get_coords(self): return [101,102,103,104,105,106]\n')
            env = dict(os.environ, HOME=tmp, PYTHONPATH=str(sdk.parent))

            def local_transport(command, **kwargs):
                argv = shlex.split(command[-1])
                argv[0] = sys.executable
                return real_run(argv, env=env, **kwargs)

            frame = np.arange(10 * 12 * 3, dtype=np.uint8).reshape(10, 12, 3)
            session = capture.CaptureSession(root / 'synthetic_capture')
            with patch('subprocess.run', side_effect=local_transport), \
                    patch.object(cv2, 'imshow'), \
                    patch.object(cv2, 'waitKey', side_effect=[32, ord('q')]):
                capture.capture_loop(lambda: frame, session,
                                     read_pose=lambda: capture.read_robot_pose('fixture-only'))
            self.assertTrue((root / 'port_closed').exists())
            image = session.folder / 'calibration001.png'
            np.testing.assert_array_equal(cv2.imread(str(image)), frame)
            saved = json.loads(image.with_suffix('.json').read_text())
            self.assertEqual(saved['robot']['coords'], POSE['coords'])
            self.assertEqual(saved['robot']['moving'], 0)
            with (session.folder / 'poses.csv').open(newline='') as stream:
                row = next(csv.DictReader(stream))
            self.assertEqual([float(row[k]) for k in capture.COLUMNS[1:]], POSE['angles'] + POSE['coords'])

    def test_missing_pose_cannot_silently_save_photo_only(self):
        capture = importlib.import_module('calibration.capture_handeye')
        with tempfile.TemporaryDirectory() as tmp:
            session = capture.CaptureSession(tmp)
            for pose in [None, {}, [], -1]:
                with self.subTest(pose=pose), self.assertRaises(ValueError):
                    session.save(np.zeros((8, 8, 3), np.uint8), pose)
                self.assertEqual(session.next_number, 1)
                self.assertFalse(list(Path(tmp).glob('*.png')))


if __name__ == '__main__':
    unittest.main()
