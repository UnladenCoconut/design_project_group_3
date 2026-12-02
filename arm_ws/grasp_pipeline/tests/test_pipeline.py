"""Offline tests: no ROS, camera, ssh or robot. Run from the package root:
    /usr/bin/python3 -m unittest discover -s tests -t . -v
"""
import io
import json
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from calibration.handeye import load_calibration  # noqa: E402
from drivers.robot import mycobot_worker as w  # noqa: E402
from drivers.robot.client import worker_config  # noqa: E402
from drivers.target.hsv_node import pick_detection, wait_for_detection  # noqa: E402
from utils.config import load_config  # noqa: E402
from utils.grasp import check_travel, closing_axis_yaw_deg, plan_from_camera_point  # noqa: E402
from utils.transforms import coords_to_mat, mat_to_coords  # noqa: E402

CFG = load_config()
FIXTURE = str(ROOT / 'tests' / 'fixture_handeye.json')
CAL = load_calibration(dict(CFG['calibration'], handeye_source=FIXTURE), check_hashes=False)
WCFG = worker_config(CFG['robot'], 'angles')
COORDS = [244.8, -47, 148.9, 175.98, -6.76, -134.75]
POINT = [0.02, 0.04, 0.30]


def grasp_cfg(**kw):
    return dict(CFG['grasp'], **kw)


class ConfigTests(unittest.TestCase):
    def test_overrides_and_unknown_keys(self):
        c = load_config(overrides=['grasp.insertion_depth_m=0.02', 'target.label=red'])
        self.assertEqual(c['grasp']['insertion_depth_m'], 0.02)
        self.assertEqual(c['target']['label'], 'red')
        with self.assertRaises(KeyError):
            load_config(overrides=['grasp.insertion=0.02'])

    def test_worker_gets_linear_interface_only_for_vertical(self):
        self.assertEqual(worker_config(CFG['robot'], 'vertical_down')['motion_interface'], 'coords_linear')
        self.assertEqual(worker_config(CFG['robot'], 'preserve_current')['motion_interface'], 'angles')


class GraspPlanTests(unittest.TestCase):
    # Reference values produced by the old guarded_hover/mvp_hover.target_from_camera_point (clearance 0.20 m).
    OLD_VERTICAL = [195.04490578011362, -77.87430396753356, 85.50164203695017, 180.0, 0.0, -134.75]
    OLD_PRESERVE = [206.43886465113863, -74.92382938063746, 85.41908483934014, 175.98, -6.76, -134.75]
    OLD_SURFACE = [202.88301309495688, -87.05520684911339, -199.87135796304983]

    def test_hover_matches_old_mvp(self):
        plan = plan_from_camera_point(POINT, COORDS, CAL, grasp_cfg())
        np.testing.assert_allclose(plan['surface_base_mm'], self.OLD_SURFACE, atol=1e-9)
        np.testing.assert_allclose(plan['poses']['hover']['target_flange_mm_deg'], self.OLD_VERTICAL, atol=1e-9)
        plan = plan_from_camera_point(POINT, COORDS, CAL, grasp_cfg(orientation_mode='preserve_current'))
        np.testing.assert_allclose(plan['poses']['hover']['target_flange_mm_deg'], self.OLD_PRESERVE, atol=1e-9)

    def test_pose_ladder_and_vertical_tcp(self):
        g = grasp_cfg()
        plan = plan_from_camera_point(POINT, COORDS, CAL, g)
        s = np.array(plan['surface_base_mm'])
        z = {k: v['tcp_base_mm'][2] for k, v in plan['poses'].items()}
        self.assertAlmostEqual(z['grasp'], s[2] - g['insertion_depth_m'] * 1000)       # below the top surface
        self.assertAlmostEqual(z['pregrasp'], z['grasp'] + g['pregrasp_offset_m'] * 1000)
        self.assertAlmostEqual(z['retreat'], z['grasp'] + g['retreat_offset_m'] * 1000)
        self.assertAlmostEqual(z['hover'], s[2] + g['hover_clearance_m'] * 1000)
        for pose in plan['poses'].values():
            np.testing.assert_allclose(pose['tcp_base_mm'][:2], s[:2], atol=1e-9)   # straight down
            t = coords_to_mat(pose['target_flange_mm_deg'])
            np.testing.assert_allclose((t @ CAL.T_flange_tcp)[:3, 3] * 1000, pose['tcp_base_mm'], atol=1e-9)
            np.testing.assert_allclose((t @ CAL.T_flange_tcp)[:3, 1], [0, 0, -1], atol=1e-12)  # approach axis down

    def test_compensation_shifts_every_pose(self):
        cfg = dict(CFG['calibration'], handeye_source=FIXTURE, hand_eye_compensation_mm=dict(x=3, y=-2, z=-5))
        cal = load_calibration(cfg, check_hashes=False)
        a = plan_from_camera_point(POINT, COORDS, CAL, grasp_cfg())
        b = plan_from_camera_point(POINT, COORDS, cal, grasp_cfg())
        for name in a['poses']:
            np.testing.assert_allclose(np.subtract(b['poses'][name]['tcp_base_mm'], a['poses'][name]['tcp_base_mm']),
                                       [3, -2, -5], atol=1e-9)

    def test_min_z_and_travel_guards(self):
        with self.assertRaises(ValueError):
            plan_from_camera_point(POINT, COORDS, CAL, grasp_cfg(min_tcp_z_mm=0))   # surface is at -200 mm here
        plan = plan_from_camera_point(POINT, COORDS, CAL, grasp_cfg())
        with self.assertRaises(ValueError):
            check_travel(plan['poses']['grasp'], 100.0)
        with self.assertRaises(ValueError):
            plan_from_camera_point(POINT, COORDS, CAL, grasp_cfg(orientation_mode='tilted'))

    def test_coords_round_trip_and_closing_yaw(self):
        np.testing.assert_allclose(mat_to_coords(coords_to_mat(COORDS)), COORDS, atol=1e-9)
        down = np.diag([1., -1., -1., 1.])          # optical z down, x along base x
        self.assertAlmostEqual(closing_axis_yaw_deg([0, 0, 0, 1], down), 0.0)
        quat_z90 = [0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4)]
        self.assertAlmostEqual(closing_axis_yaw_deg(quat_z90, down), -90.0)


class HSVTargetTests(unittest.TestCase):
    @staticmethod
    def message(stamp_s=100., objects=None, frame='camera_color_optical_frame'):
        locked = dict(label='green_cuboid', status='LOCKED', stable=dict(valid=True, position_m=POINT))
        return json.dumps(dict(stamp_s=stamp_s, frame_id=frame, objects=[locked] if objects is None else objects))

    def test_only_fresh_locked_wanted_label(self):
        after = int(99e9)
        _, o = pick_detection(self.message(), 'green_cuboid', after)
        self.assertEqual(o['stable']['position_m'], POINT)
        self.assertIsNone(pick_detection(self.message(stamp_s=98.), 'green_cuboid', after))
        self.assertIsNone(pick_detection(self.message(), 'red', after))
        collecting = dict(label='green_cuboid', status='COLLECTING', stable=dict(valid=False, position_m=None))
        self.assertIsNone(pick_detection(self.message(objects=[collecting]), 'green_cuboid', after))
        two = json.loads(self.message())['objects'] * 2
        with self.assertRaises(ValueError):
            pick_detection(self.message(objects=two), 'green_cuboid', after)
        with self.assertRaises(ValueError):
            pick_detection(self.message(frame='camera_depth_optical_frame'), 'green_cuboid', after)

    def test_wait_spins_then_unsubscribes(self):
        msgs = [self.message(stamp_s=1.), self.message(objects=[]), self.message(stamp_s=200.)]

        class Msg:
            def __init__(self, data): self.data = data

        class Node:
            destroyed = False
            def create_subscription(self, kind, topic, callback, depth): self.topic, self.cb = topic, callback; return 'sub'
            def destroy_subscription(self, sub): self.destroyed = True

        node = Node()

        def spin(n, timeout_sec):
            if msgs:
                n.cb(Msg(msgs.pop(0)))
        d, _ = wait_for_detection(node, CFG['target'], after_ns=int(150e9), clock=iter(range(100)).__next__,
                                  spin=spin, msg_type=object)
        self.assertEqual(d['stamp_s'], 200.)
        self.assertEqual(node.topic, '/hsv_blob_grab/detections')
        self.assertTrue(node.destroyed)
        node = Node()
        with self.assertRaises(TimeoutError):
            wait_for_detection(node, dict(CFG['target'], timeout_s=3), after_ns=0, clock=iter(range(100)).__next__,
                               spin=lambda n, timeout_sec: None, msg_type=object)
        self.assertTrue(node.destroyed)


class WorkerTests(unittest.TestCase):
    """mycobot_worker.py is the unchanged MVP worker; these are the MVP protocol tests."""
    Q = [0, -45, 0, -45, 0, 45]
    GOAL = [5, -44, -50, 2, 0, 48]
    TARGET = [250, -42, 163, 180, 0, -135]

    class Robot:
        def __init__(self, q, coords, flag=1):
            self.q, self.coords, self.flag, self.sent = q, coords, flag, []
        def get_angles(self): return self.q
        def get_coords(self): return self.coords
        def is_moving(self): return 0
        def get_error_information(self): return 0
        def send_coords(self, *a, **kw): self.sent.append(('coords', a, kw))
        def send_angles(self, a, *args, **kw): self.sent.append(('angles', a)); self.q = a
        def is_in_position(self, data, id=0): self.checked = (data, id); return self.flag
        def stop(self): self.sent.append('stop')

    def test_linear_mode_sends_cartesian_pose_once_and_vendor_checks_it(self):
        c = dict(WCFG, motion_interface='coords_linear')
        r = self.Robot(self.Q, self.TARGET)
        self.assertTrue(w.move_once(r, c, self.Q, self.TARGET, self.Q, lambda row: None, sleep=lambda x: None)['reached'])
        self.assertEqual(r.sent, [('coords', (self.TARGET, 5), {'mode': 1, '_async': True})])
        self.assertEqual(r.checked, (self.TARGET, 1))

    def test_one_joint_send_and_bad_goal_rejected_before_motion(self):
        r = self.Robot(self.Q, self.TARGET)
        self.assertTrue(w.move_once(r, WCFG, self.GOAL, self.TARGET, self.Q, lambda row: None, sleep=lambda x: None)['reached'])
        self.assertEqual(r.sent, [('angles', self.GOAL)])
        r = self.Robot(self.Q, self.TARGET)
        with self.assertRaises(ValueError):
            w.move_once(r, WCFG, [0, 0, 0, 0, 0, 181], self.TARGET, self.Q, lambda row: None)
        self.assertEqual(r.sent, [])

    def test_vendor_flag_decides_arrival_and_timeout_stops(self):
        c = dict(WCFG, motion_interface='coords_linear')
        far = [262, -42, 163, 180, 0, -135]
        result = w.move_once(self.Robot(self.Q, far, 1), c, self.Q, self.TARGET, self.Q, lambda row: None, sleep=lambda x: None)
        self.assertTrue(result['reached'])
        self.assertAlmostEqual(result['position_error_mm'], 12)
        r = self.Robot(self.Q, self.TARGET, 0)
        times = iter([0, 0, 41])
        with self.assertRaises(TimeoutError):
            w.move_once(r, c, self.Q, self.TARGET, self.Q, lambda row: None, clock=lambda: next(times), sleep=lambda x: None)
        self.assertEqual([s if s == 'stop' else s[0] for s in r.sent], ['coords', 'stop'])

    def test_j6_45_only_when_configured(self):
        q = [0, -45, 0, -45, 0, -20]
        self.assertEqual(w.joints(q, WCFG, initial=True), q)
        with self.assertRaises(ValueError):
            w.joints(q, dict(WCFG, require_initial_j6_45=True), initial=True)
        with self.assertRaises(ValueError):
            w.joints([0, -45, 0, -45, 0, -95], WCFG)


class CliTests(unittest.TestCase):
    def test_help_and_goal_choices(self):
        sys.path.insert(0, str(ROOT / 'scripts'))
        import hover
        with self.assertRaises(SystemExit), unittest.mock.patch('sys.stderr', io.StringIO()):
            hover.parse_args(['--goal', 'grasp'])         # grasp/retreat are not executable yet
        a = hover.parse_args(['--goal', 'pregrasp', '--set', 'grasp.insertion_depth_m=0.02'])
        self.assertEqual((a.goal, a.execute), ('pregrasp', False))

    def test_main_plans_without_motion_using_stubs(self):
        """Whole main() with fake rclpy, fake HSV message and fake arm: plan-only must send cancel."""
        import tempfile
        import types
        sys.path.insert(0, str(ROOT / 'scripts'))
        import hover
        sent = []

        class FakeArm:
            def __init__(self, *a): pass
            def __enter__(self): return self
            def __exit__(self, *e): return False
            def snapshot(self): return dict(event='snapshot', coords=COORDS, angles=[0, -45, 0, -45, 0, 45])
            def solve(self, target): sent.append(('solve', target)); return dict(event='plan', goal_deg=[0] * 6)
            def finish(self, execute): sent.append(('finish', execute)); return dict(event='complete', reached=False), False

        logger = types.SimpleNamespace(info=lambda m: None)
        node = types.SimpleNamespace(get_logger=lambda: logger, destroy_node=lambda: None)
        fake_rclpy = types.SimpleNamespace(init=lambda: None, create_node=lambda n: node, try_shutdown=lambda: None,
                                           spin_once=None)
        detection = json.loads(HSVTargetTests.message())
        obj = detection['objects'][0]
        with tempfile.TemporaryDirectory() as tmp, \
                unittest.mock.patch.dict(sys.modules, rclpy=fake_rclpy), \
                unittest.mock.patch.object(hover, 'RemoteArm', FakeArm), \
                unittest.mock.patch.object(hover, 'load_calibration', lambda c: CAL), \
                unittest.mock.patch('drivers.target.hsv_node.wait_for_detection', lambda *a, **k: (detection, obj)), \
                unittest.mock.patch('sys.stdout', io.StringIO()):
            hover.main(['--set', f'paths.results_dir={tmp}'])
            result = json.loads(next(Path(tmp).glob('grasp-*/result.json')).read_text())
        self.assertTrue(result['success'])
        self.assertFalse(result['motion_sent'])
        np.testing.assert_allclose(sent[0][1], GraspPlanTests.OLD_VERTICAL, atol=1e-9)
        self.assertEqual(sent[1], ('finish', False))


import unittest.mock  # noqa: E402

if __name__ == '__main__':
    unittest.main()
