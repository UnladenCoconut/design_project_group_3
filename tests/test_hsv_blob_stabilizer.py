"""Time-window stabilizer: synthetic 5 Hz camera-frame candidates with known truth."""
import unittest

import numpy as np

from HSV_blob_grab.stabilizer import GraspStabilizer


def axes_for(angle_deg, normal=(0., 0., -1.)):
    n = np.array(normal, float); n /= np.linalg.norm(n)
    e1 = np.array([1., 0., 0.]) - n*n[0]; e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
    a = np.radians(angle_deg); x = np.cos(a)*e1 + np.sin(a)*e2
    return [x.tolist(), np.cross(n, x).tolist(), n.tolist()]


def report(position, angle_deg, *, label='red', color='red', shape='bar', uv=(320., 240.), valid=True, width=0.03):
    pose = dict(valid=valid, position_m=list(position) if valid else None,
                axes_camera=axes_for(angle_deg) if valid else None, jaw_opening_m=width if valid else None)
    return dict(instances=[dict(label=label, color=color, shape=shape, candidate_pose=pose,
                                minimum_rectangle=dict(center_uv=list(uv)))])


def feed(stabilizer, seconds, rate=5., start=0., **kwargs):
    rng = np.random.default_rng(1)
    out = None
    for k in range(int(seconds*rate)):
        t = start + k/rate
        noise = rng.normal(0, 0.0005, 3)
        angle = kwargs.get('angle', 30.) + rng.normal(0, 0.5) + (90.*(k % 2) if kwargs.get('flip90') else 0.) \
            + (180.*(k % 2) if kwargs.get('flip180') else 0.)
        r = report(np.array(kwargs.get('position', (0.02, -0.01, 0.30))) + noise, angle,
                   label=kwargs.get('label', 'red') if not callable(kwargs.get('label')) else kwargs['label'](k),
                   color=kwargs.get('color', 'red'), shape=kwargs.get('shape', 'bar'),
                   valid=kwargs.get('valid', True))
        stabilizer.update(r, timestamp_s=t)
        out = r['instances'][0]
    return out


class StabilizerTests(unittest.TestCase):
    def test_collects_for_the_window_then_locks_on_the_robust_average(self):
        s = GraspStabilizer(window_s=5., min_samples=15)
        early = feed(s, 2.)
        self.assertEqual(early['stable_pose']['status'], 'COLLECTING')
        self.assertFalse(early['stable_pose']['valid'])
        item = feed(s, 6., start=2.)
        pose = item['stable_pose']
        self.assertEqual(pose['status'], 'LOCKED')
        np.testing.assert_allclose(pose['position_m'], [0.02, -0.01, 0.30], atol=0.001)
        x = np.array(pose['axes_camera'][0])
        self.assertAlmostEqual(abs(np.degrees(np.arctan2(x[1], x[0]))) % 180, 30., delta=1.)
        self.assertAlmostEqual(pose['depth_m'], 0.30, delta=0.001)
        self.assertAlmostEqual(pose['jaw_opening_m'], 0.03)
        self.assertIn(item['temporal']['samples'], (25, 26))  # 5 s at 5 Hz, endpoints inclusive

    def test_equivalent_flips_do_not_break_the_axis(self):
        for shape, flag, symmetry in (('bar', 'flip180', 180.), ('square', 'flip90', 90.)):
            with self.subTest(shape=shape):
                s = GraspStabilizer(window_s=5., min_samples=15)
                item = feed(s, 6., shape=shape, **{flag: True})
                self.assertEqual(item['stable_pose']['status'], 'LOCKED', item['temporal'])
                self.assertEqual(item['temporal']['symmetry_deg'], symmetry)
                self.assertLess(item['temporal']['angle_std_deg'], 2.)

    def test_round_objects_lock_without_a_preferred_axis(self):
        s = GraspStabilizer(window_s=5., min_samples=15)
        rng = np.random.default_rng(0)
        for k in range(30):
            r = report((0., 0., 0.25), float(rng.uniform(0, 180)), label='green_cylinder', color='green', shape='round')
            s.update(r, timestamp_s=k/5)
        pose = r['instances'][0]['stable_pose']
        self.assertEqual(pose['status'], 'LOCKED')
        np.testing.assert_allclose(pose['axes_camera'][0], [1., 0., 0.], atol=1e-9)  # camera +x in the plane

    def test_moving_object_is_unstable_until_old_samples_age_out(self):
        s = GraspStabilizer(window_s=5., min_samples=15)
        feed(s, 6.)
        moved = feed(s, 2., start=6., position=(0.06, -0.01, 0.30))
        self.assertEqual(moved['stable_pose']['status'], 'UNSTABLE')
        self.assertFalse(moved['stable_pose']['valid'])
        settled = feed(s, 6., start=8., position=(0.06, -0.01, 0.30))
        self.assertEqual(settled['stable_pose']['status'], 'LOCKED')
        np.testing.assert_allclose(settled['stable_pose']['position_m'][0], 0.06, atol=0.001)

    def test_lost_object_and_missing_depth_never_keep_an_old_pose(self):
        s = GraspStabilizer(window_s=5., min_samples=15, max_gap_s=1.)
        feed(s, 6.)
        no_depth = feed(s, 1.6, start=6., valid=False)
        self.assertEqual(no_depth['stable_pose']['status'], 'NO_POSE')
        s.update(dict(instances=[]), timestamp_s=20.)
        self.assertEqual(s.tracks, {})

    def test_green_label_is_a_majority_vote_on_one_track(self):
        s = GraspStabilizer(window_s=5., min_samples=15)
        item = feed(s, 6., color='green', shape='round',
                    label=lambda k: 'green_cuboid' if k % 5 == 0 else 'green_cylinder')
        self.assertEqual(item['temporal']['label'], 'green_cylinder')
        self.assertEqual(len(s.tracks), 1)

    def test_two_objects_of_different_colours_get_separate_tracks(self):
        s = GraspStabilizer()
        r = dict(instances=[report((0, 0, .3), 0)['instances'][0],
                            report((0.1, 0, .3), 0, label='pink', color='pink', uv=(500., 240.))['instances'][0]])
        s.update(r, timestamp_s=0.)
        self.assertEqual(len({i['track_id'] for i in r['instances']}), 2)

    def test_invalid_settings_are_rejected(self):
        for kwargs in (dict(window_s=0), dict(min_samples=2), dict(min_span_ratio=1.5),
                       dict(max_angle_std_deg=float('nan')), dict(min_inlier_ratio=0)):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                GraspStabilizer(**kwargs)


if __name__ == '__main__':
    unittest.main()
