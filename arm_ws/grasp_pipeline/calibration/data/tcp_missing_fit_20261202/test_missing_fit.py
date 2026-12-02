"""Synthetic missing-record inference only; no robot measurements here."""
import importlib.util
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation


class MissingFitTests(unittest.TestCase):
    def test_missing_corner_identified_but_within_corner_pose_not_identifiable(self):
        path = Path(__file__).with_name('fit_missing.py')
        self.assertTrue(path.exists(), 'missing-record enumeration not implemented')
        spec = importlib.util.spec_from_file_location('missing_fit', path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        rng = np.random.default_rng(46)
        truth = np.array([7., 5., 121.])
        anchor = {}
        block = []
        for row in [1, 5]:
            for col in range(1, 7):
                fixed = np.array([300.-25.*col, 80.-25.*row, -90.])
                for pose in range(1, 6):
                    t = np.eye(4)
                    t[:3, :3] = Rotation.random(random_state=rng).as_matrix()
                    t[:3, 3] = fixed-t[:3, :3]@truth
                    key = (row, col, pose)
                    if row == 5 and col >= 4:
                        if key != (5, 5, 3):
                            block.append(t)
                    else:
                        anchor[key] = t
        out = mod.evaluate_candidates(anchor, block)
        best = min(x['all_rms_mm'] for x in out)
        winners = [x['missing_index'] for x in out if abs(x['all_rms_mm']-best)<1e-8]
        self.assertEqual(winners, [[5, 5, i] for i in range(1, 6)])
        self.assertEqual(len(out), 15)
        self.assertLess(best, 1e-8)
        for x in out:
            if x['missing_index'][1] == 5:
                np.testing.assert_allclose(x['tip_flange_mm'], truth, atol=1e-8)
        self.assertGreater(min(x['all_rms_mm'] for x in out if x['missing_index'][1] != 5), 1.)


if __name__ == '__main__':
    unittest.main()
