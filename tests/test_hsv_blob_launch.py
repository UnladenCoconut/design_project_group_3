"""HSV_blob_grab launch; run with system Python after sourcing ROS 2 setup.bash."""
from pathlib import Path
import unittest

import yaml

from _launch_helper import ROOT, ROS_AVAILABLE, launch_command

PACKAGE_YAML = ROOT / 'HSV_blob_grab' / 'config' / 'params.yaml'


def command(package_yaml=None, global_yaml=None, **overrides):
    return launch_command('HSV_blob_grab', package_yaml, global_yaml, **overrides)


@unittest.skipUnless(ROS_AVAILABLE, 'Run launch tests with ROS system Python after sourcing setup.bash')
class HSVBlobLaunchTests(unittest.TestCase):
    def test_default_live_command(self):
        cmd, _ = command()
        self.assertEqual(cmd[:3], ['/usr/bin/python3.12', '-m', 'HSV_blob_grab'])
        self.assertIn('--live', cmd)
        self.assertIn('--preview', cmd)
        self.assertEqual(cmd[cmd.index('--frames') + 1], '100')
        self.assertEqual(cmd[cmd.index('--colors') + 1], 'all')
        self.assertEqual(cmd[cmd.index('--square-fill-ratio') + 1], '0.88')
        self.assertEqual(cmd[cmd.index('--hsv-config') + 1], str(ROOT / 'HSV_blob_grab/config/hsv.yaml'))
        self.assertEqual(Path(cmd[cmd.index('--output') + 1]).parent, ROOT / 'runs')

    def test_depth_configuration_and_cli_override(self):
        cmd, _ = command(mode='replay', depth='true', depth_image='samples/blue/depth.png',
                         calibration='samples/blue/calibration.json', min_quality='0.3', confirm_frames='4')
        self.assertIn('--depth', cmd)
        self.assertEqual(cmd[cmd.index('--min-quality') + 1], '0.3')
        self.assertEqual(cmd[cmd.index('--confirm-frames') + 1], '4')
        self.assertIn(str(ROOT / 'samples/blue/depth.png'), cmd)
        self.assertNotIn('--depth', command(depth='false')[0])
        with self.assertRaises(ValueError):
            command(depth='maybe')

    def test_only_limits_blas_subprocess_oversubscription(self):
        self.assertEqual(command()[1].get('OPENBLAS_NUM_THREADS'), '1')

    def test_yaml_overrides_roi_and_unique_replay_output(self):
        settings = yaml.safe_load(PACKAGE_YAML.read_text())
        settings['HSV_blob_grab'].update(mode='replay', colors=['blue'], roi='10 20 100 120')
        cmd, _ = command(yaml.safe_dump(settings), colors='[red, green_cylinder]', roi='30 40 130 140')
        index = cmd.index('--colors')
        self.assertEqual(cmd[index + 1:index + 3], ['red', 'green_cylinder'])
        cmd_yaml, _ = command(yaml.safe_dump(settings))
        self.assertEqual(cmd_yaml[cmd_yaml.index('--colors') + 1], 'blue')
        index = cmd.index('--roi')
        self.assertEqual(cmd[index + 1:index + 5], ['30', '40', '130', '140'])
        self.assertNotIn('--live', cmd)
        self.assertNotIn('--frames', cmd)
        self.assertIn('--no-preview', cmd)
        self.assertEqual(cmd[cmd.index('--rgb') + 1], str(ROOT / 'samples/red_2/rgb.png'))
        second, _ = command(mode='replay')
        self.assertNotEqual(cmd[cmd.index('--output') + 1], second[second.index('--output') + 1])

    def test_invalid_mode_preview_roi_and_config(self):
        for overrides in (dict(mode='invalid'), dict(preview='maybe'), dict(roi='1 2 3'),
                          dict(roi='0 0 x 20'), dict(roi='20 0 10 20')):
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                command(**overrides)
        with self.assertRaises(ValueError):
            command(colors='[]')
        for content in ('[]', 'HSV_blob_grab: {}', 'HSV_blob_grab: [1]'):
            with self.subTest(content=content), self.assertRaises(ValueError):
                command(content)
        cmd, _ = command(preview='false', serial='test-serial')
        self.assertIn('--no-preview', cmd)
        self.assertEqual(cmd[cmd.index('--serial') + 1], 'test-serial')


if __name__ == '__main__':
    unittest.main()
