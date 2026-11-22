"""YOLO_object_detection launch; run with system Python after sourcing ROS 2 setup.bash."""
from pathlib import Path
import unittest

import yaml

from _launch_helper import ROOT, ROS_AVAILABLE, launch_command

PACKAGE_YAML = ROOT / 'YOLO_object_detection' / 'config' / 'params.yaml'
GLOBAL_YAML = ROOT / 'config' / 'visual_component.yaml'


def command(package_yaml=None, global_yaml=None, **overrides):
    return launch_command('YOLO_object_detection', package_yaml, global_yaml, **overrides)[0]


@unittest.skipUnless(ROS_AVAILABLE, 'Run launch tests with ROS system Python after sourcing setup.bash')
class YoloLaunchTests(unittest.TestCase):
    def test_default_launch_builds_live_command_from_both_yaml_files(self):
        cmd = command()
        self.assertEqual(cmd[0], '/usr/bin/python3.12')                       # workspace YAML
        self.assertEqual(cmd[1:4], ['-m', 'YOLO_object_detection', 'live'])  # package YAML
        self.assertIn('--preview', cmd)
        self.assertEqual(cmd[cmd.index('--frames') + 1], '100')
        self.assertIn(str(ROOT / 'YOLO_object_detection' / 'models' / 'best.pt'), cmd)
        self.assertNotIn('--hsv', cmd)
        self.assertEqual(Path(cmd[cmd.index('--output') + 1]).parent, ROOT / 'runs')
        self.assertTrue(Path(cmd[cmd.index('--output') + 1]).name.startswith('YOLO_object_detection_'))

    def test_priority_cli_over_package_over_workspace(self):
        workspace = yaml.safe_load(GLOBAL_YAML.read_text())
        workspace['visual_component'].update(frames=50, fps=15, output_root='elsewhere')
        package = yaml.safe_load(PACKAGE_YAML.read_text())
        package['YOLO_object_detection'].update(conf=0.61, frames=7)
        cmd = command(yaml.safe_dump(package), yaml.safe_dump(workspace), preview='false')
        self.assertEqual(cmd[cmd.index('--conf') + 1], '0.61')
        self.assertEqual(cmd[cmd.index('--frames') + 1], '7')     # package beats workspace
        self.assertEqual(cmd[cmd.index('--fps') + 1], '15')       # workspace value used
        self.assertNotIn('--preview', cmd)                        # command line beats both
        self.assertEqual(Path(cmd[cmd.index('--output') + 1]).parent, ROOT / 'elsewhere')

    def test_invalid_yaml_rejected(self):
        for content in ('[]', 'YOLO_object_detection: {}', 'YOLO_object_detection: [1, 2]',
                        'YOLO_object_detection: {mode: live, hsv: true}'):
            with self.subTest(content=content), self.assertRaises(ValueError):
                command(content)
        with self.assertRaises(ValueError):
            command(None, 'visual_component: {unknown_key: 1}')
        with self.assertRaises(ValueError):
            command(mode='invalid')

    def test_replay_uses_workspace_relative_assets_and_unique_outputs(self):
        first, second = command(mode='replay'), command(mode='replay')
        self.assertEqual(first[3], 'replay')
        self.assertEqual(first[first.index('--rgb') + 1], str(ROOT / 'samples/blue/rgb.png'))
        self.assertNotIn('--frames', first)
        self.assertNotEqual(first[first.index('--output') + 1], second[second.index('--output') + 1])


if __name__ == '__main__':
    unittest.main()
