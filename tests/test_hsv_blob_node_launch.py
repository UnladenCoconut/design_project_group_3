"""HSV_blob_grab_node launch; run with system Python after sourcing ROS 2 setup.bash."""
import unittest

import yaml

from _launch_helper import ROOT, ROS_AVAILABLE, launch_command


def command(package_yaml=None, global_yaml=None, **overrides):
    return launch_command('HSV_blob_grab_node', package_yaml, global_yaml, **overrides)[0]


def params(cmd):
    return dict(cmd[i+1].split(':=', 1) for i, arg in enumerate(cmd) if arg == '-p')


@unittest.skipUnless(ROS_AVAILABLE, 'Run launch tests with ROS system Python after sourcing setup.bash')
class NodeLaunchTests(unittest.TestCase):
    def test_default_command_passes_every_yaml_value_as_ros_parameter(self):
        cmd = command()
        self.assertEqual(cmd[:5], ['/usr/bin/python3.12', '-m', 'HSV_blob_grab.node', '--ros-args', '-r'])
        self.assertEqual(cmd[5], '__node:=hsv_blob_grab')
        p = params(cmd)
        self.assertEqual(p['colors'], '[all]')
        self.assertEqual(p['rate_hz'], '5.0')
        self.assertEqual(p['window_s'], '5.0')
        self.assertEqual(p['roi'], "''")
        self.assertEqual(p['hsv_config'], str(ROOT / 'HSV_blob_grab/config/hsv.yaml'))
        self.assertEqual(p['depth_topic'], '/camera/camera/aligned_depth_to_color/image_raw')

    def test_overrides_and_validation(self):
        p = params(command(colors='[red, green_cylinder]', window_s='8', publish_overlay='false'))
        self.assertEqual((p['colors'], p['window_s'], p['publish_overlay']), ('[red, green_cylinder]', '8', 'false'))
        settings = yaml.safe_load((ROOT / 'HSV_blob_grab/config/params.yaml').read_text())
        settings['HSV_blob_grab_node']['colors'] = ['pink']
        self.assertEqual(params(command(yaml.safe_dump(settings)))['colors'], '[pink]')
        for overrides in (dict(rate_hz='0'), dict(roi='1 2 3'), dict(colors='[]'), dict(publish_overlay='maybe')):
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                command(**overrides)


if __name__ == '__main__':
    unittest.main()
