"""Workspace/package YAML merging, checked without ROS (launch.Substitution is stubbed if absent)."""
from pathlib import Path
import sys
import tempfile
import types
import unittest

ROOT = Path(__file__).resolve().parents[1]
try:
    from launch import Substitution  # noqa: F401  (real ROS 2 launch)
except ImportError:  # Only the merge logic is tested here; it does not use ROS.
    stub = types.ModuleType('launch'); stub.Substitution = object
    subs = types.ModuleType('launch.substitutions'); subs.LaunchConfiguration = None
    sys.modules.update({'launch': stub, 'launch.substitutions': subs})
sys.path.insert(0, str(ROOT / 'launch'))
import _params  # noqa: E402


class WorkspaceParamsTests(unittest.TestCase):
    ARGS = dict(mode='', python='', frames='', conf='')

    def write(self, directory, name, text):
        path = Path(directory) / name
        path.write_text(text, encoding='utf-8')
        return path

    def test_package_overrides_workspace_and_fills_missing(self):
        with tempfile.TemporaryDirectory() as d:
            g = self.write(d, 'g.yaml', 'visual_component: {python: /usr/bin/python3.12, frames: 100}')
            p = self.write(d, 'p.yaml', 'pkg: {mode: live, conf: 0.25, frames: 7}')
            values = _params.merged('pkg', p, g, self.ARGS)
        self.assertEqual(values, dict(mode='live', python='/usr/bin/python3.12', frames=7, conf=0.25))

    def test_missing_unknown_and_nonscalar_are_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            g = self.write(d, 'g.yaml', 'visual_component: {python: x}')
            for text in ('pkg: {mode: live}', 'pkg: {mode: live, conf: 1, frames: 1, typo: 1}',
                         'pkg: {mode: {a: 1}, conf: 1, frames: 1}', 'pkg: {mode: [], conf: 1, frames: 1}',
                         'pkg: {mode: [[a]], conf: 1, frames: 1}', 'other: {}'):
                with self.subTest(text=text), self.assertRaises(ValueError):
                    _params.merged('pkg', self.write(d, 'p.yaml', text), g, self.ARGS)
            bad = self.write(d, 'bad.yaml', 'visual_component: {not_a_workspace_key: 1}')
            with self.assertRaises(ValueError):
                _params.merged('pkg', self.write(d, 'p.yaml', 'pkg: {mode: a, conf: 1, frames: 1}'), bad, self.ARGS)

    def test_list_values_round_trip_through_launch_text(self):
        self.assertEqual(_params.as_text(['red', 'green_cylinder']), '[red, green_cylinder]')
        for text in ('[red, green_cylinder]', 'red green_cylinder'):
            self.assertEqual(_params.as_list('colors', text), ['red', 'green_cylinder'])
        self.assertEqual(_params.as_list('colors', 'all'), ['all'])
        for text in ('[]', '[1, 2]', ''):
            with self.subTest(text=text), self.assertRaises(ValueError):
                _params.as_list('colors', text)

    def test_shipped_yaml_files_resolve_for_every_launch_argument(self):
        import importlib.util
        for package in ('YOLO_object_detection', 'HSV_blob_grab'):
            source = (ROOT / 'launch' / f'{package}.launch.py').read_text()
            namespace = {}
            exec(source[source.index('ARGUMENTS = {'):source.index('\n}\n') + 3], namespace)
            values = _params.merged(package, ROOT / package / 'config' / 'params.yaml',
                                    _params.GLOBAL_FILE, namespace['ARGUMENTS'])
            with self.subTest(package=package):
                self.assertEqual(values.keys(), namespace['ARGUMENTS'].keys())
                self.assertEqual(values['python'], '/usr/bin/python3.12')
                self.assertEqual(values['frames'], 100)

    def test_workspace_file_holds_only_shared_keys(self):
        self.assertEqual(set(_params.load_global()), _params.GLOBAL_KEYS)


if __name__ == '__main__':
    unittest.main()
