"""Shared YAML loading for the visual_component launch files.

Priority (highest first):  name:=value on the command line
                           > <package>/config/params.yaml
                           > config/visual_component.yaml (workspace-wide)
Relative paths are resolved from the workspace root, never from the caller's cwd.
"""
from datetime import datetime
from pathlib import Path
from uuid import uuid4

import yaml
from launch import Substitution
from launch.substitutions import LaunchConfiguration

ROOT = Path(__file__).resolve().parents[1]
GLOBAL_FILE = ROOT / 'config' / 'visual_component.yaml'
GLOBAL_SECTION = 'visual_component'
# Keys the workspace file may define. output_root is used by launch only.
GLOBAL_KEYS = {'python', 'width', 'height', 'fps', 'serial', 'frames', 'preview', 'output_root'}


def root_path(text):
    path = Path(str(text)).expanduser()
    return path if path.is_absolute() else ROOT / path


def _section(path, section):
    document = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(document, dict) or not isinstance(document.get(section), dict):
        raise ValueError(f'{path}: expected a top-level "{section}:" mapping')
    values = document[section]
    for name, value in values.items():
        scalar = lambda v: v is not None and isinstance(v, (str, int, float, bool))
        if not (scalar(value) or (isinstance(value, list) and value and all(scalar(v) for v in value))):
            raise ValueError(f'{path}: {name} must be a scalar or a nonempty list of scalars; '
                             'use "" for empty strings')
    return values


def load_global(path=GLOBAL_FILE):
    values = _section(path, GLOBAL_SECTION)
    unknown = values.keys() - GLOBAL_KEYS
    if unknown:
        raise ValueError(f'{path}: unknown workspace keys {sorted(unknown)}')
    return values


def merged(section, package_file, global_file, arguments):
    """Return {name: value} for every launch argument, workspace keys first."""
    workspace = load_global(global_file)
    package = _section(package_file, section)
    unknown = package.keys() - arguments.keys()
    if unknown:
        raise ValueError(f'{package_file}: unknown keys {sorted(unknown)}')
    values = {name: workspace[name] for name in arguments if name in workspace}
    values.update(package)
    missing = arguments.keys() - values.keys()
    if missing:
        raise ValueError(f'{sorted(missing)} not set in {package_file} or {global_file}')
    return values


def as_text(value):
    if isinstance(value, list):
        return '[' + ', '.join(as_text(v) for v in value) + ']'
    return str(value).lower() if isinstance(value, bool) else str(value)


def as_list(name, text):
    """Parse a launch value such as '[red, green_cylinder]', 'red' or 'red green'."""
    import yaml
    value = yaml.safe_load(text) if text.strip().startswith('[') else text.split()
    if isinstance(value, str):
        value = [value]
    if not isinstance(value, list) or not value or not all(isinstance(v, str) and v for v in value):
        raise ValueError(f'{name} must be a nonempty list of names, e.g. [red, green_cylinder]')
    return value


class YamlDefault(Substitution):
    """Resolve a default at launch time, so params_file/global_params_file overrides work."""

    def __init__(self, section, name, arguments):
        super().__init__()
        self.section, self.name, self.arguments = section, name, arguments

    def describe(self):
        return f'YAML {self.section}.{self.name} (or {GLOBAL_SECTION}.{self.name})'

    def perform(self, context):
        package_file = root_path(LaunchConfiguration('params_file').perform(context))
        global_file = root_path(LaunchConfiguration('global_params_file').perform(context))
        return as_text(merged(self.section, package_file, global_file, self.arguments)[self.name])


def default_output(context, prefix):
    global_file = root_path(LaunchConfiguration('global_params_file').perform(context))
    output_root = root_path(load_global(global_file).get('output_root', 'runs'))
    return output_root / f"{prefix}_{datetime.now().strftime('%Y%m%d_%H%M%S')}_{uuid4().hex[:8]}"


def switch(name, text):
    text = text.lower()
    if text not in ('true', 'false', '1', '0'):
        raise ValueError(f'{name} must be true or false')
    return text in ('true', '1')
