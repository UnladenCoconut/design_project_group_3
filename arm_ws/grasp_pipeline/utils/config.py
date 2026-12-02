"""YAML config loading. Priority: CLI --set overrides > config file."""
from pathlib import Path

import yaml

DEFAULT = Path(__file__).resolve().parent.parent / 'config' / 'default.yaml'


def load_config(path=DEFAULT, overrides=()):
    cfg = yaml.safe_load(Path(path).read_text())
    for item in overrides:              # "grasp.insertion_depth_m=0.02"
        key, _, raw = item.partition('=')
        if not _:
            raise ValueError(f'override must be section.key=value: {item}')
        node = cfg
        *parents, leaf = key.split('.')
        for p in parents:
            node = node[p]
        if leaf not in node:
            raise KeyError(f'unknown config key {key}')
        node[leaf] = yaml.safe_load(raw)
    return cfg
