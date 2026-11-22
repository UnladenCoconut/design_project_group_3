"""Load the archived eye-in-hand extrinsic T_flange_color.

Direction: p_flange = T_flange_color @ p_color (column vectors, metres).
``joint6_flange`` is the myCobot 280-Pi J6 mounting interface, NOT the
two-finger grasp centre (TCP) and NOT the robot base.

The 2026-11-18 result is an OFFLINE CANDIDATE: hold-out residuals were
23-32 mm / 2.2-3.7 deg. ``load_handeye`` refuses it unless the caller passes
``allow_undeployed=True`` explicitly, so nothing uses it by accident.
"""
import json
from pathlib import Path

from .transforms import RigidTransform

DATA = Path(__file__).resolve().parent / 'data'
DEFAULT_HANDEYE = DATA / 'handeye_20261118' / 'result.json'


def load_handeye(path=DEFAULT_HANDEYE, *, allow_undeployed=False):
    """Return (RigidTransform joint6_flange <- color_optical, metadata dict)."""
    document = json.loads(Path(path).read_text(encoding='utf-8'))
    status = str(document.get('status', ''))
    deployed = 'not deployed' not in status and 'candidate' not in status
    if not deployed and not allow_undeployed:
        raise RuntimeError(f'{path}: hand-eye result is not deployed ({status!r}); '
                           'pass allow_undeployed=True only for offline analysis')
    transform = RigidTransform('joint6_flange', 'color_optical', document['T_flange_color_m'])
    metadata = dict(path=str(path), status=status, deployed=deployed,
                    method=document.get('method'), train=document.get('train'),
                    holdout=document.get('holdout'), residuals_mm_deg=document.get('residuals_mm_deg'))
    return transform, metadata
