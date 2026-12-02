"""Target source: LOCKED stable pose from the HSV_blob_grab node (/hsv_blob_grab/detections)."""
import json

import numpy as np


def pick_detection(message, label, after_ns):
    """One detections JSON string -> (detection, object) or None.

    Only a LOCKED stable pose of `label`, stamped after the robot snapshot, is used.
    More than one LOCKED object of that label is refused (exactly one target)."""
    d = json.loads(message)
    if not np.isfinite(d.get('stamp_s', np.nan)) or d['stamp_s'] * 1e9 < after_ns:
        return None
    if 'color_optical' not in str(d.get('frame_id', '')):
        raise ValueError('detections not in a colour optical frame: ' + str(d.get('frame_id')))
    found = [o for o in d['objects']
             if o.get('label') == label and o.get('status') == 'LOCKED' and o['stable']['valid']]
    if len(found) > 1:
        raise ValueError(f'{len(found)} locked {label} objects; need exactly one')
    return (d, found[0]) if found else None


def wait_for_detection(node, target_cfg, after_ns, clock, spin, msg_type=None):
    """Spin `node` until one LOCKED target newer than after_ns arrives; returns (detection, object)."""
    if msg_type is None:
        from std_msgs.msg import String as msg_type
    inbox = []
    sub = node.create_subscription(msg_type, target_cfg['detections_topic'], lambda m: inbox.append(m.data), 10)
    deadline = clock() + float(target_cfg['timeout_s'])
    try:
        while clock() < deadline:
            spin(node, timeout_sec=.2)
            while inbox:
                picked = pick_detection(inbox.pop(0), target_cfg['label'], after_ns)
                if picked is not None:
                    return picked
        raise TimeoutError(f"no LOCKED {target_cfg['label']} on {target_cfg['detections_topic']} within "
                           f"{target_cfg['timeout_s']} s; is the camera driver + HSV node running with this colour?")
    finally:
        node.destroy_subscription(sub)
