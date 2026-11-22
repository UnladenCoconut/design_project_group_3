"""Persist one result directory; copied from the former shared Segmenter.save."""
import json
from pathlib import Path

import cv2


def save(report, masks, overlay, output):
    """Write result.json, overlay.png and masks/; never overwrite an existing directory."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output / 'masks').mkdir()
    for item, mask in zip(report['instances'], masks):
        if not cv2.imwrite(str(output / item['mask_path']), mask):
            raise IOError(item['mask_path'])
    if not cv2.imwrite(str(output / 'overlay.png'), overlay):
        raise IOError('overlay.png')
    (output / 'result.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
