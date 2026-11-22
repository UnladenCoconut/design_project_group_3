"""YOLO instance segmentation + calibrated RGB-D visible-surface XYZ, without camera I/O."""
import json
from pathlib import Path
import time

import cv2
import numpy as np

from RGBD_calibration.geometry import load_calibration, project_depth, localize_mask
from .grasp import GraspEstimator

CLASSES = ['blue', 'green_1', 'green_cylinder', 'pink', 'purple', 'red', 'yellow']
RAW_CLASSES = ['blue', 'green_1', 'green_cylinder', 'pink', 'purple', 'red_1', 'red_2', 'yellow']


class Segmenter:
    """YOLO frontend plus RGB-D processing/save/run (HSV now lives in HSV_blob_grab)."""

    def __init__(self, model, confidence=.25, imgsz=384, device='cpu'):
        # Lazy import: importing this module must not initialize torch/ultralytics.
        from ultralytics import YOLO
        model = Path(model)
        if not model.is_file():
            raise FileNotFoundError(model)
        self.model = YOLO(str(model))
        if list(self.model.names.values()) != RAW_CLASSES:
            raise ValueError('Expected original eight-class block segmentation checkpoint')
        self.confidence, self.imgsz, self.device = confidence, imgsz, device
        self.grasp_estimator = GraspEstimator()

    def _backend_report(self):
        return dict(segmentation_backend='yolo', model_architecture_classes=8,
                    duplicate_policy='merged_class_mask_iou_nms', mask_nms_iou=.5)

    def _segment(self, bgr):
        """Return candidates in stable, descending-confidence order."""
        prediction = self.model.predict(bgr, imgsz=self.imgsz, conf=self.confidence,
                                        retina_masks=True, device=self.device, verbose=False)[0]
        if prediction.masks is None:
            return []
        order = sorted(range(len(prediction.masks.data)),
                       key=lambda j: (-float(prediction.boxes.conf[j]), j))
        candidates = []
        for j in order:
            raw = int(prediction.boxes.cls[j])
            cls = 5 if raw in (5, 6) else (6 if raw == 7 else raw)
            candidates.append(dict(instance_index=j, raw_class_id=raw,
                raw_class_name=RAW_CLASSES[raw], class_id=cls, label=CLASSES[cls],
                confidence=float(prediction.boxes.conf[j]),
                mask=(prediction.masks.data[j].cpu().numpy() > .5).astype(np.uint8)))
        return candidates

    def run(self, rgb, depth, calibration, output):
        """Replay native depth PNG. Refuse an existing output directory."""
        output = Path(output)
        if output.exists():
            raise FileExistsError(output)
        bgr = cv2.imread(str(rgb), cv2.IMREAD_COLOR)
        native = cv2.imread(str(depth), cv2.IMREAD_UNCHANGED)
        report, masks, overlay = self.process(bgr, native, load_calibration(calibration))
        self.save(report, masks, overlay, output)
        return report

    @staticmethod
    def save(report, masks, overlay, output):
        """Persist a result once; never overwrite an existing run/frame directory."""
        output = Path(output)
        output.mkdir(parents=True, exist_ok=False)
        (output / 'masks').mkdir()
        for item, mask in zip(report['instances'], masks):
            if not cv2.imwrite(str(output / item['mask_path']), mask):
                raise IOError(item['mask_path'])
        if not cv2.imwrite(str(output / 'overlay.png'), overlay):
            raise IOError('overlay.png')
        (output / 'result.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')

    def process(self, bgr, depth, calibration):
        """Return (JSON-safe report, list of uint8 0/255 masks, BGR overlay)."""
        started = time.perf_counter()
        c = calibration['color']
        parameters = [calibration['scale']]
        for stream in ('depth', 'color'):
            parameters.extend(calibration[stream][key] for key in ('fx', 'fy', 'width', 'height'))
        if not np.isfinite(parameters).all() or any(value <= 0 for value in parameters):
            raise ValueError('Expected finite positive calibration scale, focal lengths and dimensions')
        if bgr is None or bgr.dtype != np.uint8 or bgr.shape != (c['height'], c['width'], 3):
            raise ValueError('Expected calibrated uint8 BGR image shape')
        if depth is None:
            raise ValueError('Expected calibrated uint16 depth image, not None')
        cloud = project_depth(depth, calibration)
        candidates = self._segment(bgr)
        report = dict(camera_frame='color_optical', units='m', axes='x right; y down; z forward',
                      depth_alignment=calibration.get('alignment','native_depth_to_color_projection'),
                      surface_estimator='real_sample_nearest_coordinate_median',
                      output_classes=CLASSES, raw_instance_count=len(candidates),
                      suppressed_instances=[], geometry_counts=cloud['counts'], instances=[])
        report.update(self._backend_report())
        masks, overlay, kept = [], bgr.copy(), []
        for candidate in candidates:
            item = dict(candidate)
            mask = item.pop('mask')
            if mask.shape != bgr.shape[:2]:
                raise ValueError('Segmenter must return original RGB-size masks')
            j, cls = item['instance_index'], item['class_id']
            duplicate = None
            if report['mask_nms_iou'] is not None:
                for previous_index, previous_class, previous_mask in kept:
                    if cls != previous_class:
                        continue
                    intersection = np.count_nonzero(mask & previous_mask)
                    union = np.count_nonzero(mask | previous_mask)
                    iou = intersection / max(1, union)
                    if iou > report['mask_nms_iou']:
                        duplicate = dict(raw_instance_index=j, raw_class_id=item['raw_class_id'],
                            confidence=item['confidence'], kept_raw_instance_index=previous_index, mask_iou=iou)
                        break
            if duplicate is not None:
                report['suppressed_instances'].append(duplicate)
                continue
            kept.append((j, cls, mask))
            loc, inlier_indices = localize_mask(mask, cloud)
            grasp = self.grasp_estimator.estimate(
                cloud['xyz'][inlier_indices], frame_id=report['camera_frame'])
            representative = loc['representative_cloud_index']
            if representative is not None:
                loc.update(representative_native_depth_uv=cloud['depth_uv'][representative].tolist(),
                           representative_raw_depth=int(cloud['raw_depth'][representative]),
                           representative_color_uv=cloud['color_uv_float'][representative].tolist())
            item.update(mask_path=f'masks/{j:03d}.png', localization=loc, grasp=grasp)
            report['instances'].append(item)
            masks.append(mask*255)
            pixels = mask.astype(bool)
            color = np.array([(61+cls*47)%255, (197+cls*31)%255, (83+cls*73)%255], dtype=np.uint8)
            overlay[pixels] = (.6*overlay[pixels]+.4*color).astype(np.uint8)
            label = item['label']
            label += ' HSV' if item['confidence'] is None else f" {item['confidence']:.2f}"
            cv2.putText(overlay, label, (12, 28+24*j), cv2.FONT_HERSHEY_SIMPLEX, .7, (255,255,255), 2)
            if 'pixel_center_uv' in item:
                uv = tuple(int(round(v)) for v in item['pixel_center_uv'])
                cv2.drawMarker(overlay, uv, (255,255,255), cv2.MARKER_CROSS, 14, 2)
        report['processing_ms'] = (time.perf_counter()-started)*1000
        return report, masks, overlay
