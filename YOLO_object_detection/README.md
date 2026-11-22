# YOLO_object_detection: block instance segmentation + visible-surface XYZ

The YOLO part of the former `realsenseseg` package, with the `--hsv` switch removed (HSV now lives only in `HSV_blob_grab`). Depends on `RGBD_calibration` and torch/ultralytics.

## What it does

1. `segment.py`: runs `models/best.pt` (YOLO26n-seg, original eight classes) and merges red_1/red_2 on output, giving seven classes: blue, green_1, green_cylinder, pink, purple, red, yellow. Same-class duplicate masks with IoU > 0.5 are suppressed.
2. Uses `RGBD_calibration.geometry` to project native depth into the colour image and takes a robust visible-surface point inside the eroded mask.

`localization.xyz_m` is in `color_optical` (metres). It is a **representative point on the visible surface, not the object centre and not a grasp point**. `grasp.py` is a placeholder whose result is always `valid=false`.

## Launch

```bash
source /opt/ros/jazzy/setup.bash
L=~/visual_component/launch/YOLO_object_detection.launch.py

ros2 launch $L                          # live, saves 100 frames
ros2 launch $L frames:=0 conf:=0.4      # continuous, higher confidence threshold
ros2 launch $L mode:=replay             # offline sample samples/blue
ros2 launch $L mode:=replay rgb:=samples/red_2/rgb.png depth:=samples/red_2/depth.png \
  calibration:=samples/red_2/calibration.json
ros2 launch $L device:=cuda:0           # GPU on the Jetson
```

## Where to change parameters

- This package: `YOLO_object_detection/config/params.yaml` (model, conf, imgsz, device, offline inputs).
- Resolution, FPS, serial, frame count, preview, Python: `config/visual_component.yaml`.

## Using Python directly

```bash
cd ~/visual_component
/usr/bin/python3.12 -m YOLO_object_detection replay --rgb samples/blue/rgb.png \
  --depth samples/blue/depth.png --calibration samples/blue/calibration.json --output runs/yolo_blue_test
```

```python
from YOLO_object_detection import Segmenter, load_calibration
seg = Segmenter('YOLO_object_detection/models/best.pt')
report, masks, overlay = seg.process(bgr, depth, load_calibration('samples/blue/calibration.json'))
```

## Role in the project and open items

The team's flow is: navigate to the raised platform first, then look for the block from an inspection pose. Long-range search with YOLO is not planned; HSV_blob_grab is the primary detector for grasping. Possible later uses of this package: confirming the class before a grasp, or giving HSV a region of interest.

- No `orange` class (the model was trained before orange blocks were added); retraining is needed if orange matters.
- Class names differ from HSV (`green_1` vs `green_cuboid`); to be unified.
- Still a command-line program that opens the camera itself and saves every frame; not yet a ROS node.
- Training and validation images come from the same recordings (time split), not independent scenes.
- The model check requires the original eight-class checkpoint; a checkpoint with a different class list fails immediately.
