# RGBD_calibration: camera access, intrinsics and extrinsics

The only package in the workspace that owns camera geometry. `YOLO_object_detection` and `HSV_blob_grab` both take the camera and projection functions from here. Importing it never opens a camera and never imports torch.

## Contents

| File | Purpose |
|---|---|
| `camera.py` | RealSense SDK streaming with depth aligned to colour; intrinsics come from the stream profile the SDK **actually returns** |
| `geometry.py` | Load recorded calibration JSON; project native depth into the colour image; robust visible-surface point inside a mask |
| `recording.py` | Read-only playback of SDK `.db3` recordings, RGB/depth paired within 20 ms, optional Zstd-compressed messages (source ROS first) |
| `checkerboard.py` | Checkerboard PnP pose, default 9×6 inner corners, 25 mm squares |
| `transforms.py` | Frame-labelled rigid transforms; composition checks the intermediate frame |
| `handeye.py` | Load the hand-eye result `T_flange_color`; refused by default while not deployed |
| `config/params.yaml` | Final camera serial, intrinsics file, board size, hand-eye file and `handeye_deployed` |
| `data/d435_134322071576.json` | Factory intrinsics and native depth->colour extrinsic snapshot of the final D435 |
| `data/handeye_20261118/` | Hand-eye result `result.json`, 11 flange poses `robot.json`, checkerboard observations `vision.json` |
| `tools/handeye_extract.py` | Extract checkerboard poses from `~/Documents/1..11.db3` into `vision.json` |
| `tools/handeye_solve.py` | Fit with groups 2–8 (Park), hold out 9–11, write `result.json` |

## Current status

- **Final camera**: D435, serial 134322071576, firmware 5.12.7.150 (confirmed 2026-11-04). The intrinsics are the factory calibration stored on the device (RealSense recordings save them automatically); no Zhang calibration has been done. Live capture does not read this file; it uses the intrinsics returned by the SDK, so a resolution change needs new intrinsics.
- **Depth range check**: against checkerboard PnP, mean absolute deviation 0.50 / 1.90 / 2.85 mm at 20–30 / 30–40 / 40–50 cm. This is a validation, not a calibration, and the board was not measured with a ruler.
- **Hand-eye extrinsic**: offline initial estimate from 2026-11-18, direction `p_flange = T_flange_color @ p_color`. Hold-out residuals 23–32 mm and 2.2–3.7° (cross-pose consistency, not absolute accuracy). `handeye_deployed: false`.
- `joint6_flange` is the J6 mounting face, **not the two-finger centre (TCP)**; the TCP offset has not been measured.

### Why the hand-eye error is large (analysis of the 2026-11-18 data)

- The camera side is consistent: within one recording the board pose varies by about 1 mm, reprojection error 0.6–1 px.
- Tsai, Park, Horaud and Daniilidis all give almost the same result, so the solver is not the problem.
- Groups used for fitting also have 19–26 mm residuals, so the inputs disagree with each other. `robot.json` is nominal URDF forward kinematics from spreadsheet joint readings; joint zeros, angle signs and the row-to-recording pairing are unverified (J5/J6 were never zeroed).
- Rotation diversity is low in one direction (relative-rotation singular values 2.1 / 0.9 / 0.19 rad).

Next time: verify joint zeros and directions, fix the board and camera mount, record 15–20 poses with >30° between them including tilts, and read joint angles **while** recording.

## Usage

```python
import RGBD_calibration as calib

params = calib.load_params()                         # *_file entries are absolute Paths
cal = calib.load_calibration(calib.FINAL_CAMERA_CALIBRATION)

T, info = calib.load_handeye(allow_undeployed=True)  # offline analysis only; online code uses load_deployed_handeye()
p_flange = T.matrix @ [x, y, z, 1.0]

with calib.RealSenseCamera(width=640, height=480, fps=30) as cam:
    frame = cam.read()                               # frame.bgr / frame.depth / frame.calibration
```

## Redoing the hand-eye calibration

```bash
source /opt/ros/jazzy/setup.bash
cd ~/visual_component
/usr/bin/python3.12 RGBD_calibration/tools/handeye_extract.py --output runs/handeye_new
cp RGBD_calibration/data/handeye_20261118/robot.json runs/handeye_new/   # or new flange poses
/usr/bin/python3.12 RGBD_calibration/tools/handeye_solve.py --data runs/handeye_new
```

Write to a new folder first; replace `data/` and edit `params.yaml` only after checking the result. The solve script needs scipy and OpenCV 4.x.

## Not done yet

- Recording paths are still hard-coded in the tools (board size 9×6, `~/Documents`); plan: register them in `params.yaml`.
- Two calibration parsers (`geometry.load_calibration` and `recording.calibration_from_strings`) return slightly different formats; plan: merge them.
- `camera.py` does not warn when the connected serial differs from `params.yaml`.
- Joint-zero check, camera-mount rigidity check, TCP offset.
- A service that converts camera-frame poses to the robot base.
