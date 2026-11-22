# visual_component

Vision workspace for the Leo Rover Team 3 project (AERO62520): three side-by-side Python packages that share one workspace-wide configuration file.

```
visual_component/
├── config/visual_component.yaml   Workspace settings (Python, camera, frames, preview, output root)
├── launch/                        Three launch entry points + shared YAML merging (_params.py)
├── RGBD_calibration/              Camera access, intrinsics/extrinsics, calibration tools
│   ├── config/params.yaml         Camera identity, intrinsics file, board size, hand-eye file + deployed flag
│   ├── data/                      D435 factory-intrinsics snapshot, 2026-11-18 hand-eye result
│   └── tools/                     Hand-eye extraction / solving scripts
├── YOLO_object_detection/         YOLO instance segmentation + visible-surface XYZ
│   ├── config/params.yaml
│   └── models/best.pt
├── HSV_blob_grab/                 HSV blobs -> shape / closing direction -> RGB-D pose; ROS 2 node
│   ├── config/params.yaml         CLI section + node section
│   └── config/hsv.yaml            Colour thresholds
├── samples/                       Two RGB-D regression samples
└── tests/
```

## Package dependencies

```
YOLO_object_detection ──┐
                        ├──> RGBD_calibration
HSV_blob_grab ──────────┘
```

YOLO and HSV never import each other (enforced by tests). Only YOLO needs torch/ultralytics.

| Package | Question it answers | Output |
|---|---|---|
| `RGBD_calibration` | How is the camera streamed? How do pixels + depth become metres? Where is the camera relative to the flange? | `RealSenseCamera`, `load_calibration`, `project_depth`, `localize_mask`, `RigidTransform`, `load_handeye` |
| `YOLO_object_detection` | Which block class is it, and where is it in front of the camera? | Instance masks, class, confidence, visible-surface `xyz_m` (not the object centre, not a grasp point) |
| `HSV_blob_grab` | Where is the selected block and along which direction should the gripper close? | Seven targets (red / pink / orange / blue / purple / green cylinder / green cuboid); the ROS node publishes camera-frame poses and depth at 5 Hz after 5–10 s of stabilization |

All coordinates are in `color_optical` (metres; x right, y down, z forward). **The hand-eye extrinsic is not deployed**: `handeye_deployed: false`, and `load_deployed_handeye()` refuses it, so no output may be treated as robot-base coordinates.

## Parameters and priority

```
command line name:=value  >  <package>/config/params.yaml  >  config/visual_component.yaml
```

- Settings that several packages must agree on (camera resolution, FPS, serial, frame count, preview, Python, output root) live only in `config/visual_component.yaml`.
- Settings that affect a single package live in that package's `config/params.yaml`. A key repeated there overrides the workspace value.
- Unknown keys, missing keys or non-scalar values (lists of scalars are allowed) fail at launch time; nothing silently falls back.
- Use a different file with `params_file:=...` (package) or `global_params_file:=...` (workspace).
- Relative paths are always resolved from the workspace root, regardless of the terminal's current directory.

## Common commands

```bash
source /opt/ros/jazzy/setup.bash

# YOLO: live / offline sample
ros2 launch ~/visual_component/launch/YOLO_object_detection.launch.py
ros2 launch ~/visual_component/launch/YOLO_object_detection.launch.py mode:=replay

# HSV grasp-pose node (start the camera driver first in another terminal; other nodes can share it)
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
ros2 launch ~/visual_component/launch/HSV_blob_grab_node.launch.py colors:="[red, green_cylinder]"

# HSV command line for debugging: live colour / live RGB-D continuous / offline single image
ros2 launch ~/visual_component/launch/HSV_blob_grab.launch.py
ros2 launch ~/visual_component/launch/HSV_blob_grab.launch.py depth:=true frames:=0
ros2 launch ~/visual_component/launch/HSV_blob_grab.launch.py mode:=replay

# All tests (source ROS first; launch/node tests are skipped without ROS)
cd ~/visual_component && /usr/bin/python3.12 -m unittest discover -s tests -v
```

Each package has its own `README.md` with details. No `colcon build` is needed. The YOLO and HSV command-line modes open the camera themselves, so only one can run at a time; the HSV node subscribes to the camera driver and does not take exclusive ownership. All outputs are in the camera frame; nothing here moves the arm.

Planned: a coordinate-transform service in `RGBD_calibration` (camera frame -> robot base), once the hand-eye calibration is accurate enough.

## Mapping from the old `~/realsenseseg`

| Old location | New location | Notes |
|---|---|---|
| `gripper_HSV/` | `HSV_blob_grab/` | Renamed, then extended: `colors` list, green cylinder/cuboid split by shape, square and round blobs now get a closing direction, ROS node with 5–10 s stabilization |
| `bins_detection/hsv.py` | `HSV_blob_grab/hsv.py` | No longer inherits YOLO's `Segmenter`; only 2D colour segmentation is kept |
| `config/hsv.yaml` | `HSV_blob_grab/config/hsv.yaml` | Only used by HSV_blob_grab now |
| `config/gripper_HSV.yaml` | `HSV_blob_grab/config/params.yaml` | Shared keys moved to the workspace YAML |
| `realsenseseg/{segment,grasp,cli}.py` | `YOLO_object_detection/` | `--hsv` switch removed |
| `config/params.yaml` | `YOLO_object_detection/config/params.yaml` | Same as above |
| `models/best.pt` | `YOLO_object_detection/models/best.pt` | The duplicate `best.before_rotation_*.pt` was not copied |
| `realsenseseg/{camera,geometry,transforms}.py` | `RGBD_calibration/` | Moved unchanged |
| `gripper_HSV/recording.py` + `verification/checker_range_*/analysis_recording.py` | `RGBD_calibration/recording.py` | Two near-identical copies merged; Zstd decoding is loaded on demand |
| `verification/checker_range_*/checker_math.py` | `RGBD_calibration/checkerboard.py` | |
| `config/calibration/d435_134322071576.json` | `RGBD_calibration/data/` | |
| `verification/handeye_20261118/` | `RGBD_calibration/data/handeye_20261118/` + `tools/` | Hard-coded paths removed; algorithm unchanged |

**Not carried over** (still in `~/realsenseseg`): the `bins_detection` seven-colour box demo, YOLO's full-frame HSV comparison mode, old import shims, `tools/calibrate_hsv.py` (old two-green schema; running it would overwrite the new thresholds), `evaluate_hsv.py`, `replay_hsv_recording.py`, and the historical evidence under `verification/` and `runs/`.

## Known open issues

- HSV pose on oblique views: the "top surface" plane can be a slanted facet (e.g. the blue block), and side faces bias the centre/width. Planned fix: reference the platform plane and use the object footprint; keep the inspection pose close to top-down.
- Grasping must descend below the detected top surface, and the arm must first move to an inspection pose; neither is handled in this workspace yet.
- Hand-eye residuals are 23–32 mm (offline candidate, not deployed); TCP offset not measured.
- The ROS node has only been tested with injected messages, not yet with the live camera driver.

## Dependencies

System Python 3.12 (`/usr/bin/python3.12`); no virtual environment. See `requirements.txt` and `constraints-system.txt`. `pyproject.toml` puts torch/ultralytics in an optional `yolo` extra; the HSV and calibration packages do not need them. YOLO uses Ultralytics (AGPL-3.0); check licence obligations before making the repository public.
