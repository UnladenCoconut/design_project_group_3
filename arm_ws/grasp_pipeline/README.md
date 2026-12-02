# grasp_pipeline

The eye-in-hand grasping code from `guarded_hover/` (the MVP), refactored into the module layout of Seeed reBot-DevArm-Grasp. `guarded_hover/` is unchanged and kept as the historical version.

## Uploaded calibration baseline (2 December 2026)

The branch-root README documents the new hand-eye and pencil-tip TCP estimates, their errors, and the plan for offset measurement and optimisation next week. Machine-readable values are in `../calibration_baseline_20261202.json`. These values are selected as development baselines, not physically accepted calibrations, and are not automatically loaded by `config/default.yaml`.

This upload preserves the original local configuration, including absolute `/home/student/...` paths and hashes referencing the previous hand-eye/CAD evidence outside this branch. Before using the hardware path on another machine, explicitly review `calibration.handeye_source`, both source hashes, `calibration.cad_source`, `calibration.T_flange_tcp_m`, `robot.ssh_host`, `robot.ssh_socket`, `paths.visual_root` and `paths.results_dir`. Do not bypass hash checks or substitute a TCP orientation to make a file load. Offline tests use bundled fixtures and do not need those external files.

## Structure

| Module | File | Role (origin) |
|---|---|---|
| Config | `config/default.yaml` | All parameters live here, grouped by camera / calibration / target / grasp / robot (was `mvp_config.json`) |
| Calibration | `calibration/handeye.py` | Reads `T_flange_color` from the hand-eye result file (hash-checked), the CAD TCP, and a base-frame compensation (new, from reBot) |
| Target source | `drivers/target/hsv_node.py` | Subscribes to the LOCKED stable pose from `/hsv_blob_grab/detections` (moved from `mvp_hover.py`) |
| | `drivers/target/depth_pixel.py` | Legacy fixed pixel plus SDK depth (moved from `mvp_hover.py`) |
| Arm | `drivers/robot/client.py` | PC side: starts the worker over ssh and talks the JSON-lines protocol (split out of `main()`) |
| | `drivers/robot/mycobot_worker.py` | Runs on the Pi; **logic identical** to `mvp_worker.py` (vendor IK, single command, vendor `is_in_position` arrival check) |
| Grasp poses | `utils/grasp.py` | hover / pregrasp / grasp / retreat pose ladder; insertion depth, minimum z and travel checks (new, from reBot) |
| Transforms | `utils/transforms.py` | Conversions between controller coords and 4×4 matrices, back-projection |
| Entry point | `scripts/hover.py` | Plan, optionally run the vendor IK check, then execute one move |
| Tests | `tests/test_*.py` | 41 offline tests for planning/protocol, hand-eye recording and TCP record export; includes the old-MVP numerical comparison |

## Pose ladder (TCP, end effector vertical)

```
hover    = top surface + hover_clearance_m (0.20)    inspection pose
pregrasp = grasp + pregrasp_offset_m (0.08)
grasp    = top surface - insertion_depth_m (0.015)   below the detected top surface
retreat  = grasp + retreat_offset_m (0.10)
```
The detected point first gets `hand_eye_compensation_mm` added (base frame, default 0). Once measurements show a repeatable offset, fill it in here.

## Usage

```bash
source /opt/ros/jazzy/setup.bash
# Terminal 1: camera driver   Terminal 2: HSV node (same as before)
cd /path/to/design_project_group_3/arm_ws/grasp_pipeline
/usr/bin/python3 scripts/hover.py                              # live feedback/vision + vendor IK, no motion (not offline)
/usr/bin/python3 scripts/hover.py --execute                    # move once to hover
/usr/bin/python3 scripts/hover.py --goal pregrasp --execute    # move once to pregrasp
/usr/bin/python3 scripts/hover.py --upright-here               # plan/check IK for vertical orientation; no motion without --execute
/usr/bin/python3 scripts/hover.py --set grasp.insertion_depth_m=0.02 --set target.label=red
/usr/bin/python3 -m unittest discover -s tests -t . -v         # offline tests
```
Results go to `~/arm_ws/results/grasp-*/`. `result.json` → `plan.poses` holds all four poses.

## Board-contact records (collect first, calibrate later)

Edit `calibration/gripper_TCP_calibration.py` in VS Code. One `RECORDS` table contains all 270 slots: 9 rows × 6 columns × 5 poses, keyed by `(row, col, pose)`, from `(1,1,1)` to `(9,6,5)`. Each row has 12 values, with J1–J6 first and coords `[x,y,z,rx,ry,rz]` second, so both readbacks are entered together without switching tables. Mark the board origin and index directions on the printed 25 mm grid.

At each stationary contact, replace that row's 12 `None` values with the actual six `mc.get_angles()` values followed by the six `mc.get_coords()` values. A commented numeric example immediately above the table is format-only, not a measurement, and is not exported. In an existing `mc` session, valid six-item lists `q = mc.get_angles()` and `c = mc.get_coords()` can be printed together using `print(q + c)`. The script itself does not create `mc` or open the connection. Angles are J1–J6 in degrees. Coords use mm/degrees; only base-reference/flange-end settings make them the base-frame flange pose, not the pen-tip pose. For a missing side, retain six `None` values, not zeros; an incomplete six-value side is rejected. Record actual reference settings and mounting notes in `SESSION_INFO`; unknown values stay `None`. Pen extrinsics are optional for raw recording.

```bash
cd /path/to/design_project_group_3/arm_ws/grasp_pipeline
/usr/bin/python3 calibration/gripper_TCP_calibration.py
```

This command only exports `calibration/data/gripper_tcp_records_<time>-<id>.json`, with slot indices, paired/unpaired readbacks, notes and progress counts. Partial collections are allowed. Each export is a separate snapshot; it does not clear the editable tables or resume/import previous JSON automatically. `--output /path/to/new.json` chooses an explicit output and refuses overwrite. No camera, SSH, robot connection, motion, TCP solving or runtime-config updates occur. Existing pivot/FK helpers are retained for later work but are not called by this recording entry point.

## Simple hand-eye photo capture

Close any existing `mc` Python session or other robot serial user, and stop the camera's ROS driver/Viewer. For password-based SSH, first establish the reusable connection in your own terminal (enter the password only at the SSH prompt):

```bash
ssh -o ControlMaster=auto -o ControlPersist=1h -S ~/.hermes/cache/scratch/arm-interactive.sock -fN arm
```

```bash
cd /path/to/design_project_group_3/arm_ws/grasp_pipeline/calibration
/usr/bin/python3 capture_handeye.py --output "$HOME/handeye_capture_new_session"
```

Focus the preview window, stop moving the arm, then press Space. Each press queries `get_angles()` and `get_coords()` on the Pi and saves the raw photo plus the 12 values in the filename-matched `poses.csv` row. Names remain `calibration001.png` through `calibration100.png`; Q/Esc quits. Files go to the selected `--output` directory (the example uses `$HOME/handeye_capture_new_session`); without that option, the default is `calibration/data/handeye_capture/`. A same-stem JSON retains raw readback/timing; J1–J6 are degrees, coords are mm/mm/mm/deg/deg/deg. Reference/end settings are currently unknown, not assumed to be base/flange. Sampling is sequential, not hardware-synchronized: keep the arm stationary throughout capture. There is no chessboard detector, solver, movement, servo release or homing command.

Failed/invalid readback, detected movement or a handled save error does not advance the number; read the terminal message, then press Space again. Invalid six-value reads are retried at most three times; SSH has a 15-second timeout. Each query opens/closes the Pi serial link and refuses another visible owner. Default host is `arm`; use `--ssh-host` / `--ssh-socket` to override. The helper is sent over SSH, so no manual file copy to the Pi is needed.

Restart continues numbering, keeps existing photos and filled CSV rows, and never fills an old photo using a new pose. Do not edit the CSV or run another capture in the same folder while recording. Use `--output /path/to/another/folder` for a new batch. PNG/JSON use exclusive creation and CSV uses atomic replacement with handled-error rollback; a sudden process kill/power loss can still leave incomplete files requiring inspection. The bundled session is now complete: 100 photos with matched readings. Use a new output directory for further recording; do not replace the archived measurements.

## Not done yet / known limitations

- **grasp / retreat are planned but cannot be executed**: this needs the gripper open/close sequence and multiple moves; the worker still allows only one move per run.
- **Grasp yaw is not aligned**: `closing_axis_yaw_base_deg` (the detected closing direction in the base frame) is only recorded. Which TCP axis the jaws close along has not been measured, so the code still keeps the current RZ.
- `min_tcp_z_mm` is null (table height not measured), so the minimum-z check is off for now.
- Still pending: the hand-eye was solved with the URDF link6 frame but is multiplied with the controller `get_coords` pose; whether these two frames agree is unconfirmed (see PROJECT_STATUS).
- `--fixed-target` only accepts new results that contain `surface_base_mm`; old MVP results cannot be reused with it.
- Not run on hardware. The worker logic is unchanged, but the new PC-side code has not touched the real arm.
