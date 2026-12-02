# Design Project Group 3 — Arm Code

This branch contains our myCobot 280-Pi eye-in-hand calibration and grasping code, uploaded from the current `arm_ws/grasp_pipeline` workspace. Hardware: myCobot 280-Pi with an adaptive gripper and an eye-in-hand RealSense D435 (serial `134322071576`).

## Current development baseline — 2 December 2026

We have chosen the hand-eye and TCP estimates below as the starting point for further development. Next week we will measure the physical offsets, add compensation where supported by measurements, and optimise the calibration and positioning code. These are provisional development baselines, not a claim of validated grasping accuracy.

The upload preserves the existing solver algorithms and motion configuration. In particular, `config/default.yaml` still points to the previous hand-eye result and nominal CAD TCP; the new values are documented and archived here, not silently activated. The baseline summary is also available in `arm_ws/calibration_baseline_20261202.json`.

## Code contents

```text
arm_ws/
  grasp_pipeline/
    calibration/
      capture_handeye.py              # Space: save colour image + joints + coords
      handeye_robot_readback.py        # Read-only robot feedback helper over SSH
      camera_handeye_calibration.py    # Existing four-method hand-eye solver
      gripper_TCP_calibration.py       # Editable contact records + legacy FK/pivot helpers
      handeye.py                      # Runtime calibration loader / base compensation
      data/
        handeye_capture/              # Completed 100-image session, CSV and sidecars
        tcp_20261202_161821/           # 269 paired records, pivot analysis and residuals
        tcp_missing_fit_20261202/      # Missing-record sensitivity analysis and results
    config/default.yaml               # Existing local configuration (not a portable preset)
    drivers/robot/                    # PC SSH client and Pi pymycobot worker
    drivers/target/                   # HSV ROS target and legacy fixed-pixel depth input
    utils/                            # Transforms, config and grasp-pose planning
    scripts/hover.py                  # Single hover/pregrasp plan or explicit move
    tests/                            # Offline software tests
  results/
    handeye_original_solver_20261202_205257/
      run_captured_handeye.py          # CSV/photo adapter; solver logic unchanged
      original_solver.py.txt          # Exact solver snapshot used for this run
      summary.json                    # Method comparison and explicit acceptance status
      solver.log
      data/handeye_result_20261202-205318.json
```

Only the current pipeline and relevant calibration evidence are included. Colcon `build/`, `install/`, `log/`, Python caches, old capture backups, legacy `guarded_hover/`, and duplicate annotated images are excluded. This is Python application code; calibration and offline tests do not require a colcon build.

## Hand-eye result

The unchanged `camera_handeye_calibration.py` workflow fitted views 1–97 and used views 98–100 to compare TSAI, PARK, HORAUD and DANIILIDIS. It selected DANIILIDIS by the lowest mean held-out reprojection error. Those three views were used for method selection, not as an independent final test.

`T_flange_color` maps a column-vector point from the colour optical frame into the controller flange frame, according to the solver's coordinate assumptions. Translation in this matrix is in metres:

```text
[-0.673218  -0.739403   0.007716   0.048819]
[ 0.739266  -0.673249  -0.014908  -0.003767]
[ 0.016218  -0.004333   0.999859  -0.043842]
[ 0         0          0          1       ]
```

- Translation: `[48.819, -3.767, -43.842]` mm.
- Extrinsic `xyz` Euler angles: `[-0.248, -0.929, 132.323]` degrees (`R = Rz @ Ry @ Rx`).
- Transform chain: `T_base_board = T_base_flange @ T_flange_color @ T_color_board`.

| Diagnostic | Result |
|---|---:|
| Training board-position consistency RMS | 40.80 mm |
| Maximum training board-position deviation | 97.85 mm |
| Reprojection error, view 98 | 23.25 px |
| Reprojection error, view 99 | 17.01 px |
| Reprojection error, view 100 | 31.46 px |
| Mean method-selection reprojection error | 23.91 px |

All four methods missed the original script's reference targets of position deviation below 3 mm and held-out reprojection error below 3 px. The selected result is therefore a candidate, not an accepted calibration. The approximately 0.15 px median per-image board fit does not establish cross-view robot/camera consistency.

Assumptions still requiring confirmation include a fixed 9×6-inner-corner board with 25 mm pitch, archived 640×480 camera intrinsics, and the controller's reference frame, end type and Euler convention. Known solver limitations include checkerboard 180-degree index ambiguity and missing automatic acceptance/degeneracy gates. A saved result or selected method alone is not an acceptance decision; read `summary.json` as well as the original result JSON.

## End-effector TCP result

The contact dataset contains 269 actual paired joint/coordinate readbacks in 270 slots: 54 board corners × five poses, with one missing record. Grouped pivot fitting estimates the pencil-tip translation relative to the flange, not the tool orientation or the gripper's closing axis.

| Pose source / flange convention | Pencil-tip translation `[x, y, z]` (mm) | Residual RMS | Maximum residual |
|---|---|---:|---:|
| Controller `get_coords`, assuming extrinsic `xyz` | `[6.8831, 5.4794, 121.5195]` | 5.2669 mm | 17.1644 mm |
| Nominal 280-Pi URDF forward kinematics | `[6.8169, 5.4156, 120.5778]` | 5.3606 mm | 17.9142 mm |

Use the TCP estimate associated with the same flange/model convention as the rest of the calculation. The URDF-derived value is the reference for nominal URDF FK/IK; it must not be mixed with controller-frame quantities without checking the frame relationship.

The pencil tip was reported to protrude 35 mm from the gripper's grasp centre. In general:

```text
t_grasp_centre = t_pencil_tip - 35 * u       # millimetres
```

Here `u` is the flange-frame unit vector from the grasp centre towards the pencil tip. Its direction has not been verified. Only if `u = [0, 0, 1]`, the conditional grasp-centre candidates are:

- Controller route: `[6.8831, 5.4794, 86.5195]` mm.
- URDF route: `[6.8169, 5.4156, 85.5778]` mm.

These conditional values are not independently measured grasp-centre TCPs. No TCP rotation has been calibrated. Missing-record analysis weakly favours corner `(5,6)`, but `(5,5)` remains plausible; the missing pose number within a corner cannot be identified. No missing measurement has been invented or filled in. The JSON files retain these limitations and the per-sample residuals.

## Setup and offline checks

Use the existing system Python environment; no new virtual environment is required. For Ubuntu, the core offline dependencies can be installed with:

```bash
sudo apt install python3-numpy python3-scipy python3-opencv python3-yaml

git clone --branch arm_code --single-branch https://github.com/UnladenCoconut/design_project_group_3.git
cd design_project_group_3/arm_ws/grasp_pipeline
/usr/bin/python3 -m unittest discover -s tests -t . -v
```

The offline suite uses explicit synthetic/mocked robot, camera and transport fixtures. It tests capture pairing and failure handling, TCP record export, transforms, pose planning and the single-command worker protocol. It does not connect to hardware or establish physical accuracy. Live capture additionally requires `pyrealsense2` on the PC and `pymycobot` on the Pi. The full target/hover path also requires ROS 2 Jazzy and the separate team vision component.

To reproduce the real-data TCP fit without overwriting the archived result, choose a new output directory:

```bash
/usr/bin/python3 calibration/data/tcp_20261202_161821/calculate.py \
  --output "$HOME/tcp_fit_recheck_20261202"
/usr/bin/python3 calibration/data/tcp_missing_fit_20261202/test_missing_fit.py
```

To rerun the original hand-eye solver against the included 100-image dataset:

```bash
/usr/bin/python3 ../results/handeye_original_solver_20261202_205257/run_captured_handeye.py
```

The adapter resolves the workspace relative to itself and creates a new timestamped results directory. Only its local filesystem paths were made portable; detection, flip handling, fitting and method selection remain unchanged. Historical JSON files retain their original absolute paths as provenance.

## Recording a new session

See `arm_ws/grasp_pipeline/README.md` for the component guide. Do not overwrite the included completed dataset. After configuring SSH access to the robot and closing other camera/serial owners, establish a reusable SSH connection and choose a fresh capture directory:

```bash
mkdir -p "$HOME/.cache/arm"
ssh -o ControlMaster=auto -o ControlPersist=1h \
  -S "$HOME/.cache/arm/ssh.sock" -fN elephant@10.3.14.59
/usr/bin/python3 calibration/capture_handeye.py \
  --ssh-host elephant@10.3.14.59 \
  --ssh-socket "$HOME/.cache/arm/ssh.sock" \
  --output "$HOME/handeye_capture_new_session"
```

Space saves a raw image, matched CSV readback and timing JSON; Q/Esc exits. Keep the arm stationary: image acquisition and robot feedback are sequential, not hardware-synchronised. The capture helper only queries feedback and does not command movement, homing or servo release.

`gripper_TCP_calibration.py` currently exports its editable `RECORDS` table; running it does not solve TCP or connect to the arm. The uploaded table already contains this session's measurements. Preserve them before preparing a new collection.

## Integration and next iteration

1. Check controller/base/flange conventions and the mounted tool/pencil geometry against physical measurements.
2. Explicitly connect the selected hand-eye and the appropriate TCP baseline to a reviewed runtime configuration; do not assume the current loader automatically imports these new result formats or acceptance flags.
3. Measure target-versus-achieved offsets, then use `calibration.hand_eye_compensation_mm` for any supported base-frame translation compensation. No measured compensation has been supplied yet; it remains zero.
4. Recheck multiple positions and orientations, table height, approach direction and J6 cable limits; optimise calibration and offsets from the measured residuals.

`hover.py` without `--execute` still contacts the robot for feedback/vendor IK and may consume live vision input: it is not an offline test. With `--execute`, it sends one hover/pregrasp move. Grasp/retreat sequencing and gripper open/close are not implemented; closing-axis yaw is recorded but not applied. The refactored pipeline has not been physically accepted, and the table-height guard is not commissioned. Upload verification does not move the robot or activate the new calibration.

---

# Team Information

## Team Member Introductions

### Ben Kollar

Hiya, I'm Ben or just B. I did my BSc in Computer Science. I've also spent the last two years working as a software engineer for a company called Bytesnap who specialise in doing embedded device software. My current interests are around physical simulation and embodied AI; I want to get more into physical robotics in general. In my spare time I do rock climbing.

### Chris Mills

I'm Chris - before this MSc, I did a BSc in Computing & IT with the Open University. I also have four years experience as a consultant software developer for ThoughtWorks and Accenture. In my spare time I like reading (currently on book two of Hugh Howie's Silo trilogy), yoga / gym, and watching films with my husband. My interest going forward is thinking machines, and I'd like to do a PhD in neuromorphic computing / embodied AI / navigation.

### Jiacheng "Jason" Zhang

I’m Jiacheng, but you can call me Jason. I did my postgrad study in Robotics Engineering, where I worked on robotics projects involving computer vision and vision-guided manipulation. My current interests are embodied AI and VLA systems. I'd love to extend my ROS skills and I'm interested in combining LLMs with physical robots.

### Octavio Siskaran

(pending)

### Yuzhou "Ross" Li

I'm Ross. I did a BEng in Electronic Information Engineering. I’m most confident with physical hardware, electronics, actuator and mechanical design-related work. My final-year undergraduate project was a test rig for soft fluidic actuators, so I have experience with pneumatic systems, mechanical fixtures, testing and calibration. I also have experience using SolidWorks for mechanical modelling, including modelling a complete chessboard system with chess pieces and a mechanical mechanism for picking and placing the pieces. I’m particularly interested in contributing to the actuator, electronics, mechanical design, hardware and testing/integration side of the project. I’m still developing my experience with robotics software, and I’m keen to build these skills during the project. In my spare time I love watching the F1 race. 

## Processes

## Change Log

## etc
