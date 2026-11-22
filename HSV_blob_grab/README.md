# HSV_blob_grab: colour-blob grasp poses

Depends on `RGBD_calibration`; does not depend on YOLO and never imports torch. Two ways to use it:

- **ROS 2 node** (`node.py`): subscribes to the camera driver and publishes grasp poses at 5 Hz after 5–10 s of stabilization. This is what the arm uses.
- **Command line** (`python -m HSV_blob_grab`): single images, `.db3` recording playback, or opening the camera directly for debugging; results are saved to a folder.

**Outputs are camera-frame visual candidates, not robot commands.** Converting to robot coordinates waits for the hand-eye calibration in `RGBD_calibration`, after which a transform service will be added.

## Targets

| Name in YAML | Block | Top-view shape | Closing direction |
|---|---|---|---|
| `red` | red | bar | across the short side |
| `pink` | pink | bar | across the short side |
| `orange` | orange | decided per blob | rules below |
| `blue` | blue | decided per blob | rules below |
| `purple` | purple | square (cube) | across either side, 90° symmetric |
| `green_cuboid` | green cuboid | square (upright) or bar | as above |
| `green_cylinder` | green cylinder | round (upright) | any direction |

Colour comes from the thresholds in `config/hsv.yaml`; shape is decided for each blob:

- long/short ≥ `min_aspect_ratio` (1.1) → **bar**: close across the short side; 180° symmetric.
- otherwise use the fill ratio (blob area ÷ bounding-rectangle area): ≥ `square_fill_ratio` (0.88) → **square**, 90° symmetric; lower → **round**, any direction works.

The two greens share one colour and are separated only by shape: square or bar = cuboid, round = cylinder. **This needs a near top-down view**; from an oblique view both look like an upright bar. The node takes a majority vote per tracked object over the window, so one or two wrong frames do not change the result.

Yellow is not in the default list (the half-cylinder axis is unresolved). It can be requested explicitly as `yellow`, but never gets a closing direction.

## ROS 2 node

```bash
source /opt/ros/jazzy/setup.bash

# Terminal 1: camera driver (other nodes can subscribe too)
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true rgb_camera.color_profile:=640x480x30

# Terminal 2: this node
ros2 launch ~/visual_component/launch/HSV_blob_grab_node.launch.py
ros2 launch ~/visual_component/launch/HSV_blob_grab_node.launch.py colors:="[red, green_cylinder]" window_s:=8

# Terminal 3: inspect the output
ros2 topic echo /hsv_blob_grab/detections
ros2 run rqt_image_view rqt_image_view /hsv_blob_grab/overlay
```

If `realsense2_camera` is missing: `sudo apt install ros-jazzy-realsense2-camera`. If the driver uses different topic names, change `color_topic` / `depth_topic` / `camera_info_topic` in the YAML.

**Subscribes** (approximately time-synchronised): colour image, depth aligned to colour, and the matching CameraInfo.

**Publishes**:

| Topic | Type | Content |
|---|---|---|
| `/hsv_blob_grab/detections` | `std_msgs/String` (JSON) | For every object: class, status, stable pose, current-frame pose, depth, jaw opening, jitter |
| `/hsv_blob_grab/stable_poses` | `geometry_msgs/PoseArray` | LOCKED poses only; order given by `stable_order` in the JSON |
| `/hsv_blob_grab/candidate_poses` | `geometry_msgs/PoseArray` | This frame's raw poses; order given by `candidate_order` |
| `/hsv_blob_grab/overlay` | `sensor_msgs/Image` | Annotated image |

All messages use the colour image's `frame_id` and capture timestamp. Units are metres. Axes: x = gripper closing direction (along the mid-line drawn in the overlay), z = surface normal (pointing towards the camera), y = z × x. In the JSON, `depth_m` is the distance along the optical axis (the z of the position) and `distance_m` is the straight-line distance to the camera.

### Stabilization

Each object is tracked by colour and image position, keeping only the last `window_s` seconds:

| Status | Meaning |
|---|---|
| `COLLECTING` | Not enough observations yet: fewer than `min_samples`, or covering less than 80% of the window |
| `LOCKED` | After outlier rejection, position jitter ≤ 3 mm and axis jitter ≤ 3°; **only then published on `stable_poses`** |
| `UNSTABLE` | Too much jitter, or the object was moved; it locks again once old observations expire |
| `NO_POSE` | No valid depth pose for more than `max_gap_s`; an old value is never reused |

The stable pose averages the position and the normal, and takes a circular mean of the closing axis that respects the shape symmetry (bar 180°, square 90°, round fixed to the camera x direction), so the axis does not jump between equivalent edges.

The node always processes the newest frame and drops the rest instead of queueing. With the default 5 Hz and 5 s window, an object has to be seen steadily for about 4 s before it is LOCKED.

**The filter works in the camera frame, so the camera must not move during the window.** The camera is on the arm: move to the inspection pose, stop, wait for LOCKED, then move.

## Command line (debugging)

```bash
L=~/visual_component/launch/HSV_blob_grab.launch.py
ros2 launch $L                                   # opens the camera, colour only, saves 100 frames
ros2 launch $L depth:=true colors:="[red, pink]"
ros2 launch $L mode:=replay                      # offline single image
ros2 launch $L mode:=replay depth:=true recording:=/home/student/Documents/pink.db3

cd ~/visual_component
/usr/bin/python3.12 -m HSV_blob_grab --rgb samples/red_2/rgb.png --colors red green_cuboid --output runs/test
```

The command-line mode opens the camera itself and cannot run at the same time as the node.

## Where to change parameters

`HSV_blob_grab/config/params.yaml` has two sections: `HSV_blob_grab:` for the command line and `HSV_blob_grab_node:` for the node; every entry is commented. Colour thresholds are in `config/hsv.yaml`; the Python path is in the workspace `config/visual_component.yaml`.

## Files

| File | Purpose |
|---|---|
| `hsv.py` | HSV colour segmentation; only selected colours are computed |
| `geometry.py` | Minimum-area rotated rectangle and short axis |
| `estimator.py` | Main flow: class, shape, closing direction |
| `depth.py` | Surface plane fit -> camera-frame position, orientation, jaw opening |
| `stabilizer.py` | 5–10 s time-window filter used by the node |
| `pipeline.py` | One frame in -> poses and JSON out (no ROS; testable offline) |
| `ros_io.py` | ROS message <-> numpy conversion (no ROS import) |
| `node.py` | ROS 2 node |
| `tracking.py`, `selection.py`, `output.py`, `__main__.py` | Command-line tracking, drawing, saving and entry point |

## Known issues and open work

- **Oblique views bias the pose.** On the two real samples (tilts of 19° and 42°) the centre is pulled 4–7 mm towards the side face and the opening is 8–12 mm too wide. The fitted "top" plane can even be a slanted facet: on the blue block it is 67° from the table. Planned fix: fit the platform plane from a ring around the object, project the object points onto it (footprint), take centre / closing axis / width from the footprint and height from the highest point, and reject views that are too oblique. Until then, keep the inspection pose close to top-down.
- **Grasping must go lower than the reported point.** The pose is on the visible top surface; the gripper has to descend further (plus the TCP offset). Not handled here yet.
- **Minimum depth range.** The D435 cannot measure closer than about 17.5 cm (code limit 15 cm), so lock the pose at 25–50 cm and do the final approach blind.
- Not yet done: a `~/reset` service to call after the arm moves; checking the opening against the gripper's maximum and converting to the gripper's 6–99 position value; a per-colour query service; labels inside the PoseArray (a custom message would need colcon).
- The green cylinder/cuboid rule has only been checked on synthetic images; `square_fill_ratio` may need tuning on real top-down images. Orange and blue shapes are unverified.
- Touching blobs of the same colour merge; pink sometimes segments only its dark side; blue backgrounds or shelves can give false detections. Thresholds were tuned under the 2026-10-28 lighting.
- The node has only been tested with injected messages, not yet with the live camera driver. About 110 ms per frame on the lab PC; Jetson speed is unknown (below 3 Hz the default `min_samples` cannot be reached in 5 s).
- The command line (3-frame confirmation) and the node (5 s window) use different filters.
