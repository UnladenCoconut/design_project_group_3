# Team Setup Guide: RealSense D435i

Prerequisites: Ubuntu 24.04, with ROS 2 Jazzy and the official ROS apt repository already configured. Use the same installation method on a laptop or NUC.
RealSense does not require you to create a package or workspace. Install it directly using apt.

## 1. Install

```bash
sudo apt update
sudo apt install ros-jazzy-librealsense2 ros-jazzy-realsense2-camera
```

librealsense2 is the SDK, and realsense2-camera is the ROS driver. apt handles the required dependencies.

## 2. Source the environment and check the installation

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix realsense2_camera
ros2 launch realsense2_camera rs_launch.py --show-args
```

The commands should locate the package under /opt/ros/jazzy and display the launch arguments.

## 3. Connect the camera and start the driver

Use a USB 3 data connection. Close RealSense Viewer or another camera driver before launching. If the SDK command-line tools are installed, check the device first (this is optional, not required by the ROS apt installation):

```bash
rs-enumerate-devices
```

Then start RGB, aligned depth and an ordered point cloud in terminal A:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true pointcloud.enable:=true pointcloud.ordered_pc:=true
```

In terminal B, list the topics and inspect the colour camera intrinsics:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 topic echo /camera/camera/color/camera_info --once --qos-reliability best_effort
```

To view images or point clouds, run rviz2 and select the topics that are actually being published. For the point cloud, set Fixed Frame to its actual header.frame_id (camera_depth_optical_frame in the reference test). Press Ctrl+C in terminal A to stop the driver.

The reference driver 4.58.4 had an unordered-cloud row_step mismatch. ordered_pc:=true passed the local structure check; it is a configuration workaround, not a driver repair or a depth-accuracy guarantee. Do not require all teammates to install the same patch version: apt versions may change.

## 4. Check the output

In another sourced terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /camera/camera/color/image_raw sensor_msgs/msg/Image --once --no-arr --timeout 10
ros2 topic echo /camera/camera/aligned_depth_to_color/image_raw sensor_msgs/msg/Image --once --no-arr --timeout 10
ros2 topic echo /camera/camera/depth/color/points sensor_msgs/msg/PointCloud2 --once --no-arr --timeout 10
ros2 topic info /camera/camera/depth/color/points -v
```

--no-arr hides large arrays. A timeout means that no matching message arrived in that window; check the driver, topic names and QoS rather than assuming installation failed.

| Default topic | Type | Contents |
|---|---|---|
| /camera/camera/color/image_raw | Image | RGB pixels |
| /camera/camera/color/camera_info | CameraInfo | Colour intrinsics and distortion |
| /camera/camera/depth/image_rect_raw | Image | Native depth pixels |
| /camera/camera/aligned_depth_to_color/image_raw | Image | Depth aligned to colour |
| /camera/camera/aligned_depth_to_color/camera_info | CameraInfo | Intrinsics for aligned depth |
| /camera/camera/depth/color/points | PointCloud2 | 3D points and packed colour |

Names assume the default camera name/namespace. Verify ros2 topic list on your own machine.

## 5. Read the data

Image contains header (timestamp/frame), height, width, encoding, is_bigendian, step (bytes per row) and data (pixel bytes). CameraInfo contains height/width, distortion_model, d, k, r and p in addition to its header.

These are selected metadata values from the real local test on 14 October 2026, not a new live message or a guaranteed default profile:

```text
Colour:        1280 x 720, rgb8,  camera_color_optical_frame
Native depth:   848 x 480, 16UC1, camera_depth_optical_frame
Aligned depth: 1280 x 720, 16UC1, camera_color_optical_frame
Ordered cloud: 848 x 480, point_step=20, row_step=16960
Cloud frame:   camera_depth_optical_frame
Cloud fields:  x@0, y@4, z@8, rgb@16 (FLOAT32; rgb is packed colour)
```

For this ROS wrapper's 16UC1 depth output, convert millimetres to metres. Zero is missing depth; do not treat every nonzero pixel as a validated measurement. SDK/Viewer recordings need their recorded Depth_Units checked separately.

Image pixels are (u,v), not 3D coordinates. For a rectified pinhole image with valid depth Z and its matching CameraInfo: X=(u-cx)*Z/fx, Y=(v-cy)*Z/fy. Use the intrinsics of that image, not another stream. Raw distorted images need distortion-aware deprojection.

Optical coordinates are x right, y down, z forward. Transform to base_link/map using verified TF and the measurement timestamp. Match RGB/depth timestamps; do not resize native depth and call it aligned. The 848 x 480 ordered cloud is not the 1280 x 720 colour grid and must not be directly indexed with colour pixel coordinates.

Passing message/stride checks does not verify distance accuracy, mounting TF, grasping or cross-machine communication. Full local evidence is in logs/camera-test-20261014-152023/ and logs/pointcloud-ab-20261014-160731/; the interface reference is docs/04_相机与LiDAR_ROS2输出接口.md.

## 6. Live preview: RealSense Viewer or ROS topic selection

### A. RealSense Viewer (direct camera access; no ROS driver needed)

Stop the ROS camera driver first, then open the SDK viewer:

```bash
source /opt/ros/jazzy/setup.bash
realsense-viewer
```

Select the D435i and enable the Colour and Depth streams, then switch the selected streams on. Use the Record control to choose an output file and start recording; stop recording before closing. This is an SDK recording for replay/processing, not an MP4/AVI or a recording of ROS /camera topics. Its format depends on the SDK version; inspect the actual file. Our previous Viewer recordings were .db3 files. Retain depth scale/calibration when extracting them.

If realsense-viewer is not found, install the optional SDK utilities using the official SDK installation route. The ROS driver and rqt do not require a separate vendor SDK installation. Do not open the Viewer and the ROS driver against the same camera at the same time.

### B. rqt_image_view (the window with a topic dropdown)

Install the optional preview and capture tools once:

```bash
sudo apt update
sudo apt install ros-jazzy-rqt-image-view ros-jazzy-image-view
```

Leave the ROS driver from Section 3 running in terminal A. In terminal B, open the topic-selectable viewer:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view
```

Select /camera/camera/color/image_raw for RGB, /camera/camera/depth/image_rect_raw for native depth, or /camera/camera/aligned_depth_to_color/image_raw for aligned depth. Refresh the dropdown if needed. PointCloud2 is not an image topic; use RViz for the point cloud.

The Save as image button saves the currently displayed image. A displayed/colourised depth screenshot is not the original uint16 depth array; use Section 7 for numerical depth. If the command fails inside a Python virtual environment, use a normal ROS terminal (deactivate the virtual environment). If its PATH still selects the wrong Python, run:

```bash
source /opt/ros/jazzy/setup.bash
PATH=/usr/bin:/bin:$PATH ros2 run rqt_image_view rqt_image_view
```

## 7. Save a colour image or raw depth PNG

These commands use the image_view package installed above; no custom ROS package or Python script is needed. Keep the camera driver running. Save on request rather than writing every frame.

### Colour snapshot

In terminal B:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/realsense_capture
CAPTURE_DIR=$(mktemp -d "$HOME/realsense_capture/color_XXXXXX")
echo "$CAPTURE_DIR"
ros2 run image_view image_saver --ros-args \
  -r __node:=color_snapshot \
  -r image:=/camera/camera/color/image_raw \
  -r save:=/color_snapshot/save \
  -p save_all_image:=false \
  -p encoding:=bgr8 \
  -p filename_format:="$CAPTURE_DIR/color_%04i.png"
```

In terminal C, request one image:

```bash
source /opt/ros/jazzy/setup.bash
ros2 service call /color_snapshot/save std_srvs/srv/Empty '{}'
```

Wait for the saver to print Saved image. The first file is color_0000.png in the printed directory. Each subsequent service call requests another image. The service sets a save request; the file is written when a subsequent image arrives, not necessarily at the instant of the call. Press Ctrl+C in terminal B when finished.

### Raw depth snapshot

Use the same pattern with the native depth topic and 16UC1 encoding:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/realsense_capture
CAPTURE_DIR=$(mktemp -d "$HOME/realsense_capture/depth_XXXXXX")
echo "$CAPTURE_DIR"
ros2 run image_view image_saver --ros-args \
  -r __node:=depth_snapshot \
  -r image:=/camera/camera/depth/image_rect_raw \
  -r save:=/depth_snapshot/save \
  -p save_all_image:=false \
  -p encoding:=16UC1 \
  -p filename_format:="$CAPTURE_DIR/depth_%04i.png"
```

In another sourced terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 service call /depth_snapshot/save std_srvs/srv/Empty '{}'
```

The PNG retains uint16 depth values. It may look black in an ordinary viewer; do not convert to 8-bit/JPEG for measurement. For depth aligned to RGB, replace only the image remap with /camera/camera/aligned_depth_to_color/image_raw and use its matching CameraInfo. Separate snapshot requests do not guarantee an RGB-D pair with matching timestamps. A standalone PNG does not retain the ROS header/TF; prefer Section 9 for later geometric processing.

## 8. Record the colour stream as a playable video

With the ROS driver running, open another terminal:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/realsense_capture
VIDEO_DIR=$(mktemp -d "$HOME/realsense_capture/video_XXXXXX")
echo "$VIDEO_DIR"
ros2 run image_view video_recorder --ros-args \
  -r image:=/camera/camera/color/image_raw \
  -p filename:="$VIDEO_DIR/color.avi" \
  -p codec:=MJPG \
  -p fps:=15.0
```

Wait for Recording frame messages. Press Ctrl+C to finalise color.avi; open it with a video player afterwards. MJPG is lossy. fps is the recorder/output setting, not a measured camera frame rate or preservation of irregular ROS timing; frames can be skipped and low incoming rate can affect playback duration. AVI contains RGB frames only, not original depth, CameraInfo or TF. Keep a rosbag if these matter. These are local preview/recording commands, not an HTTP/RTSP streaming server.

## 9. Record the original ROS image streams with rosbag

For RGB-D processing, retain image messages, calibration and TF rather than only a video. With the driver running:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/realsense_capture
BAG_DIR="$HOME/realsense_capture/rosbag_$(date +%Y%m%d_%H%M%S)"
echo "$BAG_DIR"
ros2 bag record -s sqlite3 -o "$BAG_DIR" --topics \
  /camera/camera/color/image_raw \
  /camera/camera/color/camera_info \
  /camera/camera/depth/image_rect_raw \
  /camera/camera/depth/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw \
  /camera/camera/aligned_depth_to_color/camera_info \
  /tf /tf_static
```

Press Ctrl+C in the recorder terminal, then inspect the recording in that same terminal:

```bash
ros2 bag info "$BAG_DIR"
```

Check that the required image and CameraInfo topics have messages; zero counts/missing TF need investigation. Recording does not establish camera-to-robot mounting TF or hardware synchronisation. Images use substantial disk space; avoid recording the optional point cloud unless needed.

To replay, stop the live camera driver and other publishers of these topics first. In the terminal that still has BAG_DIR set:

```bash
ros2 bag play "$BAG_DIR"
```

Open rqt_image_view in another sourced terminal and choose the recorded image topic. In a new shell, replace "$BAG_DIR" with the actual printed bag directory. SDK Viewer recordings use a different topic/calibration layout; they are not interchangeable with this ROS-wrapper recording recipe.

