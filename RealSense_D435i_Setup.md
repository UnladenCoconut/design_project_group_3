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

Use a USB 3 data connection. First check that the SDK recognises the camera:

```bash
rs-enumerate-devices
```

Then start the camera and point cloud in terminal A:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py pointcloud.enable:=true
```

In terminal B, list the topics and inspect the colour camera intrinsics:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 topic echo /camera/camera/color/camera_info --once --qos-reliability best_effort
```

To view images or point clouds, run rviz2 and select the topics that are actually being published.
