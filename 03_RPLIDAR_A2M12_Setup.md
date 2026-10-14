# Team Setup Guide: RPLIDAR A2M12

Prerequisites: Ubuntu 24.04 with ROS 2 Jazzy installed. Use the same installation procedure on a laptop or NUC.
Follow the UOM tutorial to create a workspace, download the official driver, build it, configure udev permissions and start the driver.
For a first-time installation, complete Sections 1–3.

## 1. Install the tools

```bash
sudo apt update
sudo apt install git build-essential cmake python3-colcon-common-extensions python3-rosdep python3-serial
source /opt/ros/jazzy/setup.bash
```

Initialise rosdep if this is its first use on the computer. Skip init if it is already configured:

```bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
```

## 2. Create the workspace and install the driver

Download the existing official rplidar_ros package. mkdir creates the workspace folders; do not run ros2 pkg create. If this clone already exists, do not clone over it or rebuild just to follow the guide.

```bash
mkdir -p ~/Lidar_ws/src
cd ~/Lidar_ws/src
git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git
cd ~/Lidar_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install
source ~/Lidar_ws/install/setup.bash
```

A successful build creates the build, install and log directories.

## 3. Check the installation

```bash
ros2 pkg prefix rplidar_ros
ros2 launch rplidar_ros view_rplidar_a2m12_launch.py --show-args
```

The commands should locate Lidar_ws/install/rplidar_ros under your own HOME directory and display the launch arguments.
In each new terminal, first run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Lidar_ws/install/setup.bash
```

If you want the environment sourced automatically, keep only one corresponding source entry in .bashrc.
If you do not have the LiDAR connected, stop here.

## 4. Connect the LiDAR: one-time persistent permission setup using the UOM method

Connect the LiDAR first, and confirm that the serial port below belongs to it:

```bash
ls -l /dev/ttyUSB*
```

Check access first. If your user already has read/write access through dialout, skip permission changes. Otherwise, once you have confirmed that the LiDAR is /dev/ttyUSB0, follow Step 3 of the UOM tutorial:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Lidar_ws/install/setup.bash
sudo chmod 777 /dev/ttyUSB0
cd ~/Lidar_ws/src/rplidar_ros
source scripts/create_udev_rules.sh
```

If the LiDAR is not ttyUSB0, replace the path in the chmod command with its actual serial port. chmod 777 grants broad temporary access and is not persistent; do not apply it to an unverified port. After the udev script, reconnect the device and check permissions again. Do not remove existing dialout membership.

## 5. Start the driver using the UOM command

After confirming that the model is A2M12 and its actual serial port is /dev/ttyUSB0, run the following in a terminal. This starts the motor and opens RViz:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Lidar_ws/install/setup.bash
ros2 launch rplidar_ros view_rplidar_a2m12_launch.py
```

This launch file defaults to /dev/ttyUSB0 and a baud rate of 256000, matching the previously successful setup.
If the actual serial port is not ttyUSB0, append serial_port:=ACTUAL_PATH to the launch command, replacing ACTUAL_PATH with the actual path. If you have confirmed that /dev/rplidar points to the LiDAR, you can instead append serial_port:=/dev/rplidar.
The default UOM launch command does not automatically switch to /dev/rplidar.

Check the scan data in another terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /scan sensor_msgs/msg/LaserScan --once --truncate-length 5 --timeout 10
```

Press Ctrl+C to stop the LiDAR node. If no data is received, check the node logs, serial port and permissions first.
If the LiDAR is connected to the NUC, run the driver only on the NUC. For subscriptions from another computer, separately confirm the team network settings and ROS_DOMAIN_ID.

## 6. Read the scan data

The default node is /rplidar_node. /scan is sensor_msgs/msg/LaserScan, with frame_id=laser. Check the publisher and message definition in a sourced terminal:

```bash
ros2 topic info /scan -v
ros2 interface show sensor_msgs/msg/LaserScan
```

| Fields | Meaning / unit |
|---|---|
| header.stamp / header.frame_id | Measurement time / reference frame |
| angle_min, angle_max, angle_increment | Start, end and angular spacing; radians |
| time_increment, scan_time | Ray time spacing and scan period; seconds |
| range_min, range_max | Valid range limits; metres |
| ranges | float32 distance array; metres |
| intensities | float32 return intensity/quality array; device-specific units, may be empty |

Excerpt from the actual first frame recorded locally on 14 October 2026 (arrays shortened for display; this is not a new live measurement):

```yaml
header:
  stamp:
    sec: 1791986526
    nanosec: 380389170
  frame_id: laser
angle_min: -3.1241390705108643
angle_max: 3.1415927410125732
angle_increment: 0.0034828970674425364
range_min: 0.15000000596046448
range_max: 16.0
ranges:
- 0.1550000011920929
- 0.1550000011920929
- 0.1550000011920929
intensities:
- 0.0
- 47.0
- 47.0
```

The angles are not written beside each distance. For zero-based index i: theta=angle_min+i*angle_increment. Here the start is about -179 degrees and the spacing about 0.199555 degrees. ranges[0] is near the rear (-x), not straight ahead; ranges[897] is near zero angle and measured about 0.374 m in this frame.

In YAML, '- 47.0' is a list item containing positive 47, not negative 47. The negative value would be '- -47.0'. intensities is not a second distance array. .inf / inf means a nonfinite range; this driver converts missing zero returns to +inf. It does not prove that the direction is obstacle-free. Filter nonfinite and out-of-range values.

For each valid return: x=r*cos(theta), y=r*sin(theta), z=0 in laser. Zero angle is +x; positive angles rotate about +z. z=0 is the scan plane, not ground height. Robot/map coordinates require the real installation TF and the measurement timestamp.

The local test had 1800 samples per frame and about 11.67 Hz publication; use actual array length, not a hardcoded 1800. The startup scan_time/time_increment fields are not a verified steady scan timing model. Sensitivity was confirmed in the device log; the installed A2M12 launch declares scan_mode but does not pass it to the node, so check the log rather than assuming that argument took effect.

Full recorded frame: logs/lidar-test-20261014-150205/scan_first.yaml. Standalone field reference: docs/LiDAR_数据结构.txt. Installation TF, distance accuracy, SLAM and cross-machine operation remain separate checks.
