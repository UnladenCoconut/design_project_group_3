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

Download the existing official rplidar_ros package.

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

Once you have confirmed that the LiDAR is /dev/ttyUSB0, follow Step 3 of the UOM tutorial:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Lidar_ws/install/setup.bash
sudo chmod 777 /dev/ttyUSB0
cd ~/Lidar_ws/src/rplidar_ros
source scripts/create_udev_rules.sh
```

If the LiDAR is not ttyUSB0, replace the path in the chmod command with its actual serial port.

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
ros2 topic echo /scan --once --qos-reliability best_effort
```

Press Ctrl+C to stop the LiDAR node. If no data is received, check the node logs, serial port and permissions first.
If the LiDAR is connected to the NUC, run the driver only on the NUC. For subscriptions from another computer, separately confirm the team network settings and ROS_DOMAIN_ID.
