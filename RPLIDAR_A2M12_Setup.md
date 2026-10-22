# RPLIDAR A2M12 Setup and Filtering

This uses the [university RPLIDAR setup](https://github.com/UoMMScRobotics/UOMDocumentationForLeoRover/blob/main/Task06_Using_Sensors/RPLidar.md), then adds our filter and RViz obstacle buffer.
Ubuntu, ROS 2 Jazzy and colcon are assumed to be installed.

## 1. Set up the RPLIDAR

Create the workspace and clone the driver, following the university guide:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git
cd ..
colcon build --symlink-install
source ./install/setup.bash
```

Connect the LiDAR. Check its port with `ls /dev/ttyUSB*`; the commands below assume `/dev/ttyUSB0`.
The university permission/udev step is:

```bash
sudo chmod 777 /dev/ttyUSB0
cd ~/ros2_ws/src/rplidar_ros
source scripts/create_udev_rules.sh
cd ~/ros2_ws
```

Reconnect the USB cable afterwards. This grants broad device access; on a shared computer, use the `dialout` group instead if required by the lab administrator.

## 2. Test the RPLIDAR

Run the A2M12 driver and its raw RViz view:

```bash
ros2 launch rplidar_ros view_rplidar_a2m12_launch.py
```

If RViz shows LiDAR points that update when the surroundings change, the basic setup is working.
In another sourced terminal, you can also check `ros2 topic echo /scan --once`.
Stop this launch with Ctrl+C before starting our filtered version.

## 3. Add the filtering package

Clone or download our team branch and open a terminal in its top-level folder, beside `README.md`.
Copy just our package into the workspace:

```bash
cp -r lidar_filter_demo ~/ros2_ws/src/
```

The filter additionally needs NumPy and SciPy:

```bash
sudo apt install python3-numpy python3-scipy
export PYTHONNOUSERSITE=1
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

`PYTHONNOUSERSITE=1` keeps personal Python packages from overriding the course machine's installed packages.

## 4. Run the filtered LiDAR

In a new terminal, source the workspace and launch:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export PYTHONNOUSERSITE=1
ros2 launch lidar_filter_demo lidar_filter_demo.launch.py serial_port:=/dev/ttyUSB0
```

This starts the driver, filter and RViz together; filtering is always enabled in this simple launcher.
Use your actual port if it is not `/dev/ttyUSB0`, and do not leave the raw driver running separately.

RViz should show cyan obstacle cells with an orange buffer around them.
Its Fixed Frame should be `laser`, and the MarkerArray topic should be `/lidar_demo/markers`.
To compare scans, add LaserScan displays for `/scan` and `/scan_filtered`.

## 5. What the filter does

The filter:

- removes valid readings closer than 0.20 m;
- removes small spatial clusters containing fewer than 4 connected returns;
- publishes the filtered scan on `/scan_filtered`;
- displays retained points using a 0.03 m grid;
- adds a 0.20 m visual buffer around retained obstacles in RViz.

Thickening is an RViz visualization and does not modify the surviving `/scan_filtered` distances.

## 6. Changing the settings

Edit the copied package's YAML file:

```bash
nano ~/ros2_ws/src/lidar_filter_demo/config/params.yaml
```

The main settings are under `lidar_filter_demo: ros__parameters:`:

| Parameter | Current value | Meaning |
|---|---|---|
| `near` | `0.20` | Close-reading cutoff, metres |
| `min_cluster_points` | `4` | Minimum connected returns |
| `resolution` | `0.03` | Grid cell size, metres |
| `inflation` | `0.20` | Visual buffer radius, metres |

After changing the YAML, stop the launch with Ctrl+C and launch again.
A larger cutoff or cluster size can also remove real close or small obstacles, so change one setting at a time.

## 7. Quick troubleshooting

- No LiDAR device: reconnect it, check the USB data cable and run `ls /dev/ttyUSB*`; use the actual device in `serial_port:=...`.
- Permission denied: repeat the university permission/udev step for the correct device, then reconnect it.
- Package not found: rebuild from `~/ros2_ws` and run `source ~/ros2_ws/install/setup.bash` in that terminal.
- No `/scan`: test the raw university launch first and stop any second driver using the same USB port.
- RViz shows nothing: check Fixed Frame `laser`, topic `/lidar_demo/markers`, and that the relevant display is enabled; for LaserScan displays select Best Effort reliability.
- NumPy/SciPy import error: install the two packages above and run `export PYTHONNOUSERSITE=1` before launching.
