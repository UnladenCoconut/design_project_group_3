# RPLIDAR A2M12 Setup and Filtering

Ubuntu 24.04, ROS 2 Jazzy and colcon are required. This follows the university
RPLIDAR installation, then adds our existing filter and RViz obstacle buffer.
The simple package always enables filtering; it has no replay or `filter:=true` option.

## 1. Install and build the driver

Keep the downloaded team package at `~/lidar_filter_demo` (the folder containing
`package.xml`). Use `~/ros2_ws` as the workspace, not the package directory itself.
In a Bash terminal:

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONNOUSERSITE=1
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
# Run this clone only if rplidar_ros is not already present:
git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git
cd ~/ros2_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select rplidar_ros
source install/local_setup.bash
```

## 2. Connect and test the raw LiDAR

Connect the LiDAR through its USB interface board. Check both the sensor cable
and the USB data cable. Stop previous LiDAR launches with Ctrl+C before unplugging.
Find a stable USB path; do not assume that reconnecting keeps `ttyUSB0`:

```bash
unset LIDAR_PORT
devices=(/dev/serial/by-id/*)
if [ "${#devices[@]}" -eq 1 ] && [ -c "${devices[0]}" ]; then
    export LIDAR_PORT="${devices[0]}"
else
    printf 'Select the LiDAR path from the list below, then export LIDAR_PORT.\n'
    ls -l /dev/serial/by-id/
fi
printf 'LiDAR device: %s\n' "$LIDAR_PORT"
test -n "$LIDAR_PORT" && test -r "$LIDAR_PORT" && test -w "$LIDAR_PORT"
```

Continue only if the last check succeeds. If several serial devices are connected,
identify the LiDAR and set `export LIDAR_PORT='/dev/serial/by-id/its-actual-name'`.
If permissions fail, check `ls -l "$LIDAR_PORT"`, `id` and `fuser "$LIDAR_PORT"`.
For a device owned by `dialout`, a lab administrator can add your account with
`sudo usermod -aG dialout "$USER"`; fully log out and back in afterwards.
Do not use broad chmod or udev changes as a substitute for checking the device.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/local_setup.bash
ros2 launch rplidar_ros view_rplidar_a2m12_launch.py serial_port:="$LIDAR_PORT" serial_baudrate:=256000
```

Success requires driver health OK and updating scan points, not merely an RViz grid.
In another terminal with the same workspace and ROS domain, run
`ros2 topic echo /scan --once --qos-reliability best_effort`.
If the driver reports `SL_RESULT_OPERATION_TIMEOUT`, stop here: filtering cannot
repair a missing raw scan. Stop the launch with Ctrl+C before the filtered test.

## 3. Copy and build the filtering package

Copy source files only. These commands also work if the downloaded package was
accidentally built in place; they do not copy its `build`, `install` or `log` folders.
If you previously copied the package, replace the listed files in that copy too.

```bash
mkdir -p ~/ros2_ws/src/lidar_filter_demo
cp -r ~/lidar_filter_demo/{package.xml,setup.py,setup.cfg,LICENSE,resource,lidar_filter_demo,config,launch,rviz} ~/ros2_ws/src/lidar_filter_demo/
sudo apt install python3-numpy python3-scipy
source /opt/ros/jazzy/setup.bash
export PYTHONNOUSERSITE=1
cd ~/ros2_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select rplidar_ros lidar_filter_demo
source install/local_setup.bash
ros2 pkg prefix lidar_filter_demo
ros2 pkg prefix rplidar_ros
```

Both prefixes must point inside `~/ros2_ws/install/`, not `~/Lidar_ws` or
`~/lidar_filter_demo/install`. Stop if a different copy is selected.
`PYTHONNOUSERSITE=1` prevents personal Python packages overriding system NumPy/SciPy.

## 4. Run the filtered LiDAR

In each new terminal, source the environment and repeat the device-selection block
in section 2 (shell variables are not shared between terminals). Then run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/local_setup.bash
export PYTHONNOUSERSITE=1
test -n "$LIDAR_PORT" && test -r "$LIDAR_PORT" && test -w "$LIDAR_PORT" && ros2 launch lidar_filter_demo lidar_filter_demo.launch.py serial_port:="$LIDAR_PORT"
```

This starts exactly one driver, the filter and RViz. Do not leave the raw launch
running separately. Closing RViz alone does not stop the driver; use Ctrl+C in
its launch terminal. After reconnecting USB, stop the old launch and restart it.
RViz should show cyan obstacle cells and an orange buffer, with Fixed Frame `laser`
and MarkerArray topic `/lidar_demo/markers`. Diagnostics must report `status: ok`:

```bash
ros2 topic echo /lidar_demo/diagnostics --once
```

## 5. What the filter does

The unchanged filter removes valid returns below 0.20 m and spatial clusters with
fewer than four connected returns. It publishes `/scan_filtered`, rasterizes kept
points at 0.03 m resolution and shows a 0.20 m orange visual buffer.
This is per-scan filtering, not temporal stabilization or SLAM.
The buffer does not modify surviving LaserScan distances or prove a safe clearance.

## 6. Change settings

Edit `~/ros2_ws/src/lidar_filter_demo/config/params.yaml`, then stop and relaunch.

| Parameter | Default | Meaning |
|---|---|---|
| near | 0.20 | Close-reading cutoff, metres |
| min_cluster_points | 4 | Minimum connected returns |
| resolution | 0.03 | Display grid size, metres |
| inflation | 0.20 | Visual buffer radius, metres |

Set the driver's `serial_port` to your own stable path if you want to omit the CLI
argument. The corrected launch inherits YAML when `serial_port` is omitted; an
explicit CLI port overrides YAML. The portable YAML fallback remains `/dev/ttyUSB0`,
not an automatically discovered device. Do not commit one student's USB ID as a team default.

## 7. Troubleshooting

- Grid only / no_data / stale: check raw `/scan` and the driver terminal first; a live window is not proof of live data.
- Communication timeout: stop the launch, check sensor-to-board cable, USB data cable and supply; reconnect and reselect the stable path. A detected USB bridge alone does not prove sensor communication.
- Device absent or permission denied: check actual path, access, group membership and port holders. Reconnects can change ttyUSB numbering.
- Wrong package or missing package: rebuild section 3, source its `local_setup.bash`, and verify both package prefixes; do not mix the full Lidar_ws launcher with this simple package.
- Scans arrive but RViz is empty: check `laser`, the MarkerArray topic and enabled displays. LaserScan displays need Best Effort reliability; do not invent TF to hide a warning.
- Import error: install system NumPy/SciPy and export `PYTHONNOUSERSITE=1` before building and launching.
