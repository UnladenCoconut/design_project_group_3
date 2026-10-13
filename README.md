# Design Project Group 3

This is the development branch for Design Project Group 3. It contains sensor setup guides and a ROS 2 GUI controller for the Leo Rover project.

## Contents

| File | Description |
| --- | --- |
| `RPLIDAR_A2M12_Setup.md` | Setup and launch instructions for the RPLIDAR A2M12. |
| `RealSense_D435i_Setup.md` | Setup and launch instructions for the Intel RealSense D435i. |
| `gui_controller_leo.zip` | The complete GUI package folder, including Python code, launch files, YAML configuration, tests and usage instructions. |

## GUI Controller

The controller uses Tkinter and ROS 2 to publish velocity commands to `cmd_vel`.

- Hold Forward/Backward to drive and Left/Right to turn.
- Release a direction button or click STOP to command zero velocity.
- Edit linear and angular speeds in the GUI, then click Apply.
- Start the GUI alone or launch it together with the Leo Rover simulator.

Speed changes made in the GUI apply to the current session only. Startup defaults are stored in `config/gui_controller.yaml`.

## Setup

Prerequisites: Ubuntu 24.04 with ROS 2 Jazzy, colcon and rosdep installed. Simulation also requires the Leo simulator to be built in `~/leosim_ws`.

Download `gui_controller_leo.zip` to `~/Downloads` and extract it into the standard `~/ros2_ws/src` directory. Do not overwrite an existing package with your own changes.

```bash
mkdir -p ~/ros2_ws/src
unzip ~/Downloads/gui_controller_leo.zip -d ~/ros2_ws/src

source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src/gui_controller_leo --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install --packages-select gui_controller_leo
source install/setup.bash
```

If the package is already installed, skip extraction and building.

## Run

To start the GUI and simulator together:

```bash
source /opt/ros/jazzy/setup.bash
source ~/leosim_ws/install/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch gui_controller_leo gui_controller.launch.py simulation:=true
```

To start only the GUI:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch gui_controller_leo gui_controller.launch.py
```

Close old controller instances before starting another. Do not start a second simulator when using `simulation:=true`. If Gazebo is paused, press Play.

## Current Scope

GUI startup, editable speed settings and combined simulator startup have been tested locally. The sensor guides are provided for team setup; hardware and cross-machine acceptance remain separate tasks. This branch does not include the ROS installation or the Leo simulator itself.

Stop and check that the rover is stationary before exiting. The GUI STOP button is not a hardware emergency stop, and clean program exit does not guarantee stopping after a crash or lost commands.
