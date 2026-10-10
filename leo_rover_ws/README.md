
# Leo Rover ROS2 Workspace

### The 'just' command runner

`just` is a command runner, similar to a modern version of GNU Make.
We use it here to make running certain tasks simpler to do and consistent.

For installation on Ubuntu 24.04 run:
- `sudo snap install just --classic`

Some examples of how to use `just` in this folder:
- `just rosdep`: update and install required dependencies via `rosdep`
- `just build`: build all ROS2 packages in this folder (i.e. a `colcon build`)
- `just build src/gui_controller_leo` - build just this package.
- `just leo-gz`: start simulating the LeoRover in gazebo, and bring up the GUI controller.
- `just leo-camera`: connect to the LeoRover camera stream in a new tab (you will need to be connected to the LeoRover's wifi network).

You can list all available run commands with `just --list`.
