
# Leo Rover ROS2 Workspace

### The ['just'](https://just.systems/man/en/) command runner

[`just`](https://just.systems/man/en/) is a command runner, similar to a modern version of GNU Make.\
We use it here to make running certain tasks simpler to do and consistent.

#### Installation
For installation on Ubuntu 24.04 run:
- `sudo snap install just --classic`

#### Usage
Some examples of how to use `just` in this folder:
- `just rosdep`: update and install required dependencies via `rosdep`
- `just build`: build all ROS2 packages in this folder (i.e. a `colcon build`)
- `just build src/gui_controller_leo` - build just this package.
- `just leo-gz`: start simulating the LeoRover in gazebo, and bring up the GUI controller.
- `just leo-camera`: connect to the LeoRover camera stream in a new tab (you will need to be connected to the LeoRover's wifi network).

You can list all available run commands with `just --list`.

### [Colcon-cache](https://github.com/ruffsl/colcon-cache.git)
[`colcon-cache`](https://github.com/ruffsl/colcon-cache.git) is a third-party tool to speed up colcon builds, by only rebuilding packages that have had code changes since the last build.\
From local testing, `just build` takes 2-3 seconds normally, vs 0.3 seconds with `colcon-cache` installed, if there are no code changes.\
However, you do not need it installed to run `just build`.

#### Installation
It can be installed with pip:
- `python3 -m pip install git+https://github.com/ruffsl/colcon-cache.git --break-system-packages`
