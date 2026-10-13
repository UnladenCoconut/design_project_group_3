
# Leo Rover ROS2 Workspace

## Setup steps

### Leo Rover submodules
External repositories, e.g. leo rover common and simulator are added here as git submodules. You will need to run:
```bash
git submodule update --init --recursive
```
to pull their sources locally after you do a `git clone`.

### System dependencies
Assuming you are on Ubuntu 24.04:

- [ROS2 Jazzy Setup](https://ros2-tutorial.readthedocs.io/en/latest/installation.html):
```bash
sudo add-apt-repository universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb" # If using Ubuntu derivatives use $UBUNTU_CODENAME
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```
- Additional apt packages: 
```bash
sudo apt install -y python3-tk ros-jazzy-imu-tools
```
- Just Command Runner ([see below](#the-just-command-runner)): 
```bash
sudo snap install just --classic
```

## The ['just'](https://just.systems/man/en/) command runner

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
