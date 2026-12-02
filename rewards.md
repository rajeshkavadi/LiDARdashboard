# LiDAR Live — Complete Install Guide (Jetson)

Everything that has to be installed, the exact commands, and where each thing ends up.

- **Project location:** `/home/nvidia/sayooj/LiDARdashboard`
- **OS:** Ubuntu 18.04 (NVIDIA JetPack 4.x, `tegra-ubuntu`, aarch64)
- **ROS:** Melodic → `/opt/ros/melodic`
- **Python:** 2.7 for ROS nodes (rospy, bridge, SLAM, rosbag), 3.6 for the web dashboard (Flask + WebSocket)

## Where everything installs

| Component | Location | How |
|---|---|---|
| ROS itself | `/opt/ros/melodic` | apt (root) |
| apt libraries (PCL, etc.) | `/usr/lib` | apt (root) |
| cloudflared | `/usr/bin/cloudflared` | apt (root) |
| PDAL (optional) | `/usr/bin/pdal` | apt (root) |
| Python 3 web packages | `~/.local/lib/python3.6/site-packages` | `pip --user` |
| Python 2 scipy/numpy | `/usr/lib/python2.7/dist-packages` | apt (root) |
| catkin workspace (FAST-LIO) | `/home/nvidia/sayooj/LiDARdashboard/slam_ws/{build,devel}` | `catkin_make` |
| DEM exports | `/tmp/lidar_dem` | override with `LIDAR_DEM_DIR` |

## IMPORTANT for this Jetson (aarch64)

The repo ships `vendor/py2/scipy` and `vendor/pdal_debs/*.deb` built for **x86-64**. They will **not** load on the Jetson.

- Either delete `vendor/py2` or leave it alone — it is only added to `PYTHONPATH` and apt's `python-scipy` is used first.
- Do **not** `dpkg -i vendor/pdal_debs/*.deb`. Use `sudo apt install python-scipy` and (optionally) `pdal`.

Run the numbered steps in order. Only steps marked **[REQUIRED]** are needed for the default setup; the rest are optional components.

---

## STEP 0 — [REQUIRED] Check what is already there

Nothing is installed here.

```bash
lsb_release -a
echo $ROS_DISTRO
ls /opt/ros/                       # expect: melodic
python2 --version                  # expect: Python 2.7.x
python3 --version                  # expect: Python 3.6.x
which roslaunch rosbag rosrun roscore
```

If `/opt/ros/melodic` does not exist and this is a fresh Ubuntu 18.04 Jetson, install ROS Melodic first:

```bash
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
sudo apt install -y curl gnupg
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt update
sudo apt install -y ros-melodic-ros-base
sudo rosdep init
rosdep update
echo "source /opt/ros/melodic/setup.bash" >> ~/.bashrc
source /opt/ros/melodic/setup.bash
```

> **NOTE:** the scripts in `scripts/` hardcode `/opt/ros/melodic/setup.bash`. If this Jetson actually runs Ubuntu 20.04 + ROS Noetic, the ROS nodes here are Python 2 and will not work as-is — run `lsb_release -a`.

## STEP 1 — [REQUIRED] System packages (ROS pieces, numpy/scipy, C++ toolchain)

```bash
sudo apt update
sudo apt install -y \
  ros-melodic-ros-base \
  ros-melodic-rosbag \
  ros-melodic-tf \
  ros-melodic-nav-msgs \
  ros-melodic-sensor-msgs \
  ros-melodic-geometry-msgs \
  ros-melodic-message-generation \
  ros-melodic-message-runtime \
  python-numpy \
  python-scipy \
  python-dev \
  python3-pip \
  build-essential \
  cmake \
  git \
  curl \
  unzip
```

Optional but used by parts of the project:

```bash
# RViz (RViz tab / viewing the cloud natively)
sudo apt install -y ros-melodic-rviz

# FAST-LIO2 external SLAM backend (only if you want SLAM_BACKEND=external)
sudo apt install -y ros-melodic-pcl-ros ros-melodic-eigen-conversions \
                    libeigen3-dev libpcl-dev

# PDAL terrain classifier (DEM). Without it the DEM service falls back to
# a numpy filter, so this is optional.
sudo apt install -y pdal

# GPS logging used by recording_scripts/record_sensors.sh
sudo apt install -y gpsd gpsd-clients
```

## STEP 2 — [REQUIRED] Python 3 web packages

```bash
cd /home/nvidia/sayooj/LiDARdashboard
python3 -m pip install --user -r requirements.txt 
```

Installs into `~/.local/lib/python3.6/site-packages` — no root, no venv. Pins are for Python 3.6 (Ubuntu 18.04): Flask 2.0.3 / Werkzeug 2.0.3 / flask-sock 0.7.0 / MarkupSafe 2.0.1. Three.js is vendored in `webapp/static/vendor/`, so no Node/npm is needed.

Packages installed by that command:

```
flask==2.0.3
flask-sock==0.7.0
simple-websocket==1.1.0
werkzeug==2.0.3
jinja2==3.0.3
itsdangerous==2.0.1
markupsafe==2.0.1
numpy==1.19.5
```

## STEP 3 — [REQUIRED] Python 2 ROS dependencies (bridge, SLAM, bag stitching)

```bash
python2 -c "import numpy, scipy.spatial, rosbag, rospy; print('python2 deps OK')"
```

If that fails:

```bash
sudo apt install -y python-numpy python-scipy
```

There is no pip for Python 2 on Ubuntu 18.04; use apt as above.

## STEP 4 — [OPTIONAL] Build the catkin workspace (only for FAST-LIO2)

The default SLAM backend (`lidar_odometry.py`) is pure Python and needs **no** build. `rosrun` finds it through `ROS_PACKAGE_PATH`, which `start_slam.sh` sets. Build `slam_ws` only if you want to run FAST-LIO2:

```bash
cd /home/nvidia/sayooj/LiDARdashboard/slam_ws
rm -rf build devel            # remove the x86 build copied from the PC
source /opt/ros/melodic/setup.bash
catkin_make
source devel/setup.bash
```

Then run the exporter against FAST-LIO:

```bash
SLAM_BACKEND=external SLAM_NAME=fast-lio2 ./scripts/start_slam.sh
```

## STEP 5 — [OPTIONAL] Cloudflare Tunnel (public URL / remote browser)

ARM64 build for the Jetson (the README's amd64 `.deb` will **not** run here):

```bash
curl -L -o /tmp/cloudflared-arm64.deb \
  https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-linux-arm64.deb
sudo dpkg -i /tmp/cloudflared-arm64.deb
cloudflared --version
```

Skip the tunnel entirely with `NO_TUNNEL=1 ./scripts/start_all.sh ...`.

## STEP 6 — [OPTIONAL] Test client + run the stack

```bash
python3 -m pip install --user websocket-client==0.59.0   # WebSocket test only

cd /home/nvidia/sayooj/LiDARdashboard
source /opt/ros/melodic/setup.bash
./scripts/start_all.sh --bag        # dashboard + bridge + SLAM + DEM + tunnel
# or: NO_TUNNEL=1 ./scripts/start_all.sh --bag
# then open: http://127.0.0.1:5000/
```

Do **not** start a second LiDAR driver: the existing Livox driver must be the only publisher (`roslaunch livox_ros_driver livox_lidar_msg.launch`).
