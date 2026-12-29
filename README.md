<div align="center">

  # NAMUH X A1
  
  Indoor Autonomous Navigation of Air Purifier Agent

  [![ROS2 Jazzy](https://img.shields.io/badge/ROS2-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
  [![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange.svg)](https://gazebosim.org/)
  [![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420.svg)](https://ubuntu.com/)
  [![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB.svg?logo=python&logoColor=white)](https://www.python.org/)

</div>

--- 

## 🚀 Quick Start

1. Install `Dev Containers` in Vscode Extentions
2. Click `Dev Containers: Rebuild and Reopen Containers`
3. Install Dependencies


```bash
source /opt/ros/jazzy/setup.bash
sudo apt-get update
sudo xargs -a src/namuhx_a1_gazebo/small_house/deploy/apt-packages.txt apt-get install -y
```

4. Build

```bash
colcon build
source install/setup.bash
ros2 run namuhx_a1_gazebo nav2 setup
```

5. Run

```bash
unset A1_HOUSE_DIR
source install/setup.bash
ros2 launch namuhx_a1_gazebo nav2_launch_small_house.py
```

6. Simulation

[http://127.0.0.1:8810/mission](http://127.0.0.1:8810/mission)

## Memo

```bash
python3 src/namuhx_a1_gazebo/tracks/make_tracks.py
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to namuhx_a1_gazebo
source install/setup.bash
unset A1_MAP_DIR
ros2 launch namuhx_a1_gazebo nav2_launch_small_house.py map:=circle_track
```

```bash
ros2 launch namuhx_a1_gazebo nav2_launch_small_house.py --show-args
```

```bash
cd ~/namuhx_a1_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 daemon stop
ros2 param set /controller_server FollowPath.PathFollowCritic.cost_weight 15.0
```

```bash
python3 src/namuhx_a1_gazebo/tracks/follow_centerline.py circle_track --laps 2 --csv run.csv
```

## [Package] mppi_control

```bash
pkill -f "Xvfb :5"; pkill -f "x11vnc -display :5"; pkill -f "127.0.0.1:6080"; sleep 1
rm -f /tmp/.X5-lock /tmp/.X11-unix/X5
export DISPLAY=:5
nohup Xvfb :5 -screen 0 1920x1080x24 +extension GLX > /tmp/xvfb.log 2>&1 &
sleep 2
nohup openbox > /tmp/openbox.log 2>&1 &
nohup x11vnc -display :5 -localhost -forever -shared -nopw -rfbport 5905 > /tmp/x11vnc.log 2>&1 &
nohup websockify --web /usr/share/novnc 127.0.0.1:6080 localhost:5905 > /tmp/novnc.log 2>&1 &
sleep 2
xdpyinfo > /dev/null && echo "화면 준비 완료"
```

Terminal 1: Simulation

```bash
cd ~/namuhx_a1_ws
python3 src/namuhx_a1_gazebo/tracks/make_tracks.py
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export DISPLAY=:5 LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
ros2 launch namuhx_a1_gazebo sim.launch.py map:=circle_track
```

Terminal 2: MPPI

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export DISPLAY=:5 LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
ros2 launch mppi_control mppi.launch.py map:=circle_track algorithm:=dial_mpc #rviz:=true
```

Terminal 3: Rviz

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
rviz2 -d ~/namuhx_a1_ws/install/mppi_control/share/mppi_control/rviz/mppi.rviz --ros-args -p use_sim_time:=true
```

Terminal 4: button

```bash
source /opt/ros/jazzy/setup.bash
source ~/namuhx_a1_ws/install/setup.bash
export DISPLAY=:5 ROS_DOMAIN_ID=0
ros2 run mppi_control buttons
```

http://127.0.0.1:6080/vnc.html

## Optional Small House navigation

[Run A1 with Nav2](src/namuhx_a1_gazebo/small_house/README.md) on ROS 2 Jazzy and Gazebo Harmonic.
This mode provides a browser dashboard for setting, replacing and stopping a goal.

---