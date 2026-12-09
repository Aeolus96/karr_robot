#!/bin/bash
# Create / update the ~/karr_ws underlay on the Orin (no sudo). Students' ~/ros2_ws overlays it.
set -euo pipefail
BRANCH=${1:-robot-hardware}
mkdir -p ~/karr_ws/src
cd ~/karr_ws/src
if [ ! -d karr_robot ]; then
  git clone -b "$BRANCH" https://github.com/Aeolus96/karr_robot.git
fi
touch karr_robot/karr_gazebo/COLCON_IGNORE   # sim is for laptops; keep the robot build lean
vcs import --skip-existing < karr_robot/karr_bringup/karr_ws.repos   # micro-ROS agent (no Jazzy apt package)
source /opt/ros/jazzy/setup.bash
cd ~/karr_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
echo
echo "Source order in ~/.bashrc:  /opt/ros/jazzy -> ~/karr_ws/install -> ~/ros2_ws/install"
echo "Then rebuild ~/ros2_ws once so it records karr_ws as its underlay."
