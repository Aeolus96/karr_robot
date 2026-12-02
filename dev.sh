#!/usr/bin/env bash
# K.A.R.R. dev container helper (Linux, macOS, WSL).   Usage:  ./dev.sh <command> [args]
#
#   build      Build the Docker image (native arch: amd64 or arm64)
#   up         Start the container in the background
#   down       Stop and remove the container (build volume is kept)
#   shell      bash inside the container (ROS sourced, workspace at ~/ros2_ws)
#   colcon     colcon build --symlink-install [args]
#   deps       rosdep install for every package in the repo
#   verify     Regenerate karr.urdf from the SolidWorks export, build, run all checks
#   display    Build, then show K.A.R.R. in rviz2 with joint sliders (extra args go to ros2 launch)
#   sim        Build, then start the Gazebo simulation (extra args go to ros2 launch, e.g. steering_mode:=four_wheel)
#   teleop     Keyboard teleop in this terminal (when the sim runs with teleop:=false)
#   test       Build and run the package tests
#   glxtest    Print the OpenGL renderer the container sees
#   reset      Remove container AND build volume (clean rebuild)
#
# GUI mode is picked automatically: macOS -> vnc, Linux/WSL with $DISPLAY -> x11, else vnc.
# Override with KARR_GUI=x11|vnc|none.  vnc mode: open http://localhost:6080/vnc.html
# NVIDIA GPU (Linux host, x11): KARR_GPU=nvidia ./dev.sh up   (then ./dev.sh glxtest should name the NVIDIA card)
# GPU in WSL2 (Docker inside WSL, renders through Mesa d3d12):  KARR_GUI=vnc KARR_GPU=wsl ./dev.sh up
# ROS 2 over rmw_zenoh between machines (docs: karr_gazebo/README.md "Sim on another PC"):
#   KARR_ZENOH=router ./dev.sh up    this machine runs the zenoh router (port 7447) and the sim
#   KARR_ZENOH=client ./dev.sh up    connect to a router reached at host port ${ZENOH_PORT:-7448} (e.g. an ssh tunnel)
set -euo pipefail
cd "$(dirname "$0")"

if [[ -z "${KARR_GUI:-}" ]]; then
  if [[ "$(uname -s)" == Linux && -n "${DISPLAY:-}" ]]; then KARR_GUI=x11; else KARR_GUI=vnc; fi
fi
files=(-f docker/compose.yaml)
[[ "$KARR_GUI" != none ]] && files+=(-f "docker/gui-$KARR_GUI.yaml")
[[ "${KARR_GPU:-}" == nvidia ]] && files+=(-f docker/gpu-nvidia.yaml)
[[ "${KARR_GPU:-}" == wsl ]] && files+=(-f docker/gpu-wsl.yaml)
case "${KARR_ZENOH:-}" in
  router) files+=(-f docker/zenoh.yaml -f docker/zenoh-router.yaml) ;;
  client) files+=(-f docker/zenoh.yaml)
          export ZENOH_CONFIG_OVERRIDE="${ZENOH_CONFIG_OVERRIDE:-mode=\"client\";connect/endpoints=[\"tcp/host.docker.internal:${ZENOH_PORT:-7448}\"]}" ;;
esac
if [[ "$(uname -s)" == Linux ]]; then export USER_UID="$(id -u)" USER_GID="$(id -g)"; fi
# Inside WSL: build the image with the newer Mesa for the D3D12 GPU path (Dockerfile, WSL_MESA). Native Linux: stock Mesa.
grep -qi microsoft /proc/version 2>/dev/null && export KARR_WSL_MESA="${KARR_WSL_MESA:-1}"

dc() { docker compose "${files[@]}" "$@"; }
up() {
  [[ "$KARR_GUI" == x11 ]] && command -v xhost >/dev/null && xhost +local: >/dev/null
  dc up -d
  [[ "$KARR_GUI" == vnc ]] && echo "GUI: http://localhost:6080/vnc.html?autoconnect=1&resize=remote"
  return 0
}
in_ws() { dc exec ros ws-env bash -c "$1"; }

cmd="${1:-help}"; shift || true
case "$cmd" in
  build)   dc build ;;
  up)      up ;;
  down)    dc down ;;
  shell)   up; dc exec ros bash ;;
  colcon)  up; in_ws "colcon build --symlink-install $*" ;;
  deps)    up; in_ws "sudo apt-get update && rosdep install --from-paths src --ignore-src -y" ;;
  verify)  up; dc exec ros bash /home/ubuntu/ros2_ws/src/karr_robot/urdf_prep/tools/verify.sh ;;
  display) up; in_ws "colcon build --symlink-install && source install/setup.bash && ros2 launch karr_description display.launch.py $*" ;;
  sim)     up; in_ws "colcon build --symlink-install && source install/setup.bash && ros2 launch karr_gazebo sim.launch.py $*" ;;
  teleop)  up; in_ws "ros2 run teleop_twist_keyboard teleop_twist_keyboard" ;;
  test)    up; in_ws "colcon build --symlink-install && colcon test --event-handlers console_direct+ && colcon test-result --verbose" ;;
  glxtest) up; in_ws "glxinfo -B | grep -i -e renderer -e OpenGL.version" ;;
  reset)   dc down -v ;;
  *)       sed -n '2,19p' "$0" | sed 's/^# \{0,1\}//' ;;
esac
