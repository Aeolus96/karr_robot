#!/bin/bash
# One-time root setup on the Orin for the karr_ws underlay. Run: sudo bash setup_orin_sudo.sh
# Safe to re-run. Does not reboot and does not touch the motors.
set -euo pipefail
USER_NAME=${SUDO_USER:-karr}
HERE=$(cd "$(dirname "$0")" && pwd)

apt-get update
apt-get install -y ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-joint-state-publisher \
                   can-utils python3-can

# Serial access to the CANable2 / relay board without sudo
usermod -aG dialout "$USER_NAME"

# Interim CAN path: vcan 'can_karr' + userspace bridge to the CANable2 (slcan firmware). See karr_hardware/README.md.
echo vcan > /etc/modules-load.d/karr-vcan.conf
modprobe vcan
install -m 644 "$HERE/../systemd/karr-can-bridge.service" /etc/systemd/system/karr-can-bridge.service
systemctl daemon-reload
echo
echo "Done. Start the bridge with:  sudo systemctl enable --now karr-can-bridge"
echo "Log out and back in (or reboot later) for the dialout group to apply."
