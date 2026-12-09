#!/bin/bash
# One-time (and after-apt-upgrade) root setup on the Orin for the karr_ws underlay.
#   sudo bash setup_orin_sudo.sh
# Safe to re-run. Does not reboot and never enables motors. Notes for later upgrades: ~/POST_UPGRADE.md
set -euo pipefail
USER_NAME=${SUDO_USER:-karr}
HERE=$(cd "$(dirname "$0")" && pwd)
SYS="$HERE/../system"
L4T=$(sed -n 's/^# R\([0-9]*\) (release), REVISION: \([0-9.]*\).*/\1.\2/p' /etc/nv_tegra_release)   # e.g. 39.2.2

echo "== ROS packages, CAN tools"
apt-get update
apt-get install -y ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-joint-state-publisher \
                   can-utils python3-can
usermod -aG dialout "$USER_NAME"

echo "== CAN: CANable2 (candleLight, in-tree gs_usb) -> can_karr at 1 Mbit/s via systemd-networkd"
install -m 644 "$SYS/99-karr-can.rules" /etc/udev/rules.d/99-karr-can.rules
install -m 644 "$SYS/80-can-karr.network" /etc/systemd/network/80-can-karr.network
systemctl restart systemd-networkd
udevadm control --reload
udevadm trigger --subsystem-match=net --action=add

echo "== Relay board network: end0 static 192.168.0.4/24 (the micro-ROS agent address in karr-safety-core)"
if ! nmcli -t -f NAME con show | grep -qx karr-robot-lan; then
  nmcli con add type ethernet ifname end0 con-name karr-robot-lan ipv4.method manual \
        ipv4.addresses 192.168.0.4/24 ipv4.never-default yes ipv6.method disabled connection.autoconnect yes
fi

echo "== ZED Link Quad driver for L4T $L4T"
ZED_VER=1.5.1
ZED_DEB="stereolabs-zedlink-quad_${ZED_VER}-SL-MAX96712-L4T${L4T}_arm64.deb"
ZED_URL="https://download.stereolabs.com/drivers/zedx/${ZED_VER}/R${L4T}/${ZED_DEB}"
if dpkg -l | grep -q "stereolabs-zedlink-quad.*L4T${L4T}"; then
  echo "already installed for L4T $L4T"
else
  TMP=$(mktemp -d)
  if curl -fL -o "$TMP/$ZED_DEB" "$ZED_URL"; then
    dpkg -l | awk '/stereolabs-zedlink/ {print $2}' | xargs -r dpkg -r
    dpkg -i "$TMP/$ZED_DEB"
    echo "ZED driver installed: REBOOT needed for the cameras"
  else
    echo "!! No Stereolabs build at $ZED_URL. Check https://www.stereolabs.com/developers/drivers for L4T $L4T"
  fi
  rm -rf "$TMP"
fi

echo
echo "Done. Check: ip -br link show can_karr   (UP)   and   candump -n 5 can_karr"
