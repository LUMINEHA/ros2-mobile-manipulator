#!/usr/bin/env bash
# VÉLORA - installs ROS 2 Humble + Gazebo Fortress on Ubuntu 22.04 (amd64).
# Usage, inside the VM:  sudo bash install_velora_env.sh
# Safe to run again if it is interrupted. Log: /var/log/velora_install.log
set -euo pipefail

[ "$(id -u)" -eq 0 ] || { echo "Run with: sudo bash $0"; exit 1; }
. /etc/os-release
[ "$VERSION_CODENAME" = jammy ] || { echo "Ubuntu 22.04 required, found $PRETTY_NAME"; exit 1; }
[ "$(dpkg --print-architecture)" = amd64 ] || { echo "amd64 required"; exit 1; }
free_gb=$(df --output=avail -BG / | tail -1 | tr -dc 0-9)
[ "$free_gb" -ge 12 ] || { echo "Only ${free_gb} GB free on /, need at least 12"; exit 1; }

exec > >(tee -a /var/log/velora_install.log) 2>&1
trap 'echo "FAILED at line $LINENO - see /var/log/velora_install.log"' ERR
export DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a
apt() { apt-get -o DPkg::Lock::Timeout=600 -o Acquire::Retries=3 "$@"; }

echo "== 1/5 Base tools and locale"
apt update
apt install -y curl gnupg ca-certificates locales software-properties-common
locale-gen en_US.UTF-8
add-apt-repository -y universe

echo "== 2/5 Official ROS 2 and Gazebo repositories"
ver=1.3.0
tmp=$(mktemp -d)
curl -fL --retry 3 -o "$tmp/ros2-apt-source.deb" \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.jammy_all.deb"
dpkg -i "$tmp/ros2-apt-source.deb"
curl -fL --retry 3 -o /usr/share/keyrings/gazebo-archive-keyring.gpg https://packages.osrfoundation.org/gazebo.gpg
echo "deb [arch=amd64 signed-by=/usr/share/keyrings/gazebo-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
  > /etc/apt/sources.list.d/gazebo-stable.list
rm -rf "$tmp"

echo "== 3/5 System update (the ROS docs require this before installing Humble)"
apt update
apt upgrade -y

echo "== 4/5 ROS 2 Humble, Gazebo Fortress, ros2_control"
apt install -y \
  ros-humble-desktop ros-dev-tools \
  ignition-fortress ros-humble-ros-gz ros-humble-gz-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-teleop-twist-keyboard \
  ros-humble-rqt-joint-trajectory-controller ros-humble-tf-transformations \
  python3-numpy python3-scipy python3-matplotlib liburdfdom-tools mesa-utils

echo "== 5/5 Shell setup"
user=${SUDO_USER:-root}
rc="$(getent passwd "$user" | cut -d: -f6)/.bashrc"
line='source /opt/ros/humble/setup.bash'
grep -qxF "$line" "$rc" 2>/dev/null || echo "$line" >> "$rc"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init
[ "$user" = root ] || sudo -H -u "$user" rosdep update --rosdistro humble

echo "== DONE. Close this terminal and open a new one."
