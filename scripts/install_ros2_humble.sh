#!/usr/bin/env bash
set -euo pipefail

export DEBIAN_FRONTEND=noninteractive

echo "=== [1/5] Temel paketler ve UTF-8 locale ayarlaniyor ==="
apt-get update -y
apt-get install -y locales curl gnupg lsb-release software-properties-common
locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
add-apt-repository universe -y

echo "=== [2/5] Resmi ROS 2 APT deposu ve GPG anahtari ekleniyor ==="
curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
chmod a+r /usr/share/keyrings/ros-archive-keyring.gpg

CODENAME="$(. /etc/os-release && echo "$UBUNTU_CODENAME")"
ARCH="$(dpkg --print-architecture)"
echo "deb [arch=${ARCH} signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${CODENAME} main" \
  > /etc/apt/sources.list.d/ros2.list

echo "=== [3/5] ROS 2 Humble, colcon ve MAVROS2 paketleri kuruluyor ==="
apt-get update -y
apt-get install -y \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  python3-rosdep \
  ros-humble-mavros \
  ros-humble-mavros-extras \
  ros-humble-mavros-msgs

echo "=== [4/5] MAVROS GeographicLib harita veri setleri yukleniyor ==="
if [[ -x /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh ]]; then
  /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
fi

echo "=== [5/5] Kullanici (~/.bashrc) yapilandirmasi guncelleniyor ==="
TARGET_USER="${SUDO_USER:-$USER}"
TARGET_HOME="$(eval echo "~${TARGET_USER}")"
USER_BASHRC="${TARGET_HOME}/.bashrc"
if [[ -f "$USER_BASHRC" ]] && ! grep -Fq "/opt/ros/humble/setup.bash" "$USER_BASHRC"; then
  echo "" >> "$USER_BASHRC"
  echo "# ROS 2 Humble" >> "$USER_BASHRC"
  echo "source /opt/ros/humble/setup.bash" >> "$USER_BASHRC"
  chown "${TARGET_USER}:${TARGET_USER}" "$USER_BASHRC"
fi

echo "=== [TAMAMLANDI] ROS 2 Humble + MAVROS2 basariyla kuruldu! ==="
