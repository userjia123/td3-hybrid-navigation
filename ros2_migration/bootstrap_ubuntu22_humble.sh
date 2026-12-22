#!/usr/bin/env bash
set -euo pipefail

ROS_DISTRO_TARGET="${ROS_DISTRO_TARGET:-humble}"
SIM_BACKEND="${SIM_BACKEND:-fortress}"  # fortress | classic
TARGET_WS="${1:-$HOME/robot_ws_ros2}"

source /etc/os-release
if [[ "${VERSION_CODENAME:-}" != "jammy" ]]; then
  echo "Expected Ubuntu 22.04 (jammy), found ${PRETTY_NAME:-unknown}." >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y curl locales software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository universe -y

# Install the current official ROS repository configuration package.
ROS_APT_SOURCE_VERSION="${ROS_APT_SOURCE_VERSION:-$(
  curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | sed -n 's/.*"tag_name": "\([^"]*\)".*/\1/p' | head -1
)}"
if [[ -z "$ROS_APT_SOURCE_VERSION" ]]; then
  echo "Could not resolve ros-apt-source release version." >&2
  exit 1
fi
ROS_APT_DEB="/tmp/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.jammy_all.deb"
curl -fL -o "$ROS_APT_DEB" \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.jammy_all.deb"
sudo dpkg -i "$ROS_APT_DEB"
sudo apt-get update

sudo apt-get install -y \
  "ros-${ROS_DISTRO_TARGET}-desktop" \
  "ros-${ROS_DISTRO_TARGET}-navigation2" \
  "ros-${ROS_DISTRO_TARGET}-nav2-bringup" \
  "ros-${ROS_DISTRO_TARGET}-slam-toolbox" \
  "ros-${ROS_DISTRO_TARGET}-cartographer-ros" \
  "ros-${ROS_DISTRO_TARGET}-xacro" \
  python3-colcon-common-extensions python3-rosdep python3-vcstool \
  python3-venv build-essential cmake git

case "$SIM_BACKEND" in
  fortress)
    sudo apt-get install -y "ros-${ROS_DISTRO_TARGET}-ros-gz"
    ;;
  classic)
    sudo apt-get install -y "ros-${ROS_DISTRO_TARGET}-gazebo-ros-pkgs"
    ;;
  *) echo "SIM_BACKEND must be fortress or classic" >&2; exit 2 ;;
esac

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update

mkdir -p "$TARGET_WS/src"
python3 -m venv --system-site-packages "$TARGET_WS/.venv"
source "$TARGET_WS/.venv/bin/activate"
python -m pip install --upgrade pip
python -m pip install --extra-index-url https://download.pytorch.org/whl/cpu \
  torch==2.2.2 numpy==1.26.4 tensorboard==2.16.2

echo
echo "ROS 2 Humble environment is ready at: $TARGET_WS"
echo "Next: copy/port packages into $TARGET_WS/src, then run:"
echo "  source /opt/ros/humble/setup.bash"
echo "  rosdep install --from-paths $TARGET_WS/src --ignore-src -r -y"
echo "  cd $TARGET_WS && colcon build --symlink-install"
