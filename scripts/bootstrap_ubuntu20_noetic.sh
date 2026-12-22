#!/usr/bin/env bash
set -eo pipefail  # ROS and Conda setup hooks can read unset environment variables.

WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO_TARGET="${ROS_DISTRO_TARGET:-noetic}"
CARTOGRAPHER_MODE="${CARTOGRAPHER_MODE:-apt}"  # apt | external | none
INSTALL_CONDA="${INSTALL_CONDA:-1}"

if [[ ! -r /etc/os-release ]]; then
  echo "This installer requires Ubuntu Linux." >&2
  exit 1
fi
source /etc/os-release
if [[ "${VERSION_CODENAME:-}" != "focal" ]]; then
  echo "Expected Ubuntu 20.04 (focal), found ${PRETTY_NAME:-unknown}." >&2
  echo "Use a focal machine or container for ROS Noetic reproducibility." >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y curl git gnupg2 lsb-release ca-certificates build-essential cmake

if [[ ! -f "/opt/ros/${ROS_DISTRO_TARGET}/setup.bash" ]]; then
  sudo mkdir -p /usr/share/keyrings
  curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    | sudo tee /usr/share/keyrings/ros-archive-keyring.gpg >/dev/null
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" \
    | sudo tee /etc/apt/sources.list.d/ros1.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y "ros-${ROS_DISTRO_TARGET}-desktop-full"
fi

sudo apt-get install -y \
  python3-rosdep python3-catkin-tools python3-vcstool python3-pip \
  "ros-${ROS_DISTRO_TARGET}-teb-local-planner" \
  "ros-${ROS_DISTRO_TARGET}-rosbridge-server"

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update --include-eol-distros
source "/opt/ros/${ROS_DISTRO_TARGET}/setup.bash"

case "$CARTOGRAPHER_MODE" in
  apt)
    sudo apt-get install -y "ros-${ROS_DISTRO_TARGET}-cartographer-ros"
    ;;
  external)
    if [[ -z "${CARTOGRAPHER_SETUP:-}" || ! -f "$CARTOGRAPHER_SETUP" ]]; then
      echo "CARTOGRAPHER_MODE=external requires CARTOGRAPHER_SETUP=/path/to/install_isolated/setup.bash" >&2
      exit 1
    fi
    ;;
  none) ;;
  *) echo "Unknown CARTOGRAPHER_MODE=$CARTOGRAPHER_MODE" >&2; exit 2 ;;
esac

ROSDEP_SKIP_KEYS="torch python3-torch"
if [[ "$CARTOGRAPHER_MODE" != "apt" ]]; then
  ROSDEP_SKIP_KEYS="$ROSDEP_SKIP_KEYS cartographer_ros"
fi
rosdep install --from-paths "$WORKSPACE_ROOT/src" --ignore-src -r -y \
  --rosdistro "$ROS_DISTRO_TARGET" --skip-keys="$ROSDEP_SKIP_KEYS"

if [[ "$INSTALL_CONDA" == "1" ]]; then
  CONDA_SH=""
  for candidate in \
    "$HOME/miniconda3/etc/profile.d/conda.sh" \
    "$HOME/miniforge3/etc/profile.d/conda.sh" \
    "$HOME/anaconda3/etc/profile.d/conda.sh"; do
    if [[ -f "$candidate" ]]; then
      CONDA_SH="$candidate"
      break
    fi
  done

  if [[ -z "$CONDA_SH" ]]; then
    installer="$(mktemp --suffix=.sh)"
    trap 'rm -f "$installer"' EXIT
    curl -fL -o "$installer" \
      https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh
    bash "$installer" -b -p "$HOME/miniforge3"
    CONDA_SH="$HOME/miniforge3/etc/profile.d/conda.sh"
  fi

  source "$CONDA_SH"
  conda env update --file "$WORKSPACE_ROOT/environment.yml" --prune
fi

"$WORKSPACE_ROOT/scripts/build_workspace.sh"

echo
echo "Installation complete."
echo "Next: source $WORKSPACE_ROOT/scripts/setup_env.sh"
