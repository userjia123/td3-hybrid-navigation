#!/usr/bin/env bash
# Source this file: source scripts/setup_env.sh

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "Please source this script: source scripts/setup_env.sh" >&2
  exit 2
fi

ROBOT_WS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO_TARGET="${ROS_DISTRO_TARGET:-noetic}"
ROBOT_CONDA_ENV="${ROBOT_CONDA_ENV:-ros_drl}"

ROS_SETUP="/opt/ros/${ROS_DISTRO_TARGET}/setup.bash"
if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ROS setup not found: $ROS_SETUP. Run scripts/bootstrap_ubuntu20_noetic.sh first." >&2
  return 1
fi
source "$ROS_SETUP"

# Optional source-built TEB overlay for machines without an apt installation.
if [[ -n "${TEB_SETUP:-}" ]]; then
  source "$TEB_SETUP" --extend
fi

# Cartographer may be installed by apt or in an isolated source workspace.
CARTOGRAPHER_SETUP="${CARTOGRAPHER_SETUP:-}"
if [[ -z "$CARTOGRAPHER_SETUP" ]]; then
  for candidate in \
    "$ROBOT_WS_ROOT/third_party/cartographer_ws/install_isolated/setup.bash" \
    "$HOME/cartographer_ws/install_isolated/setup.bash"; do
    if [[ -f "$candidate" ]]; then
      CARTOGRAPHER_SETUP="$candidate"
      break
    fi
  done
fi
if [[ -n "$CARTOGRAPHER_SETUP" && -f "$CARTOGRAPHER_SETUP" ]]; then
  source "$CARTOGRAPHER_SETUP" --extend
fi

if [[ -f "$ROBOT_WS_ROOT/devel/setup.bash" ]]; then
  source "$ROBOT_WS_ROOT/devel/setup.bash" --extend
fi

CONDA_SH="${CONDA_SH:-}"
if [[ -z "$CONDA_SH" ]]; then
  for candidate in \
    "$HOME/miniconda3/etc/profile.d/conda.sh" \
    "$HOME/miniforge3/etc/profile.d/conda.sh" \
    "$HOME/anaconda3/etc/profile.d/conda.sh"; do
    if [[ -f "$candidate" ]]; then
      CONDA_SH="$candidate"
      break
    fi
  done
fi
if [[ -n "$CONDA_SH" && -f "$CONDA_SH" ]]; then
  source "$CONDA_SH"
  conda activate "$ROBOT_CONDA_ENV"
else
  echo "No Conda setup found. Using the current Python environment." >&2
fi

export ROBOT_WS_ROOT ROS_DISTRO_TARGET ROBOT_CONDA_ENV
