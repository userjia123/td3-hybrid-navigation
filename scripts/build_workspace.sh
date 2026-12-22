#!/usr/bin/env bash
set -eo pipefail  # ROS and Conda setup hooks can read unset environment variables.

WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO_TARGET="${ROS_DISTRO_TARGET:-noetic}"
source "/opt/ros/${ROS_DISTRO_TARGET}/setup.bash"

# Preserve a source-built Cartographer overlay when present.
for candidate in \
  "${CARTOGRAPHER_SETUP:-}" \
  "$WORKSPACE_ROOT/third_party/cartographer_ws/install_isolated/setup.bash" \
  "$HOME/cartographer_ws/install_isolated/setup.bash"; do
  if [[ -n "$candidate" && -f "$candidate" ]]; then
    source "$candidate" --extend
    break
  fi
done

cd "$WORKSPACE_ROOT"
catkin_make \
  -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  "$@"

echo
echo "Build complete. Run: source $WORKSPACE_ROOT/scripts/setup_env.sh"
