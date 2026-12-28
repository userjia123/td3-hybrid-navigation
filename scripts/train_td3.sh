#!/usr/bin/env bash
set -eo pipefail  # ROS and Conda setup hooks can read unset environment variables.

WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WORKSPACE_ROOT/scripts/setup_env.sh"

# GazeboEnv owns the single roslaunch process. Use isolated, free ports by
# default so an unrelated ROS/Gazebo session cannot create duplicate entities.
free_port() {
  python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1]); s.close()'
}
export ROS_MASTER_URI="${ROS_MASTER_URI_OVERRIDE:-http://127.0.0.1:$(free_port)}"
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI_OVERRIDE:-http://127.0.0.1:$(free_port)}"
# Only the automatically allocated training master belongs to this process.
unset TD3_PRIVATE_MASTER
if [[ -z "${ROS_MASTER_URI_OVERRIDE:-}" ]]; then
  export TD3_PRIVATE_MASTER="$ROS_MASTER_URI"
fi

echo "Training ROS master: $ROS_MASTER_URI"
echo "Training Gazebo master: $GAZEBO_MASTER_URI"
cd "$WORKSPACE_ROOT/src/TD3"
exec python3 train_td3.py "$@"
