#!/usr/bin/env bash
set -eo pipefail  # ROS and Conda setup hooks can read unset environment variables.

WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WORKSPACE_ROOT/scripts/setup_env.sh"

python3 -m py_compile \
  "$WORKSPACE_ROOT/src/drl_navigator/scripts/car_srvenv.py" \
  "$WORKSPACE_ROOT/src/drl_navigator/scripts/move_srv.py" \
  "$WORKSPACE_ROOT/src/TD3/lidar_env.py" \
  "$WORKSPACE_ROOT/src/TD3/train_td3.py"

for script in "$WORKSPACE_ROOT/scripts/"*.sh; do
  bash -n "$script"
done
python3 -c "import torch; from torch.utils.tensorboard import SummaryWriter"
roslaunch td3_navigation train.launch --nodes >/dev/null
roslaunch nav_global_planner drl_navigator_movebase.launch --nodes >/dev/null
roslaunch nav_global_planner drl_navigator_standalone.launch --nodes >/dev/null

if rospack find cartographer_ros >/dev/null 2>&1; then
  roslaunch nav_global_planner drl_navigator_movebase.launch \
    use_cartographer:=true --nodes >/dev/null
  echo "Cartographer overlay: OK"
else
  echo "Cartographer overlay: not found (AMCL mode remains available)"
fi

echo "Workspace smoke tests: OK"
