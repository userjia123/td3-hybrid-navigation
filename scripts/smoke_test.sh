#!/usr/bin/env bash
set -eo pipefail  # ROS and Conda setup hooks can read unset environment variables.

WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WORKSPACE_ROOT/scripts/setup_env.sh"

python3 -m py_compile \
  "$WORKSPACE_ROOT/scripts/dynamic_crossing.py" \
  "$WORKSPACE_ROOT/scripts/compare_rule_teb.py" \
  "$WORKSPACE_ROOT/src/nav_global_planner/scripts/rule_teb.py" \
  "$WORKSPACE_ROOT/src/nav_global_planner/src/teb_guidance/learned.py" \
  "$WORKSPACE_ROOT/src/TD3/train_teb.py" \
  "$WORKSPACE_ROOT/src/TD3/guide_td3.py" \
  "$WORKSPACE_ROOT/src/TD3/guide_rollout.py" \
  "$WORKSPACE_ROOT/src/drl_navigator/scripts/car_srvenv.py" \
  "$WORKSPACE_ROOT/src/drl_navigator/scripts/move_srv.py" \
  "$WORKSPACE_ROOT/src/TD3/lidar_env.py" \
  "$WORKSPACE_ROOT/src/TD3/train_td3.py"

for script in "$WORKSPACE_ROOT/scripts/"*.sh; do
  bash -n "$script"
done
python3 -c "import torch; from torch.utils.tensorboard import SummaryWriter"
python3 -c "from teb_guidance import Route, Supervisor"
python3 "$WORKSPACE_ROOT/src/nav_global_planner/test/test_teb_guidance.py"
python3 "$WORKSPACE_ROOT/src/TD3/test_guide_td3.py"
bash "$WORKSPACE_ROOT/scripts/train_td3_teb.sh" --help | grep -F -- '--eval-only' >/dev/null
roslaunch td3_navigation train.launch --nodes >/dev/null
roslaunch nav_global_planner drl_navigator_movebase.launch --nodes >/dev/null
roslaunch nav_global_planner drl_navigator_movebase.launch rule_guidance:=true --nodes | grep -Fx /rule_teb
roslaunch nav_global_planner drl_navigator_movebase.launch td3_guidance:=true --nodes | grep -Fx /rule_teb
roslaunch nav_global_planner drl_navigator_standalone.launch --nodes >/dev/null
roslaunch nav_global_planner drl_navigator_standalone.launch rejoin_guard:=true --nodes >/dev/null

if rospack find cartographer_ros >/dev/null 2>&1; then
  roslaunch nav_global_planner drl_navigator_movebase.launch \
    use_cartographer:=true --nodes >/dev/null
  echo "Cartographer overlay: OK"
else
  echo "Cartographer overlay: not found (AMCL mode remains available)"
fi

echo "Workspace smoke tests: OK"
