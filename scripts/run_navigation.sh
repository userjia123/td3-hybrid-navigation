#!/usr/bin/env bash
set -eo pipefail  # ROS and Conda setup hooks can read unset environment variables.

WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WORKSPACE_ROOT/scripts/setup_env.sh"

MODE="${1:-teb}"                  # teb | rule | td3-teb | drl
EXTRA_ARGS=()
LOCALIZATION="${2:-amcl}"        # amcl | cartographer
MAP_NAME="${MAP_NAME:-compact}"
WORLD_NAME="${WORLD_NAME:-compact_training_warehouse}"

case "$LOCALIZATION" in
  amcl) CARTOGRAPHER_ARG=false ;;
  cartographer)
    if ! rospack find cartographer_ros >/dev/null 2>&1; then
      echo "cartographer_ros is unavailable. Install it or set CARTOGRAPHER_SETUP." >&2
      exit 1
    fi
    CARTOGRAPHER_ARG=true
    ;;
  *) echo "Usage: $0 {teb|rule|td3-teb|drl} {amcl|cartographer} [guide.npz]" >&2; exit 2 ;;
esac

case "$MODE" in
  teb)
    LAUNCH_FILE=drl_navigator_movebase.launch
    ;;
  rule)
    LAUNCH_FILE=drl_navigator_movebase.launch
    EXTRA_ARGS+=(rule_guidance:=true)
    ;;
  td3-teb)
    MODEL="${3:-$WORKSPACE_ROOT/guide_runs/default/actor.npz}"
    if [[ ! -f "$MODEL" ]]; then
      echo "Missing $MODEL. Train with scripts/train_td3_teb.sh first." >&2
      exit 1
    fi
    LAUNCH_FILE=drl_navigator_movebase.launch
    EXTRA_ARGS+=(td3_guidance:=true guide_model:="$(realpath "$MODEL")")
    ;;
  drl)
    MODEL="$WORKSPACE_ROOT/src/drl_navigator/scripts/models/TD3_lidar_actor.pth"
    if [[ ! -f "$MODEL" ]]; then
      echo "Missing $MODEL. Run scripts/train_td3.sh first." >&2
      exit 1
    fi
    LAUNCH_FILE=drl_navigator_standalone.launch
    ;;
  *) echo "Usage: $0 {teb|rule|td3-teb|drl} {amcl|cartographer} [guide.npz]" >&2; exit 2 ;;
esac

exec roslaunch nav_global_planner "$LAUNCH_FILE" \
  map:="$MAP_NAME" world:="$WORLD_NAME" use_cartographer:="$CARTOGRAPHER_ARG" "${EXTRA_ARGS[@]}"
