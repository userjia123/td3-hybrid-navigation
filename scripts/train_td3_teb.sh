#!/usr/bin/env bash
# Training and evaluation use a separate directory from the velocity policy.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
# Catkin's setup hooks interpret --help if they inherit the trainer's argv.
guide_args=("$@")
set --
source "$root/scripts/setup_env.sh"
set -- "${guide_args[@]}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
if [[ "${1:-}" != "--help" && "${1:-}" != "-h" ]]; then
  for pkg in nav_global_planner teb_local_planner gazebo_ros move_base; do
    rospack find "$pkg" >/dev/null || { echo "Missing ROS package: $pkg" >&2; exit 1; }
  done
fi
exec python3 -u "$root/src/TD3/train_teb.py" "$@"
