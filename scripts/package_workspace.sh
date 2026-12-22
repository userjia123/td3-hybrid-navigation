#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
WORKSPACE_NAME="$(basename "$WORKSPACE_ROOT")"
OUTPUT="${1:-$(dirname "$WORKSPACE_ROOT")/${WORKSPACE_NAME}_portable_$(date +%Y%m%d_%H%M%S).tar.gz}"
INCLUDE_TRAINING_OUTPUTS="${INCLUDE_TRAINING_OUTPUTS:-0}"

TAR_EXCLUDES=(
  --exclude="$WORKSPACE_NAME/.git"
  --exclude="$WORKSPACE_NAME/.env"
  --exclude="$WORKSPACE_NAME/build" \
  --exclude="$WORKSPACE_NAME/devel" \
  --exclude="$WORKSPACE_NAME/install" \
  --exclude="$WORKSPACE_NAME/log" \
  --exclude="$WORKSPACE_NAME/.catkin_tools" \
  --exclude="$WORKSPACE_NAME/.codex_backup_*" \
  --exclude="$WORKSPACE_NAME/src/my_planner_backup" \
  --exclude='*.backup_*' \
  --exclude='*/__pycache__' \
  --exclude='*.pyc'
)

if [[ "$INCLUDE_TRAINING_OUTPUTS" != "1" ]]; then
  TAR_EXCLUDES+=(
    --exclude="$WORKSPACE_NAME/src/TD3/results"
    --exclude="$WORKSPACE_NAME/src/TD3/runs"
    --exclude="$WORKSPACE_NAME/src/TD3/pytorch_models"
    --exclude="$WORKSPACE_NAME/src/drl_navigator/scripts/models/*.pth"
  )
fi

tar -czf "$OUTPUT" \
  "${TAR_EXCLUDES[@]}" \
  -C "$(dirname "$WORKSPACE_ROOT")" "$WORKSPACE_NAME"

echo "Created: $OUTPUT"
echo "SHA256: $(sha256sum "$OUTPUT" | awk '{print $1}')"
