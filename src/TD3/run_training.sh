#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"

# 统一入口负责启动 Gazebo、激活 Conda、等待服务并清理子进程。
exec "$WORKSPACE_ROOT/scripts/train_td3.sh" "$@"
