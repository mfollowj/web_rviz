#!/usr/bin/env bash
# 在车机 / 黑雷神上启动 RViz2 Web 桥接节点（支持多车 robot_id 隔离）
# 用法：
#   ROBOT_ID=tr ./start_bridge.sh              # 默认 ROS_DOMAIN_ID=42, 端口 8765
#   ROBOT_ID=robot2 DOMAIN=43 PORT=8765 ./start_bridge.sh
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -f "${HOME}/SCU27RC_Nav/env.sh" ]; then
    export RC_DOMAIN_ID="${DOMAIN:-${RC_DOMAIN_ID:-42}}"
    # shellcheck disable=SC1091
    source "${HOME}/SCU27RC_Nav/env.sh"
else
    export ROS_DOMAIN_ID="${DOMAIN:-42}"
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi

PORT="${PORT:-8765}"
ROBOT_ID="${ROBOT_ID:-$(hostname)}"
echo "[bridge] robot_id=${ROBOT_ID}  ROS_DOMAIN_ID=${ROS_DOMAIN_ID}  ws://0.0.0.0:${PORT}"
exec python3 -u "${SCRIPT_DIR}/ros2_ws_bridge.py" --robot-id "${ROBOT_ID}" --host 0.0.0.0 --port "${PORT}" "$@"
