#!/usr/bin/env bash
# Runs ON THE ROBOT (copied to ~/tiago_wbc by deploy_robot.sh): start ros_control_bridge
# with the robot's own ROS installation. Settings come from bridge.env next to it.
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
[ -f "$HERE/bridge.env" ] && source "$HERE/bridge.env"

# ROS: ROS_SETUP if given, else the first PAL distro found, else plain Humble.
if [ -z "${ROS_SETUP:-}" ]; then
    for f in /opt/pal/*/setup.bash /opt/ros/humble/setup.bash; do
        [ -f "$f" ] && { ROS_SETUP="$f"; break; }
    done
fi
[ -n "${ROS_SETUP:-}" ] || { echo "no ROS setup.bash found; set ROS_SETUP in $HERE/bridge.env" >&2; exit 1; }
# shellcheck disable=SC1090
source "$ROS_SETUP"
[ -n "${BRIDGE_ROS_DOMAIN_ID:-}" ] && export ROS_DOMAIN_ID="$BRIDGE_ROS_DOMAIN_ID"

echo "[run_bridge] $(date -Is) ROS=$ROS_SETUP domain=${ROS_DOMAIN_ID:-0} rmw=${RMW_IMPLEMENTATION:-default} robot=${ROBOT_MODEL:-pro}"
exec python3 "$HERE/ros_control_bridge.py" --ros-args \
    -p robot_model:="${ROBOT_MODEL:-pro}" \
    -p wbc_namespace:="${WBC_NAMESPACE:-}" \
    -p send_commands:="${SEND_COMMANDS:-false}" \
    -p base_cmd_topic:="${BASE_CMD_TOPIC:-auto}" \
    -p max_jump:="${MAX_JUMP:-0.3}"
