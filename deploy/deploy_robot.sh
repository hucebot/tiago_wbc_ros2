#!/usr/bin/env bash
# Deploy and run ros_control_bridge on the robot, from the PC.
#
#   deploy/deploy_robot.sh deploy   copy the bridge + scripts to ROBOT_USER@ROBOT_IP:~/tiago_wbc
#   deploy/deploy_robot.sh check    preflight on the robot (ROS env, domain, controllers, base topic, DDS peers)
#   deploy/deploy_robot.sh start    start the bridge in a tmux session on the robot (sending OFF)
#   deploy/deploy_robot.sh stop     stop it (Ctrl-C: the bridge zeroes the base on exit)
#   deploy/deploy_robot.sh logs     follow its log
#   deploy/deploy_robot.sh status   is it running?
#   add --dry-run to print the commands instead of running them
#
# Settings (environment, else .env): ROBOT_IP (required), ROBOT_USER (pal), ROBOT_MODEL (pro),
# ROS_DOMAIN_ID (2), ROBOT_ROS_SETUP (auto: /opt/pal/*/setup.bash), REMOTE_DIR (tiago_wbc).
# `make robot-deploy | robot-check | robot-start | robot-stop | robot-logs` wrap this script.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cmd="${1:-}"; shift || true
DRY=0
[ "${1:-}" = "--dry-run" ] && DRY=1
case "$cmd" in
    deploy | check | start | stop | logs | status) ;;
    *) sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac

if [ -f "$ROOT/.env" ]; then
    while IFS='=' read -r key val; do
        [[ $key =~ ^[A-Za-z_][A-Za-z0-9_]*$ ]] || continue
        [ -n "${!key+x}" ] || export "$key=$val"
    done < <(grep -v '^\s*#' "$ROOT/.env" | sed 's/\s*#.*$//')
fi
ROBOT_USER="${ROBOT_USER:-pal}"
ROBOT_MODEL="${ROBOT_MODEL:-pro}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-2}"
REMOTE_DIR="${REMOTE_DIR:-tiago_wbc}"
SESSION=wbc_bridge
[ -n "${ROBOT_IP:-}" ] || { echo "ROBOT_IP is not set (put it in .env, see .env.template)" >&2; exit 1; }
TARGET="$ROBOT_USER@$ROBOT_IP"
SSH_OPTS=(-o ConnectTimeout=5 -o ServerAliveInterval=10)

run() {  # run <cmd...>: echo in dry-run mode, else execute
    if [ $DRY = 1 ]; then printf '+'; printf ' %q' "$@"; echo; else "$@"; fi
}
remote() { run ssh "${SSH_OPTS[@]}" "$TARGET" "$@"; }

wbc_namespace() {  # `namespace:` of the ROBOT_MODEL block in robots.yaml (no Python needed)
    awk -v robot="$ROBOT_MODEL" '
        $0 ~ "^" robot ":" { inblock = 1; next }
        /^[^[:space:]#]/   { inblock = 0 }
        inblock && $1 == "namespace:" { print $2; exit }' \
        "$ROOT/src/tiago_control_node/config/robots.yaml"
}

pc_ip() {  # this PC's address on the route to the robot
    ip route get "$ROBOT_IP" 2> /dev/null | awk '{for (i = 1; i < NF; i++) if ($i == "src") { print $(i + 1); exit }}'
}

check_ssh() {
    [ $DRY = 1 ] && return 0
    ssh "${SSH_OPTS[@]}" -o BatchMode=yes "$TARGET" true 2> /dev/null && return 0
    echo "Cannot ssh to $TARGET without a password. Set up a key once:  ssh-copy-id $TARGET" >&2
    exit 1
}

case "$cmd" in
    deploy)
        check_ssh
        stage="$(mktemp -d)"
        trap 'rm -rf "$stage"' EXIT
        cp "$ROOT/src/tiago_control_node/tiago_control_node/ros_control_bridge.py" \
           "$ROOT/deploy/run_bridge.sh" "$ROOT/deploy/robot_check.sh" "$stage/"
        ns="$(wbc_namespace)"
        {
            echo "# written by deploy/deploy_robot.sh on $(date -Is); edit on the robot if needed"
            echo "ROBOT_MODEL=$ROBOT_MODEL"
            echo "WBC_NAMESPACE=${ns:-}"
            echo "BRIDGE_ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
            [ -n "${ROBOT_ROS_SETUP:-}" ] && echo "ROS_SETUP=$ROBOT_ROS_SETUP"
            echo "SEND_COMMANDS=false"
        } > "$stage/bridge.env"
        chmod +x "$stage"/*.sh
        remote mkdir -p "$REMOTE_DIR"
        run scp -q "${SSH_OPTS[@]}" "$stage"/* "$TARGET:$REMOTE_DIR/"
        echo "Deployed to $TARGET:~/$REMOTE_DIR (robot_model=$ROBOT_MODEL, namespace=${ns:-?}, domain=$ROS_DOMAIN_ID)."
        echo "Next: deploy/deploy_robot.sh check"
        ;;
    check)
        check_ssh
        remote "bash ~/$REMOTE_DIR/robot_check.sh '$(pc_ip)' '$ROS_DOMAIN_ID'"
        ;;
    start)
        check_ssh
        remote "command -v tmux > /dev/null || { echo 'tmux not installed on the robot' >&2; exit 1; };
            tmux has-session -t $SESSION 2> /dev/null && { echo 'bridge already running (deploy/deploy_robot.sh stop first)'; exit 0; };
            tmux new-session -d -s $SESSION \"bash ~/$REMOTE_DIR/run_bridge.sh 2>&1 | tee -a ~/$REMOTE_DIR/bridge.log\" &&
            echo 'bridge started on the robot (sending OFF). Enable it from the PC when the ghost matches the robot:' &&
            echo '  ros2 service call /ros_control_bridge/send_commands std_srvs/srv/SetBool \"{data: true}\"'"
        ;;
    stop)
        check_ssh
        remote "tmux has-session -t $SESSION 2> /dev/null || { echo 'bridge not running'; exit 0; };
            tmux send-keys -t $SESSION C-c; sleep 2; tmux kill-session -t $SESSION 2> /dev/null; echo 'bridge stopped'"
        ;;
    logs)
        check_ssh
        remote "tail -n 50 -f ~/$REMOTE_DIR/bridge.log"
        ;;
    status)
        check_ssh
        remote "tmux has-session -t $SESSION 2> /dev/null && echo 'bridge running' || echo 'bridge not running'"
        ;;
esac
