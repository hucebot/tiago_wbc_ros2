#!/usr/bin/env bash
# Preflight, runs ON THE ROBOT (deploy_robot.sh check copies it and runs it over ssh).
# Also runs anywhere with ROS sourced, e.g. inside `make sim-robot` against the fake robot.
#
#   robot_check.sh [PC_IP] [EXPECTED_DOMAIN_ID]
# Exit code: 0 = ready, 1 = something must be fixed first.
set -o pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PC_IP="${1:-}"
EXPECTED_DOMAIN="${2:-}"
fail=0
ok()   { echo "  [ok]   $*"; }
warn() { echo "  [warn] $*"; }
bad()  { echo "  [FAIL] $*"; fail=1; }

# shellcheck disable=SC1091
[ -f "$HERE/bridge.env" ] && source "$HERE/bridge.env"
if ! command -v ros2 > /dev/null 2>&1; then
    for f in ${ROS_SETUP:-} /opt/pal/*/setup.bash /opt/ros/humble/setup.bash; do
        # shellcheck disable=SC1090
        [ -f "$f" ] && { source "$f"; ROS_SETUP="$f"; break; }
    done
fi
[ -n "${BRIDGE_ROS_DOMAIN_ID:-}" ] && export ROS_DOMAIN_ID="$BRIDGE_ROS_DOMAIN_ID"

echo "== ROS environment"
if command -v ros2 > /dev/null 2>&1; then ok "ros2 found (${ROS_SETUP:-already sourced}, ROS_DISTRO=${ROS_DISTRO:-?})"; else bad "ros2 not found: set ROS_SETUP in bridge.env"; exit 1; fi
domain="${ROS_DOMAIN_ID:-0}"
if [ -n "$EXPECTED_DOMAIN" ] && [ "$domain" != "$EXPECTED_DOMAIN" ]; then
    bad "ROS_DOMAIN_ID is $domain here but $EXPECTED_DOMAIN on the PC (set ROS_DOMAIN_ID in the PC's .env to $domain)"
else
    ok "ROS_DOMAIN_ID=$domain"
fi
[ "${RMW_IMPLEMENTATION:-}" = "rmw_cyclonedds_cpp" ] && ok "RMW=rmw_cyclonedds_cpp" \
    || warn "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<unset>} (the PC uses CycloneDDS)"
if python3 -c "import rclpy, controller_manager_msgs.srv, trajectory_msgs.msg" 2> /dev/null; then
    ok "bridge Python deps (rclpy, controller_manager_msgs, trajectory_msgs)"
else
    bad "bridge Python deps missing (rclpy / controller_manager_msgs / trajectory_msgs)"
fi

echo "== DDS discovery of the PC"
if [ -n "$PC_IP" ]; then
    uri="${CYCLONEDDS_URI#file://}"
    if [ -z "${CYCLONEDDS_URI:-}" ]; then
        warn "CYCLONEDDS_URI not set: if multicast is off, add $PC_IP as a <Peer> in the robot's CycloneDDS config"
    elif [ -f "$uri" ] && grep -q "$PC_IP" "$uri"; then
        ok "$PC_IP is a peer in $uri"
    elif [ -f "$uri" ]; then
        bad "$PC_IP is not a <Peer> in $uri: the robot won't discover the PC (see configs/tiago_cyclonedds.xml)"
    else
        warn "CYCLONEDDS_URI=$CYCLONEDDS_URI (inline config?): check that $PC_IP is a peer"
    fi
else
    warn "PC address unknown: skipped the peer check"
fi

echo "== controllers"
controllers="$(timeout 15 ros2 control list_controllers 2> /dev/null)"
if [ -z "$controllers" ]; then
    # no ros2controlcli (or no controller_manager): fall back to the controllers' state topics
    topics="$(timeout 20 ros2 topic list --no-daemon --spin-time 3 2> /dev/null)"
    for c in arm_left_controller arm_right_controller head_controller torso_controller; do
        if grep -q "^/$c/controller_state$" <<< "$topics"; then ok "$c (state topic present)"; else bad "$c not found"; fi
    done
else
    for c in arm_left_controller arm_right_controller head_controller torso_controller mobile_base_controller; do
        line="$(grep -E "^$c[[:space:]]" <<< "$controllers")"
        if grep -q "active" <<< "$line" && ! grep -q "inactive" <<< "$line"; then ok "$c active"
        elif [ -n "$line" ]; then bad "$c is not active: $line"
        else bad "$c not loaded"; fi
    done
fi

echo "== mobile base command topic (the bridge auto-detects it)"
found=0
for t in /mobile_base_controller/cmd_vel_unstamped /mobile_base_controller/cmd_vel; do
    info="$(timeout 20 ros2 topic info --no-daemon --spin-time 3 "$t" 2> /dev/null)"
    type="$(awk '/^Type:/ {print $2}' <<< "$info")"
    nsub="$(awk '/^Subscription count:/ {print $3}' <<< "$info")"
    if [ "${nsub:-0}" -gt 0 ]; then ok "$t <- $nsub subscriber(s), $type"; found=1; fi
done
[ $found = 1 ] || warn "no subscriber on the base command topics (base won't move; arms are fine)"

echo "== wrist force/torque (emergency stop)"
topics="${topics:-$(timeout 20 ros2 topic list --no-daemon --spin-time 3 2> /dev/null)}"
for t in /wrist_left_ft/corrected /wrist_right_ft/corrected; do
    if grep -q "^$t$" <<< "$topics"; then ok "$t"; else warn "$t not published: no F/T emergency stop on that wrist"; fi
done

echo
if [ $fail = 0 ]; then echo "READY"; else echo "NOT READY: fix the [FAIL] items above"; fi
exit $fail
