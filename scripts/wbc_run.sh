#!/usr/bin/env bash
# Run a command in the native (pixi) setup with the right ROS + DDS environment:
#   scripts/wbc_run.sh [--robot] <command...>
#
#   (no flag)  local only: loopback DDS, ROBOT_IP ignored
#   --robot    talk to the robot at ROBOT_IP (from the environment or .env)
#
# Loads .env if present (values already in the environment win), sources the
# colcon workspace if it was built, then exec's the command. pixi tasks use it.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

mode=local
if [ "${1:-}" = "--robot" ]; then mode=robot; shift; fi

if [ -f "$ROOT/.env" ]; then
    while IFS='=' read -r key val; do
        [[ $key =~ ^[A-Za-z_][A-Za-z0-9_]*$ ]] || continue
        [ -n "${!key+x}" ] || export "$key=$val"
    done < <(grep -v '^\s*#' "$ROOT/.env" | sed 's/\s*#.*$//')
fi

if [ "$mode" = robot ]; then
    if [ -z "${ROBOT_IP:-}" ]; then
        echo "ROBOT_IP is not set: put it in .env or run 'ROBOT_IP=10.68.0.1 pixi run ...'" >&2
        exit 1
    fi
else
    unset ROBOT_IP
fi

# shellcheck source=scripts/dds_env.sh
source "$ROOT/scripts/dds_env.sh"
if [ -f "$ROOT/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$ROOT/install/setup.bash"
fi
exec "$@"
