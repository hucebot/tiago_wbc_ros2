#!/usr/bin/env bash
# Run analyze.py inside a container (needs numpy + matplotlib; the host may not have them).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
IMG="${IMG:-tiago_wbc_ros2:pip}"
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e MPLCONFIGDIR=/tmp -v "$ROOT/benchmark:/bench" --entrypoint /entrypoint.sh "$IMG" \
  python3 /bench/analyze.py /bench/results 2>&1 | grep -v -E "^\[Entrypoint\]|UserWarning|warnings.warn"
