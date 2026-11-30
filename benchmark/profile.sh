#!/usr/bin/env bash
# Where does the time go? perf-profile bench_qp.py in both images and break the
# samples down by shared object (DSO). Needs perf on the host (linux-tools for the
# running kernel); the container runs --privileged so it can open perf events.
#
#   benchmark/profile.sh            -> benchmark/results/perf_{source,pip}.txt
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/benchmark/results"
CPU="${CPU:-4}"
PERF_DIR="${PERF_DIR:-$(dirname "$(readlink -f "$(ls -d /usr/lib/linux-tools/"$(uname -r)"/perf)")")}"
TRACEEVENT="$(readlink -f /usr/lib/x86_64-linux-gnu/libtraceevent.so.1)"
CFG=/home/ros2_ws/install/tiago_dual_cartesio_config/share/tiago_dual_cartesio_config/capsules/urdf

for pair in "source:${IMG_SRC:-tiago_wbc_ros2:source}" "pip:${IMG_PIP:-tiago_wbc_ros2:latest}"; do
  label=${pair%%:*}; img=${pair#*:}
  docker run --rm --privileged --cpuset-cpus="$CPU" \
    -v "$PERF_DIR:/perf:ro" -v "$TRACEEVENT:/usr/lib/x86_64-linux-gnu/libtraceevent.so.1:ro" \
    -v "$ROOT/benchmark:/bench" -v "$ROOT/src/tiago_control_node/config:/cfg:ro" \
    --entrypoint /entrypoint.sh "$img" bash -c "
      /perf/perf record -q -F 4999 -o /tmp/perf.data -- \
        python3 /bench/bench_qp.py --urdf $CFG/tiago_pro_capsules.urdf \
          --pairs $CFG/tiago_pro_capsules_collision_pairs.json --home /cfg/home_poses.yaml \
          --scenarios reach,circle,self_collision,obstacle --label $label \
          --out /tmp/prof.npz > /tmp/bench.log 2>&1
      { echo '### by DSO'; /perf/perf report -i /tmp/perf.data --stdio --sort dso 2>/dev/null | grep -v '^#' | grep -v '^\$' | head -25;
        echo; echo '### by DSO,symbol (top 40)';
        /perf/perf report -i /tmp/perf.data --stdio --sort dso,sym 2>/dev/null | grep -v '^#' | grep -v '^\$' | head -40; } \
        > /bench/results/perf_${label}.txt
      chown $(id -u):$(id -g) /bench/results/perf_${label}.txt"
  echo "== $label"; head -20 "$OUT/perf_${label}.txt"
done
