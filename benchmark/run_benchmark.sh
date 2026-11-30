#!/usr/bin/env bash
# Run bench_qp.py in the source-built and the pip images, interleaved, pinned to
# one CPU, then analyse. Results land in benchmark/results/.
#
#   benchmark/run_benchmark.sh                         # defaults below
#   REPS=10 CPU=2 BACKENDS="qpOASES OSQP" benchmark/run_benchmark.sh
#
# Interleaving (A B, B A, A B, ...) cancels slow drift (thermal, turbo budget,
# background load) between the two images. Pick a P-core with an idle sibling.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/benchmark/results"
# A = the old source-built image (only exists if you kept it, e.g. `docker tag` before
# rebuilding, or rebuild it from commit 2e425bc), B = the current pip image.
IMG_SRC="${IMG_SRC:-tiago_wbc_ros2:source}"
IMG_PIP="${IMG_PIP:-tiago_wbc_ros2:latest}"
for img in "$IMG_SRC" "$IMG_PIP"; do
  docker image inspect "$img" > /dev/null 2>&1 || { echo "image $img not found (see benchmark/README.md)"; exit 1; }
done
CPU="${CPU:-4}"
REPS="${REPS:-5}"          # runs per image for every back-end...
REPS_QP="${REPS_QP:-25}"   # ...except qpOASES (the production one, ~12 s/run)
PACED_REPS="${PACED_REPS:-2}"
BACKENDS="${BACKENDS:-qpOASES OSQP proxQP eiQuadProg qpSWIFT}"
CFG=/home/ros2_ws/install/tiago_dual_cartesio_config/share/tiago_dual_cartesio_config/capsules/urdf

mkdir -p "$OUT"
# keep any previous run's raw files instead of mixing them into this one
KEEP="${KEEP:-0}"            # KEEP=1: add to the existing results instead of archiving them
SCALE_SLOW="${SCALE_SLOW:-0.25}"  # scenario-length scale for every back-end except qpOASES
RUN_TIMEOUT="${RUN_TIMEOUT:-300}"  # s; a back-end that cannot finish a run in this is reported as DNF
if [[ $KEEP != 1 ]] && compgen -G "$OUT/*.npz" > /dev/null; then
  old="$OUT/previous_$(date +%Y%m%d_%H%M%S)"; mkdir -p "$old"; mv "$OUT"/*.npz "$old"/
  echo "moved previous results to $old"
fi
echo "load before start: $(cut -d' ' -f1-3 /proc/loadavg)"
LOG="$OUT/run.log"
[[ $KEEP == 1 ]] || : > "$LOG"

bench() {  # bench <label> <image> <backend> <rep> [--paced]
  local label=$1 img=$2 be=$3 rep=$4; shift 4
  local tag="${label}_${be}_r${rep}${1:+_paced}"
  docker run --rm --cpuset-cpus="$CPU" --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v "$ROOT/benchmark:/bench" \
    -v "$ROOT/src/tiago_control_node/config:/cfg:ro" \
    --entrypoint /entrypoint.sh "$img" \
    timeout "$RUN_TIMEOUT" python3 /bench/bench_qp.py \
      --urdf "$CFG/tiago_pro_capsules.urdf" \
      --pairs "$CFG/tiago_pro_capsules_collision_pairs.json" \
      --home /cfg/home_poses.yaml \
      --backend "$be" --rep "$rep" --label "$label" --scale "$([[ $be == qpOASES ]] && echo 1 || echo "$SCALE_SLOW")" "$@" \
      --out "/bench/results/${tag}.npz" >>"$LOG" 2>&1 || echo "!! $tag failed (see $LOG)"
  [[ -f "$OUT/${tag}.npz" ]] || echo "!! no result for $tag"
}

echo "images: src=$IMG_SRC pip=$IMG_PIP | cpu=$CPU | reps=$REPS (qpOASES: $REPS_QP) | backends=$BACKENDS"
MAXREP=$(( REPS_QP > REPS ? REPS_QP : REPS ))
for rep in $(seq 0 $((MAXREP - 1))); do
  for be in $BACKENDS; do
    n=$REPS; [[ $be == qpOASES ]] && n=$REPS_QP
    (( rep < n )) || continue
    if (( rep % 2 == 0 )); then order="src pip"; else order="pip src"; fi
    for which in $order; do
      if [[ $which == src ]]; then bench source "$IMG_SRC" "$be" "$rep"; else bench pip "$IMG_PIP" "$be" "$rep"; fi
    done
    echo "rep $rep / $be done"
  done
done

# Paced (100 Hz, like the node): the CPU idles between ticks, so frequency
# scaling + cache cooling show up -- closer to deployment latency.
for rep in $(seq 0 $((PACED_REPS - 1))); do
  if (( rep % 2 == 0 )); then order="src pip"; else order="pip src"; fi
  for which in $order; do
    if [[ $which == src ]]; then bench source "$IMG_SRC" qpOASES "$rep" --paced; else bench pip "$IMG_PIP" qpOASES "$rep" --paced; fi
  done
  echo "paced rep $rep done"
done

grep -ao "\[\(source\|pip\) .*" "$LOG" > "$OUT/summary_lines.txt" || true
echo "raw results in $OUT  --  now: benchmark/analyze.sh"
