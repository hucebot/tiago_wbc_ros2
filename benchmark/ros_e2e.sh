#!/usr/bin/env bash
# End-to-end ROS run: build the *current* ./src inside an image, start the
# whole-body controller headless, drive it with ros_e2e.py target poses, and
# measure the loop period + tracking. Isolated docker network + private
# ROS_DOMAIN_ID, so it never touches a real robot.
#
#   benchmark/ros_e2e.sh                     # TIAGo Pro, tiago_wbc_ros2:latest
#   ROBOT_MODEL=dual benchmark/ros_e2e.sh    # TIAGo++
#   IMAGES="a:img1 b:img2" benchmark/ros_e2e.sh
#   -> benchmark/results/e2e_<label>_<robot>_latest.json
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CPUS="${CPUS:-4,6}"
ROBOT_MODEL="${ROBOT_MODEL:-pro}"
# label:image pairs to test (space separated). The current ./src is built inside each.
IMAGES="${IMAGES:-pip:tiago_wbc_ros2:latest}"

for pair in $IMAGES; do
  label=${pair%%:*}; img=${pair#*:}
  out="/bench/results/e2e_${label}_${ROBOT_MODEL}_latest.json"
  echo "== $label ($img) robot=$ROBOT_MODEL"
  docker run --rm --cpuset-cpus="$CPUS" -e ROS_DOMAIN_ID=77 -e ROBOT_MODEL="$ROBOT_MODEL" \
    -v "$ROOT/src:/ws/src:ro" -v "$ROOT/benchmark:/bench" \
    --entrypoint /entrypoint.sh "$img" bash -c "
      set -e
      mkdir -p /tmp/ws && cd /tmp/ws && cp -r /ws/src .
      colcon build --packages-select tiago_control_node > /tmp/build.log 2>&1 || { cat /tmp/build.log; exit 1; }
      source install/setup.bash
      ns=\$(python3 -c 'from tiago_control_node.robots import load_profile as l; print(l(\"$ROBOT_MODEL\").namespace)')
      ros2 run tiago_control_node wbc_node --ros-args -r __ns:=/\$ns \
        --params-file install/tiago_control_node/share/tiago_control_node/config/params.yaml > /tmp/node.log 2>&1 &
      NODE=\$!
      python3 /bench/ros_e2e.py --robot $ROBOT_MODEL --label $label --out $out 2>&1 \
        | grep -v -E 'UserWarning|warnings.warn|^\[dds\]'
      kill -INT \$NODE; sleep 1
      grep -a -E 'Solver fail|Traceback|Error' /tmp/node.log | head -5 || true
      chown $(id -u):$(id -g) $out"
done
