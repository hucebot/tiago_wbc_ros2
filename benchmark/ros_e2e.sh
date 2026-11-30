#!/usr/bin/env bash
# End-to-end ROS run in both images: build the *current* ./src inside each (so
# the node code is identical and only the OpenSoT install differs), start
# tiago_pro_opensot_node headless, drive it with ros_e2e.py target poses.
# Isolated docker network + private ROS_DOMAIN_ID, so it never touches a real robot.
#
#   benchmark/ros_e2e.sh            -> benchmark/results/e2e_{source,pip}.json
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CPUS="${CPUS:-4,6}"
CFG=/home/ros2_ws/install/tiago_dual_cartesio_config/share/tiago_dual_cartesio_config/capsules/urdf

# label:image pairs to test (space separated). The current ./src is built inside each.
IMAGES="${IMAGES:-pip:tiago_wbc_ros2:latest}"
for pair in $IMAGES; do
  label=${pair%%:*}; img=${pair#*:}
  echo "== $label ($img)"
  docker run --rm --cpuset-cpus="$CPUS" -e ROS_DOMAIN_ID=77 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -v "$ROOT/src:/ws/src:ro" -v "$ROOT/benchmark:/bench" \
    --entrypoint /entrypoint.sh "$img" bash -c "
      set -e
      mkdir -p /tmp/ws && cd /tmp/ws && cp -r /ws/src .
      colcon build --packages-select tiago_control_node > /tmp/build.log 2>&1 || { cat /tmp/build.log; exit 1; }
      source install/setup.bash
      ros2 run tiago_control_node tiago_pro_opensot_node --ros-args -r __ns:=/tiago_pro -r __node:=tiago_pro_opensot_control \
        --params-file /ws/src/tiago_control_node/config/params.yaml > /tmp/node.log 2>&1 &
      NODE=\$!
      python3 /bench/ros_e2e.py --urdf $CFG/tiago_pro_capsules.urdf --label $label \
        --out /bench/results/e2e_${label}_${ROBOT_MODEL:-pro}_latest.json 2>&1 | grep -v -E 'UserWarning|warnings.warn'
      kill -INT \$NODE; sleep 1
      grep -a -E 'Solver fail|Traceback|Error' /tmp/node.log | head -5 || true
      chown $(id -u):$(id -g) /bench/results/e2e_${label}_${ROBOT_MODEL:-pro}_latest.json"
done
