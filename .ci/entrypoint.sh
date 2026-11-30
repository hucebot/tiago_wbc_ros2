#!/bin/bash
# Image entrypoint: source ROS + the dependency workspace + our workspace, set up
# DDS (ROS_DOMAIN_ID / CycloneDDS, see scripts/dds_env.sh), then exec the command.
#
# Local by default. Set ROBOT_IP (and ROS_DOMAIN_ID to match the robot) to talk to a
# real robot, or CYCLONEDDS_URI to use a hand-written profile from /home/configs.

source "/opt/ros/humble/setup.bash"
[ -f "/home/ros2_ws/install/local_setup.bash" ] && source "/home/ros2_ws/install/local_setup.bash"
[ -f "/home/wbc_ws/install/setup.bash" ] && source "/home/wbc_ws/install/setup.bash"

source /usr/local/share/wbc/dds_env.sh

exec "$@"
