#!/bin/bash
# Entrypoint for the pip-OpenSoT image (.ci/Dockerfile.pip). Same contract as
# entrypoint.sh, minus the forest/venv paths that only exist in the source build.

source "/opt/ros/humble/setup.bash"
[ -f "/home/ros2_ws/install/local_setup.bash" ] && source "/home/ros2_ws/install/local_setup.bash"
[ -f "/home/forest_ws/install/setup.bash" ] && source "/home/forest_ws/install/setup.bash"

DDS_ENV="${DDS_ENV:-local}"
DDS_PROFILE="/home/configs/cyclonedds_${DDS_ENV}.xml"
if [ -f "$DDS_PROFILE" ]; then
    export CYCLONEDDS_URI="file://${DDS_PROFILE}"
    echo "[Entrypoint] CycloneDDS profile: ${DDS_PROFILE} (DDS_ENV=${DDS_ENV})"
else
    echo "[Entrypoint] No CycloneDDS profile for DDS_ENV='${DDS_ENV}' (${DDS_PROFILE} missing); using DDS defaults"
fi

exec "$@"
