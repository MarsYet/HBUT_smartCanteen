#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/restaurant_ws/install/setup.bash
# compose.yaml mounts your working copy of the student package at /overlay so edits take effect after a container
# restart, without rebuilding the image.
if [ -d /overlay/restaurant_delivery_student ]; then
  export PYTHONPATH="/overlay:${PYTHONPATH:-}"
fi
exec "$@"
