#!/usr/bin/env bash
set -euo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec env -i HOME="$HOME" USER="${USER:-uav1}" PATH=/usr/local/bin:/usr/bin:/bin LANG=C.UTF-8 PYTHONUNBUFFERED=1 \
    bash --noprofile --norc -c '
        source /opt/ros/noetic/setup.bash
        cd "$1"
        catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS1 -DPYTHON_EXECUTABLE=/usr/bin/python3
        catkin build -j2 -p1 --no-status --continue-on-failure
    ' bash "$workspace"
