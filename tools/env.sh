#!/usr/bin/env bash
export AMPHIBIOUS_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export AMPHIBIOUS_PX4_ROOT="$AMPHIBIOUS_WS/vendor/PX4_Firmware"
if [[ ! -f "$AMPHIBIOUS_WS/devel/setup.bash" ]]; then
    echo "Build this workspace first: tools/build.sh" >&2
    return 1
fi
_amphibious_shell_flags=$-
set +u
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH ROSLISP_PACKAGE_DIRECTORIES PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH
source /opt/ros/noetic/setup.bash
source "$AMPHIBIOUS_WS/devel/setup.bash"
if [[ $_amphibious_shell_flags == *u* ]]; then
    set -u
fi
unset _amphibious_shell_flags
export GAZEBO_PLUGIN_PATH="$AMPHIBIOUS_WS/devel/lib:$AMPHIBIOUS_PX4_ROOT/runtime/px4_sitl_default/plugins"
export GAZEBO_MODEL_PATH="$AMPHIBIOUS_WS/src/description/amphibious_description/models:$AMPHIBIOUS_PX4_ROOT/Tools/sitl_gazebo/models"
export LD_LIBRARY_PATH="$AMPHIBIOUS_WS/devel/lib:$AMPHIBIOUS_PX4_ROOT/runtime/px4_sitl_default/plugins:/usr/local/lib:/opt/ros/noetic/lib"
export GAZEBO_MODEL_DATABASE_URI=""
mkdir -p "$AMPHIBIOUS_WS/logs/sitl_iris_0"
