#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODE_FILE="${ROOT_DIR}/.amphibious_mode"
BUILT_MODE_FILE="${ROOT_DIR}/.amphibious_built_mode"
BACKGROUND_PIDS=()

usage() {
  cat <<USAGE
Usage:
  $0 status
  $0 switch {drone|ground}
  $0 build [drone|ground]
  $0 stop_sensor
  $0 [drone|ground] {sensor|mapping|planner|run_ctrl|rviz|takeoff|land|estop|release_estop}
  $0 {sensor|mapping|planner|run_ctrl|rviz|takeoff|land|estop|release_estop}

Aliases:
  drone: uav, fly
  ground: vehicle, ugv, car
USAGE
}

normalize_mode() {
  case "${1:-}" in
    drone|uav|fly) echo "drone" ;;
    ground|vehicle|ugv|car) echo "ground" ;;
    *) return 1 ;;
  esac
}

current_mode() {
  if [[ -f "${MODE_FILE}" ]]; then
    tr -d '[:space:]' < "${MODE_FILE}"
  else
    echo "ground"
  fi
}

switch_mode() {
  "${ROOT_DIR}/shfiles/switch_mode.sh" "$1" >/dev/null
}

built_mode() {
  if [[ -f "${BUILT_MODE_FILE}" ]]; then
    tr -d '[:space:]' < "${BUILT_MODE_FILE}"
  else
    echo "unknown"
  fi
}

source_original_mode_env() {
  case "$(current_mode)" in
    drone)
      [[ -f /home/pc/REAL_DRONE_400/devel/setup.bash ]] && source /home/pc/REAL_DRONE_400/devel/setup.bash
      ;;
    ground)
      [[ -f /home/pc/vehicle_ws/devel/setup.bash ]] && source /home/pc/vehicle_ws/devel/setup.bash
      ;;
  esac
}

setup_ros_env() {
  source /opt/ros/noetic/setup.bash
  if [[ -f /home/pc/ws_livox/devel/setup.bash ]]; then
    source /home/pc/ws_livox/devel/setup.bash
  fi

  if [[ -f "${ROOT_DIR}/devel/setup.bash" && "$(built_mode)" == "$(current_mode)" ]]; then
    source "${ROOT_DIR}/devel/setup.bash"
  else
    source_original_mode_env
  fi
}

zero_ground_cmd() {
  rostopic pub -1 /vel_cmd geometry_msgs/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
}

ground_stop_msg() {
  printf '%s\n' "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
}

ground_stamped_stop_msg() {
  printf '%s\n' "{header: {stamp: now, frame_id: ''}, twist: {linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}}"
}

cleanup_background() {
  local status=$?
  trap - EXIT INT TERM HUP

  if [[ ${#BACKGROUND_PIDS[@]} -gt 0 ]]; then
    echo "Stopping background sensor processes..."
    for pid in "${BACKGROUND_PIDS[@]}"; do
      kill -INT "-${pid}" 2>/dev/null || kill -INT "${pid}" 2>/dev/null || true
    done
    sleep 2
    for pid in "${BACKGROUND_PIDS[@]}"; do
      kill -TERM "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true
    done
    wait "${BACKGROUND_PIDS[@]}" 2>/dev/null || true
  fi

  exit "${status}"
}

run_background() {
  local delay="$1"
  shift

  setsid "$@" &
  BACKGROUND_PIDS+=("$!")
  sleep "${delay}"
}

run_mavcmd() {
  rosrun mavros mavcmd long "$@" || true
  sleep 1
}

ground_fcu_url() {
  if [[ -n "${GROUND_FCU_URL:-}" ]]; then
    echo "${GROUND_FCU_URL}"
  elif [[ -e /dev/px4 ]]; then
    echo "/dev/px4:921600"
  elif [[ -e /dev/serial/by-id/usb-1a86_USB_Single_Serial_5B7A032375-if00 ]]; then
    echo "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B7A032375-if00:921600"
  else
    echo "/dev/ttyACM0:921600"
  fi
}

stop_sensor_leftovers() {
  echo "Stopping known sensor leftovers..."

  rosnode kill /mavros >/dev/null 2>&1 || true
  rosnode kill /camera/realsense2_camera >/dev/null 2>&1 || true
  rosnode kill /camera/realsense2_camera_manager >/dev/null 2>&1 || true
  rosnode kill /livox_lidar_publisher >/dev/null 2>&1 || true

  pkill -INT -f "roslaunch mavros px4.launch" 2>/dev/null || true
  pkill -INT -f "mavros_node" 2>/dev/null || true
  pkill -INT -f "roslaunch realsense2_camera rs_camera.launch" 2>/dev/null || true
  pkill -INT -f "roslaunch livox_ros_driver2 msg_MID360.launch" 2>/dev/null || true
  sleep 2
  pkill -TERM -f "roslaunch mavros px4.launch" 2>/dev/null || true
  pkill -TERM -f "mavros_node" 2>/dev/null || true
  pkill -TERM -f "roslaunch realsense2_camera rs_camera.launch" 2>/dev/null || true
  pkill -TERM -f "roslaunch livox_ros_driver2 msg_MID360.launch" 2>/dev/null || true
}

stop_ground_motion_sources() {
  rosnode list 2>/dev/null | awk '
    /ego_planner_node/ || /traj_server/ || /patchwork/ { print }
  ' | xargs -r rosnode kill >/dev/null 2>&1 || true

  pkill -INT -f "roslaunch ego_planner single_run_in_exp.launch" 2>/dev/null || true
  pkill -INT -f "ego_planner_node" 2>/dev/null || true
  pkill -INT -f "traj_server" 2>/dev/null || true
  pkill -INT -f "offline_own_data" 2>/dev/null || true
  sleep 1
  pkill -TERM -f "roslaunch ego_planner single_run_in_exp.launch" 2>/dev/null || true
  pkill -TERM -f "ego_planner_node" 2>/dev/null || true
  pkill -TERM -f "traj_server" 2>/dev/null || true
  pkill -TERM -f "offline_own_data" 2>/dev/null || true
}

ground_estop_once() {
  rostopic pub -1 /emergency_stop std_msgs/UInt8 "data: 1" || true
  rostopic pub -1 /vel_cmd geometry_msgs/Twist "$(ground_stop_msg)" || true
  rostopic pub -1 /cmd_vel geometry_msgs/TwistStamped "$(ground_stamped_stop_msg)" || true
  rostopic pub -1 /cmd_vel_stamped geometry_msgs/TwistStamped "$(ground_stamped_stop_msg)" || true
}

ground_estop_hold() {
  stop_ground_motion_sources
  ground_estop_once
  echo "Ground emergency stop is active. Keep this running to hold /emergency_stop=1; press Ctrl-C after the vehicle is safe."

  while true; do
    rostopic pub -1 /emergency_stop std_msgs/UInt8 "data: 1" >/dev/null 2>&1 || true
    rostopic pub -1 /vel_cmd geometry_msgs/Twist "$(ground_stop_msg)" >/dev/null 2>&1 || true
    sleep 0.1
  done
}

ground_release_estop() {
  rostopic pub -1 /emergency_stop std_msgs/UInt8 "data: 0"
  zero_ground_cmd
}

clean_active_planner_build() {
  rm -rf     "${ROOT_DIR}/build/active_planner"     "${ROOT_DIR}/devel/include/ego_planner"     "${ROOT_DIR}/devel/include/traj_utils"     "${ROOT_DIR}/devel/lib/ego_planner"     "${ROOT_DIR}/devel/lib/plan_env"     "${ROOT_DIR}/devel/lib/rosmsg_tcp_bridge"     "${ROOT_DIR}/devel/lib/drone_detect"     "${ROOT_DIR}/devel/lib/libbspline_opt.so"     "${ROOT_DIR}/devel/lib/libpath_searching.so"     "${ROOT_DIR}/devel/lib/libplan_env.so"     "${ROOT_DIR}/devel/lib/libtraj_utils.so"     "${ROOT_DIR}/devel/share/ego_planner"     "${ROOT_DIR}/devel/share/traj_utils"
}

run_build() {
  local requested="${1:-}"
  if [[ -n "${requested}" ]]; then
    local mode
    mode="$(normalize_mode "${requested}")" || { usage >&2; exit 2; }
    switch_mode "${mode}"
  fi

  clean_active_planner_build
  source /opt/ros/noetic/setup.bash
  [[ -f /home/pc/ws_livox/devel/setup.bash ]] && source /home/pc/ws_livox/devel/setup.bash
  cd "${ROOT_DIR}"
  catkin_make
  current_mode > "${BUILT_MODE_FILE}"
}

run_status() {
  local mode link_target
  mode="$(current_mode)"
  link_target="$(readlink -f "${ROOT_DIR}/src/active_planner" 2>/dev/null || true)"
  echo "amphibious_ws: ${ROOT_DIR}"
  echo "mode: ${mode}"
  echo "built_mode: $(built_mode)"
  echo "active_planner: ${link_target:-missing}"
  if [[ -f "${ROOT_DIR}/devel/setup.bash" ]]; then
    if [[ "$(built_mode)" == "${mode}" ]]; then
      echo "devel: ready for ${mode}"
    else
      echo "devel: built for $(built_mode); run '${ROOT_DIR}/shfiles/amphibious.sh build ${mode}' for this mode"
    fi
  else
    echo "devel: not built yet; use '${ROOT_DIR}/shfiles/amphibious.sh build'"
  fi
}

run_action() {
  local mode="$1"
  local action="$2"
  switch_mode "${mode}"
  setup_ros_env

  case "${action}" in
    sensor)
      stop_sensor_leftovers
      trap cleanup_background EXIT INT TERM HUP
      if [[ "${mode}" == "drone" ]]; then
        if [[ -e /dev/ttyACM0 ]]; then
          sudo chmod 777 /dev/ttyACM0 || true
          sleep 2
        fi
        run_background 3 roslaunch mavros px4.launch
        run_mavcmd 511 105 5000 0 0 0 0 0
        run_mavcmd 511 31 5000 0 0 0 0 0
        run_background 3 roslaunch realsense2_camera rs_camera.launch
      else
        run_background 3 roslaunch mavros px4.launch fcu_url:="$(ground_fcu_url)"
        run_mavcmd 511 105 5000 0 0 0 0 0
        run_mavcmd 511 31 5000 0 0 0 0 0
      fi
      source /home/pc/ws_livox/devel/setup.bash
      roslaunch livox_ros_driver2 msg_MID360.launch
      ;;
    mapping)
      roslaunch fast_lio mapping_mid360.launch rviz:=false
      ;;
    planner)
      roslaunch ego_planner single_run_in_exp.launch
      ;;
    run_ctrl)
      if [[ "${mode}" == "drone" ]]; then
        roslaunch px4ctrl run_ctrl.launch
      else
        roslaunch ground_ctrl run_ctrl.launch \
          port:="${GROUND_CTRL_PORT:-/dev/dji_a_board}" \
          baud_rate:="${GROUND_CTRL_BAUD:-115200}" \
          protocol:="${GROUND_CTRL_PROTOCOL:-dji_a_board}" \
          parity:="${GROUND_CTRL_PARITY:-even}" \
          rc_enabled:="${GROUND_RC_ENABLED:-true}" \
          rc_link_required:="${GROUND_RC_LINK_REQUIRED:-false}" \
          rc_topic:="${GROUND_RC_TOPIC:-/mavros/rc/in}" \
          rc_kill_channel:="${GROUND_RC_KILL_CHANNEL:-7}" \
          rc_kill_pwm_threshold:="${GROUND_RC_KILL_PWM_THRESHOLD:-1750}" \
          rc_kill_active_high:="${GROUND_RC_KILL_ACTIVE_HIGH:-true}" \
          rc_timeout:="${GROUND_RC_TIMEOUT:-0.5}" \
          max_angular_z:="${GROUND_CTRL_MAX_W:-1.5}" \
          min_angular_z:="${GROUND_CTRL_MIN_W:-0.7}"
      fi
      ;;
    rviz)
      roslaunch ego_planner rviz.launch
      ;;
    takeoff)
      if [[ "${mode}" == "drone" ]]; then
        rostopic pub -1 /px4ctrl/takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 1"
      else
        ground_release_estop
      fi
      ;;
    land)
      if [[ "${mode}" == "drone" ]]; then
        rostopic pub -1 /px4ctrl/takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 2"
      else
        ground_estop_hold
      fi
      ;;
    estop|emergency_stop)
      if [[ "${mode}" == "drone" ]]; then
        rostopic pub -1 /px4ctrl/takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 2"
      else
        ground_estop_hold
      fi
      ;;
    release_estop|release|resume)
      if [[ "${mode}" == "drone" ]]; then
        echo "Drone release_estop is not implemented; use the normal controller/takeoff flow."
      else
        ground_release_estop
      fi
      ;;
    stop_sensor)
      stop_sensor_leftovers
      ;;
    *)
      usage >&2
      exit 2
      ;;
  esac
}

main() {
  local first="${1:-}"
  local second="${2:-}"

  case "${first}" in
    -h|--help|help|"")
      usage
      exit 0
      ;;
    status)
      run_status
      exit 0
      ;;
    switch)
      [[ -n "${second}" ]] || { usage >&2; exit 2; }
      switch_mode "${second}"
      run_status
      exit 0
      ;;
    build)
      run_build "${second}"
      exit 0
      ;;
  esac

  if mode="$(normalize_mode "${first}" 2>/dev/null)"; then
    [[ -n "${second}" ]] || { usage >&2; exit 2; }
    run_action "${mode}" "${second}"
  else
    run_action "$(current_mode)" "${first}"
  fi
}

main "$@"
