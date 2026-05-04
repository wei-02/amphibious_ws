#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC_DIR="${ROOT_DIR}/src"
MODE="${1:-}"

usage() {
  echo "Usage: $0 {drone|ground}"
  echo "  drone  -> use REAL_DRONE_400 planner packages"
  echo "  ground -> use vehicle_ws ground planner packages"
}

case "${MODE}" in
  drone|uav|fly)
    MODE="drone"
    TARGET="/home/pc/REAL_DRONE_400/src/planner"
    ;;
  ground|vehicle|ugv|car)
    MODE="ground"
    TARGET="/home/pc/vehicle_ws/src/ego-planner-for-ground-robot/planner"
    ;;
  -h|--help|help|"")
    usage
    exit 0
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

if [[ ! -d "${TARGET}" ]]; then
  echo "Target planner directory not found: ${TARGET}" >&2
  exit 1
fi

ln -sfn "${TARGET}" "${SRC_DIR}/active_planner"
printf '%s\n' "${MODE}" > "${ROOT_DIR}/.amphibious_mode"

echo "amphibious_ws mode: ${MODE}"
echo "active_planner -> ${TARGET}"
echo "Run this after switching if you want amphibious_ws binaries rebuilt:"
echo "  ${ROOT_DIR}/shfiles/amphibious.sh build"
