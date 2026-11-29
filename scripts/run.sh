#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mode=localization
use_planning=true
use_mpc=true
teleop=false
launch_args=()

usage() {
  echo "Usage: $0 [--mapping|--localization-only] [--no-mpc] [name:=value ...]"
  echo "       $0 --teleop"
  echo "Default: localization, A* planning, local avoidance and MPC."
  echo "  --mapping            Map with manual control (no planning or MPC)."
  echo "  --localization-only  Localize without planning or MPC."
  echo "  --no-mpc             Disable MPC for manual control."
  echo "  --teleop             Keyboard control in a second terminal; disable MPC first."
  echo "  -h, --help           Show help. Launch arguments are forwarded to ROS 2."
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --mapping) mode=mapping; use_planning=false; use_mpc=false ;;
    --localization-only) mode=localization; use_planning=false; use_mpc=false ;;
    --no-mpc) use_mpc=false ;;
    --teleop) teleop=true ;;
    *:=*) launch_args+=("$1") ;;
    *) echo "[error] Unknown option: $1" >&2; usage >&2; exit 1 ;;
  esac
  shift
done
if [[ "${teleop}" == true && ( "${mode}" != localization || "${use_mpc}" != true || ${#launch_args[@]} -gt 0 ) ]]; then
  echo "[error] Use --teleop on its own, in a second terminal." >&2
  exit 1
fi

# shellcheck source=scripts/setup.sh
source "${ROOT_DIR}/scripts/setup.sh"
agv_activate_conda
agv_check_dependencies
agv_source_workspace
cd "${ROOT_DIR}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-${ROOT_DIR}/log/ros}"
mkdir -p "${ROS_LOG_DIR}"
if [[ "${teleop}" == true ]]; then
  exec ros2 run agv_control keyboard_teleop
fi
exec ros2 launch agv_main system.launch.py \
  "mode:=${mode}" "use_planning:=${use_planning}" "use_mpc:=${use_mpc}" "${launch_args[@]}"
