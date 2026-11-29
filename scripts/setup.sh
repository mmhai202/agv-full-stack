#!/usr/bin/env bash
# Source this file to load helpers; execute it to install dependencies and build.

AGV_ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
AGV_CONDA_PREFIX="$(realpath -m "${AGV_CONDA_PREFIX:-${AGV_ROOT_DIR}/.conda}")"
export AGV_CONDA_PREFIX

AGV_DEPENDENCIES=(
  python 'setuptools<80' colcon-common-extensions pytest pytest-cov pyyaml
  ros-humble-ros-base ros-humble-ament-index-python
  ros-humble-rclpy ros-humble-launch ros-humble-launch-ros ros-humble-ros2launch
  ros-humble-geometry-msgs ros-humble-nav-msgs ros-humble-sensor-msgs
  ros-humble-lifecycle-msgs ros-humble-tf2-ros-py
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rviz2
  'gazebo=11.*' ros-humble-gazebo-ros ros-humble-gazebo-plugins
  ros-humble-slam-toolbox ros-humble-nav2-map-server
)

agv_init_conda() {
  local conda_executable="${CONDA_EXE:-}" conda_base
  if [[ ! -x "${conda_executable}" ]]; then
    conda_executable="$(type -P conda || true)"
  fi
  if [[ -z "${conda_executable}" ]]; then
    echo "[error] Install Miniforge/Miniconda and add conda to PATH." >&2
    return 1
  fi
  conda_base="$("${conda_executable}" info --base)" || return 1
  if [[ "${AGV_CONDA_PREFIX}" == "$(realpath -m "${conda_base}")" ]]; then
    echo "[error] AGV_CONDA_PREFIX must not point to the Conda base environment." >&2
    return 1
  fi
  AGV_CONDA_EXE="${conda_executable}"
  # shellcheck disable=SC1091
  source "${conda_base}/etc/profile.d/conda.sh"
}

agv_activate_conda() {
  if [[ ! -d "${AGV_CONDA_PREFIX}/conda-meta" ]]; then
    echo "[error] Missing environment: ${AGV_CONDA_PREFIX}. Run scripts/setup.sh first." >&2
    return 1
  fi
  agv_init_conda || return 1

  # Drop inherited system ROS and this workspace's old overlay before activation.
  local var entry cleaned had_nounset=0 status=0
  local -a entries
  for var in PATH PYTHONPATH LD_LIBRARY_PATH CMAKE_PREFIX_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_PACKAGE_PATH; do
    cleaned=""
    IFS=: read -r -a entries <<< "${!var-}"
    for entry in "${entries[@]}"; do
      case "${entry}" in
        /opt/ros/*|"${AGV_ROOT_DIR}/install"|"${AGV_ROOT_DIR}/install/"*) continue ;;
      esac
      [[ -z "${entry}" ]] && continue
      cleaned+="${cleaned:+:}${entry}"
    done
    if [[ -n "${cleaned}" ]]; then export "${var}=${cleaned}"; else unset "${var}"; fi
  done
  unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_ETC_DIR
  [[ $- == *u* ]] && had_nounset=1
  set +u
  conda activate "${AGV_CONDA_PREFIX}" || status=$?
  if [[ "${had_nounset}" -eq 1 ]]; then set -u; fi
  [[ "${status}" -eq 0 ]] || return "${status}"
  export PATH="${CONDA_PREFIX}/bin:${PATH}"
  export PYTHONNOUSERSITE=1
}

agv_check_dependencies() {
  local command spec package missing=0
  for command in python3 ros2 colcon xacro gzserver; do
    if [[ "$(type -P "${command}" || true)" != "${CONDA_PREFIX}/bin/"* ]]; then
      echo "[missing] ${command} in ${CONDA_PREFIX}/bin" >&2
      missing=1
    fi
  done
  local -a packages=()
  for spec in "${AGV_DEPENDENCIES[@]}"; do
    if [[ "${spec}" == ros-humble-* ]]; then
      package="${spec#ros-humble-}"
      packages+=("${package//-/_}")
    fi
  done
  if ! "${CONDA_PREFIX}/bin/python3" - "${CONDA_PREFIX}" "${packages[@]}" <<'PY'
import importlib
from pathlib import Path
import sys

prefix = Path(sys.argv[1]).resolve()
failed = False
for module in ("rclpy", "geometry_msgs.msg", "nav_msgs.msg", "sensor_msgs.msg",
               "tf2_ros", "launch_ros", "yaml", "pytest"):
    try:
        importlib.import_module(module)
    except Exception as error:
        print(f"[missing] {module}: {error}", file=sys.stderr)
        failed = True
try:
    from ament_index_python.packages import get_package_prefix
    for package in sys.argv[2:]:
        try:
            location = Path(get_package_prefix(package)).resolve()
            if not location.is_relative_to(prefix):
                raise ValueError(f"found outside environment: {location}")
        except Exception as error:
            print(f"[missing] {package}: {error}", file=sys.stderr)
            failed = True
except ImportError as error:
    print(f"[missing] {error}", file=sys.stderr)
    failed = True
sys.exit(1 if failed else 0)
PY
  then
    missing=1
  fi
  if [[ "${missing}" -ne 0 ]]; then
    echo "[error] Missing dependencies. Run ${AGV_ROOT_DIR}/scripts/setup.sh" >&2
    return 1
  fi
}

agv_source_workspace() {
  local workspace_setup="${AGV_ROOT_DIR}/install/local_setup.bash" had_nounset=0 status=0
  if [[ ! -f "${workspace_setup}" ]]; then
    echo "[error] Workspace is not built. Run scripts/setup.sh first." >&2
    return 1
  fi
  [[ $- == *u* ]] && had_nounset=1
  set +u
  # Use the active underlay rather than replaying underlays captured at build time.
  # shellcheck disable=SC1090
  source "${workspace_setup}" || status=$?
  if [[ "${had_nounset}" -eq 1 ]]; then set -u; fi
  [[ "${status}" -eq 0 ]] || return "${status}"
  "${CONDA_PREFIX}/bin/python3" - "${AGV_ROOT_DIR}/install" <<'PY'
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory

try:
    share = Path(get_package_share_directory("agv_main"))
    if not share.is_relative_to(Path(sys.argv[1])):
        raise ValueError(f"agv_main is outside this workspace: {share}")
    if not (share / "launch/system.launch.py").is_file():
        raise FileNotFoundError(share / "launch/system.launch.py")
    import agv_planning.astar_planner
    import agv_control.mpc_path_follower
except Exception as error:
    print(f"[error] {error}. Run scripts/build.sh", file=sys.stderr)
    sys.exit(1)
PY
}

agv_build_workspace() {
  cd "${AGV_ROOT_DIR}" || return 1
  colcon build --symlink-install --base-paths "${AGV_ROOT_DIR}/src" || return 1
  echo "[ok] Workspace ready. Run scripts/run.sh"
}

agv_install_dependencies() {
  local conda_action=create
  agv_init_conda || return 1
  if [[ -d "${AGV_CONDA_PREFIX}/conda-meta" ]]; then conda_action=install; fi
  "${AGV_CONDA_EXE}" "${conda_action}" --yes --prefix "${AGV_CONDA_PREFIX}" \
    --override-channels --strict-channel-priority -c conda-forge -c robostack-humble \
    "${AGV_DEPENDENCIES[@]}" || return 1
  agv_activate_conda || return 1
  agv_check_dependencies || return 1
  agv_build_workspace
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  set -euo pipefail
  if [[ $# -eq 1 && ( "$1" == -h || "$1" == --help ) ]]; then
    echo "Usage: $0 [--help]"
    echo "Install dependencies in AGV_CONDA_PREFIX (default: <workspace>/.conda) and build."
    exit 0
  fi
  if [[ $# -ne 0 ]]; then echo "Usage: $0 [--help]" >&2; exit 1; fi
  agv_install_dependencies
fi
