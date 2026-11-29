#!/usr/bin/env bash
set -euo pipefail

if [[ $# -eq 1 && ( "$1" == -h || "$1" == --help ) ]]; then
  echo "Usage: $0 [--help]"
  echo "Rebuild with the existing Conda environment."
  exit 0
fi
if [[ $# -ne 0 ]]; then echo "Usage: $0 [--help]" >&2; exit 1; fi

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=scripts/setup.sh
source "${ROOT_DIR}/scripts/setup.sh"
agv_activate_conda
agv_check_dependencies
agv_build_workspace
