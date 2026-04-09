#!/usr/bin/env bash

set -euo pipefail

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "Cleaning workspace: ${workspace_dir}"

rm -rf \
  "${workspace_dir}/build" \
  "${workspace_dir}/install" \
  "${workspace_dir}/log"

find "${workspace_dir}" \
  \( -type d -name "__pycache__" \
  -o -type f -name "*.pyc" \
  -o -type f -name "*.pyo" \) \
  -print -exec rm -rf {} +

echo "Workspace cleaned."
