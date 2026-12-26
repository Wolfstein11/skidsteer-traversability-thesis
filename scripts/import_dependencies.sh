#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
if ! command -v vcs >/dev/null 2>&1; then
  echo "Falta vcstool. En Ubuntu: sudo apt install python3-vcstool" >&2
  exit 1
fi
if [[ "${1:-}" == "references" ]]; then
  mkdir -p references
  vcs import --input config/reference.repos references
elif [[ "${1:-}" == "navigation2" ]]; then
  mkdir -p ros2_ws/src
  vcs import --input config/navigation2-source.repos ros2_ws/src
else
  mkdir -p ros2_ws/src
  vcs import --input config/external.repos ros2_ws/src
fi
