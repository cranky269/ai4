#!/usr/bin/env bash
# Rebuild only the M0 isolated packages; never install into the system Python.
set -eo pipefail
REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ $# == 1 && "$1" == --position-audit ]]; then
  audit_dir="$REPO/lib/venv/position_audit"
  if [[ ! -d "$audit_dir" ]]; then
    /usr/bin/python3 -m pip install --no-deps --target "$audit_dir" \
      -r "$REPO/lib/venv/position-audit-requirements.txt"
  fi
  PYTHONPATH="$audit_dir${PYTHONPATH:+:$PYTHONPATH}" \
    /usr/bin/python3 -c 'import pyulog, numpy, matplotlib'
  exit
fi
if [[ "${1:-}" == --check ]]; then
  exec bash "$REPO/catkin_ws/src/uav_sim/scripts/start_mounted_radar.sh" --check-env
fi
if [[ $# -gt 0 ]]; then
  echo '用法：bash scripts/冲突库下载/install_m0_deps.sh [--check|--position-audit]' >&2
  exit 2
fi
if [[ -d "$REPO/lib/venv/sensor_python" ]]; then
  echo '隔离依赖已存在；仅检查，不覆盖。' >&2
else
  /usr/bin/python3 -m pip install --target "$REPO/lib/venv/sensor_python" -r "$REPO/lib/venv/requirements.txt"
fi
exec bash "$REPO/catkin_ws/src/uav_sim/scripts/start_mounted_radar.sh" --check-env
