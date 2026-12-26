#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAAC_ROOT=""

if [[ -n "${ISAAC_PATH:-}" && -x "${ISAAC_PATH}/python.sh" ]]; then
  ISAAC_ROOT="${ISAAC_PATH}"
elif [[ -n "${ISAACSIM_PATH:-}" && -x "${ISAACSIM_PATH}/python.sh" ]]; then
  ISAAC_ROOT="${ISAACSIM_PATH}"
elif [[ -x "${HOME}/isaacsim/python.sh" ]]; then
  ISAAC_ROOT="${HOME}/isaacsim"
elif [[ -d "${HOME}/.local/share/ov/pkg" ]]; then
  for d in "${HOME}/.local/share/ov/pkg"/isaac*; do
    if [[ -x "${d}/python.sh" ]]; then
      ISAAC_ROOT="${d}"
    fi
  done
fi

if [[ -z "${ISAAC_ROOT}" ]]; then
  echo "[ERROR] Isaac Sim installation not found." >&2
  echo "Set ISAAC_PATH to your Isaac Sim folder, e.g.:" >&2
  echo "  export ISAAC_PATH=\"\$HOME/isaacsim\"" >&2
  exit 1
fi

exec "${ISAAC_ROOT}/python.sh" "${SCRIPT_DIR}/run_pick_and_place.py" "$@"
