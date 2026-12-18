#!/usr/bin/env bash
# Standalone Pass 2 offline cinematography renderer wrapper.
# Usage:
#   ./exts/fasim.replicator.sdg/scripts/cinema_render.sh <take_dir> [options]
# Example:
#   ./exts/fasim.replicator.sdg/scripts/cinema_render.sh ~/fasim_data/cinema_takes/20261218_loading --quality balanced --output demo.mp4
#   ./exts/fasim.replicator.sdg/scripts/cinema_render.sh <take_dir> --camera-script new_shots.yaml --preview-keyframes
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EXT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
FASIM_ROOT="$(cd "${EXT_ROOT}/../.." && pwd)"

if [ -f "${FASIM_ROOT}/config/fa_sim.conf" ]; then
    # shellcheck source=/dev/null
    source "${FASIM_ROOT}/config/fa_sim.conf"
fi
if [ -f "${FASIM_ROOT}/config/fa_sim.local.conf" ]; then
    # shellcheck source=/dev/null
    source "${FASIM_ROOT}/config/fa_sim.local.conf"
fi

ISAACSIM_DIR="${ISAACSIM_DIR:-${HOME}/isaacsim}"
if [ ! -x "${ISAACSIM_DIR}/python.sh" ]; then
    echo "[cinema:render] ERROR: Isaac Sim python.sh not found at ${ISAACSIM_DIR}/python.sh" >&2
    exit 1
fi

case "${RUN_ASSET_REGION_PROFILE:-none}" in
    us|china)
        unset ISAACSIM_ASSET_ROOT
        export ISAACSIM_ASSET_REGION_PROFILE="${RUN_ASSET_REGION_PROFILE}"
        ;;
esac

export ISAAC_PATH="${ISAACSIM_DIR}"
export PYTHONPATH="${EXT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"

exec "${ISAACSIM_DIR}/python.sh" --no-ros-env -m fasim.replicator.sdg.cinema_renderer "$@"
