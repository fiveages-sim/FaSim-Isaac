#!/usr/bin/env bash
# Standalone Pass 2 offline cinematography renderer wrapper.
# Supports two render backends:
#   --backend isaac  (default) Headless Isaac Sim via ${ISAACSIM_DIR}/python.sh
#   --backend ovrtx  Standalone OVRTX + OVStage via isolated ${FASIM_OVRTX_VENV:-<FaSim-Isaac>/.venv-ovrtx}
#
# Usage:
#   ./exts/fasim.replicator.sdg/scripts/cinema_render.sh <take_dir> [options]
# Example:
#   ./exts/fasim.replicator.sdg/scripts/cinema_render.sh ~/fasim_data/cinema_takes/20261218_loading --quality balanced --output demo.mp4
#   ./exts/fasim.replicator.sdg/scripts/cinema_render.sh <take_dir> --backend ovrtx --quality balanced --output demo_ovrtx.mp4
#   ./exts/fasim.replicator.sdg/scripts/cinema_render.sh <take_dir> --backend ovrtx --preview-keyframes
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

# Detect requested backend from CLI (--backend <val> | --backend=<val>) or env
BACKEND="${CINEMA_RENDER_BACKEND:-isaac}"
args=("$@")
for ((i = 0; i < ${#args[@]}; i++)); do
    case "${args[$i]}" in
        --backend)
            if (( i + 1 < ${#args[@]} )); then
                BACKEND="${args[$((i + 1))]}"
            fi
            ;;
        --backend=*)
            BACKEND="${args[$i]#--backend=}"
            ;;
    esac
done
BACKEND="${BACKEND,,}"

case "${RUN_ASSET_REGION_PROFILE:-none}" in
    us|china)
        unset ISAACSIM_ASSET_ROOT
        export ISAACSIM_ASSET_REGION_PROFILE="${RUN_ASSET_REGION_PROFILE}"
        ;;
esac

ISAACSIM_DIR="${ISAACSIM_DIR:-${HOME}/isaacsim}"
export PYTHONPATH="${EXT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"

if [ "${BACKEND}" = "ovrtx" ]; then
    OVRTX_VENV="${FASIM_OVRTX_VENV:-${FASIM_ROOT}/.venv-ovrtx}"
    OVRTX_PY="${OVRTX_VENV}/bin/python"
    if [ ! -x "${OVRTX_PY}" ]; then
        echo "[cinema:render] ERROR: OVRTX venv not found at ${OVRTX_VENV}" >&2
        echo "[cinema:render] Provision it once with:" >&2
        echo "  ${SCRIPT_DIR}/setup_ovrtx_venv.sh" >&2
        exit 1
    fi
    if [ -d "${ISAACSIM_DIR}" ]; then
        export ISAAC_PATH="${ISAACSIM_DIR}"
    fi
    export CINEMA_RENDER_BACKEND="ovrtx"
    exec "${OVRTX_PY}" -m fasim.replicator.sdg.cinema_renderer "$@"
fi

if [ ! -x "${ISAACSIM_DIR}/python.sh" ]; then
    echo "[cinema:render] ERROR: Isaac Sim python.sh not found at ${ISAACSIM_DIR}/python.sh" >&2
    exit 1
fi

export ISAAC_PATH="${ISAACSIM_DIR}"
exec "${ISAACSIM_DIR}/python.sh" --no-ros-env -m fasim.replicator.sdg.cinema_renderer "$@"
