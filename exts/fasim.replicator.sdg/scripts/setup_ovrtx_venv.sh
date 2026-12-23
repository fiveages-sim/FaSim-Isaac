#!/usr/bin/env bash
# Provision an isolated uv virtual environment for the standalone OVRTX
# Pass 2 offline cinema renderer (no system-site-packages, no usd-core/pxr
# so ovrtx's bundled libusd never collides with external pxr wheels).
#
# Usage:
#   ./exts/fasim.replicator.sdg/scripts/setup_ovrtx_venv.sh [--recreate]
#
# Environment overrides:
#   FASIM_OVRTX_VENV        Target venv path (default: <FaSim-Isaac>/.venv-ovrtx)
#   FASIM_OVRTX_PYTHON_VER  CPython version for uv venv (default: 3.12)
#   FASIM_OVRTX_SPEC        ovrtx package spec (default: ovrtx)
#   FASIM_OVSTAGE_SPEC      ovstage package spec (default: ovstage)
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

VENV_DIR="${FASIM_OVRTX_VENV:-${FASIM_ROOT}/.venv-ovrtx}"
PY_VER="${FASIM_OVRTX_PYTHON_VER:-3.12}"
OVRTX_SPEC="${FASIM_OVRTX_SPEC:-ovrtx}"
OVSTAGE_SPEC="${FASIM_OVSTAGE_SPEC:-ovstage}"

RECREATE=0
for arg in "$@"; do
    case "$arg" in
        --recreate) RECREATE=1 ;;
        -h|--help)
            sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'
            exit 0
            ;;
        *)
            echo "[setup-ovrtx] Unknown option: $arg" >&2
            exit 2
            ;;
    esac
done

if ! command -v uv >/dev/null 2>&1; then
    echo "[setup-ovrtx] ERROR: 'uv' not found on PATH. Install uv first (https://docs.astral.sh/uv/)." >&2
    exit 1
fi

if [ "$RECREATE" -eq 1 ] && [ -d "$VENV_DIR" ]; then
    echo "[setup-ovrtx] Removing existing venv: $VENV_DIR"
    rm -rf "$VENV_DIR"
fi

if [ ! -x "${VENV_DIR}/bin/python" ]; then
    echo "[setup-ovrtx] Creating isolated Python ${PY_VER} venv at ${VENV_DIR}"
    uv venv --python "${PY_VER}" "${VENV_DIR}"
fi

echo "[setup-ovrtx] Installing ${OVRTX_SPEC}, ${OVSTAGE_SPEC}, and pure-Python cinema dependencies..."
uv pip install --python "${VENV_DIR}/bin/python" \
    --extra-index-url https://pypi.nvidia.com \
    "${OVRTX_SPEC}" \
    "${OVSTAGE_SPEC}" \
    numpy \
    pillow \
    pyyaml

"${VENV_DIR}/bin/python" -c "
import ovrtx, ovstage, numpy, PIL, yaml
print(f'[setup-ovrtx] Ready: ovrtx={ovrtx.__version__} ovstage={ovstage.__version__} numpy={numpy.__version__}')
"
