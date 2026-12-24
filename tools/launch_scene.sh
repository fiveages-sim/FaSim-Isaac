#!/bin/bash

# Non-interactive FaSim-Isaac standalone scene runner (uses python.sh + tools/launch_scene.py)

set -u

print_info() { echo "[INFO] $1"; }
print_warn() { echo "[WARN] $1"; }
print_error() { echo "[ERROR] $1" >&2; }

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FA_SIM_CONFIG="${SCRIPT_DIR}/config/fa_sim.conf"
FA_SIM_LOCAL_CONFIG="${SCRIPT_DIR}/config/fa_sim.local.conf"

USD_PATH=""
HEADLESS=0
WINDOW_WIDTH=""
WINDOW_HEIGHT=""
SHOW_UI=0
CLI_PHYSICS=""
CLI_KIT_PROFILE=""
CLI_ROS_WS=""
CLI_ASSET_REGION=""
READY_FILE=""
NO_AUTOPLAY=0
NO_ATM=0

usage() {
    cat <<'EOF'
用法:
  ./tools/launch_scene.sh --usd PATH [选项]

选项:
  --usd PATH            要打开的 USD/USDA 场景路径（必填）
  --headless            无头模式运行（不创建 GUI 窗口）
  --window-width N      GUI 窗口宽度（默认 1280）
  --window-height N     GUI 窗口高度（默认 720）
  --show-ui             保留编辑器界面面板（默认以 F7 纯视口模式启动）
  --physics physx|newton
  --kit-profile NAME    Kit settings 预设档位
  --ros-ws PATH         ROS2 工作空间（含 install/setup.bash）
  --asset-region none|us|china
  --ready-file PATH     场景就绪后原子写入的 JSON 文件路径
  --no-autoplay         打开场景但不自动 Play
  --no-atm              不启动 arms_target_manager 伴随进程
  -h, --help
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --usd)
            USD_PATH="${2:-}"; shift 2
            ;;
        --headless)
            HEADLESS=1; shift
            ;;
        --window-width)
            WINDOW_WIDTH="${2:-}"; shift 2
            ;;
        --window-height)
            WINDOW_HEIGHT="${2:-}"; shift 2
            ;;
        --show-ui)
            SHOW_UI=1; shift
            ;;
        --physics)
            CLI_PHYSICS="${2:-}"; shift 2
            ;;
        --kit-profile)
            CLI_KIT_PROFILE="${2:-}"; shift 2
            ;;
        --ros-ws)
            CLI_ROS_WS="${2:-}"; shift 2
            ;;
        --asset-region)
            CLI_ASSET_REGION="${2:-}"; shift 2
            ;;
        --ready-file)
            READY_FILE="${2:-}"; shift 2
            ;;
        --no-autoplay)
            NO_AUTOPLAY=1; shift
            ;;
        --no-atm)
            NO_ATM=1; shift
            ;;
        -h|--help)
            usage; exit 0
            ;;
        *)
            print_error "未知参数: $1"
            usage >&2
            exit 2
            ;;
    esac
done

if [ -z "$USD_PATH" ]; then
    print_error "缺少必填参数 --usd PATH"
    usage >&2
    exit 2
fi

if [ ! -f "$FA_SIM_CONFIG" ]; then
    print_error "找不到配置文件: $FA_SIM_CONFIG"
    exit 1
fi
# shellcheck source=config/fa_sim.conf
source "$FA_SIM_CONFIG"
if [ -f "$FA_SIM_LOCAL_CONFIG" ]; then
    # shellcheck source=/dev/null
    source "$FA_SIM_LOCAL_CONFIG"
fi

# Standalone scene runner defaults to physx even when fa_sim.local.conf sets
# RUN_PHYSICS_BACKEND="newton" for the GUI editor; override with --physics or FASIM_SCENE_PHYSICS.
RUN_PHYSICS_BACKEND="${FASIM_SCENE_PHYSICS:-physx}"
RUN_ROS2_WS="${RUN_ROS2_WS:-${HOME}/ros2_ws}"
RUN_ISAAC_ROS_WS="${RUN_ISAAC_ROS_WS:-${SCRIPT_DIR}/${ISAAC_JAZZY_WS_NAME:-isaac_jazzy_ws}}"
RUN_ASSET_REGION_PROFILE="${RUN_ASSET_REGION_PROFILE:-none}"
RUN_KIT_PROFILE="${RUN_KIT_PROFILE:-none}"

normalize_physics() {
    case "${1,,}" in
        1|physx|normal|p) echo physx ;;
        2|newton|n) echo newton ;;
        *) echo "" ;;
    esac
}

normalize_asset_region() {
    case "${1,,}" in
        ""|none|off|0|default) echo "none" ;;
        us|usa|primary) echo "us" ;;
        cn|china|zh|prc) echo "china" ;;
        *) echo "" ;;
    esac
}

resolve_ros_ws_setup() {
    local root="$1"
    if [ -z "$root" ] || [ "$root" = "none" ] || [ "$root" = "-" ]; then
        echo ""
        return 0
    fi
    if [ -f "${root}/install/setup.bash" ]; then
        echo "${root}/install/setup.bash"
        return 0
    fi
    if [ -f "${root}/setup.bash" ]; then
        echo "${root}/setup.bash"
        return 0
    fi
    echo ""
}

if [ -n "$CLI_PHYSICS" ]; then
    ans="$(normalize_physics "$CLI_PHYSICS")"
    if [ -z "$ans" ]; then
        print_error "无效 --physics: $CLI_PHYSICS（用 physx|newton）"
        exit 1
    fi
    RUN_PHYSICS_BACKEND="$ans"
else
    ans="$(normalize_physics "$RUN_PHYSICS_BACKEND")"
    RUN_PHYSICS_BACKEND="${ans:-physx}"
fi

if [ -n "$CLI_ROS_WS" ]; then
    RUN_ROS2_WS="$CLI_ROS_WS"
fi

if [ -n "$CLI_KIT_PROFILE" ]; then
    RUN_KIT_PROFILE="$CLI_KIT_PROFILE"
fi

if [ -n "$CLI_ASSET_REGION" ]; then
    ans="$(normalize_asset_region "$CLI_ASSET_REGION")"
    if [ -z "$ans" ]; then
        print_error "无效 --asset-region: $CLI_ASSET_REGION（用 none|us|china）"
        exit 1
    fi
    RUN_ASSET_REGION_PROFILE="$ans"
else
    ans="$(normalize_asset_region "${RUN_ASSET_REGION_PROFILE:-none}")"
    RUN_ASSET_REGION_PROFILE="${ans:-none}"
fi

kit_profile_candidates() {
    local backend="${1:-}" name
    echo "none"
    for name in $(printf '%s\n' "${!ISAAC_KIT_PROFILE_DESC[@]}" | sort); do
        case "$name" in
            newton-*)
                if [ -z "$backend" ] || [ "$backend" = "newton" ]; then echo "$name"; fi
                ;;
            physx-*)
                if [ -z "$backend" ] || [ "$backend" = "physx" ]; then echo "$name"; fi
                ;;
            *)
                echo "$name"
                ;;
        esac
    done
}

normalize_kit_profile() {
    local backend="${1:-}" profile="${RUN_KIT_PROFILE:-none}"
    [ -n "$profile" ] || profile="none"
    case "$profile" in
        newton-physx)
            print_warn "Kit 档位 ${profile} 为 6.2 旧名，已映射为 6.3 档位 sdg"
            profile="sdg"
            ;;
        newton-physx-min)
            print_warn "Kit 档位 ${profile} 为 6.2 旧名，已映射为 6.3 档位 newton-no-cudagraph"
            profile="newton-no-cudagraph"
            ;;
        physx-compat|physx-compat-full)
            print_warn "Kit 档位 ${profile} 为 6.2 旧名，已映射为 6.3 档位 physx-no-sync"
            profile="physx-no-sync"
            ;;
    esac
    RUN_KIT_PROFILE="$profile"
    if [ "$profile" = "none" ]; then
        return 0
    fi
    if ! kit_profile_candidates "$backend" | grep -qx -- "$profile"; then
        print_warn "Kit 档位 ${profile} 不适用于 --physics ${backend}，已重置为 none"
        RUN_KIT_PROFILE="none"
    fi
}

normalize_kit_profile "$RUN_PHYSICS_BACKEND"

source_ros_workspaces() {
    local setup underlay_setup
    underlay_setup="$(resolve_ros_ws_setup "${RUN_ISAAC_ROS_WS}")"
    if [ -n "$underlay_setup" ] && [ "${RUN_ROS2_WS}" != "${RUN_ISAAC_ROS_WS}" ]; then
        print_info "source Isaac ROS underlay: ${underlay_setup}"
        set +u
        # shellcheck disable=SC1090
        source "$underlay_setup"
        set -u
    fi

    setup="$(resolve_ros_ws_setup "${RUN_ROS2_WS}")"
    if [ -z "$setup" ]; then
        if [ "${RUN_ROS2_WS}" = "none" ] || [ -z "${RUN_ROS2_WS}" ]; then
            print_warn "未 source ROS2 工作空间；ROS2ControlLaunch 可能找不到 *_description"
        else
            print_error "找不到 setup.bash: ${RUN_ROS2_WS}/install/setup.bash"
            exit 1
        fi
        return 0
    fi
    print_info "source ROS2 工作空间: ${setup}"
    set +u
    # shellcheck disable=SC1090
    source "$setup"
    set -u
}

ZENOH_PID=""
cleanup_zenoh() {
    if [ -n "${ZENOH_PID:-}" ]; then
        print_info "正在停止 Zenoh router（进程组 $ZENOH_PID）..."
        kill -TERM -"$ZENOH_PID" 2>/dev/null || true
        sleep 0.5
        kill -KILL -"$ZENOH_PID" 2>/dev/null || true
        wait "$ZENOH_PID" 2>/dev/null || true
    fi
}

source_ros_workspaces

if [ "${RMW_IMPLEMENTATION:-}" = "rmw_zenoh_cpp" ]; then
    if ! pgrep -x rmw_zenohd >/dev/null 2>&1; then
        print_info "检测到 RMW_IMPLEMENTATION=rmw_zenoh_cpp，启动 Zenoh router..."
        setsid ros2 run rmw_zenoh_cpp rmw_zenohd &
        ZENOH_PID=$!
        trap cleanup_zenoh EXIT INT TERM
        sleep 1
    fi
fi

if [ ! -d "${ISAACSIM_DIR}" ] || [ ! -x "${ISAACSIM_DIR}/python.sh" ]; then
    print_error "未找到 Isaac Sim 或 python.sh: ${ISAACSIM_DIR}"
    exit 1
fi

_ros_distro="${ROS_DISTRO:-}"
if [ -z "${_ros_distro}" ]; then
    _ros_distro="jazzy"
    if [ -f /etc/os-release ]; then
        _os_id="$(. /etc/os-release && echo "${ID:-}")"
        _os_ver="$(. /etc/os-release && echo "${VERSION_ID:-}")"
        if [ "$_os_id" = "ubuntu" ] && [[ "${_os_ver%%.*}" =~ ^[0-9]+$ ]] && (( ${_os_ver%%.*} >= 26 )); then
            _ros_distro="lyrical"
        fi
        unset _os_id _os_ver
    fi
fi
_isaac_ros2_lib="${ISAACSIM_DIR}/exts/isaacsim.ros2.core/${_ros_distro}/lib"
if [ ! -d "${_isaac_ros2_lib}" ]; then
    for _d in jazzy lyrical humble; do
        if [ -d "${ISAACSIM_DIR}/exts/isaacsim.ros2.core/${_d}/lib" ]; then
            _isaac_ros2_lib="${ISAACSIM_DIR}/exts/isaacsim.ros2.core/${_d}/lib"
            break
        fi
    done
    unset _d
fi
if [ -d "${_isaac_ros2_lib}" ]; then
    export LD_LIBRARY_PATH="${_isaac_ros2_lib}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
fi

if [ -f "${SCRIPT_DIR}/tools/isaac_env_guard.sh" ]; then
    export ISAACSIM_DIR="${ISAACSIM_DIR}"
    export FASIM_FULL_HOST_ROS=1
    # shellcheck disable=SC1091
    source "${SCRIPT_DIR}/tools/isaac_env_guard.sh"
fi

case "$RUN_ASSET_REGION_PROFILE" in
    us|china)
        unset ISAACSIM_ASSET_ROOT
        export ISAACSIM_ASSET_REGION_PROFILE="$RUN_ASSET_REGION_PROFILE"
        ;;
esac

KIT_ARGS=()
i=0
for ext in "${ISAAC_EXCLUDED_EXTS[@]:-}"; do
    [ -n "$ext" ] || continue
    KIT_ARGS+=("--/app/extensions/excluded/${i}=${ext}")
    i=$((i + 1))
done

if [ "${RUN_KIT_PROFILE}" != "none" ] && [ -n "${RUN_KIT_PROFILE}" ]; then
    var="ISAAC_KIT_PROFILE_$(printf '%s' "$RUN_KIT_PROFILE" | tr 'a-z-' 'A-Z_')"
    if declare -p "$var" >/dev/null 2>&1; then
        local_ref_name="$var"
        local_arr_expr="${local_ref_name}[@]"
        for s in "${!local_arr_expr}"; do
            [ -n "$s" ] || continue
            KIT_ARGS+=("$s")
        done
    else
        print_error "未知 kit 预设档位: ${RUN_KIT_PROFILE}"
        exit 1
    fi
fi

for s in "${ISAAC_KIT_SETTINGS[@]:-}"; do
    [ -n "$s" ] || continue
    KIT_ARGS+=("$s")
done

RUNNER_CMD=(
    "${ISAACSIM_DIR}/python.sh"
    --no-ros-env
    "${SCRIPT_DIR}/tools/launch_scene.py"
    --usd "$USD_PATH"
    --physics "$RUN_PHYSICS_BACKEND"
    --ext-folder "${SCRIPT_DIR}/exts"
)
if [ "$HEADLESS" -eq 1 ]; then
    RUNNER_CMD+=(--headless)
fi
if [ -n "$WINDOW_WIDTH" ]; then
    RUNNER_CMD+=(--window-width "$WINDOW_WIDTH")
fi
if [ -n "$WINDOW_HEIGHT" ]; then
    RUNNER_CMD+=(--window-height "$WINDOW_HEIGHT")
fi
if [ "$SHOW_UI" -eq 1 ]; then
    RUNNER_CMD+=(--show-ui)
fi
if [ -n "$READY_FILE" ]; then
    RUNNER_CMD+=(--ready-file "$READY_FILE")
fi
if [ "$NO_AUTOPLAY" -eq 1 ]; then
    RUNNER_CMD+=(--no-autoplay)
fi
for ka in "${KIT_ARGS[@]:-}"; do
    [ -n "$ka" ] || continue
    RUNNER_CMD+=("--kit-arg=${ka}")
done

print_info "启动 standalone runner: physics=${RUN_PHYSICS_BACKEND} headless=${HEADLESS} usd=${USD_PATH}"

if [ "$NO_ATM" -eq 1 ]; then
    export FASIM_DISABLE_ARMS_TARGET_MANAGER=1
fi

if [ -z "${ZENOH_PID:-}" ]; then
    exec "${RUNNER_CMD[@]}"
fi

CHILD_PID=""
forward_sig() {
    local sig="$1"
    if [ -n "$CHILD_PID" ]; then
        kill -"$sig" "$CHILD_PID" 2>/dev/null || true
    fi
}
trap 'forward_sig INT' INT
trap 'forward_sig TERM' TERM

"${RUNNER_CMD[@]}" &
CHILD_PID=$!
wait "$CHILD_PID"
rc=$?
exit "$rc"
