#!/usr/bin/env bash
# CARLA PC: MediaMTX + bridge with network:=wired_rtsp_broadcast (local colcon workspace).
# host in that config is 127.0.0.1, so CARLA must run on this machine.
# Requires: source install/setup.bash, GStreamer packages. MediaMTX still via Docker
# (scripts/docker_run_compose.sh mediamtx) unless a mediamtx binary is on PATH.
# See README.md "RTSP 송출과 원격 수신".
#
# Naming: scripts/docker_* = Docker image; scripts/run_* = local colcon workspace.
#
# Usage:
#   source ~/3rdparty/carla/carla_ws/install/setup.bash
#   scripts/run_rtsp_broadcast.sh                    # MediaMTX + bridge + carla_gui
#   scripts/run_rtsp_broadcast.sh --no-gui           # MediaMTX + bridge only
#   scripts/run_rtsp_broadcast.sh vehicle:=ioniq5    # extra launch args (after options)
#   scripts/run_rtsp_broadcast.sh --help
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
GUI=true
LAUNCH_ARGS=()

usage() {
    sed -n '2,/^set -euo pipefail$/p' "$0" | sed '$d; s/^# \?//'
}

while [ $# -gt 0 ]; do
    case "$1" in
        -h|--help|help)
            usage
            exit 0
            ;;
        --no-gui)
            GUI=false
            shift
            ;;
        --gui)
            GUI=true
            shift
            ;;
        *)
            LAUNCH_ARGS+=("$1")
            shift
            ;;
    esac
done

if ! command -v ros2 >/dev/null 2>&1; then
    echo "ros2 not found; source the colcon workspace first, e.g."
    echo "  source /opt/ros/humble/setup.bash && source ~/3rdparty/carla/carla_ws/install/setup.bash"
    exit 1
fi
if ! ros2 pkg prefix kiapi_carla_bridge >/dev/null 2>&1; then
    echo "kiapi_carla_bridge not on AMENT_PREFIX_PATH; source install/setup.bash after colcon build"
    exit 1
fi

echo "starting MediaMTX (RTSP :8554) ..."
if command -v mediamtx >/dev/null 2>&1; then
    if ! ss -ltn 2>/dev/null | grep -q ':8554'; then
        nohup mediamtx "$SCRIPT_DIR/../docker/mediamtx.yml" >/tmp/kiapi_mediamtx.log 2>&1 &
        echo "mediamtx started (pid $!, log /tmp/kiapi_mediamtx.log)"
        sleep 0.5
    fi
elif [ -x "$SCRIPT_DIR/docker_run_compose.sh" ]; then
    "$SCRIPT_DIR/docker_run_compose.sh" mediamtx
else
    echo "MediaMTX not found: install mediamtx on PATH or use scripts/docker_run_compose.sh mediamtx"
    exit 1
fi

args=(network:=wired_rtsp_broadcast)
if [ "$GUI" = true ]; then
    args+=(gui:=true)
fi
args+=("${LAUNCH_ARGS[@]}")

echo "launching bridge (local): ${args[*]}"
exec ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml "${args[@]}"
