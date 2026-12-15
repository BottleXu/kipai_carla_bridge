#!/usr/bin/env bash
# CARLA PC: MediaMTX + bridge with network:=wired_rtsp (Docker image).
# host in that config is 127.0.0.1, so CARLA must run on this machine.
# See README.md "RTSP 송출과 원격 수신". Build once: scripts/docker_run_compose.sh build
#
# Naming: scripts/docker_* = Docker image; scripts/run_* = local colcon workspace.
#
# Usage:
#   scripts/docker_rtsp_bridge.sh                    # MediaMTX + bridge + carla_gui
#   scripts/docker_rtsp_bridge.sh --no-gui           # MediaMTX + bridge only
#   scripts/docker_rtsp_bridge.sh vehicle:=ioniq5    # extra launch args (after options)
#   scripts/docker_rtsp_bridge.sh --no-gui tracking_camera:=false
#   scripts/docker_rtsp_bridge.sh --help
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
COMPOSE=$SCRIPT_DIR/docker_run_compose.sh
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

if [ ! -x "$COMPOSE" ]; then
    echo "docker_run_compose.sh not found or not executable: $COMPOSE"
    exit 1
fi

echo "starting MediaMTX (RTSP :8554) ..."
"$COMPOSE" mediamtx

args=(network:=wired_rtsp)
if [ "$GUI" = true ]; then
    args+=(gui:=true)
fi
args+=("${LAUNCH_ARGS[@]}")

echo "launching bridge (Docker): ${args[*]}"
exec "$COMPOSE" launch "${args[@]}"
