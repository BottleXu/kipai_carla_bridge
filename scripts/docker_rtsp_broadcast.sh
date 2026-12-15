#!/usr/bin/env bash
# CARLA PC: start/stop MediaMTX for network:=wired_rtsp_broadcast (Docker). Does not launch the bridge.
# host in wired_rtsp_broadcast.yaml is 127.0.0.1, so CARLA must run on this machine.
# See README.md "RTSP 송출과 원격 수신". Build once: scripts/docker_run_compose.sh build
#
# Naming: scripts/docker_* = Docker image; scripts/run_* = local colcon workspace.
#
# Usage:
#   scripts/docker_rtsp_broadcast.sh              # start MediaMTX (RTSP :8554)
#   scripts/docker_rtsp_broadcast.sh down         # stop MediaMTX
#   scripts/docker_rtsp_broadcast.sh --help
#
# Then launch the bridge yourself, e.g.:
#   scripts/docker_run_compose.sh launch network:=wired_rtsp_broadcast gui:=true
#   scripts/docker_run_compose.sh launch network:=wired_rtsp_broadcast
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
COMPOSE=$SCRIPT_DIR/docker_run_compose.sh

usage() {
    sed -n '2,/^set -euo pipefail$/p' "$0" | sed '$d; s/^# \?//'
}

print_next() {
    echo
    echo "MediaMTX is ready. Launch the bridge separately, for example:"
    echo "  $COMPOSE launch network:=wired_rtsp_broadcast gui:=true    # + carla_gui"
    echo "  $COMPOSE launch network:=wired_rtsp_broadcast              # no GUI"
}

if [ ! -x "$COMPOSE" ]; then
    echo "docker_run_compose.sh not found or not executable: $COMPOSE"
    exit 1
fi

case "${1:-up}" in
    -h|--help|help)
        usage
        ;;
    ""|up|start)
        echo "starting MediaMTX (RTSP :8554) ..."
        "$COMPOSE" mediamtx
        print_next
        ;;
    down|stop)
        "$COMPOSE" mediamtx down
        ;;
    *)
        echo "unknown action: $1 (use up or down; bridge launch is not run by this script)"
        echo "see: $0 --help"
        exit 1
        ;;
esac
