#!/usr/bin/env bash
# Remote PC: RTSP -> CompressedImage and TCP mux -> local DDS (Docker image).
# No CARLA client needed. Point host at the CARLA PC.
# See README.md "RTSP 송출과 원격 수신". Build once: scripts/docker_run_compose.sh build
#
# Naming: scripts/docker_* = Docker image; scripts/run_* = local colcon workspace.
#
# Usage:
#   scripts/docker_rtsp_compressed.sh                         # config host (192.168.13.45)
#   scripts/docker_rtsp_compressed.sh host:=192.168.13.45
#   scripts/docker_rtsp_compressed.sh vehicle:=ioniq5 network:=wireless_rtsp
#   scripts/docker_rtsp_compressed.sh jpeg_quality:=70
#   scripts/docker_rtsp_compressed.sh --help
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
COMPOSE=$SCRIPT_DIR/docker_run_compose.sh

usage() {
    sed -n '2,/^set -euo pipefail$/p' "$0" | sed '$d; s/^# \?//'
}

case "${1:-}" in
    -h|--help|help)
        usage
        exit 0
        ;;
esac

if [ ! -x "$COMPOSE" ]; then
    echo "docker_run_compose.sh not found or not executable: $COMPOSE"
    exit 1
fi

echo "launching carla_rtsp_compressed_010 (Docker) ..."
exec "$COMPOSE" run ros2 launch kiapi_carla_bridge kiapi_carla_rtsp_compressed.launch.xml "$@"
