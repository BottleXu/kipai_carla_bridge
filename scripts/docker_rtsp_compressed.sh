#!/usr/bin/env bash
# Remote PC: print how to run carla_rtsp_compressed_010 in Docker. Does not launch it.
# No CARLA client needed. Point host at the CARLA PC.
# See README.md "RTSP 송출과 원격 수신". Build once: scripts/docker_run_compose.sh build
#
# Naming: scripts/docker_* = Docker image; scripts/run_* = local colcon workspace.
#
# Usage:
#   scripts/docker_rtsp_compressed.sh              # show the launch command
#   scripts/docker_rtsp_compressed.sh --help
#
# Then run the receive node yourself, e.g.:
#   scripts/docker_run_compose.sh run ros2 launch kiapi_carla_bridge \
#       kiapi_carla_rtsp_compressed.launch.xml host:=192.168.13.45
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

echo "This script does not launch the receive node. Run it yourself, for example:"
echo "  $COMPOSE run ros2 launch kiapi_carla_bridge kiapi_carla_rtsp_compressed.launch.xml host:=192.168.13.45"
if [ $# -gt 0 ]; then
    echo "  $COMPOSE run ros2 launch kiapi_carla_bridge kiapi_carla_rtsp_compressed.launch.xml $*"
fi
