#!/usr/bin/env bash
# Remote PC: RTSP -> CompressedImage and TCP mux -> local DDS (local colcon workspace).
# No CARLA client needed. Point host at the CARLA PC. Requires: source install/setup.bash,
# GStreamer packages. See README.md "RTSP 송출과 원격 수신".
#
# Naming: scripts/docker_* = Docker image; scripts/run_* = local colcon workspace.
#
# Usage:
#   source ~/3rdparty/carla/carla_ws/install/setup.bash
#   scripts/run_rtsp_compressed.sh                         # config host (192.168.13.45)
#   scripts/run_rtsp_compressed.sh host:=192.168.13.45
#   scripts/run_rtsp_compressed.sh vehicle:=ioniq5 network:=wireless_rtsp
#   scripts/run_rtsp_compressed.sh jpeg_quality:=70
#   scripts/run_rtsp_compressed.sh --help
set -euo pipefail

usage() {
    sed -n '2,/^set -euo pipefail$/p' "$0" | sed '$d; s/^# \?//'
}

case "${1:-}" in
    -h|--help|help)
        usage
        exit 0
        ;;
esac

if ! command -v ros2 >/dev/null 2>&1; then
    echo "ros2 not found; source the colcon workspace first, e.g."
    echo "  source /opt/ros/humble/setup.bash && source ~/3rdparty/carla/carla_ws/install/setup.bash"
    exit 1
fi
if ! ros2 pkg prefix kiapi_carla_bridge >/dev/null 2>&1; then
    echo "kiapi_carla_bridge not on AMENT_PREFIX_PATH; source install/setup.bash after colcon build"
    exit 1
fi

echo "launching carla_rtsp_compressed_010 (local) ..."
exec ros2 launch kiapi_carla_bridge kiapi_carla_rtsp_compressed.launch.xml "$@"
