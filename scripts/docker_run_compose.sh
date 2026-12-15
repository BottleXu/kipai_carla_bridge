#!/usr/bin/env bash
# Run kiapi_carla_bridge with the Docker image (docker/compose.yaml).
# Host network/IPC; GUI needs host X (xhost). See README.md "Docker".
#
# Naming: scripts/docker_* = Docker image; scripts/run_* = local colcon workspace.
#
# Usage:
#   scripts/docker_run_compose.sh                            # default bridge launch
#   scripts/docker_run_compose.sh build                      # build image (CARLA_VERSION=1.0)
#   scripts/docker_run_compose.sh gui                        # carla_gui (xhost +local:docker)
#   scripts/docker_run_compose.sh gui --offline
#   scripts/docker_run_compose.sh bash                       # ROS-sourced shell
#   scripts/docker_run_compose.sh net-check                  # carla_net_check_010
#   scripts/docker_run_compose.sh launch vehicle:=mkz network:=wifi
#   scripts/docker_run_compose.sh run ros2 topic list        # arbitrary command in the container
#   scripts/docker_run_compose.sh mediamtx                   # RTSP server for network:=wired_rtsp (CARLA PC)
#   scripts/docker_run_compose.sh mediamtx down              # stop MediaMTX
#   scripts/docker_run_compose.sh rtsp                       # = docker_rtsp_bridge.sh --no-gui
#   scripts/docker_run_compose.sh rtsp-gui                   # = docker_rtsp_bridge.sh
#   scripts/docker_run_compose.sh rtsp-compressed host:=...  # = docker_rtsp_compressed.sh
#   CARLA_VERSION=0.9.16 scripts/docker_run_compose.sh build
#   scripts/docker_run_compose.sh down                       # stop compose services (if any)
#   scripts/docker_run_compose.sh --help
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
PKG_ROOT=$(cd "$SCRIPT_DIR/.." && pwd)
COMPOSE_FILE=$PKG_ROOT/docker/compose.yaml
COMPOSE=(docker compose -f "$COMPOSE_FILE")

usage() {
    sed -n '2,/^set -euo pipefail$/p' "$0" | sed '$d; s/^# \?//'
}

need_compose() {
    if ! command -v docker >/dev/null 2>&1; then
        echo "docker not found"
        exit 1
    fi
    if ! docker compose version >/dev/null 2>&1; then
        echo "docker compose not found (need Docker Compose V2 plugin)"
        exit 1
    fi
    if [ ! -f "$COMPOSE_FILE" ]; then
        echo "compose file not found: $COMPOSE_FILE"
        exit 1
    fi
}

allow_x11() {
    if [ -z "${DISPLAY:-}" ]; then
        echo "DISPLAY is unset; GUI/X11 apps will fail"
        return 0
    fi
    if command -v xhost >/dev/null 2>&1; then
        xhost +local:docker >/dev/null
    else
        echo "xhost not found; if the GUI cannot open, run: xhost +local:docker"
    fi
}

run_bridge() {
    # --rm: one-shot container; TTY when stdin is a terminal.
    local tty_flags=(-T)
    if [ -t 0 ] && [ -t 1 ]; then
        tty_flags=()
    fi
    "${COMPOSE[@]}" run --rm "${tty_flags[@]}" bridge "$@"
}

need_compose
cd "$PKG_ROOT"

cmd=${1:-}
case "$cmd" in
    "" )
        run_bridge
        ;;
    -h|--help|help)
        usage
        ;;
    build)
        shift
        "${COMPOSE[@]}" build "$@"
        ;;
    down)
        shift
        "${COMPOSE[@]}" down "$@"
        ;;
    gui)
        shift
        allow_x11
        run_bridge ros2 run kiapi_carla_bridge carla_gui "$@"
        ;;
    bash|shell)
        shift
        allow_x11
        run_bridge bash "$@"
        ;;
    net-check|net_check)
        shift
        run_bridge ros2 run kiapi_carla_bridge carla_net_check_010 "$@"
        ;;
    mediamtx)
        shift
        case "${1:-up}" in
            ""|up|start)
                "${COMPOSE[@]}" up -d mediamtx
                ;;
            down|stop)
                "${COMPOSE[@]}" stop mediamtx
                "${COMPOSE[@]}" rm -f mediamtx
                ;;
            -h|--help|help)
                echo "usage: $(basename "$0") mediamtx [up|down]"
                echo "  up    start MediaMTX in the background (RTSP :8554, docker/mediamtx.yml)"
                echo "  down  stop and remove the MediaMTX container"
                ;;
            *)
                echo "unknown mediamtx action: $1 (use up or down)"
                exit 1
                ;;
        esac
        ;;
    rtsp|rtsp-gui|rtsp_gui)
        shift
        gui_flag=()
        if [ "$cmd" = rtsp ]; then
            gui_flag=(--no-gui)
        fi
        exec "$SCRIPT_DIR/docker_rtsp_bridge.sh" "${gui_flag[@]}" "$@"
        ;;
    rtsp-compressed|rtsp_compressed)
        shift
        exec "$SCRIPT_DIR/docker_rtsp_compressed.sh" "$@"
        ;;
    launch)
        shift
        case " $* " in
            *" gui:=true "*|*" gui:=1 "*) allow_x11 ;;
        esac
        run_bridge ros2 launch kiapi_carla_bridge kiapi_carla_bridge.launch.xml "$@"
        ;;
    run)
        shift
        if [ $# -eq 0 ]; then
            echo "usage: $(basename "$0") run <command...>"
            exit 1
        fi
        case "$1" in
            ros2)
                case "${2:-} ${3:-}" in
                    "run kiapi_carla_bridge"|"launch kiapi_carla_bridge")
                        case "$*" in
                            *carla_gui*|*"gui:=true"*|*"gui:=1"*|*rviz*) allow_x11 ;;
                        esac
                        ;;
                esac
                ;;
            bash|rviz2) allow_x11 ;;
        esac
        run_bridge "$@"
        ;;
    *)
        run_bridge "$@"
        ;;
esac
