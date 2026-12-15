#!/usr/bin/env bash
# Run kiapi_carla_bridge with docker compose (docker/compose.yaml).
# Host network/IPC; GUI needs host X (xhost). See README.md "Docker".
#
# Usage:
#   scripts/run_compose.sh                            # default bridge launch
#   scripts/run_compose.sh build                      # build image (CARLA_VERSION=1.0)
#   scripts/run_compose.sh gui                        # carla_gui (xhost +local:docker)
#   scripts/run_compose.sh gui --offline
#   scripts/run_compose.sh bash                       # ROS-sourced shell
#   scripts/run_compose.sh net-check                  # carla_net_check_010
#   scripts/run_compose.sh launch vehicle:=mkz network:=wifi
#   scripts/run_compose.sh run ros2 topic list        # arbitrary command in the container
#   scripts/run_compose.sh mediamtx                   # RTSP server for network:=wired_rtsp (CARLA PC)
#   scripts/run_compose.sh mediamtx down              # stop MediaMTX
#   CARLA_VERSION=0.9.16 scripts/run_compose.sh build
#   scripts/run_compose.sh down                       # stop compose services (if any)
#   scripts/run_compose.sh --help
set -euo pipefail

PKG_ROOT=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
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
    launch)
        shift
        # GUI launch needs X; harmless for headless.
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
                # common GUI entrypoints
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
        # Unknown first token: treat the whole argv as the container command.
        run_bridge "$@"
        ;;
esac
