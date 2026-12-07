#!/usr/bin/env bash
# Install the carla Python client for the bridge into the user site-packages (~/.local).
# Both versions are imported as "carla", so only one can be installed at a time; pip replaces
# the installed one.
#
# Usage:
#   install_carla_client.sh 0.9.16                         # from PyPI (UE4)
#   install_carla_client.sh 0.10.0 <carla-0.10.0-*.whl>    # wheel from the CARLA 0.10.0 package
#   install_carla_client.sh 1.0 <carla-1.0-*.whl>          # wheel from the CARLA 1.0 package (not on PyPI)
set -euo pipefail

PYTHON=${PYTHON:-python3}

usage() {
    echo "usage: $(basename "$0") 0.9.16"
    echo "       $(basename "$0") 0.10.0 <carla-0.10.0-*.whl>"
    echo "       $(basename "$0") 1.0 <carla-1.0-*.whl>"
}

installed_version() {
    "$PYTHON" -c "import importlib.metadata as m; print(m.version('carla'))" 2>/dev/null || echo "none"
}

install_wheel() {
    local expected_prefix=$1
    local wheel=${2:-}
    if [ -z "$wheel" ] || [ ! -f "$wheel" ]; then
        [ -n "$wheel" ] && echo "wheel not found: $wheel"
        echo "The ${expected_prefix} client is not on PyPI; copy the wheel from the CARLA package, e.g.:"
        echo "  scp <user>@<host>:<CARLA_ROOT>/PythonAPI/carla/dist/carla-${expected_prefix}-${py_tag}-*.whl ."
        echo "then run: $(basename "$0") ${expected_prefix} ./carla-${expected_prefix}-${py_tag}-<platform>.whl"
        exit 1
    fi
    local name
    name=$(basename "$wheel")
    case "$name" in
        carla-${expected_prefix}-*.whl) ;;
        *) echo "not a carla ${expected_prefix} wheel: $name"; exit 1 ;;
    esac
    local wheel_tag
    wheel_tag=$(echo "$name" | cut -d- -f3)
    if [ "$wheel_tag" != "$py_tag" ]; then
        echo "wheel is built for $wheel_tag, but $PYTHON is $py_tag: use the ${py_tag} wheel"
        exit 1
    fi
    "$PYTHON" -m pip install --user --force-reinstall --no-deps "$wheel"
}

if [ $# -lt 1 ]; then
    usage
    exit 1
fi

version=$1
py_tag=$("$PYTHON" -c "import sys; print('cp{}{}'.format(*sys.version_info[:2]))")
echo "python: $("$PYTHON" --version 2>&1) ($py_tag), installed carla client: $(installed_version)"

case "$version" in
    0.9.16)
        "$PYTHON" -m pip install --user --force-reinstall --no-deps carla==0.9.16
        ;;
    0.10.0)
        install_wheel 0.10.0 "${2:-}"
        ;;
    1.0)
        install_wheel 1.0 "${2:-}"
        ;;
    *)
        usage
        exit 1
        ;;
esac

# Run outside the source tree so a local "carla" directory cannot shadow the installed module.
cd /
"$PYTHON" -c "import carla; print('carla client {} at {}'.format(carla.Client('localhost', 2000).get_client_version(), carla.__file__))"
