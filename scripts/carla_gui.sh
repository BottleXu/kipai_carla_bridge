#!/usr/bin/env bash
# Run carla_gui (spawn pose GUI, CARLA UE5 0.10/1.0) straight from the source tree: no ROS environment and
# no colcon build needed. Only the "실행" tab starts ROS commands; it sources /opt/ros/humble and the
# workspace install/setup.bash by itself.
#
# Usage:
#   scripts/carla_gui.sh                          # connect to 192.168.13.7:2000 at start
#   scripts/carla_gui.sh --offline                # HD map only
#   scripts/carla_gui.sh --config config/010/wifi_ioniq5.yaml
#   scripts/carla_gui.sh --help
set -euo pipefail

PYTHON=${PYTHON:-python3}
PKG_ROOT=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)

if [ ! -f "$PKG_ROOT/kiapi_carla_bridge/carla_010/gui/spawn_pose_gui.py" ]; then
    echo "kiapi_carla_bridge sources not found under $PKG_ROOT"
    exit 1
fi

missing=$("$PYTHON" - <<'EOF'
import importlib.util
hints = {
    'PyQt5': 'sudo apt install python3-pyqt5',
    'numpy': 'sudo apt install python3-numpy',
    'psutil': 'sudo apt install python3-psutil',
    'yaml': 'sudo apt install python3-yaml',
    'geopandas': 'pip install --user geopandas',
    'carla': 'scripts/install_carla_client.sh 1.0 <carla-1.0-*.whl>',
}
for module, hint in hints.items():
    if importlib.util.find_spec(module) is None:
        print('  {:<10} {}'.format(module, hint))
EOF
)
if [ -n "$missing" ]; then
    echo "missing Python modules:"
    echo "$missing"
    exit 1
fi

# The current directory is dropped from sys.path so that a "carla" directory next to it (e.g. this
# repository seen from ~/3rdparty) cannot shadow the carla client.
KIAPI_PKG_ROOT=$PKG_ROOT exec "$PYTHON" -c '
import os, sys
sys.path[:] = [p for p in sys.path if p not in ("", ".", os.getcwd())]
sys.path.insert(0, os.environ.pop("KIAPI_PKG_ROOT"))
sys.argv[0] = "carla_gui"
from kiapi_carla_bridge.carla_010.gui.spawn_pose_gui import main
sys.exit(main())
' "$@"
