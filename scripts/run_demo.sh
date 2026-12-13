#!/usr/bin/env bash
# Lance Gazebo + la chaîne de perception + RViz depuis ~/msf_ws.
set -eo pipefail
WS="$HOME/msf_ws"
SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$SRC_DIR/logs"

if [ ! -f "$WS/install/setup.bash" ]; then
  echo "Projet non compilé : lance d'abord INSTALLER_GAZEBO.bat (ou scripts/setup_wsl_ubuntu.sh)."
  exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"

# WSLg : rendu via DirectX (D3D12) sur la carte graphique Windows.
# Si plusieurs cartes sont présentes, on privilégie la Radeon.
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-AMD}"
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"

ros2 launch perception_sim demo.launch.py "$@" 2>&1 | tee "$SRC_DIR/logs/demo.log"
