#!/usr/bin/env bash
# Lance la simulation du drone d'inspection (Gazebo + PX4 + ROS 2 + RViz).
set -eo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "${REPO}/logs"
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-AMD}"  # GPU AMD sous WSLg
source /opt/ros/jazzy/setup.bash
source "${HOME}/msf_ws/install/setup.bash"
ros2 launch drone_inspection inspection.launch.py "$@" 2>&1 | tee "${REPO}/logs/inspection.log"
echo "Rapport : /tmp/inspection_report.yaml"
