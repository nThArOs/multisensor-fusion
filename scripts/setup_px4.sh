#!/usr/bin/env bash
# Installe PX4 SITL v1.16 + l'agent uXRCE-DDS + px4_msgs, puis recompile l'espace de travail.
# À lancer dans Ubuntu 24.04 (WSL2 ou natif) APRÈS scripts/setup_wsl_ubuntu.sh.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
WS="${HOME}/msf_ws"
PX4_DIR="${HOME}/PX4-Autopilot"
mkdir -p "${REPO}/logs"
exec > >(tee -a "${REPO}/logs/setup_px4.log") 2>&1

echo "== PX4-Autopilot v1.16 =="
if [ ! -d "${PX4_DIR}" ]; then
  git clone --recursive --branch release/1.16 https://github.com/PX4/PX4-Autopilot.git "${PX4_DIR}"
fi
bash "${PX4_DIR}/Tools/setup/ubuntu.sh" --no-nuttx
(cd "${PX4_DIR}" && make px4_sitl)

echo "== Micro XRCE-DDS Agent =="
if ! command -v MicroXRCEAgent >/dev/null; then
  tmp="$(mktemp -d)"
  git clone --branch v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "${tmp}/agent"
  cmake -S "${tmp}/agent" -B "${tmp}/agent/build"
  cmake --build "${tmp}/agent/build" -j"$(nproc)"
  sudo cmake --install "${tmp}/agent/build"
  sudo ldconfig /usr/local/lib/
fi

echo "== px4_msgs (release/1.16) + drone_inspection =="
mkdir -p "${WS}/src"
[ -d "${WS}/src/px4_msgs" ] || git clone --branch release/1.16 https://github.com/PX4/px4_msgs.git "${WS}/src/px4_msgs"
rsync -a --delete --exclude px4_msgs/ "${REPO}/src/" "${WS}/src/"
# Les scripts de ROS lisent des variables non définies : set -u les ferait échouer.
set +u
source /opt/ros/jazzy/setup.bash
set -u
cd "${WS}"
rosdep install --from-paths src --ignore-src -y --rosdistro jazzy || true
# Même disposition que setup_wsl_ubuntu.sh : colcon refuse de mêler --merge-install et isolé.
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DPERCEPTION_WITH_CUDA=OFF
echo "OK. Lancer : scripts/run_inspection.sh"
