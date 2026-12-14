#!/usr/bin/env bash
# Installe ROS 2 Jazzy + Gazebo Harmonic dans Ubuntu 24.04 (WSL2 ou natif),
# puis compile le projet dans ~/msf_ws (hors de /mnt/c : beaucoup plus rapide).
# Idempotent : peut être relancé sans risque.
set -euo pipefail

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$HOME/msf_ws"
LOG_DIR="$SRC_DIR/logs"
mkdir -p "$LOG_DIR"
exec > >(tee "$LOG_DIR/setup.log") 2>&1

step() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }

step "Vérification du système"
. /etc/os-release
if [ "${VERSION_CODENAME:-}" != "noble" ]; then
  echo "Ubuntu 24.04 (noble) requis, trouvé : ${PRETTY_NAME:-inconnu}"
  exit 1
fi
echo "$PRETTY_NAME OK"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  step "Ajout du dépôt ROS 2 (mot de passe Linux demandé)"
  sudo apt-get update
  sudo apt-get install -y software-properties-common curl ca-certificates
  sudo add-apt-repository -y universe
  V=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
      | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  curl -fsSL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.noble_all.deb"
  sudo apt-get install -y /tmp/ros2-apt-source.deb
  sudo apt-get update
fi

step "Installation de ROS 2 Jazzy, Gazebo Harmonic et des outils (~2 Go, patience)"
sudo apt-get install -y \
  ros-jazzy-desktop ros-jazzy-ros-gz \
  python3-colcon-common-extensions python3-rosdep rsync \
  build-essential cmake libeigen3-dev libgtest-dev mesa-utils

step "Copie du projet dans $WS/src"
mkdir -p "$WS/src"
# px4_msgs est cloné par setup_px4.sh dans $WS/src : --delete ne doit pas l'effacer.
rsync -a --delete --exclude logs --exclude build --exclude install --exclude log \
  --exclude px4_msgs/ "$SRC_DIR/src/" "$WS/src/"

# Tant que setup_px4.sh n'est pas passé, drone_inspection ne peut pas être compilé.
SKIP=()
[ -d "$WS/src/px4_msgs" ] || SKIP=(--packages-skip drone_inspection)

step "Dépendances ROS (rosdep)"
# Les scripts de ROS lisent des variables non définies : set -u les ferait échouer.
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update --rosdistro jazzy
# px4_msgs n'a pas de clé rosdep : il vient des sources ou pas du tout.
rosdep install --from-paths "$WS/src" --ignore-src -y --rosdistro jazzy --skip-keys px4_msgs

step "Compilation (CPU, sans CUDA)"
cd "$WS"
colcon build --merge-install --event-handlers console_cohesion+ "${SKIP[@]}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPERCEPTION_WITH_CUDA=OFF

step "Tests du cœur C++"
colcon test --merge-install --packages-select perception_core
colcon test-result --verbose

step "Rendu graphique détecté"
glxinfo -B 2>/dev/null | grep -E "OpenGL renderer|OpenGL version" || echo "glxinfo indisponible"

step "Installation terminée. Lance la démo avec LANCER_DEMO.bat (ou scripts/run_demo.sh)."
