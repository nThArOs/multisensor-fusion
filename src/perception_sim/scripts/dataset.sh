#!/usr/bin/env bash
# Jeu d'images annotées : une scène aléatoire par graine, plusieurs points de vue par scène.
#   dataset.sh <dossier> <première_graine> <nombre_de_scènes> [vues_par_scène]
# TARGETS=<fichier> remplace le targets.yaml de perception_alerts.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "${WS:-/opt/msf_ws}/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_DATASET:-45}" GZ_PARTITION="dataset_$$"
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"
HERE="$(dirname "$(readlink -f "$0")")"
CITY="$(ros2 pkg prefix perception_sim)/share/perception_sim/worlds/city_world.sdf"
if [[ -z "${TARGETS:-}" ]]; then
  SHARE="$(ros2 pkg prefix perception_alerts 2>/dev/null || true)/share/perception_alerts"
  TARGETS="$SHARE/config/targets.yaml"
  [[ -f "$TARGETS" ]] || TARGETS="$HERE/../../perception_alerts/config/targets.yaml"
fi
[[ -f "$TARGETS" ]] || { echo "targets.yaml introuvable : $TARGETS" >&2; exit 1; }
pids=()
cleanup() {
  ((${#pids[@]})) && kill -TERM "${pids[@]}" 2>/dev/null || true
  wait 2>/dev/null || true
  pids=()
}
trap cleanup EXIT
trap 'exit 130' INT TERM
for ((seed = $2; seed < $2 + $3; seed++)); do
  world="$(mktemp --suffix=.sdf)"
  python3 "$HERE/spawn_targets.py" "$CITY" "$world" --targets "$TARGETS" --seed "$seed"
  gz sim -r -s --headless-rendering "$world" > "/tmp/dataset_gz.log" 2>&1 &
  pids+=("$!")
  ros2 run ros_gz_bridge parameter_bridge '/cam/image@sensor_msgs/msg/Image[gz.msgs.Image' \
    '/cam/boxes@vision_msgs/msg/Detection2DArray[gz.msgs.AnnotatedAxisAligned2DBox_V' \
    > /tmp/dataset_bridge.log 2>&1 &
  pids+=("$!")
  python3 "$HERE/capture_dataset.py" "$world" "$1" --targets "$TARGETS" --seed "$seed" \
    --views "${4:-30}"
  cleanup
  rm -f "$world"
done
