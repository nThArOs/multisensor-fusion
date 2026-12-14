#!/usr/bin/env bash
# Enregistre une fois les données capteurs, puis les rejoue avec chaque configuration de fusion :
# mêmes données pour tout le monde. Le pointage de la caméra orientable et le trajet restent ceux
# de la chaîne complète qui a servi à l'enregistrement.
#   benchmark.sh record <dossier_bag> [monde] [durée_s] [attente_s]
#   benchmark.sh replay <dossier_bag> <dossier_résultats> [essais]
# Le rejeu est déterministe (offline_replay) : un essai suffit, plusieurs ne servent qu'à le vérifier.
# STRESS="--drop 0.1 --latency 0.05 --jitter 0.1 --skew" injecte des défauts embarqués au rejeu.
# EXTRA="-p nom:=valeur ..." ajoute des paramètres à toutes les configurations (ablations).
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "${WS:-/opt/msf_ws}/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_BENCH:-43}"
SHARE="$(ros2 pkg prefix perception_sim)/share/perception_sim"
BIN="$(ros2 pkg prefix perception_ros)/lib/perception_ros"
HERE="$(dirname "$(readlink -f "$0")")"
TOPICS="/lidar/points /radar/scan /thermal/detections /turret/detections /imu /ego/odom /gt/poses /tf_static /clock"
MODE="$1"
BAG="$2"

if [ "$MODE" = record ]; then
  rm -rf "$BAG"
  GALLIUM_DRIVER=d3d12 ros2 launch perception_sim demo.launch.py world:="${3:-city_world.sdf}" \
    autonomous:=true calibrate:=false rviz:=false headless:=true > "$HOME/msf_record.log" 2>&1 &
  sim=$!
  sleep "${5:-20}"
  timeout -s INT "${4:-60}" ros2 bag record -o "$BAG" $TOPICS > "$HOME/msf_bag.log" 2>&1 || true
  kill -INT "$sim" 2>/dev/null || true
  sleep 5
  pkill -f "gz sim" || true
  ros2 bag info "$BAG" | grep -E 'Duration|Topic:'
  exit 0
fi

OUT="$3"
mkdir -p "$OUT"
rm -f "$OUT"/*.json "$OUT"/*.jsonl "$OUT"/*.log

# Extrinsèques : le banc juge la fusion, pas la calibration, donc le radar est à son montage réel
# (true_mount_* de perception.yaml) et non à la position nominale enregistrée dans le bag.
TF=(--tf lidar_link 0 0 2 0 --tf thermal_link 0.5 0 2 0 --tf turret_base 0 0 2.35 0
  --tf radar_link 1.12 0.05 0.95 0.03)
one() {  # nom, capteurs, boîte, seuil d'existence, preuves de mouvement requises, [espace libre]
  "$BIN/offline_replay" "$BAG" "$OUT/$1.jsonl" "${TF[@]}" ${STRESS:-} --ros-args \
    --params-file "$SHARE/config/perception.yaml" -p fit_box:="$3" -p free_space:="${6:-true}" \
    -p sensors:="$2" -p min_existence:="$4" -p min_moving_hits:="$5" ${EXTRA:-} > "$OUT/$1.log" 2>&1
  python3 "$HERE/evaluate.py" "$OUT/$1.jsonl" "$OUT/$1.json"
}
pids=()
run() {
  [[ -n "${ONLY:-}" && ! "$1" =~ ^($ONLY)- ]] && return 0
  local name="$1"
  shift
  # Chaque rejeu lit tout le bag : on borne le parallélisme pour ne pas saturer la mémoire.
  while (($(jobs -rp | wc -l) >= ${JOBS:-4})); do wait -n; done
  one "${name}_$rep" "$@" &
  pids+=("$!")
}

ALL="[lidar,radar,thermal,camera]"
for rep in $(seq 1 "${4:-1}"); do
  run "1-avant" "[lidar,radar,thermal]" false 0.0 15
  run "2-camera" "$ALL" false 0.0 15
  run "3-boites" "$ALL" true 0.0 15
  run "4-existence" "$ALL" true 0.5 15
  run "5-sans-doppler" "$ALL" true 0.5 0
  run "6-sans-radar" "[lidar,thermal,camera]" true 0.5 0
  # Isole l'apport de l'espace libre comme preuve de mouvement, avec et sans radar.
  run "7-sans-espace-libre" "$ALL" true 0.5 15 false
  run "8-sans-radar-mobiles" "[lidar,thermal,camera]" true 0.5 15
done
for pid in "${pids[@]}"; do wait "$pid"; done
rm -f "$OUT"/*.jsonl
python3 "$HERE/report.py" "$OUT"
