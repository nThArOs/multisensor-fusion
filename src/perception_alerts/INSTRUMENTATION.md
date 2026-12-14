# Passer sur un drone réel

`launch/real.launch.py` lance le nœud d'alerte avec `config/drone_real.yaml`, sans Gazebo ni
patrouille. Le drone vole par ses propres moyens (pilote, mission PX4) : ce paquet ne le commande
pas. **Rien ici n'a été essayé sur du matériel.**

## Topics à fournir

| Topic (défaut) | Type | Qui publie | Exigences |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | pilote caméra | `rgb8` ou `bgr8`, `stamp` = instant de prise de vue |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | pilote caméra | calibré, même résolution que l'image |
| `/drone/odom` | `nav_msgs/Odometry` | `px4_bridge` ou autre | repère monde ENU, corps FLU, plus de 2 Hz |
| `/drone/rangefinder` | `sensor_msgs/Range` | pilote télémètre | facultatif, `min_range` et `max_range` remplis |

Un autre nom de topic se donne au lancement : `image_topic:=...`, `camera_info_topic:=...`,
`pose_topic:=...`, `rangefinder_topic:=...` (ce dernier suffit à activer le télémètre, avec le
`rangefinder.mount` du profil, même sous `enabled: false`).

Les pilotes `usb_cam` et `v4l2_camera` publient par défaut `/image_raw` et `/camera_info`. Donner
`image_raw` et non `image_rect` : la distorsion de `CameraInfo` est corrigée à bord, elle le serait
deux fois sur une image déjà rectifiée.

## Lancer

```bash
colcon build --packages-select perception_alerts
# Avec px4_bridge : ajouter px4_msgs et drone_inspection (et leurs dépendances).
source install/setup.bash
# Liaison PX4 (port et débit selon le câblage) :
MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600
# Puis le pilote de la caméra, puis :
export MSF_ALERTS_TOKEN=<un long secret aléatoire>
ros2 launch perception_alerts real.launch.py px4_bridge:=true \
  platform_url:=http://<adresse de la plateforme>:8080 model_path:=/chemin/modele.onnx
```

La plateforme tourne normalement au sol (voir [README.md](README.md)) ; `platform:=true` la lance à
bord. Avec `rosdep`, ajouter `--skip-keys "ros_gz_sim ros_gz_bridge"` : la simulation ne sert pas.

`px4_bridge:=true` lance le pont du paquet `drone_inspection` pour la seule odométrie : armement
automatique coupé et consignes envoyées sur des topics que PX4 n'écoute pas. La version de
`px4_msgs` doit correspondre au micrologiciel. Si une autre source publie déjà l'odométrie (MAVROS
par exemple), laisser `px4_bridge:=false` et donner `pose_topic:=...`.

## Montage

Repère du drone : x devant, y à gauche, z en haut, à partir du point dont l'odométrie donne la
position. Dans `config/drone_real.yaml`, mesurer :

- `camera.mount.xyz` : position de l'objectif, en m ;
- `camera.mount.rpy` : roulis, tangage, lacet en radians. Tangage positif vers le bas (0 :
  horizon ; 0,785 : 45 degrés ; 1,571 : à la verticale) ;
- `rangefinder.mount` : de même ; le faisceau est l'axe x du capteur (tangage 1,571 : vers le bas).

Fixer la caméra rigidement : un degré d'erreur à 30 m de distance déplace le point d'environ 0,5 m.
Une nacelle stabilisée n'est pas gérée (le montage est supposé fixe).

Après tout changement, recompiler le paquet ou passer `drone_profile:=<chemin du fichier>`.

## Calibration

Avec l'outil standard de ROS (`sudo apt install ros-jazzy-camera-calibration`), pilote lancé, sur
un damier imprimé et collé à plat (`--size` compte les coins intérieurs, `--square` la case en m) :

```bash
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  --no-service-check image:=/camera/image_raw camera:=/camera
```

Couvrir toute l'image, à plusieurs distances et inclinaisons, puis « Calibrate » et « Save »
(archive `/tmp/calibrationdata.tar.gz`, fichier `ost.yaml`). Donner ce fichier au pilote (souvent le
paramètre `camera_info_url`, `file:///chemin/ost.yaml`). Calibrer à la résolution et à la mise au
point utilisées en vol.

Avec `camera_info.required: true`, tant qu'aucune calibration exploitable n'arrive (absente, à zéro,
autre résolution, modèle de distorsion inconnu), les alertes partent sans position. Modèles gérés :
`plumb_bob`, `rational_polynomial`, `equidistant`.

## Hauteur sol

Sans télémètre, le sol est supposé plat à z = 0, l'origine de l'odométrie : armer et décoller au
sol, à la hauteur de la zone observée. L'altitude barométrique dérive, et la position avec.

Avec télémètre, le sol sous le drone donne z (puis `center_height_m` de la cible s'y ajoute). La
mesure est ignorée si elle sort de `[min_range, max_range]`, si le faisceau est à plus de 45 degrés
de la verticale ou si elle date de plus de `timeout_s` par rapport à l'image ; le calcul revient
alors à z = 0 et la page affiche `rangefinder` en `stale` (`absent` : jamais reçu). Le sol est
supposé le même sous le drone et sous la cible, et un obstacle sous le drone (toit, véhicule) fausse
la mesure.

PX4 publie son télémètre en `px4_msgs/DistanceSensor` : ce paquet ne le convertit pas, il faut un
pilote publiant `sensor_msgs/Range`.

## Synchronisation du temps

L'image, la pose et la distance sont rapprochées par leurs horodatages : ils doivent venir de la
même horloge.

- Tout sur le même ordinateur de bord : horloge système, rien à régler. Sinon, `chrony` entre les
  machines.
- `px4_bridge` date l'odométrie à sa réception, pas à la mesure.
- Le pilote caméra doit dater la prise de vue. Un décalage de 100 ms à 5 m/s fait 0,5 m, davantage
  en rotation. Vérifier avec `ros2 topic delay /camera/image_raw`.
- « Aucune image située depuis 10 s » dans le journal : horloges différentes ou pose absente.

## Vérifier avant de voler

1. `ros2 topic hz` sur chaque topic.
2. Sur la page de la plateforme : `camera`, `camera_info`, `pose` à `ok`, détecteur `ok`.
3. Drone tenu à hauteur connue, une cible posée à une distance mesurée : comparer la position de
   l'alerte. L'écart révèle surtout les erreurs de montage et de cap.

Les positions sont données dans le repère local de PX4 (mètres depuis son origine, x vers l'est, y
vers le nord), pas en latitude et longitude.

## Pistes de capteurs

Ordres de grandeur de mémoire : **prix et caractéristiques non vérifiés**, à contrôler avant achat.

| Besoin | Option | Prix indicatif |
|---|---|---|
| Caméra | USB couleur à obturateur global (capteur AR0234, par exemple) | 60 à 120 € |
| Caméra | Raspberry Pi Global Shutter Camera (pilote libcamera) | environ 60 € |
| Télémètre, moins de 10 m utiles | Benewake TFmini-S | environ 40 € |
| Télémètre, 30 à 40 m | Benewake TF02-Pro | environ 100 € |
| Télémètre, 50 à 100 m | LightWare SF11/C | environ 300 € |
| Ordinateur de bord | Raspberry Pi 5 | environ 100 € |
| Ordinateur de bord | NVIDIA Jetson Orin Nano | 250 à 350 € |

Préférer un obturateur global (pas de déformation en mouvement) et choisir la portée du télémètre
au-dessus de l'altitude de vol, avec de la marge en plein soleil.
