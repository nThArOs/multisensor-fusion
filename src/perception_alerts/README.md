# perception_alerts

Un drone patrouille, détecte des cibles dans les images de sa caméra, les situe au sol et envoie des
alertes à une plateforme web où un humain les valide ou les rejette.

Les deux côtés sont indépendants et ne se parlent qu'en HTTP ([PROTOCOLE.md](PROTOCOLE.md)) :

| Côté | Programme | Rôle |
|---|---|---|
| Drone | `alert_node` (ROS 2) | Détection, position, déduplication, boîte d'envoi sur disque |
| Plateforme | `platform_server` (Python seul, sans ROS) | Conservation, décisions, retours, page web |

La plateforme accepte plusieurs drones (la démo n'en fait voler qu'un).

![Page de l'opérateur : file des alertes, carte, détail d'une alerte](../../docs/images/console.png)

*La page de l'opérateur, ici sur des alertes d'une patrouille simulée rejouée (d'où le bandeau
indiquant qu'aucun drone ne donne de nouvelles). Vue d'ensemble du projet : [README principal](../../README.md).*

## Lancer (Ubuntu 24.04, ROS 2 Jazzy)

```bash
colcon build --packages-select perception_alerts
source install/setup.bash
python3 src/perception_sim/scripts/spawn_targets.py \
  src/perception_sim/worlds/city_world.sdf /tmp/monde.sdf \
  --targets src/perception_alerts/config/targets.yaml --seed 3
ros2 launch perception_alerts patrol.launch.py world:=/tmp/monde.sdf headless:=true
```

Ouvrir ensuite <http://127.0.0.1:8080/>. Les arguments du launch (`model_path`, `tiles`,
`targets_file`, `drone_profile`, `drone_id`, `output_dir`, `web_host`, `web_port`, `platform`,
`platform_url`, `token`, `gnss`, `heading_deg`, `noise_seed`) sont listés par `--show-args`. La page
montre l'état de chaque drone et les alertes sur une carte vue du dessus, avec les rues lues dans le
monde ; un clic sur une vignette ouvre l'image complète, la cible encadrée.

## Drone réel

`ros2 launch perception_alerts real.launch.py` : sans Gazebo ni patrouille, topics et montage en
paramètres. Topics attendus, montage, calibration et synchronisation :
[INSTRUMENTATION.md](INSTRUMENTATION.md).

## Plateforme sur une autre machine

Sur la plateforme (Python 3 seul suffit, depuis ce dossier) :

```bash
export MSF_ALERTS_TOKEN=<un long secret aléatoire>
python3 -m perception_alerts.platform_server --host 0.0.0.0 --port 8080
```

Ses options : `--host`, `--port`, `--output-dir`, `--token`, `--world` (monde SDF pour le fond de
carte). Côté drone, avec la même variable `MSF_ALERTS_TOKEN` :

```bash
ros2 launch perception_alerts patrol.launch.py world:=/tmp/monde.sdf \
  platform:=false platform_url:=http://<adresse>:8080
```

Chaque drone a son `drone_id` et son `state_dir`.

## Capteurs et profil du drone

`config/drone.yaml` dit quelles entrées existent et comment la caméra est montée. Pour désactiver un
capteur, supprimer sa section ou y ajouter `enabled: false`.

| Entrée | | Sans elle |
|---|---|---|
| `camera` | obligatoire | Pas de détection ; l'état passe à `stale` ou `absent` |
| `camera_info` | facultative | Le champ de vision `camera.horizontal_fov` est utilisé ; avec `required: true`, les alertes sont sans position |
| `pose` | facultative | Les alertes sont levées « position inconnue » |
| `rangefinder` | facultative | Le sol est supposé plat à z = 0 |

La même règle s'applique quand la pose cesse d'arriver (`pose.timeout_s`). La page montre l'état de
chaque entrée.

Avec un autre porteur, lancer le nœud seul. Exemple pour le drone d'inspection PX4 :

```bash
ros2 run perception_alerts alert_node --ros-args -p use_sim_time:=true \
  -p drone_profile:=src/perception_alerts/config/drone_inspection.yaml
```

Une `PoseStamped` doit être publiée en QoS fiable ; une odométrie est aussi
acceptée en « best effort ». Une `PoseStamped` de `frame_id` `moving` annonce
un saut : les images prises jusqu'à la pose suivante sont ignorées. La pose et l'image doivent
partager la même horloge.

## Une cible, une alerte

La déduplication se fait à bord.

- Position connue : une observation rejoint l'alerte de même cible à moins de `merge_radius_m`.
- Position inconnue : rien ne permet de distinguer deux objets. Toutes les observations d'une même
  cible forment un épisode, qui dure tant qu'elle est revue avant `unlocated_window_s` (30 s). Il y
  a donc au plus une alerte par cible et par épisode, même si plusieurs objets sont visibles.

Une alerte n'est levée qu'après `min_sightings` images. Ses mises à jour partent au plus toutes les
2 s.

```mermaid
stateDiagram-v2
  state "Candidate (à bord)" as C
  state "Levée, dans la boîte d'envoi" as L
  state "En attente (plateforme)" as P
  state "Validée" as V
  state "Rejetée" as R
  state "Abandonnée" as X

  [*] --> C : première observation
  C --> C : nouvelle image
  C --> L : min_sightings images
  C --> [*] : oubliée
  L --> P : réponse 200
  L --> L : liaison coupée, nouvel essai
  L --> X : message refusé (400, 413, 422) ou boîte pleine
  P --> V : opérateur
  P --> R : opérateur
  V --> [*]
  R --> [*]
  X --> [*]
```

En attente, une alerte reçoit encore les mises à jour du drone. Une candidate est oubliée quand la mémoire bornée est pleine ou, sans position, quand son épisode
expire. Une alerte validée ou rejetée est figée : les messages suivants du drone ne la modifient plus.

## Coupures et pannes

- Plateforme arrêtée ou liaison coupée : les alertes attendent dans `state_dir/outbox/`, même si le
  drone redémarre, et partent au retour (boîte bornée à 500 alertes et 200 Mo).
- Drone qui se tait : la plateforme le signale après 5 s.
- Modèle de détection absent ou inutilisable : le nœud le dit dans son journal et sur la page, et
  reste en vie sans détecter.
- Profil invalide : le nœud s'arrête avec un message, il n'est pas relancé.

## Paramètres de `alert_node`

| Paramètre | Défaut | Rôle |
|---|---|---|
| `drone_id` | `drone1` | Nom du drone vu par la plateforme |
| `platform_url` | `http://127.0.0.1:8080` | Adresse de la plateforme |
| `token` | variable `MSF_ALERTS_TOKEN` | Jeton partagé ; préférer la variable |
| `drone_profile` | `config/drone.yaml` du paquet | Entrées et montage de la caméra |
| `state_dir` | `~/perception_alerts_drone` | Boîte d'envoi et mémoire des alertes levées |
| `targets_file` | `config/targets.yaml` du paquet | Liste des cibles |
| `model_path` | `/opt/msf_ai/yolox_nano.onnx` | Détecteur YOLOX (ONNX) |
| `input_size`, `tiles` | 416, 1 | Entrée du réseau, découpage de l'image |
| `image_topic`, `camera_info_topic`, `pose_topic`, `rangefinder_topic` | vide | Remplacent les topics du profil |
| `max_range_m` | 80 | Au-delà, la détection située est écartée |
| `unlocated_window_s` | 30 | Durée d'un épisode sans position |

Le launch place `state_dir` dans `output_dir/drone_state`.

`patrol_node` : `waypoints` (x0, y0, x1, y1, ...), `speed` (4 m/s), `altitude` (18 m), `pitch`
(0,8 rad), `hold_s` (1 s d'immobilité entre deux sauts), `world_name`, `model_name`.

Publications : `/alerts` (`std_msgs/String`, JSON, une fois par nouvelle alerte) et
`/alerts/annotated` (image).

## Bruit des capteurs

La patrouille publie sur `/drone/pose` la pose que mesureraient les capteurs, et la pose exacte sur
`/drone/pose_truth`.

| Argument | Défaut | Effet |
|---|---|---|
| `gnss` | `standard` | Biais lent + bruit blanc par axe : `standard` 1,5 m + 0,3 m, `rtk` 2 cm + 1 cm, `none` |
| `heading_deg` | 3.0 | Écart-type du biais de cap (tiré une fois par essai), plus 0,5° de bruit ; 0 = cap exact |
| `noise_seed` | 1 | Même graine, mêmes erreurs |

Ces valeurs sont des ordres de grandeur, pas la mesure d'un capteur précis. Altitude et inclinaison
restent exactes.

## Vérifier les positions

```bash
python3 src/perception_sim/scripts/eval_alerts.py /tmp/monde.sdf ~/perception_alerts/alerts.json
```

Les alertes sans position sont comptées à part et ignorées.

## Ajouter une cible

1. Ajouter une entrée dans `config/targets.yaml` avec un nom et un `label` uniques (les clés
   sont commentées dans le fichier ; le bloc `sim` sert à la simulation).
2. Avoir un modèle qui la détecte :
   - modèle COCO (80 classes) : renseigner `coco_classes` ;
   - autre modèle : un fichier `<modèle>.classes.txt` à côté de l'ONNX, un nom de cible par
     ligne, dans l'ordre des classes (le `classes.txt` des jeux de données simulés).
3. Recompiler le paquet, ou passer `targets_file:=...`, puis relancer.

## Retours pour le réentraînement

Chaque décision copie, sur la plateforme, la vignette et son annotation YOLO dans
`feedback/<decision>/<cible>/`. Une alerte validée porte la boîte, avec l'indice de la cible parmi
les cibles actives du drone ; une alerte rejetée a une annotation vide (contre-exemple). Avec
plusieurs drones, ils doivent partager le même `targets.yaml`. Rien n'est réentraîné
automatiquement.

## Limites

- Sol supposé plat (z = 0, ou la hauteur mesurée sous le drone) : un relief fausse la position.
- COCO n'a pas de classe « arbre » : les arbres demandent un modèle entraîné.
- La page et les décisions n'ont pas d'authentification : ouvrir `web_host` au réseau permet à
  quiconque l'atteint de voir les images et de décider. Pas de chiffrement, et un seul jeton pour
  tous les drones.
- Une cible est reconnue par sa position : deux objets plus proches que `merge_radius_m` font une
  seule alerte, et une cible qui se déplace peut en lever plusieurs.
- Deux drones qui voient le même objet lèvent deux alertes.
- La plateforme ne purge ni ne borne ce qu'elle conserve : tout porteur du jeton peut remplir son
  disque.
- À bord, seules les 100 alertes vues le plus récemment gardent leurs images : une plus ancienne
  n'est renvoyée qu'après une meilleure observation, comme après un redémarrage.
- Le drone ne reçoit pas les décisions. Il n'oublie pas ses alertes levées : pour une nouvelle
  scène, changer `output_dir` (launch) ou `state_dir`.
- Après un redémarrage de la plateforme, un drone n'est listé qu'à son premier message.
- `patrol_node` téléporte la caméra par petits sauts : ce n'est pas un modèle de vol.

## Tests

Sans ROS, depuis ce dossier (`numpy`, `opencv`, `pyyaml`) :

```bash
python3 -m unittest discover -s test   # ou : python3 -m pytest test
```

## Détecteur entraîné sur la simulation

`src/perception_sim/scripts/train_yolox.py` réentraîne YOLOX-nano sur les images produites par
`dataset.sh` (voir `scripts/requirements-train.txt`). Mesures sur 500 images simulées jamais vues
(1824 voitures), seuil 0,25 :

| Modèle | Voitures trouvées | Précision | Temps CPU par image |
|---|---|---|---|
| COCO, sans entraînement | 20 % | 93 % | 52 ms |
| Entraîné, entrée 416 | 90 % | 95 % | 45 ms |
| Entraîné, entrée 640 | 93 % | 97 % | 88 ms |

Ces chiffres ne valent que pour le rendu Gazebo et ses quatre modèles de voitures : sur des images
réelles, il faut réentraîner et remesurer. Le modèle n'est pas versionné dans ce dépôt. Pour
l'utiliser, garder le fichier `<modèle>.classes.txt` à côté de l'ONNX et passer `model_path:=...`.
