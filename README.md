# Fusion multi-capteurs lidar · radar · IR · IMU — C++17 / CUDA / ROS 2

[![CI](https://github.com/nThArOs/multisensor-fusion/actions/workflows/ci.yml/badge.svg)](https://github.com/nThArOs/multisensor-fusion/actions)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue) ![CUDA](https://img.shields.io/badge/CUDA-12-76b900) ![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314e) ![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange) ![License MIT](https://img.shields.io/badge/license-MIT-green)

Chaîne de perception embarquable qui **synchronise**, **calibre** et **fusionne** un lidar 3D, un radar, une caméra infrarouge, une caméra couleur orientable et une IMU pour **détecter, reconnaître et pister des véhicules en mouvement**, et les contourner. La chaîne tourne sur une simulation Gazebo Harmonic et est conteneurisée avec CUDA.

- **Cœur C++17 sans ROS** (`perception_core`) : il est testable unitairement et portable sur cible embarquée.
- **Accélération CUDA** du prétraitement lidar et du seuillage infrarouge. Un repli CPU automatique prend le relais sans GPU.
- **Nœuds ROS 2 composables** pour la chaîne de perception, exécutés dans un seul process avec une communication intra-process sans copie.
- **Caméra orientable et détecteur appris** (YOLOX-nano) : le lidar propose, la caméra se tourne pour confirmer.
- **Banc d'évaluation** : un enregistrement rejoué avec différentes combinaisons de capteurs.
- **Drone d'inspection autonome** (PX4 + Gazebo) : la même charge utile sur un quadrirotor X500 qui cartographie un ouvrage en 3D, évite les obstacles et géolocalise les défauts thermiques sur les façades.
- **Docker multi-stage** (CUDA 12.6 + ROS 2 Jazzy + Gazebo Harmonic) et **CI GitHub Actions** : format, tests et sanitizers du cœur, compilation CUDA, compilation et tests ROS, publication de l'image sur GHCR.

---

## La simulation en images

Monde urbain Gazebo Harmonic. En bas, RViz : nuage lidar, pistes publiées et les trois caméras.

![Vue d'ensemble de la ville simulée](docs/images/ville.jpg)

![RViz : nuage lidar, pistes fusionnées et caméras](docs/images/rviz.jpg)

| Caméra couleur embarquée | Caméra thermique (fausses couleurs) |
|---|---|
| ![Caméra couleur](docs/images/camera.jpg) | ![Caméra thermique](docs/images/thermique.jpg) |

## Architecture

```mermaid
flowchart LR
  subgraph GZ["Gazebo Harmonic"]
    L[gpu_lidar 32 nappes]
    T[caméra thermique L16]
    I[IMU 200 Hz]
    CAM[caméra couleur sur tourelle]
    O[odométrie]
    GT[poses vérité terrain]
  end
  GT --> RS["radar_sim<br/>Pd(SNR), bruit, clutter"]
  L --> LD["lidar_detector<br/>voxel CUDA → sol RANSAC → clusters"]
  T --> TD["thermal_detector<br/>seuil CUDA → blobs → gisement/site"]
  LD --> RB
  RS --> RB
  TD --> RB
  LD --> AT["attention<br/>choix de la cible<br/>+ YOLOX-nano"]
  CAM --> AT
  AT -->|pointage| CAM
  AT --> RB
  subgraph fusion_tracker
    RB["ReorderBuffer<br/>remise en ordre temporelle"] --> EM["EgoMotion<br/>odom + IMU à t capteur"]
    EM --> MTT["Pisteur multi-cibles<br/>EKF + hongrois"]
  end
  I --> EM
  O --> EM
  MTT --> OUT["/fusion/tracks + RViz"]
  OUT --> AT
  OUT --> NAV["navigation<br/>évitement réactif"]
  L --> NAV
  O --> LD
  LD -.-> CAL["calibration<br/>ApproximateTime + Umeyama-RANSAC<br/>+ décalage temporel"]
  RS -.-> CAL
  TD -.-> CAL
```

| Module | Ce qu'il fait |
|---|---|
| **Synchronisation** (`sync/`) | Les mesures gardent l'horodatage capteur. Une file de remise en ordre attend les capteurs lents, puis libère les scans dans l'ordre chronologique. La pose du porteur est **interpolée** à l'instant exact de chaque scan (slerp), ou **propagée par intégration gyro** quand l'odométrie est en retard. |
| **Calibration** (`calibration/`) | Extrinsèque lidar ↔ radar **sans mire**, à partir des cibles de la scène : association plus proche voisin mutuel, puis Umeyama + RANSAC, en alternance de type ICP. On peut donc partir d'une estimation au mètre ruban. S'y ajoutent l'estimation du **décalage temporel** entre capteurs (alignement des séries de distance), le modèle sténopé et l'erreur de reprojection. |
| **Lidar** (`lidar/`) | Un kernel CUDA fusionné (transformation + filtres + clé de voxel) suivi d'un voxel grid par `sort_by_key` / `reduce_by_key`, sans hachage ni atomics, avec des buffers device réutilisés. Viennent ensuite le sol ou la surface par RANSAC et un clustering euclidien sur grille de hachage. Avec `fit_box`, le centre d'un véhicule vu partiellement est estimé par ajustement d'un rectangle en L (Zhang et al., 2017) plutôt que par le centroïde des points. Avec `free_space`, une carte d'espace libre 2D en repère monde repère les points apparus là où le lidar voyait à travers juste avant : c'est une preuve de mouvement qui ne dépend pas du radar. |
| **Infrarouge** (`thermal/`) | Seuil adaptatif (moyenne + kσ, réduction sur GPU), composantes 8-connexes, centroïde pondéré, puis conversion pixel → gisement/site. |
| **Caméra orientable** (`navigation/attention`) | La tourelle vise en priorité ce qui est proche, dans l'axe du porteur et en mouvement, et ignore pendant 20 s ce qu'elle vient de vérifier. Un réseau YOLOX-nano (OpenCV DNN, classes voiture, bus, camion) produit des directions avec un score « véhicule ». |
| **Radar** (`radar/`) | Gazebo n'a pas de radar : il est modélisé à partir de la vérité terrain, avec l'équation radar (SNR en 1/R⁴), une Pd sigmoïde, un bruit sur distance, gisement, site et vitesse radiale, un champ de vue et un clutter poissonnien. |
| **Pistage** (`tracking/`) | Modèle à vitesse constante en 3D, mises à jour **asynchrones** et trois modèles de mesure : cartésien (lidar), polaire + Doppler en EKF (radar), gisement/site seuls en EKF (IR). Association globale par l'**algorithme hongrois** avec fenêtre du χ², mise à jour sous forme de Joseph, cycle de vie tentative → confirmée → supprimée. Chaque piste porte une **probabilité d'existence**, qui baisse quand un capteur qui devrait la voir ne la voit pas, et une **probabilité d'être un véhicule** mise à jour par la caméra. Seules les pistes dont le mouvement est prouvé sont publiées (`min_moving_hits`), par le Doppler du radar ou par l'espace libre du lidar (au moins 50 % de points neufs, `min_moving_fraction`), et observé sur 15 mesures. Une piste presque immobile sans preuve depuis 4 s n'est plus publiée (`motion_timeout`). |
| **Évitement** (`navigation/obstacle_avoider`) | Évitement réactif à partir du nuage lidar brut et des pistes, avec suivi de l'axe de la rue. Ce n'est pas un planificateur. |

## Résultats

### Scénario synthétique (sans ROS)

Scénario reproductible (`fusion_demo`) : un porteur mobile et deux cibles qui se croisent, avec des fausses alarmes radar. Les erreurs sont mesurées en régime établi et moyennées sur 10 tirages.

| Capteurs | RMSE position | RMSE vitesse | Changements d'ID |
|---|---:|---:|---:|
| radar seul | 0,232 m | 0,342 m/s | 0 |
| lidar seul | 0,147 m | 0,400 m/s | 0 |
| radar + caméra IR | 0,052 m | 0,198 m/s | 0 |
| lidar + radar | 0,114 m | 0,292 m/s | 0 |
| **lidar + radar + caméra IR** | **0,042 m** | **0,194 m/s** | **0** |

La caméra IR, très précise en angle, et le radar, précis en distance et en vitesse radiale, se complètent : leur fusion divise l'erreur de position par 5 environ par rapport au radar seul.

Pour comparer le prétraitement lidar CPU et CUDA sur ta machine :

```bash
make bench        # 131 072 points/scan, voxel 0,20 m
```

## Drone d'inspection (PX4 + Gazebo)

![Vol d'inspection simulé](docs/inspection_flight.png)

Le drone décolle, contourne un arbre, fait deux orbites autour du bâtiment (à 4 m puis 8 m) en évitant le pylône, puis revient se poser. En vol, il construit une carte 3D et repère les points chauds sur les façades.

| Module | Ce qu'il fait |
|---|---|
| **Cartographie** (`mapping/`) | Carte d'occupation 3D en log-odds alimentée par le lidar (espace libre par lancer de rayon Amanatides-Woo) et par le radar (retours seuls). Inflation incrémentale pour la marge de sécurité, distance au plus proche obstacle, normales de surface par ACP. |
| **Évitement** (`planning/`) | Planificateur local réactif de type VFH 3D : échantillonnage de directions, distance libre dans la carte gonflée, score progrès / dégagement / continuité, freinage proportionnel à l'espace libre. En mode dégagement, seules les directions qui éloignent des obstacles sont admises. |
| **Mission** (`planning/`) | Orbites d'inspection autour de l'ouvrage, caméra tournée vers la façade, avec temps d'arrêt par point de passage. |
| **Défauts thermiques** (`inspection/`) | Chaque détection IR est projetée dans la carte par lancer de rayon. Elle n'est retenue que si le rayon arrive par de l'espace connu libre, sur une surface plane, sous une incidence ≤ 60°. Fusion des vues, confirmation après 3 observations. |
| **Pont PX4** (`drone_inspection`) | Odométrie PX4 NED/FRD → ROS ENU/FLU + TF, consignes de vitesse en mode offboard via uXRCE-DDS, séquence d'armement recommandée par PX4, atterrissage en fin de mission. |

**Vol simulé en boucle fermée** (`inspection_sim`, sans ROS) : mission bouclée en 113 s pour 163 m parcourus, distance minimale aux obstacles 1,00 m (marge de sécurité respectée), **4 défauts sur 4 retrouvés, erreur moyenne 0,10 m, 0 fausse alarme**.

```bash
make inspection   # ou : build/core/inspection_sim vol.csv  (trajectoire en CSV)
```

**Simulation complète** (Ubuntu 24.04 ou WSL2, GPU quelconque, AMD compris) :

```bash
scripts/setup_wsl_ubuntu.sh   # ROS 2 Jazzy + Gazebo Harmonic + build
scripts/setup_px4.sh          # PX4 v1.16 SITL + agent XRCE-DDS + px4_msgs
scripts/run_inspection.sh     # Gazebo + PX4 + navigation + RViz (lidar, radar, IR, carte 3D)
```

Sous Windows : `scripts\windows\INSTALLER_GAZEBO.bat`, puis `INSTALLER_PX4.bat`, puis `LANCER_DRONE.bat`. Le rapport d'inspection est écrit dans `/tmp/inspection_report.yaml`.

## Alertes et validation humaine

Le paquet [perception_alerts](src/perception_alerts/README.md) est un démonstrateur : un drone
patrouille au-dessus de voitures placées au hasard, les détecte dans sa caméra, estime leur position
avec un GNSS et un cap bruités, et les signale sur une page web où un opérateur les valide quand il
veut, sans arrêter le vol. Les cibles (voiture, arbre, personne) sont déclarées dans un seul fichier
`targets.yaml`.

## Démarrage rapide

### 1. Cœur C++ seul (sans ROS, sans GPU)

```bash
sudo apt install cmake libeigen3-dev libgtest-dev
make test         # tests unitaires et d'intégration
make demo         # tableau ci-dessus
```

### 2. Démo complète dans Docker (GPU NVIDIA)

Prérequis : Docker, [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html), un pilote NVIDIA.

```bash
docker compose build
xhost +local:docker
docker compose up demo          # Gazebo + RViz : nuage lidar, image IR, pistes
# ou, sans affichage :
docker compose up headless
```

L'image contient la démo de fusion et `perception_alerts`, mais pas `drone_inspection` (PX4 et `px4_msgs` n'y sont pas installés).

> `perception_ros` a besoin d'OpenCV (`libopencv-dev`, module `dnn`) ; `rosdep` l'installe avec les autres dépendances.

La calibration en ligne écrit son résultat dans `results/` (`/tmp/results/calibration_result.yaml` dans le conteneur). Le radar simulé est volontairement monté 12 cm et environ 1,7° à côté de sa position nominale (`config/perception.yaml`), et le nœud de calibration doit retrouver cet écart.

### 3. Développement

```bash
docker compose run --rm dev     # sources montées dans /ws/src
colcon build --merge-install --packages-skip drone_inspection --cmake-args -DPERCEPTION_WITH_CUDA=ON
```

## Mondes simulés et évitement

| Monde | Contenu |
|---|---|
| `fusion_world.sdf` (défaut) | scène dégagée, trois cibles mobiles et trois réflecteurs de calibration |
| `city_world.sdf` | rue avec bâtiments, arbres, lampadaires, véhicules garés et mobiles, réflecteurs |
| `walls_world.sdf` | parcours en chicanes entre des murs, sans réflecteurs |

```bash
ros2 launch perception_sim demo.launch.py world:=city_world.sdf autonomous:=true calibrate:=false
```

- `autonomous:=true` confie le porteur à l'évitement et active la caméra orientable.
- Le détecteur visuel attend le modèle [YOLOX-nano ONNX](https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx) (Apache 2.0) dans `/opt/msf_ai/yolox_nano.onnx` (paramètre `model_path` du nœud `attention`). Il n'est pas versionné.
- Les mondes urbains téléchargent leurs modèles depuis [Gazebo Fuel](https://app.gazebosim.org/fuel) au premier lancement (connexion nécessaire).
- Sous WSL2 (Windows), `export GALLIUM_DRIVER=d3d12` fait rendre Gazebo par la carte graphique.

## Banc d'évaluation

`src/perception_sim/scripts/` enregistre les données des capteurs une fois, puis les rejoue avec plusieurs configurations de fusion et les compare à la vérité terrain.

```bash
cd src/perception_sim/scripts
WS=/chemin/du/workspace bash benchmark.sh record ~/bag_ville city_world.sdf 60
WS=/chemin/du/workspace bash benchmark.sh replay ~/bag_ville ~/res_ville
```

- **Rejeu déterministe** : `offline_replay` fait passer le bag dans la détection lidar et la fusion, dans un seul fil et à l'horloge du bag. Deux rejeux donnent le même résultat, au bit près.
- **Visibilité** : une voiture que le lidar ne voit pas (moins de 3 points) n'est comptée ni comme manquée ni, si elle est suivie, comme fausse piste.
- **Retard de la chaîne** : à chaque instant noté, on prend la dernière piste publiée à cet instant et on l'extrapole.
- **Défauts embarqués** : `STRESS="--latency 0.05 --jitter 0.1 --drop 0.2 --skew"` retarde ou perd des messages et déforme le nuage comme un lidar tournant en mouvement.

`report.py` donne pour chaque configuration le GOSPA, les objets manqués, les fausses pistes, l'erreur, le NEES médian (1,39 attendu si la covariance est juste), la reconnaissance des véhicules et les changements d'identité.

### Résultats (simulation)

Voitures seules, moyenne sur six trajets (ville et murs, dont deux avec un trafic différent) enregistrés après le choix des réglages. GOSPA en mètres, plus bas est meilleur.

| Configuration | GOSPA | Manquées | Fausses pistes par image | NEES |
|---|---|---|---|---|
| Réglage précédent | 2,43 | 32 % | 0,52 | 9,5 |
| **Réglage actuel** | **1,72** | **29 %** | **0,25** | **5,6** |
| Sans espace libre (Doppler seul) | 1,83 | 45 % | 0,11 | 9,4 |
| Sans radar | 1,95 | 41 % | 0,20 | 2,6 |

| Défaut injecté (réglage actuel) | GOSPA | Manquées | Fausses pistes par image |
|---|---|---|---|
| Retard de 50 à 150 ms | 1,72 | 30 % | 0,24 |
| 20 % de messages capteurs perdus | 1,69 | 31 % | 0,19 |
| Balayage lidar en mouvement, non corrigé | 4,79 | 28 % | 2,38 |
| Balayage lidar, corrigé (`deskew_period: 0.1`) | 1,87 | 31 % | 0,31 |

La correction du balayage est désactivée par défaut, car le nuage Gazebo est instantané. **Sur un vrai lidar tournant, il faut l'activer** : sans elle, la rotation du porteur fait paraître le décor mobile.

À lire avec prudence : quatre des six trajets suivent les mêmes parcours que ceux du réglage, et tout est simulé, sans comparaison avec des données réelles. La trajectoire et le pointage de la caméra restent ceux de la chaîne complète qui a enregistré les données. Le radar est simulé à partir de la vérité terrain : le décor vu par le lidar le masque, mais sans réflexions multiples.

## Réentraîner le détecteur

Les scripts de `src/perception_sim/scripts/` produisent un jeu d'images annotées en simulation,
réentraînent YOLOX-nano à partir des poids COCO et mesurent le résultat. Les cibles viennent de
`perception_alerts/config/targets.yaml`.

```bash
S=src/perception_sim/scripts
WS=/chemin/du/workspace bash $S/dataset.sh ~/jeu_train 0 200   # dossier, première graine, scènes
WS=/chemin/du/workspace bash $S/dataset.sh ~/jeu_val 1000 30   # graines distinctes
python3 -m venv ~/venv_train && ~/venv_train/bin/pip install -r scripts/requirements-train.txt
git clone --branch 0.3.0 https://github.com/Megvii-BaseDetection/YOLOX.git ~/YOLOX
~/venv_train/bin/python $S/train_yolox.py ~/jeu_train ~/jeu_val \
  --yolox ~/YOLOX --weights yolox_nano.pth --out ~/modele
~/venv_train/bin/python $S/eval_detector.py ~/jeu_val ~/modele/yolox_nano_sim_416.onnx
```

`dataset.sh` demande un workspace ROS compilé et Gazebo. L'entraînement ne demande pas ROS ; il
tourne sur CPU avec les paquets de `scripts/requirements-train.txt` (GPU : installer la version de
torch correspondante). Les poids `yolox_nano.pth` sont ceux publiés avec
[YOLOX](https://github.com/Megvii-BaseDetection/YOLOX) et ne sont pas versionnés. Le modèle produit
s'utilise avec `model_path:=...` ; il n'a été entraîné que sur des images simulées, et demandera des
images réelles pour un vrai drone.

## Structure

```
src/
├── perception_core/                 # C++17 + CUDA, sans ROS
│   ├── include/perception_core/
│   │   ├── common/                  types, géométrie, données capteurs, backend
│   │   ├── sync/                    TimedBuffer, PoseBuffer, ImuIntegrator, EgoMotion, ReorderBuffer
│   │   ├── calibration/             PinholeCamera, recalage rigide, ExtrinsicCalibrator, décalage temporel
│   │   ├── lidar/                   Preprocessor (CPU/CUDA), GroundSegmenter, EuclideanClusterer, FreeSpaceMap, SweepMotion, LidarDetector
│   │   ├── thermal/                 ThresholdBackend (CPU/CUDA), HotspotDetector
│   │   ├── radar/                   modèle radar, RadarSimulator
│   │   ├── tracking/                MotionModel, MeasurementModel, assignation, cycle de vie, pisteur
│   │   ├── navigation/              évitement d'obstacles, choix de ce que la caméra regarde
│   │   ├── mapping/                 VoxelMap (occupation 3D, inflation, normales)
│   │   ├── planning/                LocalPlanner (évitement), MissionManager (orbites)
│   │   ├── inspection/              AnomalyMapper (géolocalisation des défauts IR)
│   │   └── gpu/                     disponibilité et fabriques CUDA
│   ├── src/<module>/                implémentations ; src/gpu/cuda/*.cu (kernels, RAII)
│   ├── test/                        un fichier GoogleTest par module + scénario d'intégration
│   └── tools/                       fusion_demo, bench_preprocess, scénario synthétique
├── perception_msgs/                 RadarScan, Detection3DArray, BearingArray, TrackArray
├── perception_ros/                  un .hpp + un .cpp par nœud, conversions, cache de TF
├── perception_sim/                  mondes Gazebo, pont ros_gz, configs, launch, RViz, banc d'évaluation
├── perception_alerts/               détection de cibles, alertes, page de validation (Python)
└── drone_inspection/                pont PX4, navigation, modèle X500 équipé, site d'inspection, launch
scripts/                             installation WSL/PX4 et lanceurs (.sh et .bat Windows)
docs/architecture.md                 modules, dépendances, design patterns, conventions
docker/                              Dockerfile multi-stage, script d'installation ROS
```

L'architecture et les design patterns (Strategy, Factory, Facade, Visitor, Policy, RAII) sont détaillés dans [docs/architecture.md](docs/architecture.md).

## Choix techniques

- **Cœur indépendant de ROS** : les algorithmes se testent en millisecondes, sans simulateur, et se réutilisent tels quels hors ROS (autre middleware, cible bare-metal).
- **Voxel grid GPU par tri** plutôt que par table de hachage : le résultat est déterministe et identique au CPU (vérifié par `CudaMatchesCpu` sur machine GPU), sans contention d'atomics.
- **Horodatage capteur et remise en ordre** plutôt qu'une synchronisation stricte des messages : la fusion reste correcte avec des capteurs à fréquences et latences différentes. `message_filters::ApproximateTime` est réservé à la calibration, où l'on veut des paires simultanées.
- **Composants ROS 2** dans un `component_container_mt` : les nuages de points ne sont ni sérialisés ni copiés entre nœuds.

## Limites connues et pistes

- Le clustering lidar reste sur CPU. Il s'exécute sur le nuage déjà sous-échantillonné, mais pourrait passer sur GPU (union-find).
- La carte d'espace libre est en 2D, suppose un sol plat (z = 0 sous le porteur) et ne voit pas un mobile plus lent qu'environ une cellule par fenêtre, ni un mobile apparu dans une zone jamais observée. La carte couvre 400 m centrés sur le point de départ.
- Exiger 15 mesures de mouvement retarde l'apparition d'une nouvelle piste d'environ une seconde. Un véhicule qui s'arrête disparaît des pistes publiées au bout de 4 s.
- Le radar simulé modélise les occultations (cibles, et décor vu par le lidar) et l'étendue des cibles de façon grossière, sans réflexions multiples ni fluctuation d'écho.
- Les probabilités de détection des capteurs sont des valeurs choisies, pas mesurées.
- L'évitement est réactif : il contourne des obstacles isolés mais ne garantit pas la sortie d'un parcours de murs.
- Le modèle est à vitesse constante. Un IMM (CV/CT) améliorerait le suivi des cibles qui manœuvrent.
- Un fouillis radar dense peut créer une piste fantôme passagère. JPDA ou PMBM seraient plus robustes que le GNN.
- La détection IR est un seuillage. Un détecteur appris pourrait le remplacer à interface constante (`BearingArray`).
- La CI teste le cœur C++, puis lance `colcon test`, qui couvre les paquets ROS ayant des tests (`perception_ros`, `perception_alerts`). Les nœuds de `drone_inspection` sont seulement compilés, et aucun scénario Gazebo n'y tourne (il faut un GPU pour le rendu du lidar et des caméras).
- Rien n'a été essayé sur un drone ni avec des capteurs réels.

## Licence

MIT, voir [LICENSE](LICENSE).

Modèles 3D chargés depuis Gazebo Fuel par les mondes urbains, publiés par OpenRobotics. Le drone [X3 UAV](https://app.gazebosim.org/OpenRobotics/fuel/models/X3%20UAV) est sous licence CC BY 4.0.
