# Fusion multi-capteurs lidar · radar · IR · IMU — C++17 / CUDA / ROS 2

[![CI](https://github.com/nThArOs/multisensor-fusion/actions/workflows/ci.yml/badge.svg)](https://github.com/nThArOs/multisensor-fusion/actions)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue) ![CUDA](https://img.shields.io/badge/CUDA-12-76b900) ![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314e) ![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange) ![License MIT](https://img.shields.io/badge/license-MIT-green)

Chaîne de perception embarquable qui **synchronise**, **calibre** et **fusionne** un lidar 3D, un radar, une caméra optronique infrarouge et une IMU pour **détecter et pister des cibles mobiles**. La chaîne tourne sur une simulation Gazebo Harmonic et est conteneurisée avec CUDA.

- **Cœur C++17 sans ROS** (`perception_core`) : il est testable unitairement et portable sur cible embarquée.
- **Accélération CUDA** du prétraitement lidar et du seuillage infrarouge. Un repli CPU automatique prend le relais sans GPU.
- **Nœuds ROS 2 composables**, exécutés dans un seul process avec une communication intra-process sans copie.
- **Drone d'inspection autonome** (PX4 + Gazebo) : la même charge utile sur un quadrirotor X500 qui cartographie un ouvrage en 3D, évite les obstacles et géolocalise les défauts thermiques sur les façades.
- **Docker multi-stage** (CUDA 12.6 + ROS 2 Jazzy + Gazebo Harmonic) et **CI GitHub Actions** : format, tests, sanitizers, build CUDA, build ROS, image publiée sur GHCR.

---

## Architecture

```mermaid
flowchart LR
  subgraph GZ["Gazebo Harmonic"]
    L[gpu_lidar 32 nappes]
    T[caméra thermique L16]
    I[IMU 200 Hz]
    O[odométrie]
    GT[poses vérité terrain]
  end
  GT --> RS["radar_sim<br/>Pd(SNR), bruit, clutter"]
  L --> LD["lidar_detector<br/>voxel CUDA → sol RANSAC → clusters"]
  T --> TD["thermal_detector<br/>seuil CUDA → blobs → gisement/site"]
  LD --> RB
  RS --> RB
  TD --> RB
  subgraph fusion_tracker
    RB["ReorderBuffer<br/>remise en ordre temporelle"] --> EM["EgoMotion<br/>odom + IMU à t capteur"]
    EM --> MTT["Pisteur multi-cibles<br/>EKF + hongrois"]
  end
  I --> EM
  O --> EM
  MTT --> OUT["/fusion/tracks + RViz"]
  LD -.-> CAL["calibration<br/>ApproximateTime + Umeyama-RANSAC<br/>+ décalage temporel"]
  RS -.-> CAL
  TD -.-> CAL
```

| Module | Ce qu'il fait |
|---|---|
| **Synchronisation** (`sync/`) | Les mesures gardent l'horodatage capteur. Une file de remise en ordre attend les capteurs lents, puis libère les scans dans l'ordre chronologique. La pose du porteur est **interpolée** à l'instant exact de chaque scan (slerp), ou **propagée par intégration gyro** quand l'odométrie est en retard. |
| **Calibration** (`calibration/`) | Extrinsèque lidar ↔ radar **sans mire**, à partir des cibles de la scène : association plus proche voisin mutuel, puis Umeyama + RANSAC, en alternance de type ICP. On peut donc partir d'une estimation au mètre ruban. S'y ajoutent l'estimation du **décalage temporel** entre capteurs (alignement des séries de distance), le modèle sténopé et l'erreur de reprojection. |
| **Lidar** (`lidar/`) | Un kernel CUDA fusionné (transformation + filtres + clé de voxel) suivi d'un voxel grid par `sort_by_key` / `reduce_by_key`, sans hachage ni atomics, avec des buffers device réutilisés. Viennent ensuite le sol ou la surface par RANSAC et un clustering euclidien sur grille de hachage. |
| **Infrarouge** (`thermal/`) | Seuil adaptatif (moyenne + kσ, réduction sur GPU), composantes 8-connexes, centroïde pondéré, puis conversion pixel → gisement/site. |
| **Radar** (`radar/`) | Gazebo n'a pas de radar : il est modélisé à partir de la vérité terrain, avec l'équation radar (SNR en 1/R⁴), une Pd sigmoïde, un bruit sur distance, gisement, site et vitesse radiale, un champ de vue et un clutter poissonnien. |
| **Pistage** (`tracking/`) | Modèle à vitesse constante en 3D, mises à jour **asynchrones** et trois modèles de mesure : cartésien (lidar), polaire + Doppler en EKF (radar), gisement/site seuls en EKF (IR). Association globale par l'**algorithme hongrois** avec fenêtre du χ², mise à jour sous forme de Joseph, cycle de vie tentative → confirmée → supprimée. |

## Résultats

Scénario synthétique reproductible (`fusion_demo`) : un porteur mobile et deux cibles qui se croisent, avec des fausses alarmes radar. Les erreurs sont mesurées en régime établi et moyennées sur 10 tirages.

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

## Démarrage rapide

### 1. Cœur C++ seul (sans ROS, sans GPU)

```bash
sudo apt install cmake libeigen3-dev libgtest-dev
make test         # 60 tests unitaires et d'intégration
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

La calibration en ligne écrit son résultat dans `results/` (`/tmp/calibration_result.yaml` dans le conteneur). Le radar simulé est volontairement monté 12 cm et environ 1,7° à côté de sa position nominale (`config/perception.yaml`), et le nœud de calibration doit retrouver cet écart.

### 3. Développement

```bash
docker compose run --rm dev     # sources montées dans /ws/src
colcon build --cmake-args -DPERCEPTION_WITH_CUDA=ON
```

## Structure

```
src/
├── perception_core/                 # C++17 + CUDA, sans ROS
│   ├── include/perception_core/
│   │   ├── common/                  types, géométrie, données capteurs, backend
│   │   ├── sync/                    TimedBuffer, PoseBuffer, ImuIntegrator, EgoMotion, ReorderBuffer
│   │   ├── calibration/             PinholeCamera, recalage rigide, ExtrinsicCalibrator, décalage temporel
│   │   ├── lidar/                   Preprocessor (CPU/CUDA), GroundSegmenter, EuclideanClusterer, LidarDetector
│   │   ├── thermal/                 ThresholdBackend (CPU/CUDA), HotspotDetector
│   │   ├── radar/                   modèle radar, RadarSimulator
│   │   ├── tracking/                MotionModel, MeasurementModel, assignation, cycle de vie, pisteur
│   │   ├── mapping/                 VoxelMap (occupation 3D, inflation, normales)
│   │   ├── planning/                LocalPlanner (évitement), MissionManager (orbites)
│   │   ├── inspection/              AnomalyMapper (géolocalisation des défauts IR)
│   │   └── gpu/                     disponibilité et fabriques CUDA
│   ├── src/<module>/                implémentations ; src/gpu/cuda/*.cu (kernels, RAII)
│   ├── test/                        un fichier GoogleTest par module + scénario d'intégration
│   └── tools/                       fusion_demo, bench_preprocess, scénario synthétique
├── perception_msgs/                 RadarScan, Detection3DArray, BearingArray, TrackArray
├── perception_ros/                  un .hpp + un .cpp par nœud, conversions, cache de TF
├── perception_sim/                  monde Gazebo, pont ros_gz, configs, launch, RViz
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
- Le modèle est à vitesse constante. Un IMM (CV/CT) améliorerait le suivi des cibles qui manœuvrent.
- Un fouillis radar dense peut créer une piste fantôme passagère. JPDA ou PMBM seraient plus robustes que le GNN.
- La détection IR est un seuillage. Un détecteur appris (TensorRT) pourrait le remplacer à interface constante (`BearingArray`).
- La couche ROS est compilée et testée par la CI. Le scénario Gazebo complet demande un GPU pour le rendu du lidar et des caméras.

## Licence

MIT, voir [LICENSE](LICENSE).
