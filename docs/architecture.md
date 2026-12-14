# Architecture logicielle

## Principes

1. **Cœur indépendant du middleware.** `perception_core` ne connaît ni ROS ni Gazebo. Tous les algorithmes se testent en millisecondes et se réutilisent tels quels sur une autre cible (autre middleware, bare-metal).
2. **Un module = un dossier = un namespace.** Les en-têtes publics sont dans `include/perception_core/<module>/`, les implémentations dans `src/<module>/`.
3. **Les nœuds ROS sont de fines couches d'adaptation.** Ils lisent les paramètres, convertissent les messages (`conversions.hpp`) et délèguent au cœur.
4. **CUDA reste confiné aux fichiers `.cu`.** Aucun en-tête public n'inclut `cuda_runtime.h`. Sans CUDA, un *stub* est compilé et tout bascule sur le CPU.

## Paquets

Les flèches vont du paquet vers ce dont il dépend.

```mermaid
flowchart TD
  sim["perception_sim<br/>mondes, launch, scripts"] --> ros["perception_ros<br/>nœuds de perception"]
  ros --> core["perception_core<br/>C++17, sans ROS"]
  ros --> msgs["perception_msgs"]
  insp["drone_inspection<br/>pont PX4, navigation"] --> core
  insp --> msgs
  insp -. à l'exécution .-> ros
  alerts["perception_alerts<br/>Python"]
  sim -. "scripts : targets.yaml, détecteur" .-> alerts
```

`perception_alerts` ne dépend ni du cœur C++ ni de la fusion. Son côté drone est un nœud ROS 2, sa
plateforme un programme Python sans ROS ; les deux se parlent en HTTP
([PROTOCOLE.md](../src/perception_alerts/PROTOCOLE.md), détails dans son
[README](../src/perception_alerts/README.md)).

## Modules de `perception_core`

| Module (namespace) | Rôle | Principaux types |
|---|---|---|
| `common` (`perception`) | Alias Eigen, conventions angulaires, données capteurs | `Pose`, `PointXYZI`, `RadarDetection`, `ComputeBackend` |
| `sync` (`perception::sync`) | Synchronisation temporelle | `TimedBuffer<T>`, `PoseBuffer`, `ImuIntegrator`, `EgoMotion`, `ReorderBuffer<T>` |
| `calibration` (`perception::calib`) | Caméra, recalage rigide, extrinsèques, décalage temporel | `PinholeCamera`, `fitRigidRansac`, `ExtrinsicCalibrator`, `estimateTimeOffset` |
| `lidar` (`perception::lidar`) | Prétraitement, sol, clustering, espace libre | `PointCloudPreprocessor`, `GroundSegmenter`, `EuclideanClusterer`, `FreeSpaceMap`, `SweepMotion`, `LidarDetector` |
| `thermal` (`perception::thermal`) | Points chauds infrarouges | `ThresholdBackend`, `HotspotDetector` |
| `radar` (`perception::radar`) | Modèle physique et simulateur | `RadarParams`, `idealMeasurement`, `RadarSimulator` |
| `tracking` (`perception::tracking`) | Pistage multi-cibles | `MotionModel`, `MeasurementModel`, `TrackLifecycle`, `MultiTargetTracker` |
| `navigation` (`perception::nav`) | Évitement réactif et choix du point à observer | `ObstacleAvoider`, `AttentionSelector` |
| `mapping` (`perception::mapping`) | Carte d'occupation 3D | `VoxelMap` |
| `planning` (`perception::planning`) | Évitement et mission d'inspection | `LocalPlanner`, `MissionManager` |
| `inspection` (`perception::inspection`) | Géolocalisation des défauts IR | `AnomalyMapper` |
| `gpu` (`perception::gpu`) | Backends CUDA | `isAvailable()`, `makeCudaPreprocessor()`, `DeviceBuffer<T>` |

Dépendances, toujours vers le bas, sans cycle :

```mermaid
flowchart TD
  tracking --> common
  sync --> common
  calibration --> sync
  calibration --> common
  lidar --> common
  thermal --> calibration
  radar --> common
  navigation --> common
  mapping --> common
  mapping --> lidar
  planning --> mapping
  inspection --> mapping
  lidar -. fabrique .-> gpu
  thermal -. fabrique .-> gpu
  gpu --> lidar
  gpu --> thermal
```

`lidar` et `thermal` n'appellent `gpu` que dans leurs fabriques (`.cpp`). Les en-têtes publics restent découplés.

## Design patterns

| Pattern | Où | Pourquoi |
|---|---|---|
| **Strategy** | `lidar::PointCloudPreprocessor` (CPU / CUDA), `thermal::ThresholdBackend` (CPU / CUDA) | Même contrat et même sortie, quel que soit le matériel. Les tests comparent les deux implémentations. |
| **Strategy** | `tracking::MotionModel` (`ConstantVelocityModel`) | Le pisteur ne dépend pas du modèle cinématique : un IMM ou un modèle à virage constant peut s'injecter dans le constructeur. |
| **Strategy + Visitor** | `tracking::MeasurementModel`, `makeMeasurementModel()` via `std::visit` | Chaque capteur apporte sa linéarisation h(x) et son initialisation. Ajouter un capteur ne touche ni l'association ni le filtre. |
| **Factory** | `lidar::makePreprocessor`, `thermal::makeThresholdBackend`, `gpu::makeCuda*` | Choix du backend à l'exécution (`auto` / `cpu` / `cuda`), avec repli automatique. |
| **Facade** | `lidar::LidarDetector` | Un seul appel `detect()` pour prétraitement → sol → clustering. Chaque étage reste testable seul. |
| **Policy** | `tracking::TrackLifecycle` | Les règles de confirmation et de suppression sont séparées du filtrage et ajustables sans toucher au pisteur. |
| **RAII** | `gpu::DeviceBuffer<T>`, `gpu::CudaStream` | Aucune fuite mémoire GPU, et aucune réallocation en régime établi (`reserve` croissant). |
| **Template Method léger** | `sync::TimedBuffer<T>::interpolate(t, lerp)` | Une seule logique d'encadrement temporel pour les poses, les vitesses et les gyros. |
| **Cache** | `perception_ros::StaticTfCache` | Les extrinsèques statiques sont recherchées une fois, pas à chaque message. |
| **Component** (ROS 2) | tous les nœuds `perception_ros` | Composition dans un seul process, avec communication intra-process sans copie. |

## Flux de données (exécution)

```mermaid
sequenceDiagram
  participant L as lidar_detector
  participant R as radar_sim
  participant T as thermal_detector
  participant F as fusion_tracker
  participant A as attention
  participant N as navigation
  Note over L: carte d'espace libre (pose lue sur ego/odom)
  L->>F: Detection3DArray (stamp capteur, moving_fraction)
  R->>F: RadarScan (stamp capteur)
  T->>F: BearingArray (stamp capteur)
  Note over F: ReorderBuffer : attente de latency_window
  F->>F: EgoMotion.poseAt(stamp) (odométrie + IMU)
  F->>F: Measurement (Visitor par type de message)
  F->>F: MultiTargetTracker.processScan(stamp, …)
  F-->>RViz: TrackArray + MarkerArray
  L->>A: Detection3DArray
  F->>A: TrackArray
  A->>F: BearingArray (turret/detections)
  F->>N: TrackArray
  Note right of N: lit le nuage brut lidar/points
```

`attention` et `navigation` ne sont lancés qu'avec `autonomous:=true`, hors du conteneur de composants. La tourelle n'est pas dans TF en dynamique : `attention` exprime ses directions dans le repère fixe `turret_base`, en ajoutant l'angle de pan interpolé à la date de l'image.

## Conventions de code

- C++17, style Google (`.clang-format`), 100 colonnes.
- En-têtes : `#pragma once`, bloc `/// @file` + `@brief` en tête, puis Doxygen sur l'API publique uniquement.
- Les commentaires disent **pourquoi**, pas ce que le code dit déjà.
- Repères nommés explicitement : `world_T_base` transforme un point de `base` vers `world`.
- Unités SI dans les noms ou les commentaires (`_s`, `_m2`, `_db`, `rad`).

## Drone d'inspection

```
lidar ─┐                       ┌─> LocalPlanner ──> cmd_vel ──> px4_bridge ──> PX4 (offboard)
radar ─┴─> VoxelMap (odom) ────┤        ^                                         │
                               │   MissionManager (orbites)                       │
IR ──> HotspotDetector ──> AnomalyMapper (raycast dans la carte) ──> rapport     │
                                                                                  │
EgoMotion <── drone/odom (ENU/FLU) <── px4_bridge <── VehicleOdometry (NED/FRD) <─┘
```

- `mapping`, `planning` et `inspection` sont dans `perception_core` : pas de ROS, testés
  unitairement et en boucle fermée (`inspection_flight_test`).
- `drone_inspection` ne fait que de l'adaptation : conventions de repères PX4, QoS
  « best effort », extrinsèques lues une fois dans TF, horodatage capteur -> pose (EgoMotion).
- Les conventions NED/FRD <-> ENU/FLU sont centralisées dans `common/frames.hpp`
  (testées dans `frames_test`).

## Diagrammes UML

Ces diagrammes reprennent les noms du code. Les classes ne montrent que les membres et méthodes utiles
à la lecture. `..|>` : réalisation d'une interface ; losange plein : composition ; losange vide :
agrégation ; flèche pointillée : dépendance.

### Classes : détection lidar

```mermaid
classDiagram
  direction LR
  class LidarDetector {
    +detect(cloud_sensor, out_T_sensor, world_T_out, stamp) vector~LidarDetection~
    +lastStats() LidarDetectorStats
    +backend() string
  }
  class PointCloudPreprocessor {
    <<interface>>
    +process(cloud_sensor, out_T_sensor) vector~PointXYZI~
    +backend() string
  }
  class GroundSegmenter {
    +segment(points) GroundSegmentation
  }
  class EuclideanClusterer {
    +cluster(points, novelty) vector~LidarDetection~
  }
  class FreeSpaceMap {
    +integrate(points, obstacles, sensor, world_T_base, stamp)
    +judge(point, world_T_base, stamp) Novelty
  }
  class LidarDetection

  LidarDetector *-- "1" PointCloudPreprocessor : preprocessor_
  LidarDetector *-- "1" GroundSegmenter : ground_
  LidarDetector *-- "1" EuclideanClusterer : clusterer_
  LidarDetector *-- "0..1" FreeSpaceMap : free_space_
  LidarDetector ..> LidarDetection : produit
```

`LidarDetector` enchaîne prétraitement, retrait du sol et regroupement. La carte d'espace libre,
facultative, sert à prouver qu'un objet bouge.

### Classes : détection infrarouge et radar

```mermaid
classDiagram
  direction LR
  class HotspotDetector {
    +detect(image, width, height) vector~BearingDetection~
    +backend() string
  }
  class ThresholdBackend {
    <<interface>>
    +apply(image, num_pixels, sigma_k, min_abs, mask_out) float
    +name() string
  }
  class PinholeCamera {
    +project(point_body) optional~Vec2~
    +bearing(pixel) Vec3
  }
  class RadarSimulator {
    +scan(world_T_radar, radar_velocity, targets, add_noise) vector~RadarDetection~
    +setSceneRange(range)
  }
  class BearingDetection
  class RadarParams
  class SimTarget
  class RadarDetection

  HotspotDetector *-- "1" ThresholdBackend : threshold_
  HotspotDetector *-- "1" PinholeCamera : camera_
  HotspotDetector ..> BearingDetection : produit
  RadarSimulator *-- "1" RadarParams : params_
  RadarSimulator ..> SimTarget : lit
  RadarSimulator ..> RadarDetection : produit
```

La détection infrarouge ne donne qu'une direction. Le radar est simulé à partir de la vérité
terrain.

### Classes : backends de calcul et repli CPU

```mermaid
classDiagram
  direction TB
  class PointCloudPreprocessor {
    <<interface>>
    +process(cloud_sensor, out_T_sensor) vector~PointXYZI~
    +backend() string
  }
  class ThresholdBackend {
    <<interface>>
    +apply(image, num_pixels, sigma_k, min_abs, mask_out) float
    +name() string
  }
  class CpuPreprocessor
  class FallbackPreprocessor
  class CudaPreprocessor {
    <<fichier .cu>>
  }
  class CpuThresholdBackend
  class FallbackThreshold
  class CudaThresholdBackend {
    <<fichier .cu>>
  }
  class gpu {
    <<utility>>
    +isAvailable() bool
    +makeCudaPreprocessor(params) unique_ptr~PointCloudPreprocessor~
    +makeCudaThresholdBackend() unique_ptr~ThresholdBackend~
  }

  CpuPreprocessor ..|> PointCloudPreprocessor
  CudaPreprocessor ..|> PointCloudPreprocessor
  FallbackPreprocessor ..|> PointCloudPreprocessor
  FallbackPreprocessor *-- "0..1" PointCloudPreprocessor : primary_
  FallbackPreprocessor *-- "1" PointCloudPreprocessor : fallback_
  CpuThresholdBackend ..|> ThresholdBackend
  CudaThresholdBackend ..|> ThresholdBackend
  FallbackThreshold ..|> ThresholdBackend
  FallbackThreshold *-- "0..1" ThresholdBackend : primary_
  FallbackThreshold *-- "1" ThresholdBackend : fallback_
  gpu ..> FallbackPreprocessor : crée
  gpu ..> FallbackThreshold : crée
  gpu ..> CudaPreprocessor : crée
  gpu ..> CudaThresholdBackend : crée
```

`makePreprocessor` et `makeThresholdBackend` rendent le backend CPU ou, avec un GPU et sauf demande
`cpu`, un `Fallback*` qui abandonne à la première exception son `primary_` CUDA (nul si
l'initialisation échoue). Les chemins CUDA sont compilés par la CI mais n'ont jamais été exécutés.

### Classes : synchronisation

```mermaid
classDiagram
  direction TB
  class EgoMotion {
    +addOdometry(t, world_T_base, velocity_world)
    +addImu(sample)
    +poseAt(t) optional~Pose~
    +velocityAt(t) optional~Vec3~
    +sensorVelocityAt(t, base_T_sensor) optional~Vec3~
  }
  class PoseBuffer {
    +push(t, pose)
    +at(t) optional~Pose~
  }
  class ImuIntegrator {
    +push(sample)
    +deltaRotation(ta, tb) optional~Quaterniond~
  }
  class TimedBuffer~T~ {
    +push(t, value)
    +bracket(t)
    +interpolate(t, lerp) optional~T~
  }
  class ReorderBuffer~T~ {
    +push(stamp, value) bool
    +observeClock(now) bool
    +popReady(now)
  }
  class SensorMonitor {
    +markUsed(now)
    +health(now, timeout_s) SensorHealth
  }

  EgoMotion *-- "1" PoseBuffer : poses_
  EgoMotion *-- "1" ImuIntegrator : imu_
  EgoMotion *-- "1" TimedBuffer : velocities_
  PoseBuffer *-- "1" TimedBuffer : buffer_
  ImuIntegrator *-- "1" TimedBuffer : buffer_
```

`EgoMotion` donne la pose du porteur à la date de chaque mesure. `ReorderBuffer` et `SensorMonitor`
n'ont pas de lien avec lui dans le cœur : c'est le nœud `fusion_tracker` qui les assemble.

### Classes : pistage

```mermaid
classDiagram
  direction LR
  class MultiTargetTracker {
    +processScan(stamp, scan, coverage)
    +prune(now)
    +reset()
    +tracksAt(t, confirmed_only) vector~Track~
    +tracks() vector~Track~
  }
  class MotionModel {
    <<interface>>
    +predict(x, P, dt)
  }
  class ConstantVelocityModel
  class TrackLifecycle {
    +onUpdate(track)
    +shouldDelete(track, now) bool
  }
  class Track {
    +int id
    +StateVec x
    +StateCov P
    +TrackStatus status
    +double existence
    +double vehicle_probability
  }

  MultiTargetTracker o-- "1" MotionModel : motion_ (partagé)
  MultiTargetTracker *-- "1" TrackLifecycle : lifecycle_
  MultiTargetTracker *-- "0..*" Track : tracks_
  MultiTargetTracker ..> ConstantVelocityModel : par défaut
  ConstantVelocityModel ..|> MotionModel
  TrackLifecycle ..> Track
```

Le mouvement et les règles de vie des pistes sont sortis du pisteur. Il crée un
`ConstantVelocityModel` si on ne lui fournit pas de `MotionModel`.

### Classes : mesures du pisteur

```mermaid
classDiagram
  direction LR
  class MultiTargetTracker {
    +processScan(stamp, scan, coverage)
  }
  class Measurement {
    +Time stamp
    +int sensor_id
    +MeasurementData data
  }
  class CartesianMeasurement
  class RadarMeasurement
  class BearingMeasurement
  class MeasurementModel {
    <<interface>>
    +linearize(x) Linearization
    +initialState(velocity_sigma) optional~InitialState~
  }
  class CartesianModel
  class RadarSphericalModel
  class BearingModel

  MultiTargetTracker ..> Measurement : consomme
  MultiTargetTracker ..> MeasurementModel : makeMeasurementModel()
  Measurement *-- "0..1" CartesianMeasurement : data (variant)
  Measurement *-- "0..1" RadarMeasurement : data (variant)
  Measurement *-- "0..1" BearingMeasurement : data (variant)
  MeasurementModel <|.. CartesianModel
  MeasurementModel <|.. RadarSphericalModel
  MeasurementModel <|.. BearingModel
```

`data` contient exactement une des trois mesures. Les trois modèles concrets sont internes à
`measurement_model.cpp` : le pisteur ne manipule que `MeasurementModel`.

### Composants ROS 2

Mermaid n'ayant pas de diagramme de composants, ceux-ci sont des `flowchart` avec les stéréotypes
«component» et «interface» (un topic et son type de message) ; `/clock`, `/tf`, `/diagnostics` et les
marqueurs RViz sont omis.

#### Fusion

```mermaid
flowchart LR
  gz["«component»<br/>gz_bridge"]
  pts(["«interface» lidar/points<br/>sensor_msgs/PointCloud2"])
  th(["«interface» thermal/image, camera_info<br/>sensor_msgs/Image, CameraInfo"])
  gt(["«interface» gt/poses<br/>tf2_msgs/TFMessage"])
  imu(["«interface» imu<br/>sensor_msgs/Imu"])
  odom(["«interface» ego/odom<br/>nav_msgs/Odometry"])
  lidar["«component»<br/>lidar_detector"]
  thermal["«component»<br/>thermal_detector"]
  radar["«component»<br/>radar_sim"]
  det(["«interface» lidar/detections<br/>Detection3DArray"])
  bear(["«interface» thermal/detections<br/>BearingArray"])
  scan(["«interface» radar/scan<br/>RadarScan"])
  turret(["«interface» turret/detections<br/>BearingArray"])
  fusion["«component»<br/>fusion_tracker"]
  calib["«component»<br/>calibration"]
  tracks(["«interface» fusion/tracks<br/>TrackArray"])

  gz --> pts & th & gt & imu & odom
  pts --> lidar & radar
  th --> thermal
  gt --> radar
  imu --> radar & fusion
  odom --> lidar & radar & fusion
  lidar --> det
  thermal --> bear
  radar --> scan
  det --> fusion & calib
  bear --> fusion & calib
  scan --> fusion & calib
  turret --> fusion
  fusion --> tracks
```

Les quatre nœuds `lidar_detector`, `thermal_detector`, `radar_sim` et `fusion_tracker` partagent le
conteneur `perception_container` ; les types sans préfixe viennent de `perception_msgs`.

#### Autonomie et scénario de simulation

```mermaid
flowchart LR
  inputs(["«interface» turret/image, turret/joint_state<br/>sensor_msgs/Image, JointState"])
  det(["«interface» lidar/detections<br/>Detection3DArray"])
  tracks(["«interface» fusion/tracks<br/>TrackArray"])
  pts(["«interface» lidar/points<br/>sensor_msgs/PointCloud2"])
  odom(["«interface» ego/odom<br/>nav_msgs/Odometry"])
  att["«component»<br/>attention"]
  nav["«component»<br/>navigation"]
  drv["«component»<br/>scenario_driver"]
  turret(["«interface» turret/detections<br/>BearingArray"])
  pan(["«interface» turret/cmd_pan<br/>std_msgs/Float64"])
  ego(["«interface» /model/ego/cmd_vel<br/>geometry_msgs/Twist"])
  others(["«interface» /model/{nom}/cmd_vel<br/>geometry_msgs/Twist"])
  gz["«component»<br/>gz_bridge"]

  inputs & det & tracks & odom --> att
  tracks & pts & odom --> nav
  att --> turret & pan
  nav --> ego
  drv --> others
  pan & ego & others --> gz
```

`attention` et `navigation` ne sont lancés qu'avec `autonomous:=true`, et `scenario_driver` laisse
alors le porteur à `navigation` ; les capteurs d'entrée viennent de `gz_bridge`, l'image annotée
`turret/annotated` est omise.

#### Alertes

```mermaid
flowchart LR
  gz["«component»<br/>gz_bridge"]
  patrol["«component»<br/>patrol"]
  img(["«interface» /cam/image<br/>sensor_msgs/Image"])
  pose(["«interface» /drone/pose<br/>geometry_msgs/PoseStamped"])
  alerts["«component»<br/>alerts (alert_node)"]
  out(["«interface» /alerts, /alerts/annotated<br/>std_msgs/String, sensor_msgs/Image"])
  api(["«interface» HTTP /api/v1/alerts, /api/v1/status<br/>JSON"])
  platform["«component»<br/>platform_server (sans ROS)"]

  gz --> img --> alerts
  patrol --> pose --> alerts
  alerts --> out
  alerts -->|POST| api --> platform
```

Topics de la patrouille simulée (profil `drone.yaml`, dont le `/cam/camera_info` facultatif n'est
publié par personne ici) ; un profil peut aussi déclarer un télémètre (`Range`) ou une `Odometry` à
la place de la `PoseStamped`.

#### Drone d'inspection

```mermaid
flowchart LR
  px4["«component»<br/>PX4"]
  fmu(["«interface» /fmu/in/*, /fmu/out/*<br/>px4_msgs"])
  bridge["«component»<br/>px4_bridge"]
  odom(["«interface» drone/odom<br/>nav_msgs/Odometry"])
  gz["«component»<br/>gz_bridge"]
  clouds(["«interface» drone/lidar/points, drone/radar/points<br/>sensor_msgs/PointCloud2"])
  img(["«interface» /drone/thermal/image, camera_info<br/>sensor_msgs/Image, CameraInfo"])
  thermal["«component»<br/>thermal_detector"]
  bear(["«interface» thermal/detections<br/>BearingArray"])
  navig["«component»<br/>inspection_navigator"]
  cmd(["«interface» drone/cmd_vel, drone/cmd_yaw, drone/land<br/>TwistStamped, Float64, Empty"])

  px4 <--> fmu <--> bridge
  bridge --> odom --> navig
  gz --> clouds --> navig
  gz --> img --> thermal --> bear --> navig
  navig --> cmd --> bridge
```

Chaîne lancée par `inspection.launch.py` avec PX4 en simulation (SITL) ; elle n'a jamais piloté un
drone réel, et son code de sécurité actuel n'a pas été essayé avec PX4.

### Déploiement

Comme pour les composants, c'est un `flowchart`, avec les stéréotypes «node» et «artifact».

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420, "subGraphTitleMargin": {"bottom": 16}}}}%%
flowchart TB
  fc["«node»<br/>contrôleur de vol PX4<br/>(jamais essayé)"]
  subgraph drone["«node» Drone réel (prévu, jamais essayé)"]
    driver["«artifact»<br/>pilotes caméra,<br/>télémètre"]
    px4b["«artifact»<br/>MicroXRCEAgent,<br/>px4_bridge (facultatif)"]
    onnxR["«artifact»<br/>yolox_nano.onnx"]
    alertR["«artifact»<br/>alert_node,<br/>drone_real.yaml"]
    boxR[("«artifact»<br/>drone_state/outbox/")]
    driver --> alertR
    px4b -->|drone/odom| alertR
    onnxR -.-> alertR
    alertR --> boxR
  end
  subgraph sim["«node» PC de simulation (exécuté)"]
    gazebo["«artifact»<br/>Gazebo, gz_bridge,<br/>patrol_node"]
    onnxS["«artifact»<br/>yolox_nano.onnx"]
    alertS["«artifact»<br/>alert_node,<br/>drone.yaml"]
    boxS[("«artifact»<br/>drone_state/outbox/")]
    gazebo --> alertS
    onnxS -.-> alertS
    alertS --> boxS
  end
  subgraph op["«node» Plateforme opérateur"]
    server["«artifact»<br/>platform_server.py,<br/>index.html"]
    files[("«artifact»<br/>alerts.json, crops/,<br/>frames/, feedback/")]
    server <--> files
  end
  browser["«node»<br/>navigateur de l'opérateur"]

  fc -->|série, uXRCE-DDS| px4b
  boxR -->|HTTP POST<br/>/api/v1/alerts| server
  boxS -->|HTTP POST<br/>/api/v1/alerts| server
  files ~~~ browser
  browser -->|HTTP : page<br/>et décisions| server

  classDef untested stroke-dasharray:6 4
  class driver,px4b,alertR,onnxR,boxR,fc untested
```

En pointillés, la partie drone réel, jamais essayée sur matériel : le reste n'a tourné qu'en
simulation, et la plateforme (même PC ou autre machine) n'a jamais reçu d'alertes d'un drone réel. La
fusion (`perception_ros`) n'a aucun lancement pour drone réel, le modèle ONNX n'est pas versionné et
le battement de coeur (`/api/v1/status`) ne passe pas par la boîte d'envoi.
