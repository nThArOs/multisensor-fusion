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
