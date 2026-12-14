# Fusion multi-capteurs et alertes par drone : C++17, CUDA, ROS 2

[![CI](https://github.com/nThArOs/multisensor-fusion/actions/workflows/ci.yml/badge.svg)](https://github.com/nThArOs/multisensor-fusion/actions)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue) ![CUDA](https://img.shields.io/badge/CUDA-12-76b900) ![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314e) ![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange) ![License MIT](https://img.shields.io/badge/license-MIT-green)

Un porteur simulé **détecte et piste des véhicules** avec un lidar, un radar, des caméras et une IMU.
Un drone simulé **repère des voitures**, estime leur position et les envoie à une page web où **un
opérateur valide ou rejette**, sans arrêter le vol.

Tout est mesuré et montré **en simulation Gazebo**. Rien n'a été essayé sur un drone ou avec des
capteurs réels.

![Page de l'opérateur : file des alertes, carte vue du dessus, détail d'une alerte](docs/images/console.png)

*La page de l'opérateur. À gauche la file des alertes, au centre leur position sur les rues, à droite
l'image et les boutons Valider et Rejeter. Les alertes viennent d'une patrouille simulée rejouée,
d'où le bandeau « aucun drone n'a donné de nouvelles ».*

[En images](#en-images) · [Comment ça marche](#comment-ça-marche) · [Résultats](#résultats) ·
[Lancer](#lancer) · [Limites](#limites)

## En un schéma

Le dépôt contient trois chaînes qui partagent le simulateur. La page d'alertes n'utilise pas la
fusion : le drone d'alerte se sert seulement d'une caméra et de sa pose.

```mermaid
flowchart LR
  GZ["Simulateur Gazebo"]

  subgraph F["Fusion et pistage (C++)"]
    S["lidar, radar,<br/>caméras, IMU"] --> FT["pistes de véhicules"] --> NAV["évitement"]
  end

  subgraph A["Alertes par drone (Python)"]
    DR["drone<br/>détection + position"] -->|HTTP| PF["plateforme web"] --> OP(["opérateur"])
  end

  subgraph T["Entraînement du détecteur"]
    DS["images annotées<br/>automatiquement"] --> TR["YOLOX-nano<br/>réentraîné"]
  end

  GZ --> S
  GZ --> DR
  GZ --> DS
  TR -->|modèle ONNX| DR
```

Une quatrième partie, le [drone d'inspection PX4](#drone-dinspection-px4), réutilise le cœur C++ pour
cartographier un bâtiment et localiser ses points chauds.

## En images

Les bâtiments noirs visibles sur les rendus sont un défaut de texture connu du simulateur.

### Le détecteur, avant et après entraînement

![Deux scènes de test : modèle COCO à gauche, modèle réentraîné à droite](docs/images/detection_avant_apres.jpg)

Deux scènes jamais utilisées à l'entraînement, seuil 0,35. À gauche YOLOX-nano tel que publié
(COCO), à droite le même réseau réentraîné. Vert : voiture. Orange : arbre, une classe que COCO n'a
pas ; certaines boîtes d'arbre sont beaucoup trop larges. Le bandeau ne compte que les voitures.

### Le jeu d'entraînement

![Six vues d'entraînement avec leurs boîtes](docs/images/jeu_annote.jpg)

Les boîtes sont fournies par le simulateur : aucune annotation à la main.

### La simulation

| La ville | RViz : nuage lidar, pistes, caméras |
|---|---|
| ![Ville simulée avec le drone porteur](docs/images/ville.jpg) | ![RViz avec nuage lidar, pistes et trois caméras](docs/images/rviz.jpg) |
| Rues, véhicules, arbres et lampadaires. | Étiquettes numérotées : les pistes (classe, probabilité d'existence, vitesse). Les autres : les verdicts de la caméra orientable. |

| Caméra couleur | Caméra thermique |
|---|---|
| ![Vue de la caméra couleur](docs/images/camera.jpg) | ![Vue thermique en fausses couleurs](docs/images/thermique.jpg) |
| Ce que voit le porteur. | La même scène, en fausses couleurs. |

## Comment ça marche

### Étape 1 : des capteurs vers des pistes

Chaque capteur voit une chose différente. Le lidar donne des positions, le radar la vitesse
radiale, la caméra thermique une direction, la caméra couleur dit si c'est un véhicule.

```mermaid
flowchart TD
  L["lidar 32 nappes"] --> LD["voxels, sol,<br/>groupes de points,<br/>espace libre"]
  R["radar<br/>(simulé)"] --> RD["distance, angles,<br/>vitesse radiale"]
  TH["caméra thermique"] --> TD["points chauds :<br/>direction seule"]
  C["caméra orientable"] --> Y["YOLOX-nano :<br/>direction + classe"]

  LD --> RB
  RD --> RB
  TD --> RB
  Y --> RB["remise en ordre<br/>par horodatage"]

  IMU["IMU + odométrie"] --> EGO["pose du porteur<br/>à l'instant de la mesure"]
  RB --> EGO --> KF["filtre de Kalman étendu<br/>+ association hongroise"]
  KF --> OUT["pistes dont le<br/>mouvement est prouvé"]
  LD -->|cibles à vérifier| C
  OUT --> C
  OUT --> NAV["évitement réactif"]
```

1. **Détecter**, capteur par capteur. Chaque mesure garde l'heure à laquelle le capteur l'a prise.
2. **Remettre en ordre.** Les capteurs n'ont ni la même fréquence ni le même retard. La pose du
   porteur est recalculée à l'instant exact de chaque mesure.
3. **Associer et filtrer.** Chaque mesure est rattachée à une piste, ou en crée une nouvelle.
4. **Ne publier que ce qui bouge**, d'après le Doppler du radar ou des points lidar apparus dans un
   espace vu libre juste avant.
5. **Vérifier à la caméra.** Le lidar propose une cible, la caméra se tourne vers elle.

La caméra orientable et l'évitement ne sont actifs qu'avec `autonomous:=true` (la démo Docker par
défaut ne les lance pas).

Gazebo n'a pas de radar : il est calculé à partir de la vérité terrain (équation radar, probabilité
de détection, bruit, fausses alarmes).

<details>
<summary>Détail des modules de la fusion</summary>

| Module | Ce qu'il fait |
|---|---|
| **Synchronisation** (`sync/`) | Les mesures gardent l'horodatage capteur. Une file de remise en ordre attend les capteurs lents, puis libère les scans dans l'ordre chronologique. La pose du porteur est **interpolée** à l'instant exact de chaque scan (slerp), ou **propagée par intégration gyro** quand l'odométrie est en retard. |
| **Calibration** (`calibration/`) | Extrinsèque lidar-radar **sans mire**, à partir des cibles de la scène : association par plus proche voisin mutuel, puis Umeyama + RANSAC, en alternance de type ICP. S'y ajoutent l'estimation du **décalage temporel** entre capteurs, le modèle sténopé et l'erreur de reprojection. Le radar simulé est monté 12 cm et environ 1,7° à côté de sa position nominale (`config/perception.yaml`) : le nœud de calibration doit retrouver cet écart. |
| **Lidar** (`lidar/`) | Un kernel CUDA (transformation, filtres, clé de voxel) suivi d'un voxel grid par `sort_by_key` / `reduce_by_key`, avec un équivalent CPU. Puis sol ou surface par RANSAC et clustering euclidien sur grille de hachage. Avec `fit_box`, le centre d'un véhicule vu partiellement est estimé par ajustement d'un rectangle en L (Zhang et al., 2017). Avec `free_space`, une carte d'espace libre 2D repère les points apparus là où le lidar voyait à travers juste avant. |
| **Infrarouge** (`thermal/`) | Seuil adaptatif (moyenne + kσ), composantes 8-connexes, centroïde pondéré, puis conversion pixel vers gisement/site. |
| **Caméra orientable** (`navigation/attention`) | La tourelle vise en priorité ce qui est proche, dans l'axe du porteur et en mouvement, et ignore pendant 20 s ce qu'elle vient de vérifier. YOLOX-nano (OpenCV DNN, classes voiture, bus, camion) produit des directions avec un score « véhicule ». |
| **Radar** (`radar/`) | Équation radar (SNR en 1/R⁴), Pd sigmoïde, bruit sur distance, gisement, site et vitesse radiale, champ de vue et clutter poissonnien. |
| **Pistage** (`tracking/`) | Modèle à vitesse constante en 3D, mises à jour asynchrones, trois modèles de mesure : cartésien (lidar), polaire + Doppler en EKF (radar), gisement/site seuls (IR). Association globale par l'algorithme hongrois avec fenêtre du χ², mise à jour de Joseph, cycle de vie tentative, confirmée, supprimée. Chaque piste porte une probabilité d'existence et une probabilité d'être un véhicule. Publication après 15 mesures de mouvement (`min_moving_hits`) ; une piste presque immobile sans preuve depuis 4 s n'est plus publiée (`motion_timeout`). |
| **Évitement** (`navigation/obstacle_avoider`) | Évitement réactif à partir du nuage lidar brut et des pistes, avec suivi de l'axe de la rue. Ce n'est pas un planificateur. |

Choix techniques :

- **Cœur indépendant de ROS** (`perception_core`) : les algorithmes se testent sans simulateur et se réutilisent hors ROS.
- **Voxel grid GPU par tri** plutôt que par table de hachage, pour un résultat déterministe. Un test (`CudaMatchesCpu`) le compare au CPU ; il est ignoré sur une machine sans GPU.
- **Horodatage capteur et remise en ordre** plutôt qu'une synchronisation stricte des messages. `message_filters::ApproximateTime` est réservé à la calibration.
- **Composants ROS 2** dans un `component_container_mt`, avec communication intra-process.

Modules, dépendances et design patterns : [docs/architecture.md](docs/architecture.md).

</details>

### Étape 2 : du drone à l'opérateur

Le drone n'attend jamais l'opérateur. Il signale, continue sa patrouille, et la décision se prend
plus tard.

```mermaid
sequenceDiagram
  participant D as Drone (alert_node)
  participant B as Boîte d'envoi (disque)
  participant P as Plateforme web
  actor O as Opérateur

  par Vol continu
    loop à chaque image
      D->>D: détecter, projeter au sol, dédupliquer
    end
    D->>B: alerte vue sur au moins 3 images
    B-)P: POST /api/v1/alerts (réessayé tant que la liaison est coupée)
    D-)P: POST /api/v1/status (environ 1 fois par seconde)
  and Revue, quand l'opérateur veut
    O->>P: ouvre la page
    P-->>O: vignette, image complète, position
    O->>P: valider ou rejeter
    P->>P: décision figée, image copiée dans feedback/
  end
  Note over D,P: La plateforme n'appelle jamais le drone et ne le commande pas
```

1. La caméra donne une image, le détecteur des boîtes.
2. Le centre de chaque boîte est projeté au sol avec la pose du drone (GNSS et cap bruités).
3. Les vues d'une même cible à moins de 4 m les unes des autres (voiture) forment **une seule
   alerte**.
4. L'alerte attend sur disque jusqu'à ce que la plateforme l'accepte.
5. L'opérateur décide. Le drone ne reçoit pas la décision.

Le cycle de vie d'une alerte, les pannes et le format des messages sont décrits dans
[perception_alerts](src/perception_alerts/README.md) et [PROTOCOLE.md](src/perception_alerts/PROTOCOLE.md).
Les cibles (voiture, arbre, personne) se déclarent dans un seul fichier,
[`targets.yaml`](src/perception_alerts/config/targets.yaml) ; par défaut seules les voitures lèvent
des alertes, et « personne » est désactivée.

### Étape 3 : entraîner le détecteur avec le simulateur

```mermaid
flowchart LR
  SEED["graine +<br/>targets.yaml"] --> W["scène aléatoire<br/>spawn_targets.py"]
  W --> CAP["points de vue au hasard<br/>capture_dataset.py"]
  CAP --> DS[("images + boîtes<br/>format YOLO")]
  DS --> TR["train_yolox.py<br/>part des poids COCO"]
  TR --> ONNX["modèle ONNX<br/>+ classes.txt"]
  ONNX --> EV["eval_detector.py<br/>sur d'autres graines"]
  ONNX --> AN["alert_node<br/>model_path"]
  EV -.->|ajuster puis recommencer| SEED
  FB[("décisions de l'opérateur<br/>feedback/")] -.->|assemblage manuel,<br/>non automatisé| DS
```

La mesure publiée ci-dessous vient de 3000 images et 24 époques, sur CPU. **Le modèle entraîné n'est
pas dans le dépôt** : il faut le reproduire avec [ces commandes](#réentraîner-le-détecteur).

## Résultats

Tout vient de Gazebo, avec **un seul essai** par mesure.

### Détecteur de voitures

500 images jamais vues, 1824 voitures, seuil 0,25.

| Modèle | Voitures trouvées | Précision | Temps CPU par image |
|---|---:|---:|---:|
| COCO, sans entraînement | 20 % | 93 % | 52 ms |
| **Réentraîné, entrée 416** | **90 %** | **95 %** | **45 ms** |
| Réentraîné, entrée 640 | 93 % | 97 % | 88 ms |

Arbres, sur le jeu de validation : 86 % trouvés, précision 94 %.

### Patrouille complète

330 s dans la même ville avec 18 voitures, GNSS standard et cap bruité.

| Modèle | Voitures signalées | Fausses alertes | Doublons | Erreur médiane | Erreur maximale |
|---|---:|---:|---:|---:|---:|
| COCO | 15 / 18 | 0 | 0 | 1,9 m | 4,1 m |
| Réentraîné | 18 / 18 | 0 | 3 | 1,3 m | 7,4 m |

Le modèle réentraîné trouve toutes les voitures, mais produit trois doublons et une erreur maximale
plus grande.

### Fusion multi-capteurs

> Les chiffres de cette section et de l'inspection ont été mesurés **avant les dernières
> modifications de la chaîne** et n'ont pas été refaits.

Scénario synthétique sans ROS (`fusion_demo`) : porteur mobile, deux cibles qui se croisent, fausses
alarmes radar, moyenne sur 10 tirages.

| Capteurs | RMSE position | RMSE vitesse | Changements d'ID |
|---|---:|---:|---:|
| radar seul | 0,232 m | 0,342 m/s | 0 |
| lidar seul | 0,147 m | 0,400 m/s | 0 |
| radar + caméra IR | 0,052 m | 0,198 m/s | 0 |
| lidar + radar | 0,114 m | 0,292 m/s | 0 |
| **lidar + radar + caméra IR** | **0,042 m** | **0,194 m/s** | **0** |

<details>
<summary>Banc d'évaluation sur la ville simulée (GOSPA, défauts injectés)</summary>

`src/perception_sim/scripts/` enregistre les capteurs une fois, puis rejoue les mêmes données avec
plusieurs configurations et compare à la vérité terrain.

```bash
cd src/perception_sim/scripts
WS=/chemin/du/workspace bash benchmark.sh record ~/bag_ville city_world.sdf 60
WS=/chemin/du/workspace bash benchmark.sh replay ~/bag_ville ~/res_ville
```

- **Rejeu déterministe** : `offline_replay` fait passer le bag dans la détection lidar et la fusion, dans un seul fil et à l'horloge du bag.
- **Visibilité** : une voiture que le lidar ne voit pas (moins de 3 points) n'est comptée ni comme manquée ni, si elle est suivie, comme fausse piste.
- **Retard de la chaîne** : à chaque instant noté, on prend la dernière piste publiée et on l'extrapole.
- **Défauts embarqués** : `STRESS="--latency 0.05 --jitter 0.1 --drop 0.2 --skew"` retarde ou perd des messages et déforme le nuage comme un lidar tournant en mouvement.

Voitures seules, moyenne sur six trajets (ville et murs, dont deux avec un trafic différent)
enregistrés après le choix des réglages. GOSPA en mètres, plus bas est meilleur. NEES médian : 1,39
attendu si la covariance est juste.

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

La correction du balayage est désactivée par défaut, car le nuage Gazebo est instantané. **Sur un
vrai lidar tournant, il faut l'activer** : sans elle, la rotation du porteur fait paraître le décor
mobile.

À lire avec prudence : quatre des six trajets suivent les mêmes parcours que ceux du réglage. La
trajectoire et le pointage de la caméra restent ceux de la chaîne complète qui a enregistré les
données.

</details>

## Drone d'inspection (PX4)

![Trajectoire et altitude d'un vol d'inspection simulé](docs/inspection_flight.png)

Le drone décolle, contourne un arbre, fait deux orbites autour d'un bâtiment (à 4 m puis 8 m), puis
se pose. En vol, il construit une carte 3D et localise les points chauds des façades.

En boucle fermée sans ROS (`inspection_sim`) : mission en 113 s pour 163 m, distance minimale aux
obstacles 1,00 m, 4 défauts sur 4 retrouvés, erreur moyenne 0,10 m, aucune fausse alarme. La figure
correspond à ce vol. Mesure antérieure aux dernières modifications.

<details>
<summary>Détail des modules d'inspection</summary>

| Module | Ce qu'il fait |
|---|---|
| **Cartographie** (`mapping/`) | Carte d'occupation 3D en log-odds alimentée par le lidar (espace libre par lancer de rayon Amanatides-Woo) et par le radar (retours seuls). Inflation pour la marge de sécurité, distance au plus proche obstacle, normales de surface par ACP. |
| **Évitement** (`planning/`) | Planificateur local réactif de type VFH 3D : échantillonnage de directions, distance libre dans la carte gonflée, score progrès, dégagement et continuité, freinage proportionnel à l'espace libre. |
| **Mission** (`planning/`) | Orbites autour de l'ouvrage, caméra tournée vers la façade, temps d'arrêt par point de passage. |
| **Défauts thermiques** (`inspection/`) | Chaque détection IR est projetée dans la carte par lancer de rayon. Elle n'est retenue que si le rayon arrive par de l'espace connu libre, sur une surface plane, sous une incidence de 60° au plus. Confirmation après 3 observations. |
| **Pont PX4** (`drone_inspection`) | Odométrie PX4 NED/FRD vers ROS ENU/FLU et TF, consignes de vitesse en mode offboard via uXRCE-DDS, armement, atterrissage en fin de mission. |

</details>

## Avant tout vol réel

Trois comportements à corriger ou à configurer dans `drone_inspection` :

- **L'atterrissage automatique peut passer outre un pilote qui a repris la main.**
- **`auto_arm` vaut `true`** dans `config/inspection.yaml` : le pont arme le drone tout seul.
- **Si le nœud de navigation meurt, le drone reste en vol stationnaire** jusqu'à ce que les
  failsafes de PX4 agissent.

Le code de sécurité actuel n'a pas été essayé avec PX4. Pour les alertes sur un drone réel, qui ne
commandent pas le vol, voir [INSTRUMENTATION.md](src/perception_alerts/INSTRUMENTATION.md).

## Lancer

Les commandes visent Linux (Ubuntu 24.04, natif ou WSL2) et partent de la racine du dépôt.

### Le cœur C++ seul (sans ROS ni GPU)

Le plus rapide pour essayer.

```bash
sudo apt install build-essential cmake libeigen3-dev libgtest-dev
make test         # tests unitaires et d'intégration
make demo         # tableau des combinaisons de capteurs
make inspection   # vol d'inspection en boucle fermée
make bench        # prétraitement lidar CPU contre CUDA
```

### La simulation de fusion dans Docker (GPU NVIDIA)

Prérequis : Docker, [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html), un pilote NVIDIA.

```bash
docker compose build
xhost +local:docker
docker compose up demo          # Gazebo + RViz
docker compose up headless      # sans affichage
```

L'image contient la fusion et `perception_alerts`, pas `drone_inspection`. La calibration écrit son
résultat dans `results/`.

### La démonstration d'alertes

Avec ROS 2 Jazzy et Gazebo Harmonic installés (`scripts/setup_wsl_ubuntu.sh` les installe).

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y --rosdistro jazzy --skip-keys px4_msgs
colcon build --packages-select perception_alerts
source install/setup.bash
python3 src/perception_sim/scripts/spawn_targets.py \
  src/perception_sim/worlds/city_world.sdf /tmp/monde.sdf \
  --targets src/perception_alerts/config/targets.yaml --seed 3
ros2 launch perception_alerts patrol.launch.py world:=/tmp/monde.sdf headless:=true \
  model_path:=$HOME/yolox_nano.onnx
```

Puis ouvrir <http://127.0.0.1:8080/>.

- Le modèle [YOLOX-nano ONNX](https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx) (Apache 2.0) n'est pas versionné : il faut le télécharger. Sans lui, aucune détection.
- La ville télécharge ses modèles depuis [Gazebo Fuel](https://app.gazebosim.org/fuel) au premier lancement.
- Sous WSL2, `export GALLIUM_DRIVER=d3d12` fait rendre Gazebo par la carte graphique.

Pour comparer les alertes aux voitures réellement placées :

```bash
python3 src/perception_sim/scripts/eval_alerts.py /tmp/monde.sdf ~/perception_alerts/alerts.json
```

<details>
<summary>La fusion dans la ville, avec évitement et caméra orientable</summary>

Dans un workspace compilé (dans le conteneur `dev`, ou installé par les scripts) :

```bash
ros2 launch perception_sim demo.launch.py world:=city_world.sdf autonomous:=true calibrate:=false
```

| Monde | Contenu |
|---|---|
| `fusion_world.sdf` (défaut) | scène dégagée, trois cibles mobiles et trois réflecteurs de calibration |
| `city_world.sdf` | rue avec bâtiments, arbres, lampadaires, véhicules garés et mobiles, réflecteurs |
| `walls_world.sdf` | parcours en chicanes entre des murs, sans réflecteurs |

`autonomous:=true` confie le porteur à l'évitement et active la caméra orientable. Le détecteur
visuel attend `/opt/msf_ai/yolox_nano.onnx` (paramètre `model_path` du nœud `attention`).

</details>

<details>
<summary>Drone d'inspection complet (PX4 + Gazebo)</summary>

```bash
scripts/setup_wsl_ubuntu.sh   # ROS 2 Jazzy + Gazebo Harmonic + build
scripts/setup_px4.sh          # PX4 v1.16 SITL + agent XRCE-DDS + px4_msgs
scripts/run_inspection.sh     # Gazebo + PX4 + navigation + RViz
```

Sous Windows : `scripts\windows\INSTALLER_GAZEBO.bat`, puis `INSTALLER_PX4.bat`, puis
`LANCER_DRONE.bat`. Le rapport est écrit dans `/tmp/inspection_report.yaml`.

</details>

<details>
<summary>Développement dans le conteneur</summary>

```bash
docker compose run --rm dev     # sources montées dans /ws/src
colcon build --merge-install --packages-skip drone_inspection --cmake-args -DPERCEPTION_WITH_CUDA=ON
```

</details>

### Réentraîner le détecteur

`dataset.sh` demande un workspace ROS compilé et Gazebo. L'entraînement ne demande pas ROS.

<details>
<summary>Commandes</summary>

```bash
S=src/perception_sim/scripts
WS=/chemin/du/workspace bash $S/dataset.sh ~/jeu_train 0 100   # dossier, première graine, scènes (30 vues chacune)
WS=/chemin/du/workspace bash $S/dataset.sh ~/jeu_val 1000 30   # graines distinctes
python3 -m venv ~/venv_train && ~/venv_train/bin/pip install -r scripts/requirements-train.txt
git clone --branch 0.3.0 https://github.com/Megvii-BaseDetection/YOLOX.git ~/YOLOX
~/venv_train/bin/python $S/train_yolox.py ~/jeu_train ~/jeu_val \
  --yolox ~/YOLOX --weights yolox_nano.pth --out ~/modele --epochs 24
~/venv_train/bin/python $S/eval_detector.py ~/jeu_val ~/modele/yolox_nano_sim_416.onnx
```

Les poids `yolox_nano.pth` sont ceux publiés avec
[YOLOX](https://github.com/Megvii-BaseDetection/YOLOX) et ne sont pas versionnés. Avec un GPU,
installer la version de torch correspondante. Le modèle produit se passe à l'alerte avec
`model_path:=...`, en gardant le fichier `.classes.txt` à côté de l'ONNX.

</details>

## Limites

**Ce qui n'a pas été essayé :** un drone réel, des capteurs réels, des images réelles, PX4 avec le
nouveau code de sécurité, les chemins de code CUDA (la CI les compile, sans GPU pour les exécuter).

**Alertes**

- Sol supposé plat : un relief fausse la position.
- La page et les décisions n'ont pas d'authentification, et la liaison n'est pas chiffrée.
- Deux objets très proches font une seule alerte ; une cible qui se déplace peut en lever plusieurs.
- La patrouille téléporte la caméra par petits sauts : ce n'est pas un modèle de vol.
- Le détecteur n'a appris que des images simulées et quatre modèles de voitures.

<details>
<summary>Limites de la fusion, de l'évitement et de la CI</summary>

- Le clustering lidar reste sur CPU.
- La carte d'espace libre est en 2D, suppose un sol plat et ne voit pas un mobile plus lent qu'environ une cellule par fenêtre, ni un mobile apparu dans une zone jamais observée. Elle couvre 400 m centrés sur le point de départ.
- Exiger 15 mesures de mouvement retarde l'apparition d'une piste d'environ une seconde. Un véhicule qui s'arrête disparaît des pistes publiées au bout de 4 s.
- Le radar simulé modélise les occultations et l'étendue des cibles de façon grossière, sans réflexions multiples ni fluctuation d'écho.
- Les probabilités de détection des capteurs sont des valeurs choisies, pas mesurées.
- L'évitement est réactif : il contourne des obstacles isolés mais ne garantit pas la sortie d'un parcours de murs.
- Le modèle est à vitesse constante. Un IMM (CV/CT) suivrait mieux les cibles qui manœuvrent.
- Un fouillis radar dense peut créer une piste fantôme passagère.
- La détection IR est un simple seuillage.
- La CI teste le cœur C++, puis lance `colcon test` sur les paquets ROS qui ont des tests (`perception_ros`, `perception_alerts`). Les nœuds de `drone_inspection` sont seulement compilés, et aucun scénario Gazebo n'y tourne.

</details>

## Structure du projet

```
src/
├── perception_core/     C++17, CUDA optionnel, sans ROS : algorithmes, tests, outils
├── perception_msgs/     messages ROS 2
├── perception_ros/      nœuds de perception (fines couches d'adaptation)
├── perception_sim/      mondes Gazebo, launch, RViz, banc d'évaluation, jeux de données
├── perception_alerts/   détection, alertes, plateforme et page de validation (Python)
└── drone_inspection/    pont PX4, navigation, modèle X500, site d'inspection
scripts/                 installation WSL et PX4, lanceurs .sh et .bat
docker/                  Dockerfile multi-stage
docs/                    architecture et images
```

La CI GitHub Actions vérifie le format, teste le cœur (avec sanitizers), compile la version CUDA,
compile et teste le workspace ROS, et publie l'image Docker sur GHCR.

| Pour aller plus loin | |
|---|---|
| [docs/architecture.md](docs/architecture.md) | Modules, dépendances, design patterns, flux de données |
| [Diagrammes UML](docs/architecture.md#diagrammes-uml) | Classes, composants ROS 2, déploiement |
| [perception_alerts](src/perception_alerts/README.md) | Alertes : lancement, profil du drone, pannes, paramètres |
| [PROTOCOLE.md](src/perception_alerts/PROTOCOLE.md) | Format des messages drone vers plateforme |
| [INSTRUMENTATION.md](src/perception_alerts/INSTRUMENTATION.md) | Passage sur un drone réel |

## Licence

MIT, voir [LICENSE](LICENSE).

Modèles 3D chargés depuis Gazebo Fuel par les mondes urbains, publiés par OpenRobotics. Le drone [X3 UAV](https://app.gazebosim.org/OpenRobotics/fuel/models/X3%20UAV) est sous licence CC BY 4.0.
