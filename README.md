# SuburVAN Project: LiDAR mapping and localisation

The SuburVAN is a van that drives a closed circuit. This project gives it a way to know where it is
without GPS, using LiDARs and an IMU. It works in two phases. In phase 1 (mapping) the van drives
the circuit once and we build a 3D map. In phase 2 (localisation) the van finds its position in
that map, live, on the next drives.

The work is split into four axes (A, B, C, D). Each axis owns one block and talks to the next one
through a fixed data format.

```mermaid
flowchart LR
    S[LiDARs + IMU] --> A[Axis A<br/>sensors and fusion]
    A -->|Format 1: scans| B[Axis B<br/>odometry]
    B -->|Format 2: keyframes + poses| C[Axis C<br/>map and loop closure]
    C -->|Format 3: map| D[Axis D<br/>localisation]
```

| Axis | Role | Input | Output | Folder | Section |
|---|---|---|---|---|---|
| A | Sensors and fusion | raw LiDAR and IMU | Format 1 | _TBD_ | [Axis A](#axis-a) |
| B | Odometry | Format 1 | Format 2 | [`axis_b_odometry/`](axis_b_odometry/) | [Axis B](#axis-b-odometry) |
| C | Map and loop closure | Format 2 | Format 3 | [`axis_c_mapping/`](axis_c_mapping/) | [Axis C](#axis-c-mapping-and-loop-closure) |
| D | Localisation | Format 3 and live scans | pose of the van | _TBD_ | [Axis D](#axis-d) |

---

## Axis A : synchronisation et fusion

Noeud ROS 2 (C++) qui transforme le flux brut du LiDAR Livox en scans propres
et datés, pour l'axe B (odométrie).

## 1. Ce que fait le code et ce qu'il doit atteindre

Le LiDAR n'envoie pas de scan complet : il envoie des paquets (`CustomMsg`)
de quelques millisecondes (86 091 paquets en 523 s sur le bag, soit environ 165 par seconde en moyenne). Le projet a besoin d'un scan de 100 ms
(10 Hz) où chaque point a son heure exacte.

Le noeud `axis_a` :

1. date chaque point : `timebase + offset_time`, exprimé en secondes depuis le début du scan ;
2. applique une transformation rigide vers le repère véhicule (`extrinsic_R`, `extrinsic_t`) ;
3. regroupe les paquets en scans de 100 ms et abandonne un scan s'il y a un trou de plus de 50 ms ;
4. republie l'IMU avec l'horloge corrigée (`imu_offset_ns`).

Objectif : livrer le **Format 1** (nuage `PointCloud2` daté) à l'axe B, sans que B
ait besoin de connaître le capteur.

| Entrée | Type |
|---|---|
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` |
| `/livox/imu` | `sensor_msgs/msg/Imu` |

| Sortie | Contenu |
|---|---|
| `/axis_a/cloud` | `PointCloud2`, champs `x, y, z, t` (float32). Unités : m ; `t` en s depuis le début du scan. `header.stamp` = début du scan, `frame_id` = `vehicle` |
| `/axis_a/imu` | IMU avec horodatage corrigé |

Le GPS (`/fix`) ne passe pas par l'axe A : il va directement à l'axe C.

## 2. Ce qui est déjà fait

- [x] Analyse du bag de l'entreprise (LiDAR, IMU, GPS ; 523 s)
- [x] Paquet de messages Livox (`scripts/setup_livox_msgs.sh`)
- [x] Datation par point
- [x] Passage au repère véhicule (paramétrable, identité par défaut)
- [x] Découpe en scans de 100 ms avec détection de trous
- [x] Republication de l'IMU avec correction de l'horloge
- [x] Diagnostic de l'écart d'horloge LiDAR/IMU au démarrage
- [x] Paramètres dans `config/axis_a.yaml`

## 3. Ce qui a été testé

Test sur les 90 premières secondes du bag `rawlidar_complet` (LiDAR + IMU, rejoués avec `ros2 bag play`), soit 910 scans. Le bag complet (523 s) reste à tester.

- Compilation avec `colcon build --merge-install` (ROS 2 Jazzy)
- Cadence de `/axis_a/cloud` : environ 10,5 scans par seconde, estimée sur 900 scans à partir des horodatages du log (cible : 10 Hz ; mesure avec `ros2 topic hz` à refaire)
- Points par scan : entre 76 800 et 91 100 sur les scans affichés dans le log (1 scan sur 10)
- Mesures IMU par scan : 20 à 22 dans la fenêtre de 100 ms
- Trous détectés : 0 sur les 910 scans du test (90 premières secondes)
- Écart entre les horloges LiDAR et IMU au démarrage : -0,008 s (horloges concordantes)

## 4. Ce qui reste à faire

- Obtenir la **calibration extrinsèque** du capteur auprès de l'entreprise (identité pour l'instant)
- Vérifier que les horloges LiDAR et IMU restent concordantes sur tout le bag (écart de -0,008 s au démarrage)
- Faire valider le Format 1 (noms de champs `x, y, z, t`) par l'axe B
- Transformer l'IMU dans le repère véhicule (non fait)
- Filtrer les points invalides (NaN), non fait
- Fusion de plusieurs LiDAR si l'entreprise en fournit (un seul `lidar_id` dans le bag actuel)
- Tests automatiques
- Mesurer le temps de calcul sur le calculateur embarqué

## Utilisation

Prérequis : ROS 2 Jazzy, `colcon`, `git`, un workspace (ici `~/ws_lidar`).

```bash
# 1. Messages Livox (une seule fois)
mkdir -p ~/ws_lidar/src
bash scripts/setup_livox_msgs.sh ~/ws_lidar

# 2. Placer ce dossier dans le workspace et compiler
cp -r . ~/ws_lidar/src/axis_a
cd ~/ws_lidar
source /opt/ros/jazzy/setup.bash
colcon build --merge-install
source install/setup.bash

# 3. Lancer le noeud (terminal 1)
ros2 run axis_a axis_a --ros-args --params-file ~/ws_lidar/src/axis_a/config/axis_a.yaml

# 4. Rejouer le bag (terminal 2, apres avoir fait les deux source)
ros2 bag play <chemin_du_bag> --topics /livox/lidar /livox/imu

# 5. Verifier (terminal 3)
ros2 topic hz /axis_a/cloud
```

Paramètres (`config/axis_a.yaml`) : `window_ms`, `max_gap_ms`, `imu_offset_ns`,
`frame_id`, `extrinsic_R`, `extrinsic_t`.


---

## Axis B: odometry

Owner: Arthur (`@Arthurpmarinho`). Code: [`axis_b_odometry/`](axis_b_odometry/). Design: [`docs/design/axis_b_architecture.md`](docs/design/axis_b_architecture.md) and [`docs/design/axis_b_uml.md`](docs/design/axis_b_uml.md).

### What it does

Axis B estimates how the van moved since the last scan. For each scan it does six things.

1. Filters the cloud: keeps points between a minimum and a maximum range, optionally removes
   the ground, and keeps one point per small cube (voxel grid) so ICP is fast.
2. Predicts the motion (constant velocity) and deskews the scan (corrects the distortion
   caused by the van moving during one LiDAR sweep).
3. Registers the scan with ICP (Iterative Closest Point, KISS-ICP style): it moves the scan
   until it fits a small map of the last metres. The result is the pose of the van.
4. Checks the ICP result; a bad result is not used.
5. Updates the local map with the new scan.
6. Makes a keyframe every 2 m or 30° and sends it to Axis C.

Axis B drifts slowly over long distances; Axis C corrects that with loop closure.

### Interfaces

| Direction | Format | Content |
|---|---|---|
| In (from A) | Format 1: ROS 2 topic `/axis_a/scan`, message `scan_msgs/Scan` | one LiDAR sweep: points `x, y, z, t` (t = time inside the sweep), start time, IMU samples of that sweep |
| Out (to C) | Format 2: keyframes | pose `T_map_vehicle`, cloud in the vehicle frame, time, status (`OK`, `DEGRADED`, `RESET`). Exact message still to agree with Axis C |

### Status (2026-12-12)

*Done* means implemented and tested, *In progress* means started, *Not started* means nothing is written yet.

| Part | Status |
|---|---|
| Data types (`Pose`, `Motion`, `Scan`, `Keyframe` and others) | Done |
| Input: KITTI reader (public test dataset) | Done |
| Input: Axis A adapter (`scan_msgs/Scan`) | Not started |
| Filtering (range crop, ground removal, voxel grid) | Done |
| Local map | In progress |
| Motion prediction and deskew | Not started |
| ICP and its health check | Not started |
| Keyframes | Not started |
| Pipeline (`Odometry`) and ROS 2 node | Not started |

153 unit tests (152 pass, 1 disabled on purpose). Details, class by class, in
[`docs/design/axis_b_architecture.md`](docs/design/axis_b_architecture.md).

### Main design choices

| Choice | Why |
|---|---|
| C++17, core library without ROS | team constraint; the core can be tested on a laptop without ROS |
| One class per block (UML packages) | each block can be tested and replaced alone (for example another ICP) |
| Scan-to-local-map ICP (KISS-ICP) | more stable than scan-to-scan, still fast |
| Keyframe every 2 m or 30° | enough overlap for Axis C, without sending every scan; values are in the config |
| Validation on KITTI first | public dataset with the true path, so we can measure the drift (target < 2 %) |

---

## Axis C: mapping and loop closure

Owner: `@KhadijA-00`. Code: [`axis_c_mapping/`](axis_c_mapping/) (ROS 2 package `axis_c_mapping`).

### What it does

Axis C builds the 3D map of the circuit. The current version is a first prototype: it reads the raw
LiDAR recordings directly and estimates the trajectory by itself. It does not use the Axis B
keyframes (Format 2) yet, and it has no loop closure.

For each 100 ms of LiDAR data it does five things.

1. Filters the points: keeps those between 0.5 m and 60 m, skips windows with fewer than
   20,000 points, and keeps one point per 0.25 m voxel.
2. Predicts the motion, assuming it is the same as in the previous step.
3. Matches the scan against the last 10 scans with GICP (`small_gicp`).
4. Checks the result: it must converge, with a move of at most 4 m and a rotation of at most
   0.2 rad. Otherwise the prediction is used.
5. Adds the scan to the global map (0.3 m voxels, saved at 0.5 m).

### Interfaces

| Direction | Format | Content |
|---|---|---|
| In (current) | ROS 2 bags (sqlite3), topic `/livox/lidar`, message `livox_ros_driver2/msg/CustomMsg` | raw Livox points |
| In (target) | Format 2: keyframes from Axis B | pose, cloud, time, status of each keyframe |
| Out (current) | files | `carte_complete.pcd` (map), `trajectoire_complete.csv` (trajectory), `diagnostic_gicp.csv` (matching log) |
| Out (target) | Format 3 | corrected map for Axis D |

### Programs

| Program | Folder | What it does |
|---|---|---|
| `gicp_odometry` | `src/odometry/` | main program: trajectory and map from one or more bags |
| `pcl_odometry` | `src/odometry/` | first version, with the PCL GICP |
| `export_map` | `src/map/` | levels the map (ground at z = 0), voxel grid, writes `.pcd` + `.yaml` |
| `read_bag`, `extract_scans`, `diagnose_bags` | `src/tools/` | read and check the recordings |
| Python scripts | `scripts/` | analysis, inspection and plots of maps, trajectories, GPS and IMU |

### Status (2026-12-13)

| Part | Status |
|---|---|
| Reading Livox ROS 2 bags | Done |
| Filtering and voxel grid | Done |
| GICP matching with result check | Done |
| Global map and trajectory export | Done |
| Input from Axis B keyframes (Format 2) | Not started |
| Loop closure and pose graph optimisation | Not started |
| Output in Format 3 | Not started |
| Unit tests | Not started |

### Known limitations

- Errors accumulate over distance (drift): there is no GPS correction or loop closure yet.
- After a gap longer than 1 s in the recording, a warning is printed and the last pose is kept,
  so the map can be misaligned there.
- Comments and console messages in the code are still in French.

---

## Axis D

_To be completed by the Axis D team._

---

## Software

### Stack

| Item | Choice |
|---|---|
| Language | C++17 |
| Middleware | ROS 2 (distro to confirm with the team) |
| Build | CMake 3.16+ (colcon for the ROS packages) |
| Math | Eigen 3.3+ |
| Point clouds and registration (Axis C) | PCL, `small_gicp` |
| Tests | GoogleTest + CTest |
| Test data | KITTI odometry dataset; team recordings (ROS 2 bags, Livox LiDAR) |

### Repository layout

```
SuburVAN-Project/
├── README.md              # this file
├── axis_b_odometry/       # Axis B: C++ core library + tests
├── axis_c_mapping/        # Axis C: ROS 2 package (map building prototype)
├── docs/
│   └── design/            # Axis B design: architecture and status, UML diagrams
└── ...                    # folders of the other axes
```

### Build and test (Axis B)

```bash
sudo apt install build-essential cmake libeigen3-dev libgtest-dev
cd axis_b_odometry
cmake -S . -B build && cmake --build build -j
cd build && ctest --output-on-failure
```

### Build and run (Axis C)

Needs ROS 2, `livox_ros_driver2`, PCL and `small_gicp`. Put `axis_c_mapping/` in the `src/` folder
of a colcon workspace, then:

```bash
colcon build --packages-select axis_c_mapping
source install/setup.bash
ros2 run axis_c_mapping gicp_odometry <output_dir> <max_scans (0 = all)> <bag1> [bag2 ...]
```

The output directory must already exist.
