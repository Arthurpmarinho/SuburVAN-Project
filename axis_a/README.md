# Axe A : synchronisation et fusion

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
