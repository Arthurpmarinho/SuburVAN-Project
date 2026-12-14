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
| A | Sensors and fusion | raw LiDAR and IMU | Format 1 | [`axis_a/`](axis_a/) | [Axis A](#axis-a-sensors-and-fusion) |
| B | Odometry | Format 1 | Format 2 | [`axis_b_odometry/`](axis_b_odometry/) | [Axis B](#axis-b-odometry) |
| C | Map and loop closure | Format 2 | Format 3 | [`axis_c_mapping/`](axis_c_mapping/) | [Axis C](#axis-c-mapping-and-loop-closure) |
| D | Localisation and tests | Format 3 and live scans | pose of the van, accuracy and timing report | _no code yet_ | [Axis D](#axis-d-localisation-and-tests) |

---

## Axis A: sensors and fusion

Owner: `@Philippe-Faye`. Code: [`axis_a/`](axis_a/) (ROS 2 package `axis_a`, C++). Full notes, in French: [`axis_a/README.md`](axis_a/README.md).

### What it does

The Livox LiDAR does not send a whole scan. It sends small packets (`CustomMsg`) of a few
milliseconds each (86,091 packets in 523 s in the recording, about 165 per second). The project
needs one scan every 100 ms (10 Hz) where every point has its exact time. The `axis_a` node does
four things.

1. Gives each point its time: `timebase + offset_time`, in seconds since the start of the scan.
2. Applies a rigid transformation to the vehicle frame (`extrinsic_R`, `extrinsic_t`).
3. Groups the packets into 100 ms scans. If there is a gap of more than 50 ms between two
   packets, the scan being built is dropped.
4. Republishes the IMU with a corrected clock (`imu_offset_ns`).

The goal is Format 1: a dated cloud, so Axis B does not need to know the sensor. The GPS (`/fix`)
does not go through Axis A; it goes straight to Axis C.

### Interfaces

| Direction | Topic | Message | Content |
|---|---|---|---|
| In | `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | raw LiDAR packets |
| In | `/livox/imu` | `sensor_msgs/msg/Imu` | raw IMU |
| Out (Format 1) | `/axis_a/cloud` | `sensor_msgs/msg/PointCloud2` | fields `x, y, z, t` (`float32`); metres; `t` in seconds since the start of the scan; `header.stamp` = start of the scan; `frame_id` = `vehicle` |
| Out (Format 1) | `/axis_a/imu` | `sensor_msgs/msg/Imu` | IMU with corrected time stamps |

### Status (2026-12-14)

| Part | Status |
|---|---|
| Analysis of the company recording (LiDAR, IMU, GPS; 523 s) | Done |
| Livox message package (`scripts/setup_livox_msgs.sh`) | Done |
| Time stamp for each point | Done |
| Transformation to the vehicle frame (parameters, identity by default) | Done |
| 100 ms scans with gap detection | Done |
| IMU republished with clock correction, clock check at start | Done |
| Real extrinsic calibration (from the company) | Not started |
| IMU converted to the vehicle frame (and to m/s²) | Not started |
| Removal of invalid points (NaN) | Not started |
| Several LiDARs (only one `lidar_id` in the recording) | Not started |
| Automatic tests | Not started |
| Timing on the onboard computer | Not started |

Tested on the first 90 s of the recording (`rawlidar_complet`, replayed with `ros2 bag play`),
910 scans, ROS 2 Jazzy: about 10.5 scans per second (to measure again with `ros2 topic hz`),
76,800 to 91,100 points per scan, 20 to 22 IMU samples per scan, no gap, LiDAR minus IMU clock
difference of -0.008 s at the start. The full 523 s recording is still to be tested.

### Known limitations

- The calibration is the identity, so the cloud is not yet in a true vehicle frame.
- The IMU is still raw: acceleration in g, in the Livox frame.
- Invalid points are not removed. Axis B removes them on its side.
- The notes in `axis_a/` are still in French.

---

## Axis B: odometry

Owner: Arthur (`@Arthurpmarinho`). Code: [`axis_b_odometry/`](axis_b_odometry/). Design: [`axis_b_odometry/docs/design/axis_b_architecture.md`](axis_b_odometry/docs/design/axis_b_architecture.md) and [`axis_b_odometry/docs/design/axis_b_uml.md`](axis_b_odometry/docs/design/axis_b_uml.md).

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
| In (from A) | Format 1: ROS 2 topics `/axis_a/cloud` (`PointCloud2`) and `/axis_a/imu` (`Imu`) | one LiDAR sweep: points `x, y, z, t` (`t` = time inside the sweep, in seconds), start time in the header; the IMU samples of that sweep are taken from `/axis_a/imu` by Axis B |
| Out (to C) | Format 2: keyframes | pose `T_map_vehicle`, cloud in the vehicle frame, time, status (`OK`, `DEGRADED`, `RESET`). Exact message still to agree with Axis C |

### Status (2026-12-12)

*Done* means implemented and tested, *In progress* means started, *Not started* means nothing is written yet.

| Part | Status |
|---|---|
| Data types (`Pose`, `Motion`, `Scan`, `Keyframe` and others) | Done |
| Input: KITTI reader (public test dataset) | Done |
| Input: Axis A adapter (`/axis_a/cloud` + `/axis_a/imu`) | Not started |
| Filtering (range crop, ground removal, voxel grid) | Done |
| Local map | In progress |
| Motion prediction and deskew | Not started |
| ICP and its health check | Not started |
| Keyframes | Not started |
| Pipeline (`Odometry`) and ROS 2 node | Not started |

153 unit tests (152 pass, 1 disabled on purpose). Details, class by class, in
[`axis_b_odometry/docs/design/axis_b_architecture.md`](axis_b_odometry/docs/design/axis_b_architecture.md).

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

## Axis D: localisation and tests

### What it does

Axis D makes the van find itself on the map built in phase 1, live, and measures whether the
5 cm goal is reached. It does three things.

1. Scan-to-map ICP. The live scan goes through the same filter as in Axis B (the `ScanFilter` of
   Axis B is reused as it is). Then it is matched against the stored map, not against the previous
   scan. The first guess is the previous pose plus the motion model. Unlike Axis B, errors do not
   add up, because every scan is compared with the same fixed map.
2. Relocalisation. At start the van does not know where it is, so there is no previous pose. Scan
   Context compares the current scan with the descriptor database from Axis C and finds the place
   on the map. The same mechanism recovers from a lost track during a drive.
3. Measurement. Two numbers decide whether the project succeeds: the pose error against the GPS
   reference, and the computing time per scan, which must stay under 100 ms on the onboard
   computer.

Measuring is kept in Axis D on purpose: the person who measures must not be the person who tunes
the matching parameters.

### Tests across the project

Because Axis D has little code yet, the team also helps Axis A and Axis B with tests. For Axis B
the idea is:

| Test | What it checks |
|---|---|
| Unit tests (GoogleTest, run with `ctest`) | each class of Axis B alone: data types, filters, KITTI reader, local map |
| KITTI sequences | drift of the Axis B trajectory against the true path (target: below 2 %) |
| Replay of the company recording | the Axis A to Axis B chain works on real data: time stamps, gaps, invalid points |
| Timing | time per scan stays under 100 ms |

### Interfaces

| Direction | Format | Content |
|---|---|---|
| In | Format 3 from Axis C | the map and the descriptor database |
| In | live scans | same cleaning as Axis B |
| Out | pose of the van | 10 Hz, no GPS in the loop |
| Out | report | pose error and time per scan |

### Status (2026-12-14)

| Part | Status |
|---|---|
| Scan-to-map ICP | Not started |
| Relocalisation with Scan Context | Not started |
| Accuracy and timing measurement | Not started |
| Tests for Axis A and Axis B | In progress |

Until Axis C delivers the real map, Axis D can start with any existing map, even one built from a
public dataset.

---

## Software

### Stack

| Item | Choice |
|---|---|
| Language | C++17 |
| Middleware | ROS 2 Jazzy (used by Axis A) |
| Build | CMake 3.16+ (colcon for the ROS packages) |
| Math | Eigen 3.3+ |
| Point clouds and registration (Axis C) | PCL, `small_gicp` |
| Tests | GoogleTest + CTest |
| Test data | KITTI odometry dataset; team recordings (ROS 2 bags, Livox LiDAR) |

### Repository layout

```
SuburVAN-Project/
├── README.md              # this file
├── axis_a/                # Axis A: ROS 2 node (sensors and fusion)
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

### Build and run (Axis A)

Needs ROS 2 Jazzy, `colcon` and the Livox message package (created by a script). Run these from
the `axis_a/` folder.

```bash
# 1. Livox messages (once)
mkdir -p ~/ws_lidar/src
bash scripts/setup_livox_msgs.sh ~/ws_lidar

# 2. Copy this folder into the workspace and build
cp -r . ~/ws_lidar/src/axis_a
cd ~/ws_lidar
source /opt/ros/jazzy/setup.bash
colcon build --merge-install
source install/setup.bash

# 3. Run the node (terminal 1)
ros2 run axis_a axis_a --ros-args --params-file ~/ws_lidar/src/axis_a/config/axis_a.yaml

# 4. Replay the recording (terminal 2, after sourcing the workspace)
ros2 bag play <path_to_bag> --topics /livox/lidar /livox/imu

# 5. Check (terminal 3)
ros2 topic hz /axis_a/cloud
```

Parameters (`config/axis_a.yaml`): `window_ms`, `max_gap_ms`, `imu_offset_ns`, `frame_id`,
`extrinsic_R`, `extrinsic_t`.
