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

## Axis A

_To be completed by the Axis A team._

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
