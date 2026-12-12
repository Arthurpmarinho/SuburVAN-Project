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
| C | Map and loop closure | Format 2 | Format 3 | _TBD_ | [Axis C](#axis-c) |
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

## Axis C

_To be completed by the Axis C team._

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
| Tests | GoogleTest + CTest |
| Test data | KITTI odometry dataset; team recordings (ROS 2 bags, Livox LiDAR) |

### Repository layout

```
SuburVAN-Project/
├── README.md              # this file
├── axis_b_odometry/       # Axis B: C++ core library + tests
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

### How we work with Git

- `main` is the shared, stable branch. Nobody pushes to it directly: work on a branch and merge
  it with a pull request.
- Branch names are short and descriptive (for example `axis-b-update`, `segment-ground`).
- Commit messages start with a type: `feat:` (new code), `fix:` (bug fix), `docs:` (documentation),
  `test:`, `refactor:`.
- Run `git pull` before you start and before you push.
- Do not commit build output (`build/`) or large data files (recordings, datasets).
- Everything in the repository (code, comments, docs) is in English.
