# Axis B: odometry architecture and status

Axis B estimates how the van moved since the previous scan. It aligns each LiDAR scan to a
small map of the last metres (ICP), 10 times per second. It reads the scans of
Axis A (Format 1) and sends keyframes with their poses to Axis C (Format 2). Axis B does not
correct long-term drift: that is the job of Axis C (loop closure).

This document explains the idea of Axis B, how its pipeline works, the design decisions, and what
is done in the code. The detailed class design (all UML diagrams) is in
[`axis_b_uml.md`](axis_b_uml.md). The code is in [`axis_b_odometry/`](../../axis_b_odometry/).

Status last checked on 2026-12-12, on branch `axis-b-update` (commit `ead25cd`): 153 tests,
152 pass and 1 is disabled on purpose (see [Known issues](#6-known-issues)). Update the tables
in section 1 when you finish a class.

Contents:
1. [Status at a glance](#1-status-at-a-glance)
2. [System overview](#2-system-overview)
3. [Pipeline, one scan](#3-pipeline-one-scan)
4. [Design decisions](#4-design-decisions)
5. [UML diagrams](#5-uml-diagrams)
6. [Known issues](#6-known-issues)
7. [Open questions for the team](#7-open-questions-for-the-team)

---

## 1. Status at a glance

Status values: *Done* means implemented and tested, *In progress* means started, *Not started* means nothing is written yet.

| UML package | What it does | Status | Tests |
|---|---|---|---|
| `datatypes` | Plain data that travels between blocks (poses, scans, results) | Done | 67 |
| `input` | Reads scans from a source and turns them into a `Scan` | In progress (KITTI done, Axis A not yet) | 21 |
| `filtering` | Cleans a cloud: range crop, ground removal, voxel grid | Done | 64 (+1 disabled) |
| `motion` | Waits for a still start, predicts the next motion, deskews | Not started | 0 |
| `registration` | ICP (KISS-ICP style) and its health check | Not started | 0 |
| `local_map` | Voxel map of the last metres, used as the ICP reference | In progress | 1 |
| `keyframes` | Decides when to make a keyframe and writes it out | Not started | 0 |
| `pipeline` | `Odometry`: calls the blocks in order, keeps the tracking state | Not started | 0 |
| `ros_node` | ROS 2 wrapper: subscribes to Axis A, publishes to Axis C | Not started | 0 |

Planned order: finish `local_map`, then `registration`, `motion` and `keyframes`. With those,
`pipeline` can run end to end on KITTI. After that come `AxisAScanAdapter` and `ros_node`.

### Class by class

| Package | Class / function | Status | Notes |
|---|---|---|---|
| datatypes | `Pose` | Done | `T_map_vehicle`; rejects a matrix that is not a rotation |
| datatypes | `Motion` | Done | `T_prev_curr` + duration; `scale`, `apply_scaled` (screw motion) |
| datatypes | `Scan` | Done | points in the vehicle frame, per-point times relative to sweep start, IMU of its own sweep |
| datatypes | `ImuSample` | Done | |
| datatypes | `RegistrationResult` | Done | |
| datatypes | `Keyframe` | Done | cloud in the vehicle frame |
| datatypes | `ScanResult` | Done | one per processed scan |
| datatypes | `TrackingStatus`, `KeyframeStatus` | Done | enums |
| datatypes | `NeighborSearch` | Done | interface; `LocalMap` implements it |
| input | `ScanSource` | Done | interface; `next()` returns `std::optional<Scan>` |
| input | `KittiReader` | Done | reads `velodyne/*.bin` + `times.txt` |
| input | `AxisAScanAdapter` | Not started | turns `scan_msgs/Scan` into `Scan`: drops invalid points, converts IMU from g to m/s², applies the calibration |
| input | `Calibration` | Not started | reads the calibration file owned by Axis A |
| input | `LivoxRawReader` | Not started | temporary; only if we need the raw bags |
| filtering | `crop_range` | Done | min/max range around the LiDAR position |
| filtering | `voxel_downsample` | Done | |
| filtering | `segment_ground` | Done | RANSAC plane, fixed seed |
| filtering | `ScanFilter` | Done | crop, optional ground removal, voxel grid; one instance for ICP, one for keyframes |
| motion | `Initializer` | Not started | waits until the van is still for about 2 s; without IMU starts at identity |
| motion | `MotionPredictor` | Not started | constant velocity |
| motion | `Deskewer` | Not started | deskew to sweep start |
| registration | `Registration` | Not started | interface, so GICP can be added later |
| registration | `KissIcp`, `AdaptiveThreshold` | Not started | |
| registration | `DegradationCheck` | Not started | decides if an ICP result is bad |
| local_map | `LocalMap` | In progress | constructor, checks and `clear()` done; `add`, `prune`, `nearest` are still empty; KD-tree library not chosen yet |
| keyframes | `KeyframeSelector` | Not started | new keyframe every 2 m or 30° |
| keyframes | `KeyframeSink`, `KeyframeFileWriter` | Not started | |
| pipeline | `Odometry`, `TrackingState`, `Config` | Not started | |
| ros_node | `OdometryNode`, `RosKeyframePublisher` | Not started | only folder that may include `rclcpp` |

---

## 2. System overview

The van drives a closed circuit. Phase 1 builds a map. Phase 2 localises against that map, live, without GPS.

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'lineColor': '#9aa0a6'}}}%%
flowchart LR
    L[LiDARs 1..N] --> A[Axis A: sync + fuse]
    IMU[IMU: accel + gyro] --> A
    GPS[Low-quality GPS] -.->|weak anchor| C
    subgraph Phase1 [Phase 1: build the map]
        A -->|"Format 1: cloud + per-point time + IMU"| B[Axis B: odometry]
        B -->|"Format 2: keyframes"| C[Axis C: loop closure + map]
    end
    subgraph Phase2 [Phase 2: localise, live]
        D[Axis D: localisation]
    end
    C -->|"Format 3: map + descriptors"| D
    B -. reuses filter code .-> D
    linkStyle default stroke:#9aa0a6,stroke-width:2px
```

| Topic | Decision |
|---|---|
| Sensors | LiDARs are the main sensor (more can be added later). One IMU (accelerometer + gyroscope), not fully trusted. One low-quality GPS (metre-level error). |
| Absolute anchor | The map frame is the first pose of Axis B. Drift is corrected by Axis C, mainly by loop closure on the closed circuit. The GPS is only a weak anchor and sanity check in C; Axis B does not use the GPS. |
| Data flow | Forward only. Axis B never receives corrections from C. |
| Hardware | Mapping and localisation both run on the onboard computer (not at the same time). Mapping runs live. Budget: < 100 ms per scan. Fallback: record during mapping and run B afterwards. |
| Input (Format 1) | ROS 2 topic `/axis_a/scan`, message `scan_msgs/Scan`: header stamp = start of the sweep, `PointCloud2` with `x, y, z, t` (t in seconds since the start of the sweep), raw IMU samples in g. Axis A does not drop invalid points and its calibration is still the identity, so our adapter does the cleaning. |
| Output (Format 2) | Keyframes: pose `T_map_vehicle`, cloud in the vehicle frame, time, status (`OK`, `DEGRADED`, `RESET`). Exact message still to agree with Axis C. |
| Language | C++17 (the team's constraint, decided 2026-11-24). The earlier Python prototype (branch `axis-b-uml-update`) is only a reference now; its tests were ported. |

---

## 3. Pipeline, one scan

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'lineColor': '#9aa0a6'}}}%%
flowchart LR
    IN["Format 1: cloud + per-point time + IMU"] --> DS[Deskew]
    subgraph Filter [Filter, shared with Axis D]
        direction LR
        MR[Min-range crop] --> ROI[Max range] --> GR[Ground removal, optional] --> VX[Voxel grid]
    end
    DS --> MR
    VX --> R[ICP: robust kernel, iteration cap]
    P[Predict motion] -->|initial guess| R
    P -->|motion during sweep| DS
    IMU[IMU, optional] -.-> P
    TH[Adaptive threshold] <--> R
    R --> H{ICP ok?}
    H -->|no| DEG[Flag degraded, keep prediction]
    H -->|yes| POSE[Absolute pose]
    POSE --> LM["Local map: forget by distance and age"]
    LM -->|reference cloud| R
    POSE --> KF{"moved > 2 m or turned > 30 deg?"}
    KF -->|yes| OUT["Format 2: id, time, pose, cloud, status"]
    CFG[(config file)] -.-> Filter
    CFG -.-> KF
    linkStyle default stroke:#9aa0a6,stroke-width:2px
```

| Step | What it does | Remembers between scans |
|---|---|---|
| Predict motion | Constant-velocity model: assumes the next 100 ms look like the last 100 ms. The IMU gyro improves rotation if present; B works without it. | last motion, last timestamp |
| Deskew | Corrects the smear inside one sweep (at 30 km/h the van moves ~0.83 m during one LiDAR revolution). Uses the predicted motion and per-point timestamps. | nothing |
| Filter | Min-range crop around the sensor position, which removes the van's own body, then max range, optional ground removal and voxel grid. By default the ground is kept for ICP. Also used by Axis D. | nothing |
| ICP | Registers the scan against the local map (KISS-ICP style), with a robust kernel and an iteration cap. | nothing |
| Adaptive threshold | Search radius for point pairs. Grows when recent predictions were wrong, shrinks when motion is smooth. Updated only when the van moves (> ~0.1 m). | recent errors |
| ICP ok? | Low inliers, high residual or hitting the iteration cap marks the scan as *degraded*; the prediction is kept. | number of degraded scans in a row |
| Local map | Voxel map of recent scans (1 m voxels, at most 20 points each). Forgets points by distance and by age, so B never closes a loop by accident. | local map |
| Keyframe | New keyframe when the van moved > 2 m or turned > 30° since the last keyframe. A stopped van produces no keyframes. | last keyframe pose |

Range limits and voxel sizes are config values (the team prototype uses 0.5 to 60 m and 25 cm voxels).

`Odometry` is in one of four states: `INITIALISING` (waiting for a still
start), `FIRST_SCAN` (seeding the local map), `TRACKING`, `LOST`. After 5 degraded scans in a row,
or when two scans are more than 1 s apart (the recordings have gaps of 14 to 44 s), B resets the
local map and the next keyframe is marked `RESET`. The state diagram is in section 4.1 of the UML document.

---

## 4. Design decisions

Each decision comes with its reason.

1. Register every scan, not one in ten. At 10 Hz the motion between scans is small, so the constant-velocity guess is good even when the van brakes (a 3 m/s² brake gives a guess error of a few cm, which ICP corrects easily).
2. The initial guess comes from the previous ICP result. Detecting objects to estimate motion would already be a registration, too expensive inside 100 ms.
3. The IMU is optional. Accelerometer drift grows with time squared, so it cannot be an absolute anchor. The gyroscope is very good over 100 ms and helps in curves.
4. Scan-to-local-map, not scan-to-scan. A denser reference makes ICP converge in fewer iterations and drift less. The map is bounded, so the cost per scan stays constant over the whole circuit.
5. B does not correct drift. It cannot measure its own error without an external reference. The feedback loop lives in Axis C (loop closure).
6. The origin is the first pose, found by `Initializer`. Roll and pitch come from IMU gravity while the van is stopped at the start, yaw = 0. `Initializer` waits until the van has been still for about 2 s. If the van never stops, or there is no IMU (KITTI), it starts with roll = pitch = 0.
7. Keyframe 2 m / 30°. Starting values, tuned later. Agreed with Axis C; kept in the config.
8. When ICP fails, B keeps the prediction and flags the scan as degraded. Axis C can down-weight those keyframes. A degraded scan never goes into the local map, so a bad scan cannot spoil it. After 5 degraded scans in a row B is `LOST`: it resets the local map at the extrapolated pose and marks the next keyframe `RESET`.
9. All tunable numbers live in a config file, so experiments only change one file.
10. The core of Axis B does not depend on ROS. `AxisAScanAdapter` converts each `scan_msgs/Scan` into a `Scan`; the rest of B only knows `Scan`. Offline, scans can also come from KITTI or rosbags. If the input format changes, only the adapter changes.
11. One class per block, each block owns its state. `Odometry` only calls the blocks in order. To swap a block (for example GICP instead of KISS-ICP), write a new class with the same methods.
12. C++17 from the start (2026-11-24). It is the team's constraint and avoids porting later. Eigen for the maths, a KD-tree library for the local map. `Pose`/`Motion` reject non-rotations; `Scan`, `Keyframe` and `ImuSample` own copies of their data and cannot be changed after creation.

---

## 5. UML diagrams

All class, state and sequence diagrams are in [`docs/design/axis_b_uml.md`](axis_b_uml.md):

1. Overview: the packages (one per folder) and their classes, with `pipeline` on top.
2. Each package in detail.
3. Complete class diagram.
4. One scan, step by step: tracking states and the order of the calls.
5. to 7. What changed after the design review (2026-11-16), after reading the Axis A guide (2026-11-24) and after the first C++ implementation (2026-12-12).

The diagrams use C++ types and show the real constructors and methods of the classes already written.

To edit a diagram, copy the block into [mermaid.live](https://mermaid.live) to see
changes live, then paste it back. VS Code with the *Markdown Preview Mermaid Support* extension
also previews them.

---



## 6. Known issues

- Disabled test `SegmentGroundEdge.DISABLED_ACeilingBiggerThanTheFloorIsNotChosenAsGround`:
  `segment_ground` does not know where the sensor is, so in a tunnel a big ceiling can be chosen
  as the ground. Open design question; ground is kept in ICP by default, so it does not block ICP.
- The KD-tree library for `LocalMap::nearest` not chosen yet (nanoflann or the one in small_gicp).

---

## 7. Open questions for the team

### Format 1, from A to B
- Vehicle frame convention (x forward, y left, z up?) and origin. Does A remove the van's body?
- LiDAR-IMU clock offset (A should publish corrected stamps) and the calibration, still the identity.
- How is a LiDAR dropout signalled?

### Format 2, from B to C
- Does C need the pose of every scan, or only keyframe poses?
- Keyframe time is `timestamp_ns` (integer ns, start of the sweep), the same rule as inside B. To be confirmed with C.
- Exact ROS 2 message for keyframes.

### Team
- ROS 2 distribution: the Axis A guide uses Jazzy, the mid-term slides say Lyrical. To be fixed by the team.
- With only a low-quality GPS, what is the reference for the 5 cm accuracy target?

How to build, run the tests and the code style: [`axis_b_odometry/README.md`](../../axis_b_odometry/README.md).
