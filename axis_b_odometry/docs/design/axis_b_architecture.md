# Axis B: odometry architecture and status

Axis B estimates how the van moved since the previous scan. It aligns each LiDAR scan to a
small map of the last metres (ICP), 10 times per second. It reads the scans of
Axis A (Format 1) and sends keyframes with their poses to Axis C (Format 2). Axis B does not
correct long-term drift: that is the job of Axis C (loop closure).

This document covers the idea behind Axis B, how a scan goes through the pipeline, why the main
design choices were made, and how far the code has got. The detailed class design (all UML diagrams) is in
[`axis_b_uml.md`](axis_b_uml.md). The code is in [`axis_b_odometry/`](../../axis_b_odometry/).

Status last checked on 2026-12-12, on branch `axis-b-update` (commit `ead25cd`): 153 tests,
152 pass and 1 is disabled on purpose. Update the tables
in section 1 when you finish a class.

Contents:
1. [Status at a glance](#1-status-at-a-glance)
2. [System overview](#2-system-overview)
3. [Pipeline, one scan](#3-pipeline-one-scan)
4. [Design decisions](#4-design-decisions)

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
| input | `AxisAScanAdapter` | Not started | turns `/axis_a/cloud` + `/axis_a/imu` into `Scan`: drops invalid points, converts IMU from g to m/s², applies the calibration |
| input | `Calibration` | Not started | reads the calibration file owned by Axis A |
| input | `LivoxRawReader` | Not started | temporary; only if the raw bags are needed |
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
| Input (Format 1) | Two ROS 2 topics from Axis A (changed 2026-12-13): `/axis_a/cloud` (`PointCloud2` with `x, y, z, t`; `t` in seconds since the start of the sweep; header stamp = start of the sweep) and `/axis_a/imu` (raw IMU in g, with corrected time stamps). Our adapter joins them: it takes the IMU samples that fall inside the sweep. Axis A does not drop invalid points and its calibration is still the identity, so the adapter does the cleaning. |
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

### How a scan is matched

Every scan is registered, not one in ten. At 10 Hz the van moves very little between two scans, so repeating the last motion gives a good first guess, even during braking. A brake of 3 m/s² puts the guess off by a few centimetres, and ICP corrects that. Estimating the motion by detecting objects was rejected, since it would already be a registration and would not fit in 100 ms.

The first guess comes from the previous ICP result. The IMU is optional. The error of an accelerometer grows with the square of time, so it is not used as an anchor. The gyroscope stays accurate over 100 ms and is used in curves when it is available. B also runs without any IMU, as with KITTI.

Each scan is matched against a local map and not against the previous scan. A denser reference lets ICP converge in fewer iterations and drift less. The map only covers the last metres, so the time per scan does not grow along the circuit.

### What B does not do

B does not correct drift. Without an external reference it has no way of measuring its own error, so that is left to Axis C, by loop closure. The data flows only from B to C.

### Start, failures and keyframes

The origin of the map is the first pose. `Initializer` waits until the van has been still for about 2 s, then takes roll and pitch from gravity in the IMU and sets yaw to 0. If the van never stops, or if there is no IMU, roll and pitch are set to 0.

When ICP fails, the prediction is kept and the scan is marked as degraded. Axis C can give less weight to those keyframes. Degraded scans are not added to the local map. After 5 degraded scans in a row B is `LOST`, the local map is reset at the extrapolated pose and the next keyframe is marked `RESET`.

A keyframe is made every 2 m or 30°. Both values are starting points, to be tuned, and were agreed with Axis C.

| Choice | Why |
|---|---|
| C++17, decided 2026-11-24 | team constraint, and a later port is avoided |
| One class per block | another ICP can be tried by writing one new class |
| Core without ROS, only `AxisAScanAdapter` knows Axis A's format | if Axis A changes its output again, only the adapter changes |
