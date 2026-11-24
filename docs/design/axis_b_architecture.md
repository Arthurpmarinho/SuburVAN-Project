# Axis B — Odometry architecture

**Status: DRAFT v5 (2026-11-24): language is now C++17 and Format 1 is the one Axis A really publishes.** Owner: Axis B.
Built step by step in design sessions, then reviewed by a critic/judge pass.
Interface details live in `docs/interfaces/` (on branch `b/odometry` until it is merged). This file explains *how* Axis B works and *why*.

Contents:
1. [System overview](#1-system-overview)
2. [Axis B pipeline](#2-axis-b-pipeline)
3. [Design decisions](#3-design-decisions)
4. [Data structures and classes](#4-data-structures-and-classes)
5. [Open questions for the team](#5-open-questions-for-the-team)

---

## 1. System overview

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
| Absolute anchor | The map frame is the first pose of Axis B. Drift is corrected by Axis C, mainly by loop closure on the closed circuit. The GPS is only a weak anchor and sanity check in C; **Axis B does not use the GPS**. |
| Data flow | Forward only. Axis B never receives corrections from C. |
| Hardware | Mapping and localisation both run on the onboard computer (not at the same time). Mapping runs **live**. Budget: < 100 ms per scan. Fallback: record during mapping and run B afterwards. |
| Data and middleware | ROS 2. Axis A publishes `scan_msgs/Scan` (cloud with per-point time + IMU samples) on `/axis_a/scan`; recordings are rosbags. |
| Language | **C++17** (the team's constraint, decided 2026-11-24). The Python datatypes written earlier stay as the executable specification and reference tests. |

---

## 2. Axis B pipeline

Axis B answers one question: **how far did the van move since the previous scan?** It runs once per scan, at 10 Hz, on every scan.

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'lineColor': '#9aa0a6'}}}%%
flowchart LR
    IN["Format 1: cloud + per-point time + IMU"] --> DS[Deskew]
    subgraph Filter [Filter, shared with Axis D]
        direction LR
        MR[Min-range crop] --> ROI[ROI 80 m] --> GR[Ground removal, optional] --> VX[Voxel 0.2 m]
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
    KF -->|yes| OUT["Format 2: id, time, pose, cloud, fitness, status"]
    CFG[(config file)] -.-> Filter
    CFG -.-> KF
    linkStyle default stroke:#9aa0a6,stroke-width:2px
```

| Step | What it does | Remembers between scans |
|---|---|---|
| Predict motion | Constant-velocity model: assumes the next 100 ms look like the last 100 ms. The IMU gyro improves rotation if present; B works without it. | last motion, last timestamp |
| Deskew | Corrects the smear inside one sweep (at 30 km/h the van moves ~0.83 m during one LiDAR revolution). Uses the predicted motion and per-point timestamps. | — |
| Filter | Min-range crop around the sensor position (removes the van's own body; `crop_range` takes a `center`, because in the vehicle frame the origin is not the sensor) → ROI 80 m → ground removal (optional, off by default for ICP) → voxel 0.2 m. One function, also used by Axis D. | — |
| ICP | Registers the scan against the local map (KISS-ICP style), with a robust kernel and an iteration cap. | — |
| Adaptive threshold | Search radius for point pairs. Grows when recent predictions were wrong, shrinks when motion is smooth. Updated only when the van moves (> ~0.1 m). | recent errors |
| ICP ok? | Low inliers, high residual or hitting the iteration cap marks the scan as *degraded*; the prediction is kept. | — |
| Local map | Voxel map of recent scans. Forgets points by distance (80 m) **and** by age, so B never closes a loop by accident. | local map |
| Keyframe | New keyframe when the van moved > 2 m or turned > 30° since the last keyframe. A stopped van produces no keyframes. | last keyframe pose |

---

## 3. Design decisions

Each decision with the reason behind it.

1. **Register every scan, not one in ten.** At 10 Hz the motion between scans is small, so the constant-velocity guess is good even when the van brakes (a 3 m/s² brake gives a guess error of a few cm, which ICP corrects easily).
2. **The initial guess comes from the previous ICP result.** Detecting objects to estimate motion would already be a registration, too expensive inside 100 ms.
3. **The IMU is optional.** Accelerometer drift grows with time squared, so it cannot be an absolute anchor. The gyroscope is very good over 100 ms and helps in curves.
4. **Scan-to-local-map, not scan-to-scan.** A denser reference makes ICP converge in fewer iterations and drift less. The map is bounded, so cost per scan stays constant over the whole circuit.
5. **B does not correct drift.** It cannot measure its own error without an external reference. The feedback loop lives in Axis C (loop closure).
6. **Origin = first pose, found by `Initializer`.** Roll and pitch come from IMU gravity while the van is stopped at the start, yaw = 0. `Initializer` waits until the van has been still for `min_still_time_ns` (a few seconds; at 200 Hz, 2 s already gives 400 IMU samples to average). `Odometry` drops scans until it is ready. If the van never stops within `max_wait_ns`, or there is no IMU (KITTI), it starts with roll = pitch = 0.
7. **Keyframe 2 m / 30°.** Starting values, tuned later. They are part of the Format 2 contract, so they must be agreed with Axis C.
8. **ICP failure → keep the prediction and flag *degraded*.** Axis C can down-weight those keyframes. A degraded scan never goes into the local map, so a bad scan cannot spoil it. Known risk: if ICP fails for many scans in a row, the local map gets old and B may not recover; restarting the local map after N degraded scans was considered and left out for now.
9. **All tunable numbers live in a config file**, so experiments only change one file.
10. **The core of Axis B does not depend on ROS.** A small adapter (`AxisAScanAdapter`) converts each `scan_msgs/Scan` into a `Scan`; the rest of B only knows `Scan`. Offline, the adapter reads rosbags with `rosbag2_cpp`. On the vehicle, the same adapter sits inside a ROS node. If the input format changes, only the adapter changes.
11. **C++17 from the start** (2026-11-24). It is the team's constraint, and it avoids porting later. The design does not change: the same classes and methods, with Eigen for the maths and a KD-tree library for the local map. Timing is measured on the onboard computer early, on the first end-to-end slice. The Python datatypes already written are kept as the specification and as reference tests for the C++ classes.

---

## 4. Data structures and classes

Moved to [axis_b_uml.md](axis_b_uml.md) (all UML diagrams and their explanations).

---

## 5. Open questions for the team

**Format 1 (A → B)**
- ~~Are per-point timestamps provided?~~ **Yes** (2026-11-03). Which `PointCloud2` field holds them, and in which unit? (Depends on the LiDAR model, still unknown: Velodyne `time` in s, Ouster `t` in ns, Livox `timestamp`.) ~~Scan stamp~~ **start of the 100 ms window** (Axis A guide, 2026-11-17). The LiDAR model is a Livox; per-point time is `t`, float32 seconds since the start of the scan (see [axis_b_uml.md](axis_b_uml.md), section 2.2).
- Vehicle frame convention (x forward, y left, z up?) and origin. Does A already remove the van's body?
- ~~Does the IMU go through A?~~ **Yes**: `imu_samples` in `scan_msgs/Scan`, raw (g, original stamps). Still open: LiDAR–IMU clock offset (A should publish corrected stamps) and the calibration, still the identity.
- How is a LiDAR dropout signalled?

**Format 2 (B → C)**
- Is the pose convention in 4.5 OK for C?
- Keyframe time is `timestamp_ns` (integer ns, start of the sweep), the same rule as inside B. To be confirmed with C.
- ~~Keyframe 2 m / 30°?~~ **C agrees** (2026-11-03), kept as config values so they can change.
- ~~Should the keyframe cloud keep the ground?~~ **Yes** (2026-11-03).
- Does C need the relative pose of every scan, or only keyframe poses?

**Team**
- ~~Must mapping run live?~~ **Yes, live** (2026-11-03).
- ROS 1 or ROS 2? (ROS 2 assumed.)
- Does the spec's ground removal apply to the ICP input, or only to the map?
- ~~Implementation language?~~ **C++17** (2026-11-24; was "Python first" on 2026-11-03).
- ROS 2 distribution: the Axis A guide uses Jazzy, the mid-term slides say Lyrical (Ubuntu 26.04). To be fixed by the team.
- With only a low-quality GPS, what is the reference for the 5 cm accuracy target?
