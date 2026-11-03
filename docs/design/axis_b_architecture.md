# Axis B — Odometry architecture

**Status: DRAFT v4 (2026-11-03).** Owner: Axis B.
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
```

| Topic | Decision |
|---|---|
| Sensors | LiDARs are the main sensor (more can be added later). One IMU (accelerometer + gyroscope), not fully trusted. One low-quality GPS (metre-level error). |
| Absolute anchor | The map frame is the first pose of Axis B. Drift is corrected by Axis C, mainly by loop closure on the closed circuit. The GPS is only a weak anchor and sanity check in C; **Axis B does not use the GPS**. |
| Data flow | Forward only. Axis B never receives corrections from C. |
| Hardware | Mapping and localisation both run on the onboard computer (not at the same time). Mapping runs **live**. Budget: < 100 ms per scan. Fallback: record during mapping and run B afterwards. |
| Data and middleware | ROS. Clouds arrive as `sensor_msgs/PointCloud2`, recorded in rosbags. |
| Language | Python first (NumPy), port to C++ later where timing requires it. |

---

## 2. Axis B pipeline

Axis B answers one question: **how far did the van move since the previous scan?** It runs once per scan, at 10 Hz, on every scan.

```mermaid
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
```

| Step | What it does | Remembers between scans |
|---|---|---|
| Predict motion | Constant-velocity model: assumes the next 100 ms look like the last 100 ms. The IMU gyro improves rotation if present; B works without it. | last motion, last timestamp |
| Deskew | Corrects the smear inside one sweep (at 30 km/h the van moves ~0.83 m during one LiDAR revolution). Uses the predicted motion and per-point timestamps. | — |
| Filter | Min-range crop (removes the van's own body) → ROI 80 m → ground removal (optional, off by default for ICP) → voxel 0.2 m. One function, also used by Axis D. | — |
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
6. **Origin = first pose.** Roll and pitch come from IMU gravity while the van is stopped at the start, yaw = 0.
7. **Keyframe 2 m / 30°.** Starting values, tuned later. They are part of the Format 2 contract, so they must be agreed with Axis C.
8. **ICP failure → keep the prediction and flag *degraded*.** Axis C can down-weight those keyframes.
9. **All tunable numbers live in a config file**, so experiments only change one file.
10. **The core of Axis B does not depend on ROS.** A small adapter converts each `PointCloud2` into a `Scan`; the rest of B only knows `Scan`. Offline, the adapter reads rosbags with the Python `rosbags` library (no ROS install needed). On the vehicle, the same adapter sits inside a ROS node. If the input format changes, only the adapter changes.
11. **Python first, C++ later.** Same classes and methods in both languages, so the port is class by class. Heavy parts use compiled libraries from Python (NumPy, SciPy KD-tree) before rewriting. Timing is measured on the onboard computer early; the first blocks to port are the ones over budget, and `ScanFilter` (reused by Axis D).

---

## 4. Data structures and classes

Decision: **each block is its own class and owns its own state** (object-oriented design). The `Odometry` class only calls the blocks in order. To swap a block (for example another ICP), write a new class with the same methods; nothing else changes.

### 4.1 Data (what travels between blocks)

```mermaid
classDiagram
    class Scan {
        timestamp
        points : N x 3
        point_times : N
        imu_samples : list, optional
    }
    class RegistrationResult {
        pose : T_map_vehicle 4x4
        fitness
        iterations
        converged : bool
    }
    class Keyframe {
        id
        timestamp
        pose : T_map_vehicle 4x4
        cloud
        fitness
        status : ok or degraded
    }
    Scan ..> Keyframe : B turns some scans into
```

- `Scan` arrives from Axis A (Format 1), with one timestamp per point.
- `Keyframe` leaves for Axis C (Format 2).

### 4.2 Blocks (who does the work)

```mermaid
classDiagram
    class Odometry {
        config
        current_pose
        scan_id
        process(scan) Keyframe or None
    }
    class MotionPredictor {
        last_motion
        last_timestamp
        predict(timestamp) motion
        update(motion, timestamp)
    }
    class Deskewer {
        deskew(scan, motion) points
    }
    class ScanFilter {
        min_range, max_range
        remove_ground : bool
        voxel_size
        apply(points) points
    }
    class Registration {
        <<interface>>
        register(points, local_map, guess, threshold) RegistrationResult
    }
    class KissIcp {
        max_iterations
        kernel : Geman-McClure
    }
    class AdaptiveThreshold {
        recent_errors
        value() threshold
        update(guess, result)
    }
    class LocalMap {
        voxels
        max_distance, max_age
        add(points, pose)
        prune(pose, timestamp)
    }
    class KeyframeSelector {
        max_distance, max_angle
        last_keyframe_pose
        next_id
        select(pose, points, result) Keyframe or None
    }
    Odometry *-- MotionPredictor
    Odometry *-- Deskewer
    Odometry *-- ScanFilter
    Odometry *-- Registration
    Odometry *-- AdaptiveThreshold
    Odometry *-- LocalMap
    Odometry *-- KeyframeSelector
    Registration <|.. KissIcp
```

All thresholds (ranges, voxel size, map limits, keyframe 2 m / 30°) come from the config file, so they can change without touching the code. Axis D reuses `ScanFilter` as it is.

### 4.3 One scan, step by step

```mermaid
sequenceDiagram
    participant A as Axis A
    participant O as Odometry
    participant MP as MotionPredictor
    participant DS as Deskewer
    participant F as ScanFilter
    participant T as AdaptiveThreshold
    participant R as Registration
    participant LM as LocalMap
    participant K as KeyframeSelector
    participant C as Axis C
    A->>O: process(scan)
    O->>MP: predict(scan.timestamp)
    MP-->>O: guess motion
    O->>DS: deskew(scan, guess)
    DS-->>O: points
    O->>F: apply(points)
    F-->>O: filtered points
    O->>T: value()
    T-->>O: threshold
    O->>R: register(points, local map, guess, threshold)
    R-->>O: result
    alt ICP ok
        O->>O: current_pose = result.pose
        O->>T: update(guess, result)
        O->>MP: update(motion, timestamp)
        O->>LM: add(points, pose) and prune(pose, timestamp)
    else ICP degraded
        O->>O: current_pose = predicted pose, flag degraded
    end
    O->>K: select(pose, points, result)
    opt moved > 2 m or turned > 30 deg
        K-->>O: Keyframe
        O-->>C: Keyframe (Format 2)
    end
```

### 4.4 Pose convention (Format 2)

A pose is a 4×4 matrix `T_map_vehicle`: it takes a point measured by the van and gives the same point in the map, `p_map = T_map_vehicle · p_vehicle`. Example: van at x = 10 m facing +x, a wall 5 m ahead of it → `p_map = (15, 0, 0)`. This is the same as `poseAbs` in the MATLAB prototype. Metres, float64, rotation in the top-left 3×3 block, translation in the last column.

---

## 5. Open questions for the team

**Format 1 (A → B)**
- ~~Are per-point timestamps provided?~~ **Yes** (2026-11-03). Which `PointCloud2` field holds them, and in which unit? (Depends on the LiDAR model, still unknown: Velodyne `time` in s, Ouster `t` in ns, Livox `timestamp`.) Still open: is the scan stamp the start, middle or end of the sweep?
- Vehicle frame convention (x forward, y left, z up?) and origin. Does A already remove the van's body?
- Does the IMU go through A? Units, rate, LiDAR–IMU calibration and time offset?
- How is a LiDAR dropout signalled?

**Format 2 (B → C)**
- Is the pose convention in 4.4 OK for C?
- ~~Keyframe 2 m / 30°?~~ **C agrees** (2026-11-03), kept as config values so they can change.
- ~~Should the keyframe cloud keep the ground?~~ **Yes** (2026-11-03).
- Does C need the relative pose of every scan, or only keyframe poses?

**Team**
- ~~Must mapping run live?~~ **Yes, live** (2026-11-03).
- ROS 1 or ROS 2? (ROS 2 assumed.)
- Does the spec's ground removal apply to the ICP input, or only to the map?
- ~~Implementation language?~~ **Python first, C++ later if needed** (2026-11-03).
- With only a low-quality GPS, what is the reference for the 5 cm accuracy target?
