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
| Data and middleware | ROS. Clouds arrive as `sensor_msgs/PointCloud2`, recorded in rosbags. |
| Language | Python first (NumPy), port to C++ later where timing requires it. |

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
10. **The core of Axis B does not depend on ROS.** A small adapter converts each `PointCloud2` into a `Scan`; the rest of B only knows `Scan`. Offline, the adapter reads rosbags with the Python `rosbags` library (no ROS install needed). On the vehicle, the same adapter sits inside a ROS node. If the input format changes, only the adapter changes.
11. **Python first, C++ later.** Same classes and methods in both languages, so the port is class by class. Heavy parts use compiled libraries from Python (NumPy, SciPy KD-tree) before rewriting. Timing is measured on the onboard computer early; the first blocks to port are the ones over budget, and `ScanFilter` (reused by Axis D).

---

## 4. Data structures and classes

Decision: **each block is its own class and owns its own state** (object-oriented design). The `Odometry` class only calls the blocks in order. To swap a block (for example another ICP), write a new class with the same methods; nothing else changes.

### 4.1 Data (what travels between blocks)

```mermaid
classDiagram
    class Scan {
        timestamp_ns : int, start of sweep
        points : N x 3, vehicle frame, m
        point_times_ns : N, int, relative to timestamp_ns
        imu_samples : list of ImuSample, optional
    }
    class ImuSample {
        timestamp_ns : int
        angular_velocity : 3, rad/s, vehicle frame
        linear_acceleration : 3, m/s2, vehicle frame
    }
    class RegistrationResult {
        pose : T_map_vehicle 4x4
        fitness
        inliers
        residual
        iterations
        converged : bool
    }
    class Keyframe {
        id
        timestamp_ns : int, start of sweep
        pose : T_map_vehicle 4x4
        cloud
        fitness
        status : ok or degraded
    }
    Scan o-- ImuSample
    Scan ..> Keyframe : B turns some scans into
```

- `Scan` is built by the adapter from Format 1, with one timestamp per point. The adapter does all the cleaning once: points and IMU samples are already in the vehicle frame, IMU acceleration is in m/s² (the raw Livox IMU gives g, with the z axis flipped), and invalid points are dropped. No block after the adapter knows about sensor frames or units.
- **Times are integer nanoseconds everywhere**, and every time field says so in its name (`_ns`). A block that multiplies a time by a velocity converts to seconds at that line.
- `Keyframe` leaves for Axis C (Format 2).

### 4.2 Input (where a `Scan` comes from)

```mermaid
classDiagram
    class ScanSource {
        <<interface>>
        scans() iterator of Scan
    }
    class PointCloud2Adapter {
        calibration
        to_scan(cloud_msg, imu_msgs) Scan
    }
    class LivoxRawReader {
        calibration
        frame_period_ns : 100 ms
        add_packet(custom_msg)
        next_scan() Scan or None
    }
    class KittiReader {
        sequence_dir
        point_times_from_azimuth(points) point_times_ns
    }
    class Calibration {
        T_vehicle_lidar : 4x4
        T_lidar_imu : 4x4
        imu_accel_scale : 9.80665 if given in g
        load(path) Calibration
    }
    ScanSource <|.. PointCloud2Adapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    PointCloud2Adapter --> Calibration
    LivoxRawReader --> Calibration
```

Three sources, one interface. Everything after them only sees `Scan`.

- `PointCloud2Adapter` is the permanent one: it reads Format 1 as Axis A will publish it. Offline it reads rosbags; on the vehicle the same class sits inside a ROS node.
- `LivoxRawReader` is temporary, so B can be tested on our own recording before Axis A delivers Format 1. It follows `format_1_livox_conversion.md`: sort the packets by time, group them into 100 ms frames, drop the `(0, 0.463, 0)` placeholders, scale and rotate the IMU. It is removed (or handed to Axis A) once Format 1 exists.
- `KittiReader` reads the KITTI odometry `.bin` files, to measure accuracy against ground truth. KITTI has no IMU and no per-point time, so the time of each point is computed from its azimuth (the sensor spins at 10 Hz), as KISS-ICP does.
- `Calibration` is the only class that knows the calibration file. The file is separate from the Axis B config, because the extrinsics belong to the van, not to B: Axis A measures them and A, B and D read them.
- **IMU samples per scan:** each `Scan` carries only the samples taken during its own sweep (`timestamp_ns` to `timestamp_ns + 100 ms`). Deskew of scan k uses the samples of scan k; prediction of scan k needs the motion from scan k−1 to scan k, which are the samples of scan k−1, so `MotionPredictor` keeps them from the previous call. No sample is stored in two scans.

### 4.3 Blocks (who does the work)

```mermaid
classDiagram
    class Odometry {
        config
        current_pose
        scan_id
        process(scan) Keyframe or None
    }
    class Initializer {
        min_still_time_ns
        max_wait_ns
        add(scan)
        ready() bool
        initial_pose() T_map_vehicle 4x4
    }
    class MotionPredictor {
        last_motion
        last_timestamp_ns
        last_imu_samples
        predict(timestamp_ns) motion
        update(motion, scan)
    }
    class Deskewer {
        deskew(scan, motion) points at sweep start
    }
    class ScanFilter {
        min_range, max_range
        remove_ground : bool
        voxel_size
        apply(points) points
    }
    class Registration {
        <<interface>>
        register(points, local_map, guess) RegistrationResult
    }
    class KissIcp {
        max_iterations
        kernel : Geman-McClure
        threshold : AdaptiveThreshold
    }
    class DegradationCheck {
        min_inliers
        max_residual
        is_degraded(result) bool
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
    Odometry *-- Initializer
    Odometry *-- MotionPredictor
    Odometry *-- Deskewer
    Odometry *-- ScanFilter
    Odometry *-- Registration
    Odometry *-- DegradationCheck
    Odometry *-- LocalMap
    Odometry *-- KeyframeSelector
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
```

All thresholds (ranges, voxel size, map limits, keyframe 2 m / 30°) come from the config file, so they can change without touching the code. Axis D reuses `ScanFilter` as it is.

- **Deskew to the start of the sweep.** All points of a scan are moved to `timestamp_ns`, the same instant as the scan's pose, so pose and cloud in a keyframe always match. KISS-ICP deskews to the middle of the sweep, which halves the effect of a bad prediction; at 10 Hz the difference is a few cm, and consistency with `timestamp_ns` was preferred.
- **`AdaptiveThreshold` belongs to `KissIcp`.** It is still its own class in its own file, but only the ICP that needs it owns it. `Odometry` does not know it exists, and swapping the ICP takes the threshold with it.
- **One class decides "degraded".** `Registration` only measures (fitness, inliers, residual, iterations). `DegradationCheck` compares those numbers with the limits from the config and decides. `Odometry` only asks it, so the decision can be tested without running ICP.

### 4.4 One scan, step by step

```mermaid
sequenceDiagram
    participant S as ScanSource
    participant O as Odometry
    participant I as Initializer
    participant MP as MotionPredictor
    participant DS as Deskewer
    participant F as ScanFilter
    participant R as Registration
    participant LM as LocalMap
    participant DC as DegradationCheck
    participant K as KeyframeSelector
    participant C as Axis C
    S->>O: process(scan)
    opt not initialised yet
        O->>I: add(scan)
        I-->>O: ready? then initial_pose
        Note over O: scan dropped until ready, then current_pose = initial_pose
    end
    O->>MP: predict(scan.timestamp_ns)
    MP-->>O: guess motion
    O->>DS: deskew(scan, guess)
    DS-->>O: points
    O->>F: apply(points)
    F-->>O: filtered points
    O->>R: register(points, local map, guess)
    Note over R: KissIcp reads and updates its own AdaptiveThreshold
    R-->>O: result
    O->>DC: is_degraded(result)
    DC-->>O: degraded or ok
    alt ICP ok
        O->>O: current_pose = result.pose
        O->>MP: update(motion, scan)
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

### 4.5 Pose convention (Format 2)

A pose is a 4×4 matrix `T_map_vehicle`: it takes a point measured by the van and gives the same point in the map, `p_map = T_map_vehicle · p_vehicle`. Example: van at x = 10 m facing +x, a wall 5 m ahead of it → `p_map = (15, 0, 0)`. This is the same as `poseAbs` in the MATLAB prototype. Metres, float64, rotation in the top-left 3×3 block, translation in the last column.

---

## 5. Open questions for the team

**Format 1 (A → B)**
- ~~Are per-point timestamps provided?~~ **Yes** (2026-11-03). Which `PointCloud2` field holds them, and in which unit? (Depends on the LiDAR model, still unknown: Velodyne `time` in s, Ouster `t` in ns, Livox `timestamp`.) Still open: is the scan stamp the start, middle or end of the sweep?
- Vehicle frame convention (x forward, y left, z up?) and origin. Does A already remove the van's body?
- Does the IMU go through A? Units, rate, LiDAR–IMU calibration and time offset?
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
- ~~Implementation language?~~ **Python first, C++ later if needed** (2026-11-03).
- With only a low-quality GPS, what is the reference for the 5 cm accuracy target?
