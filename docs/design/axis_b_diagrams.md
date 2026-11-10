# Axis B — Diagrams

All diagrams of Axis B in one place, without the text around them.
Explanations and decisions are in [axis_b_architecture.md](axis_b_architecture.md).

**How to edit:** copy a block into [mermaid.live](https://mermaid.live) to see changes live, then paste it back here. VS Code with the *Markdown Preview Mermaid Support* extension also previews them.
If you change a diagram here, update the same diagram in `axis_b_architecture.md`.

## 1. System overview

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

## 2. Axis B pipeline (per scan)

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

## 3. Data (UML classes)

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

## 4. Input (UML classes)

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

## 5. Blocks (UML classes)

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

## 6. One scan, step by step (UML sequence)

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
