# Axis B — Diagrams

All diagrams of Axis B in one place, without the text around them.
Explanations and decisions are in [axis_b_architecture.md](axis_b_architecture.md).

**How to edit:** copy a block into [mermaid.live](https://mermaid.live) to see changes live, then paste it back here. VS Code with the *Markdown Preview Mermaid Support* extension also previews them.
If you change a diagram here, update the same diagram in `axis_b_architecture.md`.

## 1. System overview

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

## 2. Axis B pipeline (per scan)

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

## 3. Data (UML classes)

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

## 4. Blocks (UML classes)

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

## 5. One scan, step by step (UML sequence)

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
