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

## 3. UML diagrams

The UML class and sequence diagrams are in [axis_b_uml.md](axis_b_uml.md).
