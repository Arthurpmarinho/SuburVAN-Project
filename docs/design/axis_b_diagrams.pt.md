# Eixo B — Diagramas

Todos os diagramas do Eixo B em um só lugar, sem o texto ao redor.
Explicações e decisões estão em [axis_b_architecture.pt.md](axis_b_architecture.pt.md).

*(Tradução para português do arquivo `axis_b_diagrams.md`. Em caso de divergência, vale o original.)*

**Como editar:** copie um bloco para [mermaid.live](https://mermaid.live) para ver as mudanças ao vivo e depois cole de volta aqui. O VS Code com a extensão *Markdown Preview Mermaid Support* também mostra uma prévia.
Se você mudar um diagrama aqui, atualize o mesmo diagrama em `axis_b_architecture.md`.

## 1. Visão geral do sistema

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'lineColor': '#9aa0a6'}}}%%
flowchart LR
    L[LiDARs 1..N] --> A[Eixo A: sincronizar + fundir]
    IMU[IMU: acel. + giro] --> A
    GPS[GPS de baixa qualidade] -.->|âncora fraca| C
    subgraph Phase1 [Fase 1: construir o mapa]
        A -->|"Formato 1: nuvem + tempo por ponto + IMU"| B[Eixo B: odometria]
        B -->|"Formato 2: keyframes"| C[Eixo C: fechamento de laço + mapa]
    end
    subgraph Phase2 [Fase 2: localizar, ao vivo]
        D[Eixo D: localização]
    end
    C -->|"Formato 3: mapa + descritores"| D
    B -. reutiliza o código do filtro .-> D
    linkStyle default stroke:#9aa0a6,stroke-width:2px
```

## 2. Pipeline do Eixo B (por scan)

```mermaid
%%{init: {'theme': 'base', 'themeVariables': {'lineColor': '#9aa0a6'}}}%%
flowchart LR
    IN["Formato 1: nuvem + tempo por ponto + IMU"] --> DS[Deskew]
    subgraph Filter [Filtro, compartilhado com o Eixo D]
        direction LR
        MR[Corte de alcance mínimo] --> ROI[ROI 80 m] --> GR[Remoção do solo, opcional] --> VX[Voxel 0,2 m]
    end
    DS --> MR
    VX --> R[ICP: kernel robusto, limite de iterações]
    P[Predizer movimento] -->|chute inicial| R
    P -->|movimento durante a varredura| DS
    IMU[IMU, opcional] -.-> P
    TH[Limiar adaptativo] <--> R
    R --> H{ICP ok?}
    H -->|não| DEG[Marcar degradado, manter predição]
    H -->|sim| POSE[Pose absoluta]
    POSE --> LM["Mapa local: esquecer por distância e idade"]
    LM -->|nuvem de referência| R
    POSE --> KF{"andou > 2 m ou girou > 30 graus?"}
    KF -->|sim| OUT["Formato 2: id, tempo, pose, nuvem, fitness, status"]
    CFG[(arquivo de config)] -.-> Filter
    CFG -.-> KF
    linkStyle default stroke:#9aa0a6,stroke-width:2px
```

## 3. Dados (classes UML)

```mermaid
classDiagram
    class Scan {
        timestamp_ns : int, início da varredura
        points : N x 3, referencial do veículo, m
        point_times_ns : N, int, relativo a timestamp_ns
        imu_samples : lista de ImuSample, opcional
    }
    class ImuSample {
        timestamp_ns : int
        angular_velocity : 3, rad/s, referencial do veículo
        linear_acceleration : 3, m/s2, referencial do veículo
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
        timestamp_ns : int, início da varredura
        pose : T_map_vehicle 4x4
        cloud
        fitness
        status : ok ou degraded
    }
    Scan o-- ImuSample
    Scan ..> Keyframe : B transforma alguns scans em
```

## 4. Entrada (classes UML)

```mermaid
classDiagram
    class ScanSource {
        <<interface>>
        scans() iterador de Scan
    }
    class PointCloud2Adapter {
        calibration
        to_scan(cloud_msg, imu_msgs) Scan
    }
    class LivoxRawReader {
        calibration
        frame_period_ns : 100 ms
        add_packet(custom_msg)
        next_scan() Scan ou None
    }
    class KittiReader {
        sequence_dir
        point_times_from_azimuth(points) point_times_ns
    }
    class Calibration {
        T_vehicle_lidar : 4x4
        T_lidar_imu : 4x4
        imu_accel_scale : 9.80665 se dado em g
        load(path) Calibration
    }
    ScanSource <|.. PointCloud2Adapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    PointCloud2Adapter --> Calibration
    LivoxRawReader --> Calibration
```

## 5. Blocos (classes UML)

```mermaid
classDiagram
    class Odometry {
        config
        current_pose
        scan_id
        process(scan) Keyframe ou None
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
        deskew(scan, motion) pontos no início da varredura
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
        select(pose, points, result) Keyframe ou None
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

## 6. Um scan, passo a passo (sequência UML)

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
    participant C as Eixo C
    S->>O: process(scan)
    opt ainda não inicializado
        O->>I: add(scan)
        I-->>O: pronto? então initial_pose
        Note over O: scan descartado até ficar pronto, depois current_pose = initial_pose
    end
    O->>MP: predict(scan.timestamp_ns)
    MP-->>O: movimento estimado (chute)
    O->>DS: deskew(scan, chute)
    DS-->>O: pontos
    O->>F: apply(points)
    F-->>O: pontos filtrados
    O->>R: register(points, mapa local, chute)
    Note over R: KissIcp lê e atualiza o seu próprio AdaptiveThreshold
    R-->>O: resultado
    O->>DC: is_degraded(result)
    DC-->>O: degradado ou ok
    alt ICP ok
        O->>O: current_pose = result.pose
        O->>MP: update(motion, scan)
        O->>LM: add(points, pose) e prune(pose, timestamp)
    else ICP degradado
        O->>O: current_pose = pose predita, marca degradado
    end
    O->>K: select(pose, points, result)
    opt andou > 2 m ou girou > 30 graus
        K-->>O: Keyframe
        O-->>C: Keyframe (Formato 2)
    end
```
