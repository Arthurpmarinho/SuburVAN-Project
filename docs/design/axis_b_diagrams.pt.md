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

## 3. Diagramas UML

Os diagramas UML de classes e de sequência estão em [axis_b_uml.pt.md](axis_b_uml.pt.md).
