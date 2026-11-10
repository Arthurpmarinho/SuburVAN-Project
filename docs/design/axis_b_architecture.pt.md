# Eixo B — Arquitetura de odometria

**Status: RASCUNHO v4 (03/11/2026).** Responsável: Eixo B.
Os detalhes de interface estão em `docs/interfaces/` (na branch `b/odometry` até ser integrada). Este arquivo explica *como* o Eixo B funciona e *por quê*.

*(Tradução para português do arquivo `axis_b_architecture.md`. Em caso de divergência, vale o original.)*

Conteúdo:
1. [Visão geral do sistema](#1-visão-geral-do-sistema)
2. [Pipeline do Eixo B](#2-pipeline-do-eixo-b)
3. [Decisões de projeto](#3-decisões-de-projeto)
4. [Estruturas de dados e classes](#4-estruturas-de-dados-e-classes)
5. [Perguntas em aberto para a equipe](#5-perguntas-em-aberto-para-a-equipe)

---

## 1. Visão geral do sistema

A van percorre um circuito fechado. A Fase 1 constrói um mapa. A Fase 2 localiza a van nesse mapa, ao vivo, sem GPS.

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

| Tópico | Decisão |
|---|---|
| Sensores | Os LiDARs são o sensor principal (mais podem ser adicionados depois). Uma IMU (acelerômetro + giroscópio), não totalmente confiável. Um GPS de baixa qualidade (erro de metros). |
| Âncora absoluta | O referencial do mapa é a primeira pose do Eixo B. A deriva é corrigida pelo Eixo C, principalmente por fechamento de laço no circuito fechado. O GPS é apenas uma âncora fraca e uma verificação de sanidade no C; **o Eixo B não usa o GPS**. |
| Fluxo de dados | Somente para frente. O Eixo B nunca recebe correções do C. |
| Hardware | Mapeamento e localização rodam ambos no computador de bordo (não ao mesmo tempo). O mapeamento roda **ao vivo**. Orçamento: < 100 ms por scan. Alternativa: gravar durante o mapeamento e rodar o B depois. |
| Dados e middleware | ROS. As nuvens chegam como `sensor_msgs/PointCloud2`, gravadas em rosbags. |
| Linguagem | Primeiro Python (NumPy), depois portar para C++ onde o tempo exigir. |

---

## 2. Pipeline do Eixo B

O Eixo B responde a uma pergunta: **quanto a van andou desde o scan anterior?** Ele roda uma vez por scan, a 10 Hz, em todos os scans.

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

| Etapa | O que faz | O que lembra entre scans |
|---|---|---|
| Predizer movimento | Modelo de velocidade constante: assume que os próximos 100 ms serão iguais aos últimos 100 ms. O giroscópio da IMU melhora a rotação se existir; o B funciona sem ele. | último movimento, último timestamp |
| Deskew | Corrige o borrão dentro de uma varredura (a 30 km/h a van anda ~0,83 m durante uma revolução do LiDAR). Usa o movimento predito e os timestamps por ponto. | — |
| Filtro | Corte de alcance mínimo em torno da posição do sensor (remove a carroceria da própria van; `crop_range` recebe um `center`, porque no referencial do veículo a origem não é o sensor) → ROI 80 m → remoção do solo (opcional, desligada por padrão para o ICP) → voxel 0,2 m. Uma única função, também usada pelo Eixo D. | — |
| ICP | Registra o scan contra o mapa local (estilo KISS-ICP), com kernel robusto e limite de iterações. | — |
| Limiar adaptativo | Raio de busca para pares de pontos. Cresce quando as predições recentes erraram, diminui quando o movimento é suave. Atualizado apenas quando a van se move (> ~0,1 m). | erros recentes |
| ICP ok? | Poucos inliers, resíduo alto ou atingir o limite de iterações marca o scan como *degradado*; a predição é mantida. | — |
| Mapa local | Mapa de voxels dos scans recentes. Esquece pontos por distância (80 m) **e** por idade, para que o B nunca feche um laço sem querer. | mapa local |
| Keyframe | Novo keyframe quando a van andou > 2 m ou girou > 30° desde o último keyframe. Uma van parada não produz keyframes. | pose do último keyframe |

---

## 3. Decisões de projeto

Cada decisão com a razão por trás.

1. **Registrar todo scan, não um a cada dez.** A 10 Hz o movimento entre scans é pequeno, então o chute de velocidade constante é bom mesmo quando a van freia (uma frenagem de 3 m/s² dá um erro de chute de poucos cm, que o ICP corrige facilmente).
2. **O chute inicial vem do resultado anterior do ICP.** Detectar objetos para estimar o movimento já seria um registro, caro demais dentro de 100 ms.
3. **A IMU é opcional.** A deriva do acelerômetro cresce com o tempo ao quadrado, então ele não pode ser uma âncora absoluta. O giroscópio é muito bom em 100 ms e ajuda nas curvas.
4. **Scan contra mapa local, não scan contra scan.** Uma referência mais densa faz o ICP convergir em menos iterações e derivar menos. O mapa é limitado, então o custo por scan permanece constante ao longo do circuito inteiro.
5. **O B não corrige deriva.** Ele não consegue medir o próprio erro sem uma referência externa. O laço de realimentação fica no Eixo C (fechamento de laço).
6. **Origem = primeira pose, encontrada pelo `Initializer`.** Roll e pitch vêm da gravidade na IMU enquanto a van está parada no início, yaw = 0. O `Initializer` espera até a van ficar parada por `min_still_time_ns` (alguns segundos; a 200 Hz, 2 s já dão 400 amostras de IMU para a média). O `Odometry` descarta scans até estar pronto. Se a van nunca parar dentro de `max_wait_ns`, ou se não houver IMU (KITTI), ele começa com roll = pitch = 0.
7. **Keyframe 2 m / 30°.** Valores iniciais, ajustados depois. Fazem parte do contrato do Formato 2, então precisam ser combinados com o Eixo C.
8. **Falha do ICP → manter a predição e marcar *degradado*.** O Eixo C pode reduzir o peso desses keyframes. Um scan degradado nunca entra no mapa local, para que um scan ruim não o estrague. Risco conhecido: se o ICP falhar por muitos scans seguidos, o mapa local envelhece e o B pode não se recuperar; reiniciar o mapa local após N scans degradados foi considerado e deixado de fora por enquanto.
9. **Todos os números ajustáveis ficam em um arquivo de config**, para que os experimentos mudem só um arquivo.
10. **O núcleo do Eixo B não depende do ROS.** Um pequeno adaptador converte cada `PointCloud2` em um `Scan`; o resto do B só conhece `Scan`. Offline, o adaptador lê rosbags com a biblioteca Python `rosbags` (sem instalar o ROS). No veículo, o mesmo adaptador fica dentro de um nó ROS. Se o formato de entrada mudar, só o adaptador muda.
11. **Primeiro Python, depois C++.** Mesmas classes e métodos nas duas linguagens, então a portagem é classe por classe. As partes pesadas usam bibliotecas compiladas a partir do Python (NumPy, KD-tree do SciPy) antes de serem reescritas. O tempo é medido cedo no computador de bordo; os primeiros blocos a portar são os que estouram o orçamento e o `ScanFilter` (reutilizado pelo Eixo D).

---

## 4. Estruturas de dados e classes

Decisão: **cada bloco é sua própria classe e é dono do seu próprio estado** (projeto orientado a objetos). A classe `Odometry` apenas chama os blocos em ordem. Para trocar um bloco (por exemplo, outro ICP), escreve-se uma nova classe com os mesmos métodos; nada mais muda.

### 4.1 Dados (o que trafega entre os blocos)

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

- O `Scan` é construído pelo adaptador a partir do Formato 1, com um timestamp por ponto. O adaptador faz toda a limpeza uma única vez: pontos e amostras de IMU já estão no referencial do veículo, a aceleração da IMU está em m/s² (a IMU bruta da Livox fornece g, com o eixo z invertido) e pontos inválidos são descartados. Nenhum bloco depois do adaptador conhece referenciais de sensor ou unidades.
- **Os tempos são nanossegundos inteiros em todo lugar**, e todo campo de tempo diz isso no nome (`_ns`). Um bloco que multiplica um tempo por uma velocidade converte para segundos naquela linha.
- O `Keyframe` sai para o Eixo C (Formato 2).

### 4.2 Entrada (de onde vem um `Scan`)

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

Três fontes, uma interface. Tudo depois delas só enxerga `Scan`.

- `PointCloud2Adapter` é o permanente: lê o Formato 1 como o Eixo A vai publicá-lo. Offline lê rosbags; no veículo a mesma classe fica dentro de um nó ROS.
- `LivoxRawReader` é temporário, para que o B possa ser testado na nossa própria gravação antes de o Eixo A entregar o Formato 1. Segue `format_1_livox_conversion.md`: ordena os pacotes por tempo, agrupa em quadros de 100 ms, descarta os placeholders `(0, 0.463, 0)`, escala e rotaciona a IMU. Será removido (ou entregue ao Eixo A) quando o Formato 1 existir.
- `KittiReader` lê os arquivos `.bin` de odometria do KITTI, para medir a acurácia contra a verdade de terreno. O KITTI não tem IMU nem tempo por ponto, então o tempo de cada ponto é calculado a partir do azimute (o sensor gira a 10 Hz), como faz o KISS-ICP.
- `Calibration` é a única classe que conhece o arquivo de calibração. O arquivo é separado da config do Eixo B, porque os extrínsecos pertencem à van, não ao B: o Eixo A os mede e A, B e D os leem.
- **Amostras de IMU por scan:** cada `Scan` carrega apenas as amostras tomadas durante a sua própria varredura (`timestamp_ns` a `timestamp_ns + 100 ms`). O deskew do scan k usa as amostras do scan k; a predição do scan k precisa do movimento do scan k−1 ao scan k, que são as amostras do scan k−1, então o `MotionPredictor` as guarda da chamada anterior. Nenhuma amostra é armazenada em dois scans.

### 4.3 Blocos (quem faz o trabalho)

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

Todos os limiares (alcances, tamanho do voxel, limites do mapa, keyframe 2 m / 30°) vêm do arquivo de config, então podem mudar sem tocar no código. O Eixo D reutiliza o `ScanFilter` como está.

- **Deskew para o início da varredura.** Todos os pontos de um scan são movidos para `timestamp_ns`, o mesmo instante da pose do scan, de modo que pose e nuvem em um keyframe sempre correspondem. O KISS-ICP faz o deskew para o meio da varredura, o que reduz à metade o efeito de uma predição ruim; a 10 Hz a diferença é de poucos cm, e preferiu-se a consistência com `timestamp_ns`.
- **`AdaptiveThreshold` pertence ao `KissIcp`.** Continua sendo sua própria classe em seu próprio arquivo, mas só o ICP que precisa dele o possui. O `Odometry` não sabe que ele existe, e trocar o ICP leva o limiar junto.
- **Uma classe decide "degradado".** O `Registration` apenas mede (fitness, inliers, resíduo, iterações). O `DegradationCheck` compara esses números com os limites da config e decide. O `Odometry` só pergunta a ele, então a decisão pode ser testada sem rodar o ICP.

### 4.4 Um scan, passo a passo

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

### 4.5 Convenção de pose (Formato 2)

Uma pose é uma matriz 4×4 `T_map_vehicle`: ela pega um ponto medido pela van e dá o mesmo ponto no mapa, `p_map = T_map_vehicle · p_vehicle`. Exemplo: van em x = 10 m virada para +x, uma parede 5 m à sua frente → `p_map = (15, 0, 0)`. É o mesmo que `poseAbs` no protótipo em MATLAB. Metros, float64, rotação no bloco 3×3 superior esquerdo, translação na última coluna.

---

## 5. Perguntas em aberto para a equipe

**Formato 1 (A → B)**
- ~~Há timestamps por ponto?~~ **Sim** (03/11/2026). Qual campo do `PointCloud2` os contém, e em qual unidade? (Depende do modelo de LiDAR, ainda desconhecido: `time` da Velodyne em s, `t` da Ouster em ns, `timestamp` da Livox.) Ainda em aberto: o carimbo do scan é o início, o meio ou o fim da varredura?
- Convenção do referencial do veículo (x para frente, y para a esquerda, z para cima?) e origem. O A já remove a carroceria da van?
- A IMU passa pelo A? Unidades, taxa, calibração LiDAR–IMU e deslocamento de tempo?
- Como uma queda do LiDAR (dropout) é sinalizada?

**Formato 2 (B → C)**
- A convenção de pose da seção 4.5 está OK para o C?
- O tempo do keyframe é `timestamp_ns` (ns inteiros, início da varredura), a mesma regra usada dentro do B. A confirmar com o C.
- ~~Keyframe 2 m / 30°?~~ **O C concorda** (03/11/2026), mantido como valores de config para poder mudar.
- ~~A nuvem do keyframe deve manter o solo?~~ **Sim** (03/11/2026).
- O C precisa da pose relativa de todo scan, ou apenas das poses dos keyframes?

**Equipe**
- ~~O mapeamento precisa rodar ao vivo?~~ **Sim, ao vivo** (03/11/2026).
- ROS 1 ou ROS 2? (Assume-se ROS 2.)
- A remoção do solo da especificação se aplica à entrada do ICP, ou só ao mapa?
- ~~Linguagem de implementação?~~ **Primeiro Python, depois C++ se necessário** (03/11/2026).
- Com apenas um GPS de baixa qualidade, qual é a referência para a meta de acurácia de 5 cm?
