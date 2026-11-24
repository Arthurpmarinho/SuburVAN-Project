# Eixo B — UML

Todos os diagramas UML do Eixo B, do mais geral ao mais detalhado:

1. **Visão geral**: um pacote UML por pasta, com as classes e seus métodos públicos, e as setas entre eles.
2. **Cada pacote em detalhe**: atributos e métodos das classes de uma pasta.
3. **Diagrama completo**: tudo junto, ainda dividido por pasta.
4. **Um scan, passo a passo**: os estados de rastreamento e a ordem em que as classes chamam umas às outras.
5. **Mudanças depois da revisão de design** de 2026-11-14.
6. **Mudanças depois de ler o guia do Eixo A** (24/11/2026): C++17 e o Format 1 real.

As decisões de projeto estão em [axis_b_architecture.pt.md](axis_b_architecture.pt.md); os diagramas que não são UML estão em [axis_b_diagrams.pt.md](axis_b_diagrams.pt.md).

> **Revisado em 2026-11-16.** A primeira versão desenhou bem as peças, mas não o tempo e o estado entre scans (primeiro scan, scans degradados, frames perdidos, buracos, van parada). A seção 5 lista o que mudou e por quê.

## 1. Visão geral (pacotes)

Uma pasta por motivo de mudança. Cada pasta é uma caixa preta: as outras só usam o que ela expõe no seu `__init__.py`. Cada caixa com título é uma pasta (pacote UML). Aqui cada classe mostra só os seus métodos públicos, que é o que as outras pastas podem usar; as partes privadas estão nas seções 2 e 3.

```mermaid
---
config:
  layout: elk
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    namespace datatypes {
        class Scan {
        }
        class ImuSample {
        }
        class RegistrationResult {
        }
        class Keyframe {
        }
        class ScanResult {
        }
        class TrackingStatus {
            <<enumeration>>
        }
        class KeyframeStatus {
            <<enumeration>>
        }
        class Pose {
            +identity()$ Pose
            +from_matrix(m)$ Pose
            +as_matrix() Matrix4d
            +translation() Vector3d
            +rotation() Matrix3d
            +compose(motion: Motion) Pose
            +motion_to(other: Pose) Motion
            +apply(points) Points
        }
        class Motion {
            +identity()$ Motion
            +from_matrix(m)$ Motion
            +as_matrix() Matrix4d
            +compose(other: Motion) Motion
            +inverse() Motion
            +scale(factor) Motion
            +apply(points) Points
            +apply_scaled(points, factors) Points
            +distance() float
            +angle() float
        }
        class NeighborSearch {
            <<interface>>
            +nearest(points, max_distance) NearestResult*
        }
    }
    namespace input {
        class ScanSource {
            <<interface>>
            +scans() Iterator~Scan~*
        }
        class AxisAScanAdapter {
            +to_scan(msg: scan_msgs/Scan) Scan
            +scans() Iterator~Scan~
        }
        class LivoxRawReader {
            +add_packet(custom_msg) None
            +next_scan() Optional~Scan~
            +scans() Iterator~Scan~
        }
        class KittiReader {
            +scans() Iterator~Scan~
        }
        class Calibration {
            +load(path)$ Calibration
        }
    }
    namespace filtering {
        class ScanFilter {
            +apply(points) Points
        }
    }
    namespace motion {
        class Initializer {
            +add(scan) None
            +ready() bool
            +initial_pose() Pose
        }
        class MotionPredictor {
            +predict(dt_ns) Motion
            +update(motion: Motion, duration_ns) None
        }
        class Deskewer {
            +deskew(scan, motion: Motion, duration_ns) Points
        }
    }
    namespace registration {
        class Registration {
            <<interface>>
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
            +reset() None*
        }
        class KissIcp {
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
            +reset() None
        }
        class AdaptiveThreshold {
            +value() float
            +update(guess, result) None
        }
        class DegradationCheck {
            +is_degraded(result) bool
            +enough_points(n) bool
        }
    }
    namespace local_map {
        class LocalMap {
            +add(points, pose: Pose, timestamp_ns) None
            +prune(pose: Pose, timestamp_ns) None
            +clear() None
            +nearest(points, max_distance) NearestResult
        }
    }
    namespace keyframes {
        class KeyframeSelector {
            +record(status: KeyframeStatus) None
            +is_keyframe(pose: Pose) bool
            +create(timestamp_ns, pose: Pose, cloud, fitness) Keyframe
            +reset() None
        }
        class KeyframeSink {
            <<interface>>
            +write(keyframe: Keyframe) None*
            +close() None*
        }
        class KeyframeFileWriter {
            +write(keyframe: Keyframe) None
            +close() None
        }
    }
    namespace pipeline {
        class Odometry {
            +process(scan) ScanResult
        }
        class TrackingState {
            +status() TrackingStatus
            +initialised() None
            +check_gap(dt_ns) TrackingStatus
            +update(degraded: bool) TrackingStatus
            +restart() None
            +seeded() None
        }
        class Config {
            +load(path)$ Config
        }
    }
    namespace ros_node {
        class OdometryNode {
        }
        class RosKeyframePublisher {
            +write(keyframe: Keyframe) None
            +close() None
        }
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanSource <|.. AxisAScanAdapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    AxisAScanAdapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
    Odometry --> Config
    Odometry --> Calibration
    Odometry *-- TrackingState
    Odometry *-- Initializer
    Odometry *-- MotionPredictor
    Odometry *-- Deskewer
    Odometry *-- ScanFilter : icp_filter, keyframe_filter
    Odometry *-- Registration
    Odometry *-- DegradationCheck
    Odometry *-- LocalMap
    Odometry *-- KeyframeSelector
    NeighborSearch <|.. LocalMap
    KissIcp ..> NeighborSearch : uses
    KeyframeSink <|.. KeyframeFileWriter
    KeyframeSink <|.. RosKeyframePublisher
    OdometryNode *-- Odometry
    OdometryNode *-- AxisAScanAdapter
    OdometryNode *-- RosKeyframePublisher
```

**Como ler as setas (UML)**

| Seta | Nome | Significado aqui |
|---|---|---|
| `A *-- B` (losango cheio) | composição | A cria B e é dono dele; B morre com A |
| `A o-- B` (losango vazio) | agregação | A guarda B, mas B também existe sozinho |
| `A <\|.. B` (triângulo vazio, tracejado) | realização | B implementa a interface A |
| `A --> B` (seta cheia) | associação | A guarda uma referência a B como atributo |
| `A ..> B` (seta tracejada) | dependência | A usa B dentro de um método, sem guardá-lo |

**Regras de dependência**

- Todo pacote pode usar `datatypes` (essas setas ficam fora dos diagramas para não poluir). `datatypes` não usa ninguém.
- Nenhum pacote de bloco usa outro pacote de bloco. Só a `pipeline` conhece todos e os chama em ordem.
- Nada dentro de `src/odometry` importa ROS. O `ros_node` fica fora do núcleo (`axis_b_odometry/ros_node/`). Ele e os scripts offline são os únicos outros lugares que usam os blocos: leem com `input`, chamam a `pipeline` e gravam com um `KeyframeSink`.
- **ICP e mapa local continuam independentes** (decidido em 2026-11-10): o `KissIcp` só conhece a interface `NeighborSearch` de `datatypes`; o `LocalMap` a implementa. A `pipeline` passa o `LocalMap` como `reference`. Trocar o mapa ou o ICP não mexe no outro.
- **Decidir e agir ficam separados** (2026-11-16): `DegradationCheck` e `TrackingState` só decidem; o `Odometry` age com base na resposta deles (mantém ou descarta uma pose, esvazia o mapa, semeia). As decisões podem ser testadas sem rodar ICP.

| Pacote | Classes | Muda quando… |
|---|---|---|
| `datatypes` | Scan, ImuSample, Pose, Motion, RegistrationResult, Keyframe, ScanResult, TrackingStatus, KeyframeStatus, NeighborSearch | o contrato de dados muda (Format 1 ou 2) |
| `input` | ScanSource, AxisAScanAdapter, LivoxRawReader, KittiReader, Calibration | o sensor ou o formato de entrada muda |
| `filtering` | ScanFilter (+ funções do módulo) | a limpeza da nuvem muda (também usada pelo Eixo D) |
| `motion` | Initializer, MotionPredictor, Deskewer | o modelo de movimento ou o uso da IMU muda |
| `registration` | Registration, KissIcp, AdaptiveThreshold, DegradationCheck | o ICP é trocado ou ajustado |
| `local_map` | LocalMap | o jeito de guardar e esquecer pontos do mapa local muda |
| `keyframes` | KeyframeSelector, KeyframeSink, KeyframeFileWriter | o critério de keyframe ou o arquivo do Format 2 muda |
| `pipeline` | Odometry, TrackingState, Config | a ordem dos blocos ou as regras de rastreamento mudam |
| `ros_node` (fora do núcleo) | OdometryNode, RosKeyframePublisher | o ROS ou os tópicos mudam |

## 2. Cada pacote em detalhe

Decisão: **cada bloco é sua própria classe e é dono do seu próprio estado** (projeto orientado a objetos). A classe `Odometry` apenas chama os blocos em ordem. Para trocar um bloco (por exemplo, outro ICP), escreve-se uma nova classe com os mesmos métodos; nada mais muda.

**Visibilidade (o sinal antes de cada atributo ou método)**

| UML | Nome | Em C++ | Quem pode usar |
|---|---|---|---|
| `+` | público | `public:` | qualquer um |
| `-` | privado | `private:` | só a própria classe |
| `#` | protegido | `protected:` | a classe e suas subclasses |

O compilador obriga a visibilidade. Nenhuma classe usa `#` ainda.

Outros sinais: `*` depois de um método = abstrato (método virtual puro, `virtual ... = 0`; cada implementação escreve); `$` = estático (chamado na classe, ex. `Calibration::load(path)`); `~T~` = argumento de template, ex. `vector~ImuSample~` é `std::vector<ImuSample>`; `<<enumeration>>` = uma lista fixa de valores nomeados (um `enum class`).

**Tipos (linguagem de implementação: C++17, decidido em 24/11/2026).** Os diagramas usam nomes curtos que viram C++ assim:

| Nos diagramas | Em C++ |
|---|---|
| `int`, `float`, `bool`, `str` | `int64_t`, `double`, `bool`, `std::string` |
| `Optional~T~` | `std::optional<T>` |
| `vector~T~`, `unordered_map`, `map~K, V~` | `std::vector<T>`, `std::unordered_map`, `std::map<K, V>` |
| `Matrix4d`, `Matrix3d`, `Vector3d` | `Eigen::Matrix4d`, `Eigen::Matrix3d`, `Eigen::Vector3d` |
| `Points` | N pontos 3D: `Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>`, um ponto por linha (decidido em 24/11/2026, em `datatypes/points.hpp`). `TimesNs` é `Eigen::Matrix<int64_t, Eigen::Dynamic, 1>` |
| `NearestResult` | os vizinhos (`Points`) e suas distâncias (`std::vector<double>`) |
| `KdTree` | uma biblioteca de KD-tree (por exemplo nanoflann ou a do `small_gicp`), escolhida quando o `LocalMap` for escrito |
| `Iterator~Scan~` | um método `next()` que devolve `std::optional<Scan>` |
| `Path` | `std::filesystem::path` |

As classes de `datatypes` são structs simples ou classes `const`; os blocos são classes com estado privado.

Regra usada abaixo: em `datatypes` tudo é público (são só dados, dataclasses congeladas e enums). Nos blocos, parâmetros e estado são privados e só os métodos que a `pipeline` chama são públicos.

### 2.1 `datatypes`: o que trafega entre os blocos

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class Scan {
        +timestamp_ns : int
        +points : Points
        +point_times_ns : vector~int64_t~
        +imu_samples : vector~ImuSample~
    }
    class ImuSample {
        +timestamp_ns : int
        +angular_velocity : Vector3d
        +linear_acceleration : Vector3d
    }
    class RegistrationResult {
        +pose : Pose
        +fitness : float
        +inliers : int
        +residual : float
        +iterations : int
        +converged : bool
    }
    class Keyframe {
        +id : int
        +timestamp_ns : int
        +pose : Pose
        +cloud : Points
        +fitness : Optional~float~
        +status : KeyframeStatus
    }
    class ScanResult {
        +scan_id : int
        +timestamp_ns : int
        +tracking : TrackingStatus
        +pose : Optional~Pose~
        +degraded : bool
        +reset : bool
        +registration : Optional~RegistrationResult~
        +timings_ms : map~string, double~
        +keyframe : Optional~Keyframe~
    }
    class TrackingStatus {
        <<enumeration>>
        INITIALISING
        FIRST_SCAN
        TRACKING
        LOST
    }
    class KeyframeStatus {
        <<enumeration>>
        OK
        DEGRADED
        RESET
    }
    class Pose {
        -matrix : Matrix4d
        +identity()$ Pose
        +from_matrix(m)$ Pose
        +as_matrix() Matrix4d
        +translation() Vector3d
        +rotation() Matrix3d
        +compose(motion: Motion) Pose
        +motion_to(other: Pose) Motion
        +apply(points) Points
    }
    class Motion {
        -matrix : Matrix4d
        +identity()$ Motion
        +from_matrix(m)$ Motion
        +as_matrix() Matrix4d
        +compose(other: Motion) Motion
        +inverse() Motion
        +scale(factor) Motion
        +apply(points) Points
        +apply_scaled(points, factors) Points
        +distance() float
        +angle() float
    }
    class NeighborSearch {
        <<interface>>
        +nearest(points, max_distance) NearestResult*
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanResult o-- Keyframe
    ScanResult --> TrackingStatus
    Keyframe --> KeyframeStatus
```

- O `Scan` é montado pelo adaptador a partir do Format 1, com um tempo por ponto. O adaptador faz toda a limpeza uma vez só: pontos e amostras de IMU já vêm no referencial da van, a aceleração da IMU em m/s² (a IMU crua do Livox dá em g, com o eixo z invertido) e os pontos inválidos já foram descartados. Nenhum bloco depois do adaptador conhece referenciais de sensor ou unidades.
- **Tempos são nanossegundos inteiros em todo lugar**, e todo campo de tempo diz isso no nome (`_ns`). Um bloco que multiplica um tempo por uma velocidade converte para segundos naquela linha.
- `ScanResult` é o que `Odometry.process()` devolve em **todo** scan: a pose, o estado de rastreamento no fim da chamada, se o scan foi degradado ou causou um reset, os números do ICP, o tempo gasto em cada etapa e o keyframe, quando houver. É o que a avaliação no KITTI e as medições de tempo leem.
- O `Keyframe` sai para o Eixo C (Format 2). `fitness` é `None` num keyframe feito a partir de um scan de semeadura (keyframe 0 e keyframes `RESET`), que não teve ICP.

Unidades e referenciais:

| Campo | Unidade / referencial |
|---|---|
| `Scan.timestamp_ns` | ns, início da varredura |
| `Scan.points` | m, referencial da van |
| `Scan.point_times_ns` | ns, relativo a `timestamp_ns` |
| `ImuSample.angular_velocity` | rad/s, referencial da van |
| `ImuSample.linear_acceleration` | m/s², referencial da van |
| `Pose` (`RegistrationResult.pose`, `Keyframe.pose`, `ScanResult.pose`) | absoluta, `T_map_vehicle`, ver abaixo |
| `Motion` (`MotionPredictor.predict()`, deskew) | relativo, `T_prev_curr`, sempre junto com a sua duração em ns |
| `Keyframe.timestamp_ns` | ns, início da varredura |
| `Keyframe.cloud` | m, **referencial da van** em `Keyframe.timestamp_ns` (com deskew, chão mantido) |
| `Keyframe.status` | pior status desde o keyframe anterior: `RESET` > `DEGRADED` > `OK` |
| `ScanResult.tracking` | estado no **fim** da chamada (`LOST` dura zero scans, então um reset aparece como `reset = True`) |

**Convenção de pose (Format 2).** Uma pose é uma matriz 4×4 `T_map_vehicle`: ela pega um ponto medido pela van e devolve o mesmo ponto no mapa, `p_map = T_map_vehicle · p_vehicle`. Exemplo: van em x = 10 m olhando para +x, uma parede 5 m à frente → `p_map = (15, 0, 0)`. É o mesmo que o `poseAbs` do protótipo em MATLAB. Metros, float64, rotação no bloco 3×3 de cima à esquerda, translação na última coluna. A origem do mapa é `Initializer.initial_pose()`.

**`Pose` e `Motion` (decidido em 2026-11-10).** Duas classes em vez de matrizes 4×4 soltas, para reduzir ao mínimo os erros de referencial e de ordem. `Pose` é absoluta (`T_map_vehicle`), `Motion` é relativo (`T_prev_curr`). Os tipos só se combinam do jeito que faz sentido: `Pose.compose(Motion) → Pose`, `Pose.motion_to(Pose) → Motion`, `Motion.compose(Motion) → Motion`. Não existe `Pose.compose(Pose)`, então somar duas poses absolutas é barrado pela assinatura. O Eixo C continua recebendo uma 4×4 simples (`pose.as_matrix()`).

**Escalar um movimento (2026-11-16).** Um `Motion` só tem sentido junto com o tempo que levou, então todo bloco que guarda ou passa um também passa a sua duração em ns. `scale(factor)` estica o movimento no tempo (fator 2 = a mesma velocidade pelo dobro do tempo; usado pelo preditor). `apply_scaled(points, factors)` move cada ponto com o seu próprio fator numa só chamada sobre todos os pontos (usado pelo deskew; um laço em C++).

**Status do keyframe = status da ligação.** `Keyframe.status` descreve o caminho do keyframe anterior até este, não só este scan: um keyframe cujo ICP foi bom sai `DEGRADED` se algum scan entre os dois keyframes foi degradado, e `RESET` se o mapa foi reiniciado no meio. Um keyframe `RESET` avisa o Eixo C para não confiar na ligação com o keyframe anterior.

**`NeighborSearch.nearest(points, max_distance)`.** Devolve, para cada ponto, o ponto de referência mais próximo e a distância até ele. Um ponto sem vizinho dentro de `max_distance` recebe vizinho `NaN` e distância `inf`, para quem chama poder descartá-lo. Uma referência vazia responde `inf` para todos os pontos.

> **Nota de otimização.** `Pose` e `Motion` guardam uma matriz 4×4 do Eigen por dentro (`Eigen::Isometry3d` é uma opção) e `apply()` / `apply_scaled()` trabalham em todos os pontos de uma vez, então o custo são algumas chamadas por scan a 10 Hz. Se o profiling no computador de bordo mostrar que isso pesa, o interior das classes pode mudar sem mudar seus métodos, e nenhum outro bloco muda.

### 2.2 `input`: de onde vem um `Scan`

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class ScanSource {
        <<interface>>
        +scans() Iterator~Scan~*
    }
    class AxisAScanAdapter {
        -calibration : Calibration
        +to_scan(msg: scan_msgs/Scan) Scan
        +scans() Iterator~Scan~
    }
    class LivoxRawReader {
        -calibration : Calibration
        -frame_period_ns : int
        -pending_packets : list
        +add_packet(custom_msg) None
        +next_scan() Optional~Scan~
        +scans() Iterator~Scan~
    }
    class KittiReader {
        -sequence_dir : Path
        +scans() Iterator~Scan~
    }
    class Calibration {
        +T_vehicle_lidar : Matrix4d
        +T_lidar_imu : Matrix4d
        +imu_accel_scale : float
        +load(path)$ Calibration
    }
    ScanSource <|.. AxisAScanAdapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    AxisAScanAdapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
```

Três fontes, uma interface. Tudo depois delas só vê `Scan`.

- `AxisAScanAdapter` é o permanente: lê o Format 1 como o Eixo A o publica (`scan_msgs/Scan` em `/axis_a/scan`, veja a tabela abaixo). `to_scan()` converte uma mensagem (usado pelo `OdometryNode` no veículo); `scans()` lê um rosbag offline (com `rosbag2_cpp`) e chama `to_scan()` para cada mensagem.
- `LivoxRawReader` é temporário, para o B poder ser testado na nossa gravação antes de o nó do Eixo A estar validado. Segue `format_1_livox_conversion.md`: ordena os pacotes por tempo, agrupa em quadros de 100 ms, descarta os `(0, 0.463, 0)`, escala e gira a IMU. O Eixo A agora tem um nó que faz isso (`axis_a`); quando for validado, o `LivoxRawReader` é removido.
- `KittiReader` lê os arquivos `.bin` do KITTI odometry, para medir a precisão contra o gabarito. **Todo tempo por ponto é zero**: as nuvens do KITTI odometry já vêm com o movimento compensado, então o deskew não pode corrigi-las de novo (o leitor de KITTI do KISS-ICP também não dá tempos por ponto). O KITTI não tem IMU.
- `Calibration` é a única classe que conhece o arquivo de calibração. O arquivo é separado do config do Eixo B, porque as extrínsecas pertencem à van, não ao B: o Eixo A as mede e A, B e D as leem.
- **Amostras de IMU por scan:** cada `Scan` carrega só as amostras tiradas durante a sua própria varredura (`timestamp_ns` até `timestamp_ns + 100 ms`). A IMU é opcional e não é usada na v1; quando for, o `MotionPredictor.update()` recebe as amostras do scan. Nenhuma amostra fica em dois scans.

**Format 1 como o Eixo A entrega** (de `Axis_A_commandes_et_codes.pdf`, 17/11/2026, e dos slides de meio de projeto). O Eixo A publica `scan_msgs/Scan` em `/axis_a/scan` a cerca de 10 Hz (e só a nuvem em `/axis_a/cloud`):

| Campo de `scan_msgs/Scan` | O que o Eixo A coloca | O que o `AxisAScanAdapter` faz |
|---|---|---|
| `header.stamp` | início da janela de 100 ms | `Scan.timestamp_ns = sec * 1e9 + nanosec` |
| `cloud` campos `x`, `y`, `z` | `float32`, metros, frame `vehicle` (o Eixo A aplica `extrinsic_R` / `extrinsic_t`, ainda identidade) | copia para `Scan.points`; aplica `Calibration.T_vehicle_lidar` até as extrínsecas do Eixo A serem reais |
| `cloud` campo `t` | `float32`, **segundos** desde o início do scan | `point_times_ns = round(t * 1e9)`. O `float32` resolve cerca de 7 ns em 0,1 s, suficiente |
| `cloud`, pontos inválidos | **não removidos**: o placeholder `(0, 0.463, 0)` do Livox continua lá | descarta |
| `imu_samples` | `sensor_msgs/Imu` crua da janela: aceleração em **g**, z invertido, carimbos originais | converte para m/s² e para o frame do veículo (`Calibration`) |
| buraco de mais de 50 ms nos pacotes do LiDAR | o Eixo A joga fora o scan em construção | nada; o B vê um salto de tempo e o `check_gap()` decide |

Em aberto com o Eixo A: (1) o offset de relógio entre LiDAR e IMU ainda está em validação; o Eixo A usa `imu_offset_ns` só para **escolher** as amostras de uma janela, mas as publica com os carimbos **originais**, então o B não tem como saber o offset: o Eixo A deveria publicar carimbos corrigidos. (2) A calibração ainda é identidade. (3) A distribuição do ROS 2: o guia do Eixo A usa Jazzy, os slides dizem Lyrical.


### 2.3 `filtering`: limpar a nuvem

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class ScanFilter {
        -min_range : float
        -max_range : float
        -remove_ground : bool
        -voxel_size : float
        -center : Vector3d
        +apply(points) Points
    }
```

O Eixo D reaproveita o `ScanFilter` como está. `apply()` roda as etapas em ordem: alcance mínimo/máximo em volta de `center`, remoção de chão se `remove_ground`, grade de voxels.

- **As etapas são funções públicas do módulo** `filtering` (`crop_range(points, center, min_range, max_range)`, `segment_ground(points) → (plane, ground_mask)`, `voxel_downsample(points, voxel_size)`), e o `ScanFilter` só as compõe. Cada função mantém os seus testes, e o `ScanFilter` é testado uma vez para a ordem.
- **`center`** é a posição do LiDAR no referencial da van (translação de `Calibration.T_vehicle_lidar`). É passado uma vez ao construtor, então `apply()` recebe só os pontos.
- **O chão é mantido no ICP por padrão** (`icp_filter.remove_ground: false`, decidido em 2026-11-16, substitui a decisão de 2026-11-10). O Livox enxerga uns 25° na vertical e está inclinado 11° para baixo: é o chão que segura altura, roll e pitch. A remoção continua disponível no config, para comparar as duas nos nossos dados.
- `segment_ground` com menos de 3 pontos não dá erro: devolve um plano de `NaN` e uma máscara toda `False`, para um scan quase vazio não derrubar o nó ao vivo.

### 2.4 `motion`: partida, predição e deskew

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class Initializer {
        -min_still_time_ns : int
        -max_wait_ns : int
        -imu_buffer : vector~ImuSample~
        +add(scan) None
        +ready() bool
        +initial_pose() Pose
    }
    class MotionPredictor {
        -last_motion : Optional~Motion~
        -last_duration_ns : Optional~int~
        +predict(dt_ns) Motion
        +update(motion: Motion, duration_ns) None
    }
    class Deskewer {
        +deskew(scan, motion: Motion, duration_ns) Points
    }
```

- **`Initializer`** espera uns 2 s com a van parada e estima roll e pitch pela gravidade. Se a van nunca para, depois de `max_wait_ns` começa com roll = pitch = 0. **Sem amostras de IMU ele fica pronto depois do primeiro `add()`, e `initial_pose()` é a identidade**, então no KITTI o primeiro scan já semeia o mapa e nenhuma pose se perde.
- **O `MotionPredictor` não guarda hora nenhuma** (decidido em 2026-11-16). Ele guarda o último `Motion` bom e o tempo que ele levou. `predict(dt_ns)` devolve `last_motion.scale(dt_ns / last_duration_ns)`, então um frame perdido (dt = 200 ms) dá o dobro do movimento. Devolve a identidade antes do primeiro `update()` ou quando `dt_ns` é 0.
- **O `Deskewer`** move cada ponto para o início da varredura com `factor_i = point_times_ns[i] / duration_ns`, usando `Motion.apply_scaled()`. `motion` e `duration_ns` juntos são uma velocidade, então isso está certo mesmo quando o intervalo entre scans não é 100 ms. Se o movimento é a identidade ou `duration_ns` é 0, os pontos voltam sem mudança.
- **Deskew para o início da varredura.** Todos os pontos de um scan são levados para `timestamp_ns`, o mesmo instante da pose do scan, para pose e nuvem de um keyframe sempre baterem. O KISS-ICP faz deskew para o fim da varredura; a 10 Hz a diferença é de poucos cm, e preferimos a consistência com `timestamp_ns`.

### 2.5 `registration`: o ICP e o seu teste de saúde

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class Registration {
        <<interface>>
        +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
        +reset() None*
    }
    class KissIcp {
        -max_iterations : int
        -kernel : str
        -threshold : AdaptiveThreshold
        +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
        +reset() None
    }
    class AdaptiveThreshold {
        -initial_threshold : float
        -min_motion : float
        -max_range : float
        -recent_errors : list~float~
        +value() float
        +update(guess, result) None
    }
    class DegradationCheck {
        -min_inliers : int
        -max_residual : float
        -require_converged : bool
        +is_degraded(result) bool
        +enough_points(n) bool
    }
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
```

- **O `AdaptiveThreshold` pertence ao `KissIcp`.** Continua sendo uma classe própria, no seu próprio arquivo, mas só o ICP que precisa dele é dono dele. O `Odometry` não sabe que ele existe, e trocar o ICP leva o limite junto. Como no KISS-ICP, `value()` é a escala σ do kernel (começa em `initial_threshold` = 2,0 m) e o `KissIcp` busca vizinhos com `max_distance = 3 · σ`.
- **`reset()`** (2026-11-16): depois de um reset do mapa o palpite é o menos confiável da corrida inteira, então `KissIcp.reset()` cria um `AdaptiveThreshold` novo, de volta ao `initial_threshold`. Sem isso o limite continuaria apertado e o ICP falharia de novo logo depois do reset.
- **Referência vazia ou pobre:** se menos de `min_inliers` pontos acham vizinho, o `KissIcp` devolve `pose = guess`, `inliers` como contados e `converged = False`.
- **Uma classe só decide "degradado".** O `Registration` só mede (fitness, inliers, resíduo, iterações, convergência). O `DegradationCheck` compara esses números com os limites do config e decide: poucos inliers, resíduo alto demais ou sem convergência (bateu `max_iterations`). `enough_points(n)` usa o mesmo `min_inliers` para dizer se um scan tem pontos suficientes para semear o mapa. O `Odometry` só pergunta, então a decisão pode ser testada sem rodar ICP.

### 2.6 `local_map`: a nuvem de referência do ICP

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class LocalMap {
        -voxels : unordered_map
        -tree : KdTree
        -tree_dirty : bool
        -voxel_size : float
        -max_points_per_voxel : int
        -max_distance : float
        -max_age_ns : int
        +add(points, pose: Pose, timestamp_ns) None
        +prune(pose: Pose, timestamp_ns) None
        +clear() None
        +nearest(points, max_distance) NearestResult
    }
```

Implementa `NeighborSearch`. Duas estruturas por dentro, cada uma fazendo o que faz bem (decidido em 2026-11-16):

- **`voxels`** (um `dict` do índice do voxel para os seus pontos e a hora da última observação) guarda o mapa: voxels de 1,0 m com no máximo 20 pontos cada (valores do KISS-ICP, no config). É a densidade de armazenamento do mapa, não o voxel de 0,2 m do filtro do scan. `add()` leva os pontos para o referencial do mapa, insere, e **renova a hora da última observação de todo voxel onde cai um ponto, mesmo quando o voxel já está cheio**.
- **`tree`** (uma KD-tree sobre todos os pontos guardados, por exemplo nanoflann ou a do `small_gicp`) responde `nearest()` com o raio dado por `max_distance`. `add()`, `prune()` e `clear()` só marcam a árvore como suja; `nearest()` a remonta uma vez quando está suja. Montar a árvore é a parte cara, então acontece no máximo uma vez por scan.
- **`prune()`** esquece voxels a mais de `max_distance` (80 m) da pose atual, ou **sem observação há mais de `max_age_ns`**. A idade conta desde a última observação, não desde a criação, então uma van parada num sinal mantém o mapa, e só envelhece o que ficou para trás.
- **Scans degradados nunca entram no mapa.** A saída de uma falha longa é o reset da seção 4 (`clear()`, depois uma nova semeadura).
- O tempo por etapa é medido desde a primeira execução de ponta a ponta (`ScanResult.timings_ms`). Tudo fica atrás do `NeighborSearch`, então se não couber em 100 ms só muda o interior do `LocalMap` (por exemplo, remontar a árvore a cada k scans).

### 2.7 `keyframes`: o que vai para o Eixo C

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class KeyframeSelector {
        -max_distance : float
        -max_angle : float
        -last_keyframe_pose : Optional~Pose~
        -worst_status : KeyframeStatus
        -next_id : int
        +record(status: KeyframeStatus) None
        +is_keyframe(pose: Pose) bool
        +create(timestamp_ns, pose: Pose, cloud, fitness) Keyframe
        +reset() None
    }
    class KeyframeSink {
        <<interface>>
        +write(keyframe: Keyframe) None*
        +close() None*
    }
    class KeyframeFileWriter {
        -out_dir : Path
        +write(keyframe: Keyframe) None
        +close() None
    }
    KeyframeSink <|.. KeyframeFileWriter
```

- `is_keyframe()` diz sim quando ainda não há keyframe (keyframe 0), ou quando a van andou mais que `max_distance` (2 m) ou girou mais que `max_angle` (30°) desde o último keyframe. Só então a `pipeline` monta a nuvem do keyframe e chama `create()`, então a segunda passada do filtro roda uma vez a cada ~2 m, não em todo scan.
- `record()` é chamado em todo scan rastreado e guarda o pior status visto desde o último keyframe; `create()` o coloca no keyframe e volta para `OK`. `reset()` esquece a pose do último keyframe (o próximo scan rastreado vira keyframe) e registra `RESET`.
- **A saída espelha a entrada** (2026-11-16): `KeyframeSink` é a interface de "para onde vão os keyframes". O `KeyframeFileWriter` grava offline; o `RosKeyframePublisher` (em `ros_node`) publica. `close()` encerra a corrida (o gravador de arquivo grava um marcador de fim). O `Odometry` nunca chama um sink: quem o executa repassa `ScanResult.keyframe`. O formato dos arquivos será combinado com o Eixo C (proposta: um `.npz` por keyframe mais um índice `keyframes.csv`).

### 2.8 `pipeline`: chama os blocos em ordem

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class Odometry {
        -config : Config
        -tracking : TrackingState
        -current_pose : Pose
        -last_good_pose : Optional~Pose~
        -last_good_timestamp_ns : Optional~int~
        -previous_timestamp_ns : Optional~int~
        -icp_filter : ScanFilter
        -keyframe_filter : ScanFilter
        -scan_id : int
        +Odometry(config: Config, calibration: Calibration)
        +process(scan) ScanResult
    }
    class TrackingState {
        -status : TrackingStatus
        -degraded_in_a_row : int
        -max_degraded_scans : int
        -max_dt_ns : int
        +status() TrackingStatus
        +initialised() None
        +check_gap(dt_ns) TrackingStatus
        +update(degraded: bool) TrackingStatus
        +restart() None
        +seeded() None
    }
    class Config {
        +input : dict
        +icp_filter : dict
        +keyframe_filter : dict
        +initializer : dict
        +tracking : dict
        +registration : dict
        +degradation : dict
        +local_map : dict
        +keyframes : dict
        +output : dict
        +load(path)$ Config
    }
    Odometry --> Config
    Odometry *-- TrackingState
```

- O `Odometry` só chama os blocos na ordem da seção 4 e guarda a pose e o tempo. Ele recebe a `Calibration` para dar `center` aos dois filtros.
- **O `Odometry` é o único dono do tempo** (2026-11-16). Ele guarda `previous_timestamp_ns` e calcula `dt_ns` uma vez por scan, bom ou degradado (`dt_ns = 0` no primeiríssimo scan; `dt_ns` negativo levanta `ValueError`). Ele passa `dt_ns` aos blocos que precisam; nenhum deles guarda hora, então nenhum pode perder um scan.
- **Movimento para o preditor** (2026-11-16, substitui a regra de 2026-11-10). O `Odometry` guarda a última pose medida por um ICP bom (ou por uma semeadura) e o tempo dela. Depois de cada ICP bom ele chama `MotionPredictor.update(last_good_pose.motion_to(current_pose), timestamp − last_good_timestamp)`. As duas pontas são poses medidas, então o salto de correção que vem depois de scans degradados (cujas poses foram só preditas) nunca entra no preditor, e nenhum scan bom é desperdiçado.
- **Dois objetos `ScanFilter`** (2026-11-10): o `icp_filter` (corte, voxel de 0,2 m, chão mantido por padrão) alimenta o ICP em todo scan; o `keyframe_filter` (corte e voxel, chão mantido, voxel próprio) monta o `Keyframe.cloud` para o Eixo C.
- **O `TrackingState` só decide; o `Odometry` age** (2026-11-16). Estados e transições estão na seção 4.1. `max_degraded_scans` (5) e `max_dt` (1 s) vêm do config.
- **`Config`** lê o arquivo de config do Eixo B uma vez. Todos os limites vêm dele, então podem mudar sem tocar no código. Valores iniciais:

| Seção | Chave | Valor inicial |
|---|---|---|
| `input` | `source`, `path` | `kitti` / `rosbag` / `livox_raw`, caminho |
| `icp_filter` | `min_range`, `max_range`, `remove_ground`, `voxel_size` | ajustar, 80 m, **false**, 0,2 m |
| `keyframe_filter` | `min_range`, `max_range`, `remove_ground`, `voxel_size` | ajustar, 80 m, false, ajustar |
| `initializer` | `min_still_time`, `max_wait` | 2 s, ajustar |
| `tracking` | `max_degraded_scans`, `max_dt` | 5, 1 s |
| `registration` | `max_iterations`, `kernel`, `initial_threshold`, `min_motion` | ajustar, Geman-McClure, 2,0 m, 0,1 m |
| `degradation` | `min_inliers`, `max_residual`, `require_converged` | ajustar, ajustar, true |
| `local_map` | `voxel_size`, `max_points_per_voxel`, `max_distance`, `max_age` | 1,0 m, 20, 80 m, ajustar |
| `keyframes` | `max_distance`, `max_angle` | 2 m, 30° |
| `output` | `out_dir` | caminho |

`center` não fica neste arquivo: vem do arquivo de calibração (`Calibration.T_vehicle_lidar`), que é do Eixo A. O `AdaptiveThreshold.max_range` é o `icp_filter.max_range`.

### 2.9 `ros_node`: o invólucro ROS, fora do núcleo

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    class OdometryNode {
        -odometry : Odometry
        -adapter : AxisAScanAdapter
        -publisher : RosKeyframePublisher
        -on_cloud(msg) None
    }
    class RosKeyframePublisher {
        -topic : str
        +write(keyframe: Keyframe) None
        +close() None
    }
    OdometryNode *-- RosKeyframePublisher
```

O `OdometryNode` assina o tópico do Format 1 (`/axis_a/scan`), transforma cada mensagem num `Scan` com `AxisAScanAdapter.to_scan()`, chama `Odometry.process()` e passa `result.keyframe` (quando houver) ao `RosKeyframePublisher`, que implementa `KeyframeSink`. O tipo de mensagem do Format 2 será combinado com o Eixo C. Esta pasta é a única que inclui `rclcpp` e `scan_msgs`.

## 3. Diagrama de classes completo

Todas as classes com todos os seus membros, divididas por pasta. Use este para conferir o quadro inteiro; edite primeiro as seções acima.

```mermaid
---
config:
  layout: elk
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
classDiagram
    namespace datatypes {
        class Scan {
            +timestamp_ns : int
            +points : Points
            +point_times_ns : vector~int64_t~
            +imu_samples : vector~ImuSample~
        }
        class ImuSample {
            +timestamp_ns : int
            +angular_velocity : Vector3d
            +linear_acceleration : Vector3d
        }
        class RegistrationResult {
            +pose : Pose
            +fitness : float
            +inliers : int
            +residual : float
            +iterations : int
            +converged : bool
        }
        class Keyframe {
            +id : int
            +timestamp_ns : int
            +pose : Pose
            +cloud : Points
            +fitness : Optional~float~
            +status : KeyframeStatus
        }
        class ScanResult {
            +scan_id : int
            +timestamp_ns : int
            +tracking : TrackingStatus
            +pose : Optional~Pose~
            +degraded : bool
            +reset : bool
            +registration : Optional~RegistrationResult~
            +timings_ms : map~string, double~
            +keyframe : Optional~Keyframe~
        }
        class TrackingStatus {
            <<enumeration>>
            INITIALISING
            FIRST_SCAN
            TRACKING
            LOST
        }
        class KeyframeStatus {
            <<enumeration>>
            OK
            DEGRADED
            RESET
        }
        class Pose {
            -matrix : Matrix4d
            +identity()$ Pose
            +from_matrix(m)$ Pose
            +as_matrix() Matrix4d
            +translation() Vector3d
            +rotation() Matrix3d
            +compose(motion: Motion) Pose
            +motion_to(other: Pose) Motion
            +apply(points) Points
        }
        class Motion {
            -matrix : Matrix4d
            +identity()$ Motion
            +from_matrix(m)$ Motion
            +as_matrix() Matrix4d
            +compose(other: Motion) Motion
            +inverse() Motion
            +scale(factor) Motion
            +apply(points) Points
            +apply_scaled(points, factors) Points
            +distance() float
            +angle() float
        }
        class NeighborSearch {
            <<interface>>
            +nearest(points, max_distance) NearestResult*
        }
    }
    namespace input {
        class ScanSource {
            <<interface>>
            +scans() Iterator~Scan~*
        }
        class AxisAScanAdapter {
            -calibration : Calibration
            +to_scan(msg: scan_msgs/Scan) Scan
            +scans() Iterator~Scan~
        }
        class LivoxRawReader {
            -calibration : Calibration
            -frame_period_ns : int
            -pending_packets : list
            +add_packet(custom_msg) None
            +next_scan() Optional~Scan~
            +scans() Iterator~Scan~
        }
        class KittiReader {
            -sequence_dir : Path
            +scans() Iterator~Scan~
        }
        class Calibration {
            +T_vehicle_lidar : Matrix4d
            +T_lidar_imu : Matrix4d
            +imu_accel_scale : float
            +load(path)$ Calibration
        }
    }
    namespace filtering {
        class ScanFilter {
            -min_range : float
            -max_range : float
            -remove_ground : bool
            -voxel_size : float
            -center : Vector3d
            +apply(points) Points
        }
    }
    namespace motion {
        class Initializer {
            -min_still_time_ns : int
            -max_wait_ns : int
            -imu_buffer : vector~ImuSample~
            +add(scan) None
            +ready() bool
            +initial_pose() Pose
        }
        class MotionPredictor {
            -last_motion : Optional~Motion~
            -last_duration_ns : Optional~int~
            +predict(dt_ns) Motion
            +update(motion: Motion, duration_ns) None
        }
        class Deskewer {
            +deskew(scan, motion: Motion, duration_ns) Points
        }
    }
    namespace registration {
        class Registration {
            <<interface>>
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
            +reset() None*
        }
        class KissIcp {
            -max_iterations : int
            -kernel : str
            -threshold : AdaptiveThreshold
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
            +reset() None
        }
        class AdaptiveThreshold {
            -initial_threshold : float
            -min_motion : float
            -max_range : float
            -recent_errors : list~float~
            +value() float
            +update(guess, result) None
        }
        class DegradationCheck {
            -min_inliers : int
            -max_residual : float
            -require_converged : bool
            +is_degraded(result) bool
            +enough_points(n) bool
        }
    }
    namespace local_map {
        class LocalMap {
            -voxels : unordered_map
            -tree : KdTree
            -tree_dirty : bool
            -voxel_size : float
            -max_points_per_voxel : int
            -max_distance : float
            -max_age_ns : int
            +add(points, pose: Pose, timestamp_ns) None
            +prune(pose: Pose, timestamp_ns) None
            +clear() None
            +nearest(points, max_distance) NearestResult
        }
    }
    namespace keyframes {
        class KeyframeSelector {
            -max_distance : float
            -max_angle : float
            -last_keyframe_pose : Optional~Pose~
            -worst_status : KeyframeStatus
            -next_id : int
            +record(status: KeyframeStatus) None
            +is_keyframe(pose: Pose) bool
            +create(timestamp_ns, pose: Pose, cloud, fitness) Keyframe
            +reset() None
        }
        class KeyframeSink {
            <<interface>>
            +write(keyframe: Keyframe) None*
            +close() None*
        }
        class KeyframeFileWriter {
            -out_dir : Path
            +write(keyframe: Keyframe) None
            +close() None
        }
    }
    namespace pipeline {
        class Odometry {
            -config : Config
            -tracking : TrackingState
            -current_pose : Pose
            -last_good_pose : Optional~Pose~
            -last_good_timestamp_ns : Optional~int~
            -previous_timestamp_ns : Optional~int~
            -icp_filter : ScanFilter
            -keyframe_filter : ScanFilter
            -scan_id : int
            +process(scan) ScanResult
        }
        class TrackingState {
            -status : TrackingStatus
            -degraded_in_a_row : int
            -max_degraded_scans : int
            -max_dt_ns : int
            +status() TrackingStatus
            +initialised() None
            +check_gap(dt_ns) TrackingStatus
            +update(degraded: bool) TrackingStatus
            +restart() None
            +seeded() None
        }
        class Config {
            +input : dict
            +icp_filter : dict
            +keyframe_filter : dict
            +initializer : dict
            +tracking : dict
            +registration : dict
            +degradation : dict
            +local_map : dict
            +keyframes : dict
            +output : dict
            +load(path)$ Config
        }
    }
    namespace ros_node {
        class OdometryNode {
            -odometry : Odometry
            -adapter : AxisAScanAdapter
            -publisher : RosKeyframePublisher
            -on_cloud(msg) None
        }
        class RosKeyframePublisher {
            -topic : str
            +write(keyframe: Keyframe) None
            +close() None
        }
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanResult o-- Keyframe
    ScanSource <|.. AxisAScanAdapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    AxisAScanAdapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
    Odometry --> Config
    Odometry --> Calibration
    Odometry *-- TrackingState
    Odometry *-- Initializer
    Odometry *-- MotionPredictor
    Odometry *-- Deskewer
    Odometry *-- ScanFilter : icp_filter, keyframe_filter
    Odometry *-- Registration
    Odometry *-- DegradationCheck
    Odometry *-- LocalMap
    Odometry *-- KeyframeSelector
    NeighborSearch <|.. LocalMap
    KissIcp ..> NeighborSearch : uses
    KeyframeSink <|.. KeyframeFileWriter
    KeyframeSink <|.. RosKeyframePublisher
    OdometryNode *-- Odometry
    OdometryNode *-- AxisAScanAdapter
    OdometryNode *-- RosKeyframePublisher
```

## 4. Um scan, passo a passo

### 4.1 Estados de rastreamento (diagrama de estados UML)

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
---
stateDiagram-v2
    [*] --> INITIALISING
    INITIALISING --> FIRST_SCAN : initialised()
    FIRST_SCAN --> FIRST_SCAN : too few points to seed
    FIRST_SCAN --> TRACKING : seeded()
    TRACKING --> TRACKING : update(degraded) below the limit
    TRACKING --> LOST : check_gap(dt_ns) with dt over max_dt
    TRACKING --> LOST : update(degraded) for the 5th time in a row
    LOST --> FIRST_SCAN : restart()
```

- `INITIALISING`: os scans só alimentam o `Initializer`. Quando ele fica pronto (na hora, sem IMU), `initialised()`.
- `FIRST_SCAN`: sem ICP. O scan entra no mapa na pose predita e vira o keyframe 0 (ou um keyframe `RESET`). É **o único jeito de semear o mapa**, na partida e depois de `LOST`. Um scan com menos de `min_inliers` pontos não semeia (`DegradationCheck.enough_points()`), e o próximo scan tenta de novo.
- `TRACKING`: ICP normal. `check_gap()` antes do ICP, `update(degraded)` depois. `seeded()` e todo scan bom zeram a contagem de degradados seguidos.
- `LOST`: depois de um buraco maior que `max_dt` (1 s) ou de 5 scans degradados seguidos. Dura zero scans: na mesma chamada o `Odometry` esvazia o mapa, reinicia o limite do ICP e o seletor de keyframes, chama `restart()`, e o mesmo scan semeia o mapa novo.
- **Pose do reset.** O mapa novo é semeado na pose predita com velocidade constante, mesmo depois de um buraco longo (decidido em 2026-11-16: a van quase nunca para justo durante uma falha do sensor). Essa pose é só uma extrapolação, e por isso o keyframe seguinte é `RESET` e o Eixo C não deve confiar na ligação com o keyframe anterior. O `MotionPredictor` não é apagado: a última velocidade boa continua sendo o melhor palpite.

### 4.2 Uma chamada de `process(scan)` (sequência UML)

```mermaid
---
config:
  theme: base
  themeVariables:
    lineColor: '#9aa0a6'
    signalColor: '#9aa0a6'
    signalTextColor: '#9aa0a6'
    actorLineColor: '#9aa0a6'
    loopTextColor: '#9aa0a6'
    labelTextColor: '#000000'
---
sequenceDiagram
    participant O as Odometry
    participant TS as TrackingState
    participant I as Initializer
    participant MP as MotionPredictor
    participant DS as Deskewer
    participant F as ScanFilter (ICP)
    participant R as Registration
    participant DC as DegradationCheck
    participant LM as LocalMap
    participant K as KeyframeSelector
    participant KF as ScanFilter (keyframe)
    Note over O: dt_ns = scan.timestamp_ns - previous_timestamp_ns (0 on the first scan)
    opt TS.status() == INITIALISING
        O->>I: add(scan)
        opt I.ready()
            O->>O: current_pose = I.initial_pose()
            O->>TS: initialised()
        end
    end
    opt TS.status() != INITIALISING
        O->>MP: predict(dt_ns)
        MP-->>O: motion
        O->>O: guess = current_pose.compose(motion)
        O->>DS: deskew(scan, motion, dt_ns)
        DS-->>O: points (vehicle frame, sweep start)
        O->>F: apply(points)
        F-->>O: filtered
        opt TS.status() == TRACKING
            O->>TS: check_gap(dt_ns)
            TS-->>O: TRACKING or LOST
            opt still TRACKING
                O->>R: register(filtered, local map, guess)
                R-->>O: result
                O->>DC: is_degraded(result)
                DC-->>O: degraded
                O->>TS: update(degraded)
                TS-->>O: TRACKING or LOST
                alt ICP ok
                    O->>O: current_pose = result.pose
                    opt last_good_pose exists
                        O->>MP: update(last_good_pose.motion_to(current_pose), t - last_good_t)
                    end
                    O->>O: last_good_pose, last_good_t = current_pose, t
                    O->>LM: add(filtered, current_pose, t) then prune(current_pose, t)
                    O->>K: record(OK)
                else ICP degraded
                    O->>O: current_pose = guess
                    O->>K: record(DEGRADED)
                end
            end
        end
        opt TS.status() == LOST
            Note over O,K: gap over max_dt, or 5 degraded in a row
            O->>O: current_pose = guess
            O->>LM: clear()
            O->>R: reset()
            O->>K: reset()
            O->>TS: restart()
        end
        opt TS.status() == FIRST_SCAN
            O->>DC: enough_points(len(filtered))
            DC-->>O: yes or no
            O->>O: current_pose = guess
            opt enough points
                Note over O,LM: no ICP: this scan seeds the map
                O->>LM: add(filtered, current_pose, t)
                O->>O: last_good_pose, last_good_t = current_pose, t
                O->>TS: seeded()
            end
        end
        opt TS.status() == TRACKING and K.is_keyframe(current_pose)
            O->>KF: apply(points)
            KF-->>O: cloud (ground kept, vehicle frame)
            O->>K: create(t, current_pose, cloud, fitness or None)
            K-->>O: Keyframe
        end
    end
    Note over O: previous_timestamp_ns = t, on every scan
    Note over O: return ScanResult (pose, tracking, degraded, reset, timings, keyframe or None)
```

**Como ler.** Cada coluna é um objeto; o tempo desce. Uma seta cheia `->>` é uma chamada de método, uma seta tracejada `-->>` é o valor que ela devolve. `opt` é um `if` sem `else`, `alt … else` é um `if … else`. `Note` é só um comentário. `t` é `scan.timestamp_ns`.

Os blocos `opt` são conferidos **um depois do outro na mesma chamada**, e cada um lê o estado que o anterior pode ter mudado. É assim que um scan passa por vários estados:

- O scan que deixa o `Initializer` pronto também semeia o mapa (`INITIALISING` → `FIRST_SCAN` → `TRACKING`), então o KITTI dá uma pose por scan.
- Um scan que termina em `LOST` é reiniciado e já semeia o mapa novo (`TRACKING` → `LOST` → `FIRST_SCAN` → `TRACKING`).

Alguns casos, passo a passo:

- **Frame perdido** (dt = 200 ms): `predict()` devolve o dobro do último movimento, o deskew usa `factor = tempo_do_ponto / 200 ms`, e os dois continuam certos.
- **Um scan degradado:** a pose fica no palpite, o mapa e o preditor não são tocados, o próximo keyframe sai `DEGRADED`. No scan bom seguinte, o preditor é atualizado a partir da última pose boa sobre 200 ms, então o salto de correção não entra.
- **Buraco de 2,9 s:** `check_gap()` dá `LOST`; sem ICP; reset na pose extrapolada; keyframe `RESET`.
- **Van parada:** os mesmos voxels são observados em todo scan, então nada envelhece e nada é esquecido; nenhum keyframe, porque a van não anda.

Quem chama (script offline ou `OdometryNode`) passa `ScanResult.keyframe` para um `KeyframeSink`; o `Odometry` nunca grava arquivos nem publica.

## 5. Mudanças depois da revisão de design (2026-11-16)

O design foi revisado em 2026-11-14 por um defensor, um atacante e um júri neutro; depois as correções foram conferidas por um revisor independente. Os 9 pacotes, a regra de dependência, `Pose`/`Motion`, os tempos em ns inteiros, a interface de entrada, a interface do ICP e os dois filtros foram mantidos.

| Falha | Correção | Onde |
|---|---|---|
| Mapa local nunca semeado; sem volta depois de scans degradados | `TrackingState` com `FIRST_SCAN` e `LOST`; o reset esvazia o mapa e o limite do ICP | 2.5, 2.8, 4 |
| Tempo no preditor e no deskew | `Motion` sempre com a sua duração; `Odometry` único dono do tempo; preditor atualizado entre duas poses medidas | 2.1, 2.4, 2.8 |
| `process()` só devolvia `Optional[Keyframe]` | `ScanResult` em todo scan | 2.1 |
| Format 2 em três versões; status escondia scans degradados | Uma convenção na 2.1; status do keyframe = pior desde o anterior; nuvem no referencial da van | 2.1, 2.7 |
| Sem lado de saída | `KeyframeSink`, `KeyframeFileWriter`, `RosKeyframePublisher` | 2.7, 2.9 |
| `nearest()` sem raio; voxel do mapa indefinido; `dict` vs KD-tree | `nearest(points, max_distance)`; voxel de 1,0 m / 20 pontos; mapa de voxels + KD-tree preguiçosa | 2.1, 2.6 |
| "Idade" do voxel indefinida | Idade = tempo desde a última observação | 2.6 |
| Contradição na remoção de chão | Chão mantido no ICP por padrão | 2.3 |
| `KittiReader` + deskew corrigiria o KITTI duas vezes | Tempos por ponto zero no KITTI | 2.2 |
| `converged` ignorado | `DegradationCheck.require_converged` | 2.5 |
| Etapas do filtro como métodos privados; `center` sem origem | Funções públicas do módulo; `center` da `Calibration` no construtor | 2.3 |
| Partida não especificada | `dt_ns = 0` no primeiro scan; `Initializer` pronto na hora sem IMU; o mesmo scan semeia | 2.4, 4 |

**Ordem de implementação: primeiro uma fatia fina de ponta a ponta no KITTI** (decidido em 2026-11-16), para as partes arriscadas (ICP, mapa local, o orçamento de 100 ms) serem medidas cedo:

1. `Pose` e `Motion` (com `scale`, `apply_scaled`), com testes.
2. `KittiReader` e um `ScanFilter` mínimo (corte + voxel).
3. `LocalMap` e `KissIcp` com limite fixo.
4. `MotionPredictor`, `TrackingState`, `Odometry` devolvendo `ScanResult`.
5. Rodar uma sequência do KITTI de ponta a ponta; comparar com o gabarito e com o pacote `kiss-icp`; ler `timings_ms`.
6. Depois completar cada bloco: `AdaptiveThreshold`, `DegradationCheck`, `Deskewer` nos dados do Livox, `KeyframeSelector` + `KeyframeFileWriter`, `Initializer` com IMU, `segment_ground`, `AxisAScanAdapter` / `LivoxRawReader`, `OdometryNode`.

**Ainda em aberto com outros eixos:** Eixo C — poses de todos os scans ou só dos keyframes, o status `RESET`, o arquivo e o tipo de mensagem do Format 2. Eixo A — se o A já remove a carroceria da van da nuvem (afeta `min_range` / `center`), e a IMU no Format 1 (depois).

## 6. Mudanças após ler o guia do Eixo A (24/11/2026)

| Achado | Mudança | Onde |
|---|---|---|
| A restrição do time é C++17 (os slides) e a decisão de 24/11/2026 é implementar o Eixo B em C++17 | Tabela de visibilidade e de tipos em C++; notação `ndarray` trocada por `Matrix4d`, `Points`, `NearestResult`; `cKDTree` trocada por uma biblioteca de KD-tree; os datatypes em Python viram a especificação executável | 2, 2.1, 2.6 |
| O Eixo A publica `scan_msgs/Scan`, não uma `PointCloud2` solta | `PointCloud2Adapter` renomeado `AxisAScanAdapter`; tabela do Format 1 com o que o Eixo A realmente manda | 2.2 |
| O Eixo A ainda deixa pontos inválidos, IMU crua em g e calibração identidade | O adaptador descarta, converte e calibra, como já planejado | 2.2 |
| As gravações são 5 trechos com buracos de 14 a 44 s, a cerca de 12 m/s (45 km/h), cerca de 63 000 pontos por scan | `max_dt_ns` = 1 s reseta o mapa em cada trecho; a 12 m/s um keyframe (2 m) sai a cada ~2 scans; o Eixo C não recebe ligação entre trechos (`RESET`) | 4 |
| O protótipo do time usa small_gicp (GICP), 0,5 a 60 m, voxel de 25 cm | `Registration` é interface, então o GICP é mais uma implementação; esses números são valores de config | 2.3, 2.5 |
