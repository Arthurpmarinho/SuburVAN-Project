# Eixo B — UML

Todos os diagramas UML do Eixo B, do mais geral ao mais detalhado:

1. **Visão geral**: um pacote UML por pasta, com as classes e seus métodos públicos, e as setas entre eles.
2. **Cada pacote em detalhe**: atributos e métodos das classes de uma pasta.
3. **Diagrama completo**: tudo junto, ainda dividido por pasta.
4. **Um scan, passo a passo**: a ordem em que as classes chamam umas às outras.

As decisões de projeto estão em [axis_b_architecture.pt.md](axis_b_architecture.pt.md); os diagramas que não são UML estão em [axis_b_diagrams.pt.md](axis_b_diagrams.pt.md).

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
        class Pose {
            +identity()$ Pose
            +from_matrix(m)$ Pose
            +as_matrix() ndarray 4 x 4
            +translation() ndarray 3
            +rotation() ndarray 3 x 3
            +compose(motion: Motion) Pose
            +motion_to(other: Pose) Motion
            +apply(points) ndarray N x 3
        }
        class Motion {
            +identity()$ Motion
            +from_matrix(m)$ Motion
            +as_matrix() ndarray 4 x 4
            +compose(other: Motion) Motion
            +inverse() Motion
            +interpolate(fraction) Motion
            +apply(points) ndarray N x 3
            +distance() float
            +angle() float
        }
        class NeighborSearch {
            <<interface>>
            +nearest(points) tuple~ndarray, ndarray~*
        }
    }
    namespace input {
        class ScanSource {
            <<interface>>
            +scans() Iterator~Scan~*
        }
        class PointCloud2Adapter {
            +to_scan(cloud_msg, imu_msgs) Scan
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
            +apply(points, center) ndarray
        }
    }
    namespace motion {
        class Initializer {
            +add(scan) None
            +ready() bool
            +initial_pose() Pose
        }
        class MotionPredictor {
            +predict(timestamp_ns) Motion
            +update(motion: Motion, scan) None
        }
        class Deskewer {
            +deskew(scan, motion: Motion) ndarray N x 3
        }
    }
    namespace registration {
        class Registration {
            <<interface>>
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
        }
        class KissIcp {
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
        }
        class AdaptiveThreshold {
            +value() float
            +update(guess, result) None
        }
        class DegradationCheck {
            +is_degraded(result) bool
        }
    }
    namespace local_map {
        class LocalMap {
            +add(points, pose: Pose, timestamp_ns) None
            +prune(pose: Pose, timestamp_ns) None
            +nearest(points) tuple~ndarray, ndarray~
        }
    }
    namespace keyframes {
        class KeyframeSelector {
            +is_keyframe(pose: Pose) bool
            +create(pose: Pose, cloud, result) Keyframe
        }
    }
    namespace pipeline {
        class Odometry {
            +process(scan) Optional~Keyframe~
        }
        class Config {
            +load(path)$ Config
        }
    }
    namespace ros_node {
        class OdometryNode {
        }
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanSource <|.. PointCloud2Adapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    PointCloud2Adapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
    Odometry --> Config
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
    OdometryNode *-- Odometry
    OdometryNode *-- PointCloud2Adapter
```

**Como ler as setas (UML)**

| Seta | Nome | Significado aqui |
|---|---|---|
| `A *-- B` (losango cheio) | composição | A cria B e é dono dele; B morre com A |
| `A o-- B` (losango vazio) | agregação | A guarda B, mas B também existe sozinho |
| `A <\|.. B` (triângulo vazio, tracejado) | realização | B implementa a interface A |
| `A --> B` (seta cheia) | associação | A guarda uma referência a B como atributo |
| `A ..> B` (seta tracejada) | dependência | A usa B dentro de um método, sem guardar |

**Regras de dependência**

- Todo pacote pode usar `datatypes` (essas setas foram omitidas dos diagramas para ficarem legíveis).
- Nenhum pacote de bloco usa outro pacote de bloco. Só a `pipeline` conhece todos e chama na ordem.
- Nada dentro de `src/odometry` importa ROS. O `ros_node` fica fora do núcleo (`axis_b_odometry/ros_node/`), converte as mensagens ROS com `input` e chama a `pipeline`.
- **ICP e mapa local continuam independentes** (decidido em 2026-11-10): o `KissIcp` só conhece a interface `NeighborSearch` de `datatypes`; o `LocalMap` a implementa com uma busca rápida nos seus próprios voxels. A `pipeline` passa o `LocalMap` como `reference`. Trocar o mapa ou o ICP não mexe no outro.

| Pacote | Classes | Muda quando… |
|---|---|---|
| `datatypes` | Scan, ImuSample, Pose, Motion, RegistrationResult, Keyframe, NeighborSearch | o contrato de dados muda (Formato 1 ou 2) |
| `input` | ScanSource, PointCloud2Adapter, LivoxRawReader, KittiReader, Calibration | muda o sensor ou o formato de entrada |
| `filtering` | ScanFilter | muda a limpeza da nuvem (também usada pelo Eixo D) |
| `motion` | Initializer, MotionPredictor, Deskewer | muda o modelo de movimento ou o uso da IMU |
| `registration` | Registration, KissIcp, AdaptiveThreshold, DegradationCheck | o ICP é trocado ou ajustado |
| `local_map` | LocalMap | muda como o mapa local guarda e esquece pontos |
| `keyframes` | KeyframeSelector | muda o critério de keyframe |
| `pipeline` | Odometry, Config | muda a ordem dos blocos |
| `ros_node` (fora do núcleo) | OdometryNode | muda o ROS ou os tópicos |

## 2. Cada pacote em detalhe

Decisão: **cada bloco é sua própria classe e é dono do seu próprio estado** (projeto orientado a objetos). A classe `Odometry` apenas chama os blocos em ordem. Para trocar um bloco (por exemplo, outro ICP), escreve-se uma nova classe com os mesmos métodos; nada mais muda.

**Visibilidade (o sinal antes de cada atributo ou método)**

| UML | Nome | Em Python | Quem pode usar |
|---|---|---|---|
| `+` | público | `nome` | qualquer um |
| `-` | privado | `_nome` | só a própria classe |
| `#` | protegido | `_nome` | a classe e suas subclasses |

O Python não obriga a visibilidade: o `_` no começo é uma convenção que diz "não mexa de fora". Privado e protegido se escrevem os dois `_nome`; o sinal UML diz qual dos dois queremos. Nenhuma classe usa `#` ainda.

Outros sinais: `*` depois de um método = abstrato (a interface declara, cada implementação escreve); `$` = estático (chamado na classe, ex. `Calibration.load(path)`); `~T~` = genérico, ex. `list~ImuSample~` é `list[ImuSample]`.

Regra usada abaixo: em `datatypes` tudo é público (são só dados, dataclasses congeladas). Nos blocos, parâmetros e estado são privados e só os métodos que a `pipeline` chama são públicos.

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
        +points : ndarray N x 3
        +point_times_ns : ndarray N
        +imu_samples : list~ImuSample~
    }
    class ImuSample {
        +timestamp_ns : int
        +angular_velocity : ndarray 3
        +linear_acceleration : ndarray 3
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
        +cloud : ndarray N x 3
        +fitness : float
        +status : str
    }
    class Pose {
        -matrix : ndarray 4 x 4
        +identity()$ Pose
        +from_matrix(m)$ Pose
        +as_matrix() ndarray 4 x 4
        +translation() ndarray 3
        +rotation() ndarray 3 x 3
        +compose(motion: Motion) Pose
        +motion_to(other: Pose) Motion
        +apply(points) ndarray N x 3
    }
    class Motion {
        -matrix : ndarray 4 x 4
        +identity()$ Motion
        +from_matrix(m)$ Motion
        +as_matrix() ndarray 4 x 4
        +compose(other: Motion) Motion
        +inverse() Motion
        +interpolate(fraction) Motion
        +apply(points) ndarray N x 3
        +distance() float
        +angle() float
    }
    class NeighborSearch {
        <<interface>>
        +nearest(points) tuple~ndarray, ndarray~*
    }
    Scan o-- ImuSample
    Pose ..> Motion
```

- O `Scan` é construído pelo adaptador a partir do Formato 1, com um timestamp por ponto. O adaptador faz toda a limpeza uma única vez: pontos e amostras de IMU já estão no referencial do veículo, a aceleração da IMU está em m/s² (a IMU bruta da Livox fornece g, com o eixo z invertido) e pontos inválidos são descartados. Nenhum bloco depois do adaptador conhece referenciais de sensor ou unidades.
- **Os tempos são nanossegundos inteiros em todo lugar**, e todo campo de tempo diz isso no nome (`_ns`). Um bloco que multiplica um tempo por uma velocidade converte para segundos naquela linha.
- O `Keyframe` sai para o Eixo C (Formato 2).

Unidades e referenciais:

| Campo | Unidade / referencial |
|---|---|
| `Scan.timestamp_ns` | ns, início da varredura |
| `Scan.points` | m, referencial do veículo |
| `Scan.point_times_ns` | ns, relativo a `timestamp_ns` |
| `ImuSample.angular_velocity` | rad/s, referencial do veículo |
| `ImuSample.linear_acceleration` | m/s², referencial do veículo |
| `Pose` (`RegistrationResult.pose`, `Keyframe.pose`, `Odometry.current_pose`) | absoluta, `T_map_vehicle`, ver abaixo |
| `Motion` (`MotionPredictor.predict()`, deskew) | relativo, `T_prev_curr`: quanto a van andou durante um scan |
| `Keyframe.timestamp_ns` | ns, início da varredura |
| `Keyframe.status` | `ok` ou `degraded` |

**Convenção de pose (Formato 2).** Uma pose é uma matriz 4×4 `T_map_vehicle`: ela pega um ponto medido pela van e dá o mesmo ponto no mapa, `p_map = T_map_vehicle · p_vehicle`. Exemplo: van em x = 10 m virada para +x, uma parede 5 m à sua frente → `p_map = (15, 0, 0)`. É o mesmo que `poseAbs` no protótipo em MATLAB. Metros, float64, rotação no bloco 3×3 superior esquerdo, translação na última coluna.

**`Pose` e `Motion` (decidido em 2026-11-10).** Duas classes no lugar de matrizes 4×4 cruas, para manter no mínimo os erros de referencial e de ordem. `Pose` é absoluta (`T_map_vehicle`), `Motion` é relativo (`T_prev_curr`). Os tipos só se combinam do jeito que faz sentido: `Pose.compose(Motion) → Pose`, `Pose.motion_to(Pose) → Motion`, `Motion.compose(Motion) → Motion`. Não existe `Pose.compose(Pose)`, então somar duas poses absolutas aparece na assinatura. Cada operação (compor, inverter, interpolar para o deskew, aplicar a pontos, distância e ângulo para o teste de keyframe) é escrita e testada uma vez. O Eixo C continua recebendo uma 4×4 simples (`pose.as_matrix()`), então o Formato 2 não muda.

> **Nota de otimização.** As duas classes guardam uma 4×4 do NumPy por dentro e o `apply()` continua vetorizado, então o custo é uma chamada Python por operação, poucas por scan a 10 Hz. Se a medição no computador de bordo mostrar que isso pesa, o interior das classes pode mudar (matrizes cruas, uma biblioteca como Sophus em C++) sem mudar os métodos, e nenhum outro bloco muda.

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
    class PointCloud2Adapter {
        -calibration : Calibration
        +to_scan(cloud_msg, imu_msgs) Scan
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
        -point_times_from_azimuth(points) ndarray
    }
    class Calibration {
        +T_vehicle_lidar : ndarray 4 x 4
        +T_lidar_imu : ndarray 4 x 4
        +imu_accel_scale : float
        +load(path)$ Calibration
    }
    ScanSource <|.. PointCloud2Adapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    PointCloud2Adapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
```

Três fontes, uma interface. Tudo depois delas só enxerga `Scan`.

- `PointCloud2Adapter` é o permanente: lê o Formato 1 como o Eixo A vai publicá-lo. Offline lê rosbags; no veículo a mesma classe fica dentro de um nó ROS.
- `LivoxRawReader` é temporário, para que o B possa ser testado na nossa própria gravação antes de o Eixo A entregar o Formato 1. Segue `format_1_livox_conversion.md`: ordena os pacotes por tempo, agrupa em quadros de 100 ms, descarta os placeholders `(0, 0.463, 0)`, escala e rotaciona a IMU. Será removido (ou entregue ao Eixo A) quando o Formato 1 existir.
- `KittiReader` lê os arquivos `.bin` de odometria do KITTI, para medir a acurácia contra a verdade de terreno. O KITTI não tem IMU nem tempo por ponto, então o tempo de cada ponto é calculado a partir do azimute (o sensor gira a 10 Hz), como faz o KISS-ICP.
- `Calibration` é a única classe que conhece o arquivo de calibração. O arquivo é separado da config do Eixo B, porque os extrínsecos pertencem à van, não ao B: o Eixo A os mede e A, B e D os leem.
- **Amostras de IMU por scan:** cada `Scan` carrega apenas as amostras tomadas durante a sua própria varredura (`timestamp_ns` a `timestamp_ns + 100 ms`). O deskew do scan k usa as amostras do scan k; a predição do scan k precisa do movimento do scan k−1 ao scan k, que são as amostras do scan k−1, então o `MotionPredictor` as guarda da chamada anterior. Nenhuma amostra é armazenada em dois scans.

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
        +apply(points, center) ndarray
        -crop_range(points, center) ndarray
        -segment_ground(points) ndarray
        -voxel_downsample(points) ndarray
    }
```

O Eixo D reutiliza o `ScanFilter` como está. O `apply()` roda os passos em ordem: alcance mínimo/máximo em volta de `center` (a posição do sensor), remoção do chão se `remove_ground`, grade de voxels. Os três passos são métodos privados: de fora só existe `apply()`. (No código hoje são funções do módulo; viram métodos quando a pasta for criada.)

### 2.4 `motion`: iniciar, prever e fazer deskew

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
        -imu_buffer : list~ImuSample~
        +add(scan) None
        +ready() bool
        +initial_pose() Pose
    }
    class MotionPredictor {
        -last_motion : Motion
        -last_timestamp_ns : int
        -last_imu_samples : list~ImuSample~
        +predict(timestamp_ns) Motion
        +update(motion: Motion, scan) None
    }
    class Deskewer {
        +deskew(scan, motion: Motion) ndarray N x 3
    }
```

- **Deskew para o início da varredura.** Todos os pontos de um scan são movidos para `timestamp_ns`, o mesmo instante da pose do scan, de modo que pose e nuvem em um keyframe sempre correspondem. O KISS-ICP faz o deskew para o meio da varredura, o que reduz à metade o efeito de uma predição ruim; a 10 Hz a diferença é de poucos cm, e preferiu-se a consistência com `timestamp_ns`.
- **`Initializer`** espera uns 2 s com a van parada e estima roll e pitch pela gravidade. Se a van nunca parar, depois de `max_wait_ns` começa com roll = pitch = 0. Sem IMU começa na identidade.

### 2.5 `registration`: ICP e a verificação de saúde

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
    }
    class KissIcp {
        -max_iterations : int
        -kernel : str
        -threshold : AdaptiveThreshold
        +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
    }
    class AdaptiveThreshold {
        -recent_errors : list~float~
        +value() float
        +update(guess, result) None
    }
    class DegradationCheck {
        -min_inliers : int
        -max_residual : float
        +is_degraded(result) bool
    }
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
```

- **`AdaptiveThreshold` pertence ao `KissIcp`.** Continua sendo sua própria classe em seu próprio arquivo, mas só o ICP que precisa dele o possui. O `Odometry` não sabe que ele existe, e trocar o ICP leva o limiar junto.
- **Uma classe decide "degradado".** O `Registration` apenas mede (fitness, inliers, resíduo, iterações). O `DegradationCheck` compara esses números com os limites da config e decide. O `Odometry` só pergunta a ele, então a decisão pode ser testada sem rodar o ICP.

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
        -voxels : dict
        -voxel_size : float
        -max_distance : float
        -max_age_ns : int
        +add(points, pose: Pose, timestamp_ns) None
        +prune(pose: Pose, timestamp_ns) None
        +nearest(points) tuple~ndarray, ndarray~
    }
```

Implementa `NeighborSearch`: `nearest(points)` devolve, para cada ponto, o ponto do mapa mais próximo e a distância até ele, buscando só nos voxels vizinhos. Guarda os últimos pontos em volta da van em voxels. O `prune()` esquece voxels longe demais da pose atual ou velhos demais. Scans degradados nunca entram.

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
        -last_keyframe_pose : Pose
        -next_id : int
        +is_keyframe(pose: Pose) bool
        +create(pose: Pose, cloud, result) Keyframe
    }
```

O `is_keyframe()` diz sim quando a van andou mais que `max_distance` (2 m) ou girou mais que `max_angle` (30°) desde o último keyframe. Só então a `pipeline` monta a nuvem do keyframe e chama `create()`, então a segunda passada do filtro roda uma vez a cada ~2 m, não a cada scan.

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
        -current_pose : Pose
        -previous_pose : Pose
        -icp_filter : ScanFilter
        -keyframe_filter : ScanFilter
        -scan_id : int
        +process(scan) Optional~Keyframe~
    }
    class Config {
        +icp_filter : dict
        +keyframe_filter : dict
        +registration : dict
        +local_map : dict
        +keyframes : dict
        +load(path)$ Config
    }
    Odometry --> Config
```

O `Odometry` só chama os blocos na ordem da seção 4 e guarda a `current_pose`. **Dois objetos `ScanFilter`** (decidido em 2026-11-10): o `icp_filter` (recorte, remoção do chão, voxel 0.2 m) alimenta o ICP a cada scan; o `keyframe_filter` (recorte e voxel, **mantendo o chão**, com tamanho de voxel próprio) monta o `Keyframe.cloud` para o Eixo C. Mesma classe, dois jogos de parâmetros na config. **Movimento para o predictor** (decidido em 2026-11-10): depois de um ICP bom, o `Odometry` calcula `motion = previous_pose.motion_to(current_pose)` e chama `MotionPredictor.update()`. Depois de um ICP degradado ele não chama `update()`, então o predictor mantém o último movimento bom (velocidade constante, como faz o KISS-ICP). O `Config` lê o arquivo de config do Eixo B uma vez. Todos os limiares (alcances, tamanho do voxel, limites do mapa, keyframe 2 m / 30°) vêm do arquivo de config, então podem mudar sem tocar no código. O Eixo D reutiliza o `ScanFilter` como está.

### 2.9 `ros_node`: invólucro ROS, fora do núcleo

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
        -adapter : PointCloud2Adapter
        -on_cloud(msg) None
        -publish(keyframe) None
    }
```

Assina o tópico do Formato 1, transforma cada mensagem num `Scan` com o `PointCloud2Adapter`, chama `Odometry.process()` e publica cada keyframe (Formato 2). É o único arquivo que importa `rclpy`.

## 3. Diagrama de classes completo

Todas as classes com todos os membros, divididas por pasta. Serve para ver o todo; edite primeiro as seções acima.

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
            +points : ndarray N x 3
            +point_times_ns : ndarray N
            +imu_samples : list~ImuSample~
        }
        class ImuSample {
            +timestamp_ns : int
            +angular_velocity : ndarray 3
            +linear_acceleration : ndarray 3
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
            +cloud : ndarray N x 3
            +fitness : float
            +status : str
        }
        class Pose {
            -matrix : ndarray 4 x 4
            +identity()$ Pose
            +from_matrix(m)$ Pose
            +as_matrix() ndarray 4 x 4
            +translation() ndarray 3
            +rotation() ndarray 3 x 3
            +compose(motion: Motion) Pose
            +motion_to(other: Pose) Motion
            +apply(points) ndarray N x 3
        }
        class Motion {
            -matrix : ndarray 4 x 4
            +identity()$ Motion
            +from_matrix(m)$ Motion
            +as_matrix() ndarray 4 x 4
            +compose(other: Motion) Motion
            +inverse() Motion
            +interpolate(fraction) Motion
            +apply(points) ndarray N x 3
            +distance() float
            +angle() float
        }
        class NeighborSearch {
            <<interface>>
            +nearest(points) tuple~ndarray, ndarray~*
        }
    }
    namespace input {
        class ScanSource {
            <<interface>>
            +scans() Iterator~Scan~*
        }
        class PointCloud2Adapter {
            -calibration : Calibration
            +to_scan(cloud_msg, imu_msgs) Scan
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
            -point_times_from_azimuth(points) ndarray
        }
        class Calibration {
            +T_vehicle_lidar : ndarray 4 x 4
            +T_lidar_imu : ndarray 4 x 4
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
            +apply(points, center) ndarray
            -crop_range(points, center) ndarray
            -segment_ground(points) ndarray
            -voxel_downsample(points) ndarray
        }
    }
    namespace motion {
        class Initializer {
            -min_still_time_ns : int
            -max_wait_ns : int
            -imu_buffer : list~ImuSample~
            +add(scan) None
            +ready() bool
            +initial_pose() Pose
        }
        class MotionPredictor {
            -last_motion : Motion
            -last_timestamp_ns : int
            -last_imu_samples : list~ImuSample~
            +predict(timestamp_ns) Motion
            +update(motion: Motion, scan) None
        }
        class Deskewer {
            +deskew(scan, motion: Motion) ndarray N x 3
        }
    }
    namespace registration {
        class Registration {
            <<interface>>
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult*
        }
        class KissIcp {
            -max_iterations : int
            -kernel : str
            -threshold : AdaptiveThreshold
            +register(points, reference: NeighborSearch, guess: Pose) RegistrationResult
        }
        class AdaptiveThreshold {
            -recent_errors : list~float~
            +value() float
            +update(guess, result) None
        }
        class DegradationCheck {
            -min_inliers : int
            -max_residual : float
            +is_degraded(result) bool
        }
    }
    namespace local_map {
        class LocalMap {
            -voxels : dict
            -voxel_size : float
            -max_distance : float
            -max_age_ns : int
            +add(points, pose: Pose, timestamp_ns) None
            +prune(pose: Pose, timestamp_ns) None
            +nearest(points) tuple~ndarray, ndarray~
        }
    }
    namespace keyframes {
        class KeyframeSelector {
            -max_distance : float
            -max_angle : float
            -last_keyframe_pose : Pose
            -next_id : int
            +is_keyframe(pose: Pose) bool
            +create(pose: Pose, cloud, result) Keyframe
        }
    }
    namespace pipeline {
        class Odometry {
            -config : Config
            -current_pose : Pose
            -previous_pose : Pose
            -icp_filter : ScanFilter
            -keyframe_filter : ScanFilter
            -scan_id : int
            +process(scan) Optional~Keyframe~
        }
        class Config {
            +icp_filter : dict
            +keyframe_filter : dict
            +registration : dict
            +local_map : dict
            +keyframes : dict
            +load(path)$ Config
        }
    }
    namespace ros_node {
        class OdometryNode {
            -odometry : Odometry
            -adapter : PointCloud2Adapter
            -on_cloud(msg) None
            -publish(keyframe) None
        }
    }
    Scan o-- ImuSample
    Pose ..> Motion
    ScanSource <|.. PointCloud2Adapter
    ScanSource <|.. LivoxRawReader
    ScanSource <|.. KittiReader
    PointCloud2Adapter --> Calibration
    LivoxRawReader --> Calibration
    KittiReader --> Calibration
    Registration <|.. KissIcp
    KissIcp *-- AdaptiveThreshold
    Odometry --> Config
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
    OdometryNode *-- Odometry
    OdometryNode *-- PointCloud2Adapter
```

## 4. Um scan, passo a passo (sequência UML)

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
    participant S as ScanSource
    participant O as Odometry
    participant I as Initializer
    participant MP as MotionPredictor
    participant DS as Deskewer
    participant F as ScanFilter (ICP)
    participant KF as ScanFilter (keyframe)
    participant R as Registration
    participant LM as LocalMap
    participant DC as DegradationCheck
    participant K as KeyframeSelector
    participant C as Eixo C
    S->>O: process(scan)
    alt ainda não inicializado
        O->>I: add(scan)
        I-->>O: pronto? então initial_pose
        O->>O: quando pronto, current_pose = previous_pose = initial_pose
        Note over O: o scan só alimenta o Initializer, process() devolve None
    else inicializado
        O->>MP: predict(scan.timestamp_ns)
        MP-->>O: motion
            O->>O: chute = current_pose.compose(motion)
        O->>DS: deskew(scan, motion)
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
            O->>O: motion = previous_pose.motion_to(current_pose)
            O->>MP: update(motion, scan)
            O->>LM: add(points, pose) e prune(pose, timestamp)
        else ICP degradado
            O->>O: current_pose = chute, marca degradado
            Note over O,MP: sem update(): o MotionPredictor mantém o último movimento bom
        end
        O->>O: previous_pose = current_pose
        O->>K: is_keyframe(current_pose)
        K-->>O: sim ou não
        opt andou > 2 m ou girou > 30 graus
            O->>KF: apply(pontos com deskew)
            KF-->>O: nuvem com chão
            O->>K: create(current_pose, cloud, result)
            K-->>O: Keyframe
            O-->>C: Keyframe (Formato 2)
        end
    end
```

**Como ler.** Cada coluna é um objeto; o tempo corre para baixo. Uma seta cheia `->>` é uma chamada de método, uma seta tracejada `-->>` é o valor que ela devolve. `opt` é um `if` sem `else`, `alt … else` é um `if … else`. `Note` é só um comentário.

Ou seja, para cada scan: o `ScanSource` entrega o scan ao `Odometry`; enquanto o `Initializer` não está pronto o scan só serve para estimar a gravidade; depois o `MotionPredictor` chuta o movimento, o `Deskewer` corrige os pontos com ele, o `ScanFilter` limpa, o `Registration` alinha com o `LocalMap`, o `DegradationCheck` diz se dá para confiar no resultado e o `KeyframeSelector` decide se sai um keyframe para o Eixo C.
