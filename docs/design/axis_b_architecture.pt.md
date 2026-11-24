# Eixo B — Arquitetura de odometria

**Status: RASCUNHO v5 (24/11/2026): a linguagem agora é C++17 e o Format 1 é o que o Eixo A realmente publica.** Responsável: Eixo B.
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
| Dados e middleware | ROS 2. O Eixo A publica `scan_msgs/Scan` (nuvem com tempo por ponto + amostras de IMU) em `/axis_a/scan`; as gravações são rosbags. |
| Linguagem | **C++17** (restrição do time, decidido em 24/11/2026). Os datatypes em Python escritos antes ficam como especificação executável e testes de referência. |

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
10. **O núcleo do Eixo B não depende do ROS.** Um pequeno adaptador (`AxisAScanAdapter`) converte cada `scan_msgs/Scan` em um `Scan`; o resto do B só conhece `Scan`. Offline, o adaptador lê rosbags com `rosbag2_cpp`. No veículo, o mesmo adaptador fica dentro de um nó ROS. Se o formato de entrada mudar, só o adaptador muda.
11. **C++17 desde o início** (24/11/2026). É a restrição do time e evita portar depois. O design não muda: as mesmas classes e métodos, com Eigen para a matemática e uma biblioteca de KD-tree para o mapa local. O tempo é medido cedo no computador de bordo, na primeira fatia de ponta a ponta. Os datatypes em Python já escritos ficam como especificação e testes de referência das classes em C++.

---

## 4. Estruturas de dados e classes

Movido para [axis_b_uml.pt.md](axis_b_uml.pt.md) (todos os diagramas UML e suas explicações).

---

## 5. Perguntas em aberto para a equipe

**Formato 1 (A → B)**
- ~~Há timestamps por ponto?~~ **Sim** (03/11/2026). O LiDAR é um Livox; o tempo por ponto é `t`, float32 em segundos desde o início do scan. ~~Carimbo do scan~~ **início da janela de 100 ms** (guia do Eixo A, 17/11/2026). Veja [axis_b_uml.pt.md](axis_b_uml.pt.md), seção 2.2.
- Convenção do referencial do veículo (x para frente, y para a esquerda, z para cima?) e origem. O A já remove a carroceria da van?
- ~~A IMU passa pelo A?~~ **Sim**: `imu_samples` em `scan_msgs/Scan`, crua (g, carimbos originais). Ainda em aberto: deslocamento de relógio LiDAR–IMU (o A deveria publicar carimbos corrigidos) e a calibração, ainda identidade.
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
- ~~Linguagem de implementação?~~ **C++17** (24/11/2026; era "primeiro Python" em 03/11/2026).
- Distribuição do ROS 2: o guia do Eixo A usa Jazzy, os slides de meio de projeto dizem Lyrical (Ubuntu 26.04). O time precisa fixar.
- Com apenas um GPS de baixa qualidade, qual é a referência para a meta de acurácia de 5 cm?
