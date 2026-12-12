# Relatório — Trabalho Final de Projetos Robóticos

**Disciplina:** EMT0118 – Projetos Robóticos (UFSJ) · **Prof.:** Filipe A. S. Rocha
**Grupo:** Lucas Tateishi, Leonardo Buozi

## 1. Visão geral

O robô diferencial do grupo (CAD próprio, motores MDC800R/TT 1:48, driver TB6612, ESP32-S3 e quatro
sensores ultrassônicos) foi simulado no CoppeliaSim 4.10 e integrado ao ROS 2 Lyrical pelo plugin simROS2.
Toda a lógica que "roda no robô" (cinemática, odometria, sonares) está no script Lua não-threaded
`coppeliasim/robo_tf.lua`; o processamento dos pontos e a visualização são feitos por nós ROS 2 em Python.
Os parâmetros ficam em `config/params.yaml`.

| Parâmetro | Valor | Origem |
|---|---|---|
| raio da roda $r$ | 0,034 m | CAD |
| distância entre rodas $L$ | 0,188 m | CAD |
| velocidade máxima da roda $\omega_{max}$ | 20,94 rad/s (200 rpm) | motor MDC800R / TT 1:48 a 6 V |
| torque máximo | 0,078 N·m (≈ 0,8 kgf·cm) | stall do motor |
| timeout de comando | 0,5 s | — |
| sonares | 4 × US-016 (frente-meio, frente-esquerda, frente-direita, trás), 2 cm–3 m, abertura 15° (0,26 rad), $\sigma = (0{,}003 + 0{,}01\,d)/2$ | aula CoppeliaSim |
| extrínsecos dos sonares | medidos na cena (posição dos sensores no CAD), ver `config/extrinsecos_cena.yaml` | CAD |

## 2. Equações

**Convenção:** $x$ à frente, $y$ à esquerda, $z$ para cima, $\theta$ positivo anti-horário.
O `base_link` é o ponto médio entre as juntas das rodas; o script calcula a transformação
chassi → `base_link` a partir das posições das juntas e detecta automaticamente o sentido de giro de cada
junta (rodar para frente = rotação em torno de $-y$).

### 2.1 Cinemática inversa (comando do chassi → rodas)

$$\omega_R = \frac{v + \omega\,L/2}{r}, \qquad \omega_L = \frac{v - \omega\,L/2}{r}$$

**Saturação:** se $m = \max(|\omega_R|, |\omega_L|) > \omega_{max}$, as duas rodas são escaladas por
$\omega_{max}/m$, o que preserva a curvatura $\kappa = \omega/v$ (o robô segue o mesmo caminho, só mais
devagar). O torque das juntas é limitado a $\tau_{max}$ (`sim.setJointTargetForce`).
**Timeout:** se $t_{sim} - t_{último\ cmd} > T_{timeout}$, então $v = \omega = 0$.

### 2.2 Cinemática direta e odometria discreta

Com as velocidades **medidas** das rodas $\tilde\omega_{L,R} = \omega_{L,R} + \eta$,
$\eta \sim \mathcal N(0, (\sigma + k|\omega|)^2)$ (ruído só quando ligado):

$$v_k = \frac{r(\tilde\omega_R + \tilde\omega_L)}{2}, \qquad \omega_k = \frac{r(\tilde\omega_R - \tilde\omega_L)}{L}$$

Integração (ponto médio; `euler` usa $\theta_k$ no lugar de $\theta_k + \omega_k\Delta t/2$):

$$\begin{aligned}
x_{k+1} &= x_k + v_k\,\Delta t\,\cos\!\left(\theta_k + \tfrac{\omega_k \Delta t}{2}\right)\\
y_{k+1} &= y_k + v_k\,\Delta t\,\sin\!\left(\theta_k + \tfrac{\omega_k \Delta t}{2}\right)\\
\theta_{k+1} &= \theta_k + \omega_k\,\Delta t
\end{aligned}$$

com $\Delta t = N\cdot dt_{sim}$ ($N$ = decimação). Em `/odom` publica-se a pose e
$\dot x = v\cos\theta,\ \dot y = v\sin\theta,\ \dot\theta = \omega$, no referencial inercial `odom`.

### 2.3 Transformações

TF dinâmica (odometria) e estática (extrínsecos do sonar $i$):

$$^{o}T_{b} = \begin{bmatrix} \cos\theta & -\sin\theta & 0 & x\\ \sin\theta & \cos\theta & 0 & y\\ 0&0&1&0\\0&0&0&1\end{bmatrix},
\qquad
^{b}T_{s_i} = \begin{bmatrix} R_z(\psi_i) & \mathbf t_i\\ \mathbf 0^T & 1\end{bmatrix}$$

Leitura $d_i$ válida → ponto no eixo do sonar, no `base_link` e no `odom`:

$$^{s}\mathbf p = [d_i\ 0\ 0\ 1]^T,\qquad ^{b}\mathbf p = {}^{b}T_{s_i}\,{}^{s}\mathbf p,\qquad ^{o}\mathbf p = {}^{o}T_{b}\,{}^{b}\mathbf p$$

No CoppeliaSim o sensor de proximidade mede ao longo do seu eixo $z$, por isso o objeto do sensor é
posicionado com $^{w}T_{sensor} = {}^{w}T_{b}\,{}^{b}T_{s_i}\,R_y(90°)$.

**Ground truth:** $^{o}T_{b}^{real} = ({}^{w}T_{b}(0))^{-1}\,{}^{w}T_{b}(t)$, obtida da matriz do chassi
(`sim.getObjectMatrix`, equivalente a `sim.getObjectPose`). O ponto real detectado pelo sensor é
$^{o}\mathbf p^{real} = ({}^{w}T_{b}(0))^{-1}\,{}^{w}T_{sensor}\,\mathbf p_{detectado}$.

## 3. Arquitetura

```
              /cmd_vel (Twist)                       /sonar/us_* (Range)     
 teleop / trajetoria ───────────► ┌────────────────────────┐ ───────────────────► pontos_sonar ──► /sonar/pontos_base
                                  │  CoppeliaSim + simROS2  │  /tf  odom→base_link        │          /sonar/pontos_odom
                                  │  /sim_ros2_interface    │ ──────────────────────────► │          /sonar/cones, /arcos_odom
                                  │  (robo_tf.lua)          │  /odom, /ground_truth, /clock         │
                                  └────────────────────────┘ ────────────────► RViz2 ◄────────────┘
                     tf_sonares ── /tf_static base_link→sonar_* ──► pontos_sonar, RViz2
```

> Substituir/complementar pela figura do `rqt_graph` e do `view_frames` (salvar em `relatorio/figuras/rqt_graph.png`
> e `relatorio/figuras/frames.pdf`).

## 4. Resultados

Os números e gráficos abaixo são gerados por `scripts/rodar_experimentos.sh` → `analise/analisar.py`
e ficam em [`resultados.md`](resultados.md) e `figuras/`:

- erro de posição $e_p = \lVert (x,y)_{odom} - (x,y)_{real}\rVert$ e de orientação
  $e_\theta = \mathrm{wrap}(\theta_{odom} - \theta_{real})$ ao longo do tempo, para a **reta** (1 m) e o
  **quadrado** (lado 1 m, 4 curvas de 90°), com ruído desligado e ligado (`figuras/erro_reta.png`,
  `figuras/erro_quadrado.png`);
- influência do passo de integração: quadrado sem ruído com $\Delta t$ = 1, 5, 10 e 20 passos
  (`figuras/influencia_dt.png`);
- pontos dos sonares no frame `odom` comparados com os obstáculos reais, com ruído desligado e ligado
  (`figuras/mapa_reta.png`, `figuras/mapa_quadrado.png`).

## 5. Discussão

### 5.1 Odometria e passo de integração

Com o ruído desligado a odometria só erra por (i) deslizamento/contato das rodas no motor de física e
(ii) discretização. Na reta, $\omega \approx 0$ e o erro de discretização é nulo; os erros aparecem nas
curvas. Aumentar $\Delta t$ (decimação) tem dois efeitos: a integração supõe velocidade constante durante
todo o intervalo, deformando os cantos do quadrado, e — mais importante — as velocidades são amostradas
com menos frequência, de modo que transitórios (arranque, início/fim das curvas) são "perdidos" ou
contados em excesso. O erro de orientação cresce com $\Delta t$ e, como o erro de posição é
aproximadamente $e_p \approx s\,\sin e_\theta$ (onde $s$ é a distância percorrida depois do erro), um erro
angular pequeno numa curva vira um erro de posição que cresce linearmente com o percurso.

### 5.2 Efeito do ruído (deriva)

O ruído gaussiano nas velocidades das rodas é integrado: a variância da posição cresce com a distância
percorrida e a do ângulo também, sem limite (é um passeio aleatório). Diferenças entre as rodas viram
erro em $\theta$, que é o termo dominante: ele "gira" todo o resto da trajetória. Por isso, no
quadrado, o erro cresce depois de cada curva e a trajetória estimada não fecha; na reta o erro é menor
porque o percurso é curto e não há rotação comandada.

### 5.3 O cone do sonar

O sonar devolve apenas a distância ao obstáculo **mais próximo dentro do cone** (15°). Atribuir o ponto
ao eixo do sensor gera um erro lateral de até $d\tan(7{,}5°) \approx 0{,}13\,d$ e o arco de incerteza tem
comprimento $d\cdot\mathrm{FOV} \approx 0{,}26\,d$ (≈ 0,5 m a 2 m de distância). Consequências vistas nos
mapas: paredes "engordadas", cantos arredondados e obstáculos pequenos alargados para a largura do
cone; paredes oblíquas aparecem mais próximas do que estão, porque o eco vem da borda do cone mais
próxima. No RViz2, o setor (`/sonar/cones`) e os arcos acumulados (`/sonar/arcos_odom`) representam esse
lugar geométrico. Formas de reduzir: mais sonares com **sobreposição de cones** (a interseção dos arcos
restringe a direção), varredura (girar o robô/sensor), sensores de feixe mais estreito, e fusão
probabilística num **mapa de ocupação** (o modelo inverso do sonar marca o arco como ocupado e o setor
interno como livre; leituras de vários pontos de vista convergem para a posição real).

### 5.4 Deriva no mapa

Como $^{o}\mathbf p = {}^{o}T_{b}\,{}^{b}\mathbf p$, qualquer erro de pose contamina todos os pontos
detectados a partir daquela pose. O erro angular é amplificado pela distância: um erro $e_\theta$ desloca
um ponto a $d$ metros em cerca de $d\,e_\theta$. Com o ruído ligado as paredes aparecem **duplicadas** ou
desalinhadas quando revisitadas (a mesma parede vista antes e depois de uma curva fica em posições
diferentes) e paredes retas ficam levemente **curvas**, acompanhando a deriva contínua de $\theta$.
A tabela de `resultados.md` separa o erro de cada ponto em **cone** (independente da odometria) e
**deriva** (devido somente à pose): sem ruído a parcela de deriva é praticamente nula; com ruído ela
cresce ao longo do percurso e passa a dominar nas trajetórias mais longas.

## 6. Conclusão

O sistema cumpre o fluxo pedido: comando por `/cmd_vel` com cinemática inversa, saturação e timeout;
odometria com TF e ruído configurável; sonares com extrínsecos, TF estática, pontos em `base_link` e
`odom` e visualização da incerteza do cone. A comparação com o ground truth mostra que a odometria pura é
boa em trechos curtos, mas o erro de orientação acumulado limita o mapeamento com sonares; para o robô
real, a fusão com outro sensor de orientação (IMU) e um mapa de ocupação probabilístico seriam os
próximos passos.
