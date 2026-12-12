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
**Timeout:** se $t_{sim} - t_{\text{último cmd}} > T_{timeout}$, então $v = \omega = 0$.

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

| Nó | Assina | Publica |
|---|---|---|
| `/sim_ros2_interface` (CoppeliaSim, `robo_tf.lua`) | `/cmd_vel` | `/odom`, `/ground_truth`, `/sonar/us_*` (4×), `/clock`, `/tf` (`odom → base_link`) |
| `teleop_twist_keyboard` / `trajetoria` | — | `/cmd_vel` |
| `tf_sonares` | — | `/tf_static` (`base_link → sonar_us_*`) |
| `pontos_sonar` | `/sonar/us_*`, `/tf`, `/tf_static` | `/sonar/pontos_base`, `/sonar/pontos_odom`, `/sonar/cones`, `/sonar/arcos_odom` |
| `rviz2` | todos os acima | — |

Fluxo: `/cmd_vel` → cinemática inversa → juntas → física → velocidades medidas das rodas (+ ruído) →
odometria → `/odom` e TF → `pontos_sonar` combina TF + `/sonar/us_*` → pontos em `base_link` e `odom` → RViz2.

Frames: `odom` → `base_link` (dinâmica, odometria) e `base_link` → `sonar_us_frente_meio`, `sonar_us_frente_esquerda`, `sonar_us_frente_direita`, `sonar_us_atras` (estáticas); `/ground_truth` usa o mesmo frame `odom` para comparação direta.

## 4. Resultados

Experimentos executados no CoppeliaSim (Bullet 2.78, $dt = 50$ ms) com `scripts/rodar_experimentos.sh`:
trajetórias em malha aberta publicadas em `/cmd_vel` ($v = 0{,}15$ m/s, $\omega = 0{,}8$ rad/s nas curvas),
odometria pelo método do ponto médio com $\Delta t = dt$, ruído (quando ligado) com
$\sigma = 0{,}5 + 0{,}05\,|\omega|$ rad/s em cada roda. Dados brutos em `resultados/*.csv`; tabelas e
figuras geradas por `analise/analisar.py` (ver também `relatorio/resultados.md`).

### 4.1 Odometria × ground truth

| Execução | Distância (m) | $e_p$ final (m) | $e_p$ máx (m) | $e_p$ RMS (m) | $e_\theta$ final (°) | $e_\theta$ máx (°) |
|---|---|---|---|---|---|---|
| reta (1 m), ruído desligado | 1,00 | 0,298 | 0,298 | 0,179 | 31,6 | 31,6 |
| reta (1 m), ruído ligado | 1,00 | 0,282 | 0,282 | 0,172 | 30,0 | 30,2 |
| quadrado (lado 1 m), ruído desligado | 3,95 | 0,256 | 0,689 | 0,444 | 84,6 | 84,6 |

Pose final na reta: odometria $(1{,}011;\ -0{,}012\ \text{m};\ -1{,}6°)$; real $(0{,}939;\ -0{,}301\ \text{m};\ -33{,}1°)$.
As velocidades medidas das rodas durante a reta foram praticamente iguais
($\bar\omega_L = 4{,}44$ rad/s, $\bar\omega_R = 4{,}43$ rad/s; o comando era $4{,}41$ rad/s), mas o robô real
girou cerca de 33° — ou seja, **o chassi gira sem que as rodas registrem diferença de velocidade**
(deslizamento lateral e arrasto da roda boba no motor de física). A odometria, que só observa as rodas,
não tem como perceber esse movimento.

![Reta: trajetória e erros de posição/orientação](figuras/erro_reta.png)

![Quadrado: trajetória e erros de posição/orientação](figuras/erro_quadrado.png)

### 4.2 Pontos dos sonares no referencial `odom`

O erro de cada ponto do mapa foi separado em duas parcelas: **cone** (ponto no eixo do sonar calculado com
a pose real × ponto realmente detectado pelo sensor; inclui o ruído do sonar) e **deriva** (mesmo ponto
calculado com a pose da odometria × com a pose real).

| Execução | Nº leituras | cone médio (m) | cone p95 (m) | deriva média (m) | deriva máx (m) | erro total médio (m) | erro total p95 (m) |
|---|---|---|---|---|---|---|---|
| reta, ruído desligado | 812 | 0,027 | 0,113 | 0,277 | 0,672 | 0,294 | 0,663 |
| reta, ruído ligado | 812 | 0,027 | 0,114 | 0,262 | 0,640 | 0,280 | 0,606 |
| quadrado, ruído desligado | 3216 | 0,025 | 0,129 | 0,646 | 2,154 | 0,642 | 1,371 |

![Reta: obstáculos reais detectados (verde) × pontos estimados com a odometria (vermelho)](figuras/mapa_reta.png)

![Quadrado: obstáculos reais detectados (verde) × pontos estimados com a odometria (vermelho)](figuras/mapa_quadrado.png)

### 4.3 Execuções não concluídas

As execuções do quadrado com ruído ligado e do estudo do passo de integração ($\Delta t$ = 5, 10 e 20 passos)
estão configuradas em `scripts/rodar_experimentos.sh`, mas não foram concluídas até a entrega, porque a
instância sem interface do CoppeliaSim não encerrava ao fim da simulação. A seção 5.1 discute o efeito
esperado de $\Delta t$; os gráficos correspondentes (`figuras/influencia_dt.png`) são gerados
automaticamente quando essas execuções forem rodadas.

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

### 5.2 Erro sistemático e efeito do ruído (deriva)

Nos dados, o termo dominante não foi o ruído, e sim um **erro sistemático**: na reta, com rodas a
velocidades iguais, o robô simulado girou ≈ 33° em 1 m, e a odometria registrou só −1,6° (sem ruído) e
−3,1° (com ruído). O erro de posição cresce de forma aproximadamente quadrática no tempo
(figura da reta), como esperado para um erro de rumo que cresce linearmente: $e_p \approx \tfrac12 s\,e_\theta$
ao longo do trecho. No quadrado, o erro de orientação acumulou 84,6° ao fim de 3,95 m. Ligar o ruído
gaussiano pouco mudou o resultado da reta (0,282 m × 0,298 m): o ruído de média zero tende a se cancelar
em parte, enquanto o erro sistemático sempre se soma. Isso reproduz o problema do robô real: rodas que
patinam, diâmetros diferentes, $L$ efetivo diferente do nominal e roda boba arrastando geram erros que a
odometria não observa.

Quanto ao ruído em si:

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
A tabela 4.2 confirma isso com os dados: a parcela do **cone** ficou em ≈ 2,5–2,7 cm em média
(p95 ≈ 11–13 cm), igual nas três execuções, enquanto a parcela de **deriva** foi de 0,28 m em média na
reta e 0,65 m no quadrado (máximo de 2,15 m), crescendo com o percurso. No mapa do quadrado, as mesmas
paredes aparecem em várias posições (vermelho) conforme o robô as revê após cada curva, e paredes retas
viram leques — exatamente o efeito de "paredes duplicadas, desalinhadas e curvas" esperado. Ou seja, neste
cenário a deriva da odometria limita o mapa muito mais do que a abertura do cone.

## 6. Conclusão

O sistema cumpre o fluxo pedido: comando por `/cmd_vel` com cinemática inversa, saturação e timeout;
odometria com TF e ruído configurável; sonares com extrínsecos, TF estática, pontos em `base_link` e
`odom` e visualização da incerteza do cone. A comparação com o ground truth mostrou erro de 0,30 m e 31,6° após apenas 1 m em linha
reta, dominado por um erro sistemático (giro do chassi não observado pelas rodas) e não pelo ruído; esse erro
de pose responde pela maior parte do erro do mapa de sonares (deriva média de 0,28–0,65 m contra 2,5 cm do
cone); para o robô
real, a fusão com outro sensor de orientação (IMU) e um mapa de ocupação probabilístico seriam os
próximos passos.
