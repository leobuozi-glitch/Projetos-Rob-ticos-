# Trabalho Final — Projetos Robóticos (EMT0118 / UFSJ)

Robô diferencial do grupo simulado no **CoppeliaSim 4.10** integrado ao **ROS 2 Lyrical** pelo plugin
**simROS2** (fork da disciplina). O robô:

- recebe velocidades do chassi em `/cmd_vel` e calcula internamente as velocidades das rodas
  (cinemática inversa, saturação dos motores TT e timeout de segurança);
- estima a própria pose por **odometria** das rodas (com ruído configurável) e publica `/odom` e a TF
  `odom → base_link`;
- "enxerga" o ambiente com **2 sonares US-100**, publica `sensor_msgs/Range`, converte as leituras
  em pontos nos referenciais `base_link` e `odom` e mostra o cone de incerteza no RViz2.

## Estrutura

```
config/params.yaml            parâmetros do sistema (robô, motores, odometria, ruído, sonares)
config/extrinsecos_cena.yaml  extrínsecos dos sonares medidos na cena (gerado ao dar Play)
coppeliasim/carrinho.ttt      cena: robô do grupo (CAD) + 4 sensores ultrassônicos + paredes
coppeliasim/robo_tf.lua       script Lua não-threaded (cmd_vel, odometria, TF, sonares, ground truth, CSV)
coppeliasim/stub_cena.lua     script curto colado na cena, que carrega o robo_tf.lua do repositório
robo_tf/tf_sonares.py         nó: TFs estáticas base_link -> sonar_*
robo_tf/pontos_sonar.py       nó: pontos em base_link e odom, cones/arcos (RViz)
robo_tf/trajetoria.py         nó: trajetórias de teste (reta, quadrado, círculo) via /cmd_vel
launch/robo.launch.py         inicia os nós + RViz2
rviz/robo.rviz                configuração do RViz2
scripts/                      instalação das interfaces, abertura do CoppeliaSim e experimentos
analise/analisar.py           gráficos e tabelas (odometria x ground truth, Δt, deriva no mapa)
relatorio/                    relatório (relatorio.md) e resultados gerados
resultados/                   CSVs dos experimentos e imagens da simulação
testes/                       teste da lógica do Lua com um simulador falso (sem CoppeliaSim)
legado/                       versão anterior (scriptcarro.lua, scriptsensor.lua, nós Python avulsos)
```

## Tópicos e frames

| Tópico | Tipo | Quem publica |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` (`linear.x`, `angular.z`) | teleop / `ros2 topic pub` / `trajetoria` |
| `/odom` | `nav_msgs/msg/Odometry` (pose e velocidades no frame `odom`) | CoppeliaSim (Lua) |
| `/ground_truth` | `nav_msgs/msg/Odometry` (pose real, frame `odom`) | CoppeliaSim (Lua) |
| `/sonar/us_frente_meio`, `/sonar/us_frente_esquerda`, `/sonar/us_frente_direita`, `/sonar/us_atras` | `sensor_msgs/msg/Range` | CoppeliaSim (Lua) |
| `/sonar/pontos_base` | `sensor_msgs/msg/PointCloud2` (frame `base_link`) | `pontos_sonar` |
| `/sonar/pontos_odom` | `sensor_msgs/msg/PointCloud2` (frame `odom`, acumulado) | `pontos_sonar` |
| `/sonar/cones`, `/sonar/arcos_odom` | `visualization_msgs/msg/MarkerArray` / `Marker` | `pontos_sonar` |
| `/clock` | `rosgraph_msgs/msg/Clock` | CoppeliaSim (Lua) |
| `/tf` | `odom → base_link` (dinâmica, `simROS2.sendTransform`) | CoppeliaSim (Lua) |
| `/tf_static` | `base_link → sonar_us_*` (4 sensores) | `tf_sonares` |

Leitura fora da faixa útil do sonar US-016 (2 cm – 3 m) ou sem detecção: `range = +inf` (REP 117).
Todos os nós usam `use_sim_time:=true`; o tempo vem do `/clock` publicado pelo CoppeliaSim.

## Instalação

Pré-requisitos: ROS 2 Lyrical, CoppeliaSim 4.10.0 e o fork do simROS2 compilado em
`~/ros2_ws/src/sim_ros2_interface` (aula *ROS2 - Integração com o CoppeliaSim*).

```bash
# 1) clonar o repositório e ligá-lo ao workspace
git clone https://github.com/leobuozi-glitch/Projetos-Rob-ticos- ~/trabalho_robotica
ln -s ~/trabalho_robotica ~/ros2_ws/src/trabalho_robotica
export COPPELIASIM_ROOT_DIR=$HOME/<caminho>/CoppeliaSim   # pasta do coppeliaSim.sh

# 2) adicionar as interfaces ao plugin (Twist, Odometry, Range, TFMessage, Clock...),
#    recompilar e copiar o libsimROS2.so
~/trabalho_robotica/scripts/adicionar_interfaces.sh

# 3) compilar o pacote ROS 2
sudo apt install -y ros-lyrical-teleop-twist-keyboard ros-lyrical-tf2-tools python3-matplotlib
cd ~/ros2_ws && source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --packages-select robo_tf
source install/setup.bash
export ROBO_TF_DIR=~/trabalho_robotica
```

### Cena

A cena `coppeliasim/carrinho.ttt` já contém o robô, os quatro sensores de proximidade
(`/chassi_dyn/us_frente_meio`, `us_frente_esquerda`, `us_frente_direita`, `us_atras`) e as paredes.
O script do robô (`scriptcarro`) deve conter apenas o `coppeliasim/stub_cena.lua`, que carrega o
`robo_tf.lua` versionado; o antigo `scriptsensor` deve ser removido (o `robo_tf.lua` já lê e publica os
sonares). Ao iniciar a simulação, o script mede na cena a pose de cada sensor em relação ao
`base_link` (extrínsecos do CAD), escreve `config/extrinsecos_cena.yaml` e registra no log linhas
`[robo_tf] base_link -> sonar_...`; o nó `tf_sonares` publica exatamente esses valores como TF estática.

## Execução

```bash
# Terminal 1: simulador (com ROS 2 carregado) e dê Play
~/trabalho_robotica/scripts/coppelia_ros2.sh

# Terminal 2: nós externos + RViz2
ros2 launch robo_tf robo.launch.py

# Terminal 3: teleoperação ...
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# ... ou comando direto (o robô para após robo.timeout_cmd sem mensagens)
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}, angular: {z: 0.5}}"
# ... ou trajetória de teste
ros2 launch robo_tf robo.launch.py trajetoria:=quadrado lado:=1.0

# Depuração
ros2 topic echo /odom ; ros2 topic hz /sonar/us_frente_meio
ros2 run tf2_tools view_frames ; rqt_graph
```

### Ruído e passo de integração

Em `config/params.yaml` (ou por variável de ambiente ao abrir o simulador):

| Parâmetro | YAML | Variável |
|---|---|---|
| liga/desliga o ruído nas velocidades medidas das rodas | `odometria.ruido_ligado` | `ROBO_RUIDO=0/1` |
| desvio-padrão do ruído (rad/s) | `odometria.ruido_sigma`, `ruido_k` | `ROBO_SIGMA` |
| Δt da odometria = N × dt da simulação | `odometria.decimacao` | `ROBO_DECIM=N` |
| método de integração | `odometria.metodo` (`euler`/`ponto_medio`) | `ROBO_METODO` |
| nome do CSV gravado em `resultados/` | `simulacao.nome_execucao` | `ROBO_RUN` |

## Experimentos e relatório

```bash
~/trabalho_robotica/scripts/rodar_experimentos.sh
```

Roda sem interface gráfica: reta e quadrado com ruído desligado/ligado e o quadrado com Δt = 1, 5, 10 e 20
passos. Cada execução grava `resultados/<execucao>.csv` (odometria, ground truth, sonares) e
`resultados/paredes_<execucao>.csv` (obstáculos reais). No fim, `analise/analisar.py` gera
`relatorio/figuras/*.png` e `relatorio/resultados.md`. O relatório está em `relatorio/relatorio.md`.

## Teste sem o simulador

`python3 testes/testar_lua_mock.py /tmp/mock` executa o `robo_tf.lua` com uma API falsa do CoppeliaSim
(requer `pip install lupa`) para conferir cinemática, sinais das rodas, saturação, timeout, odometria e
sonares. Esses dados **não** substituem os experimentos no CoppeliaSim.
