# Robô móvel diferencial — CoppeliaSim e ROS 2

## 1. Descrição

Projeto de um robô móvel com acionamento diferencial, desenvolvido no CoppeliaSim e integrado ao ROS 2 Lyrical.

O sistema possui:
- Controle de velocidade linear e angular por meio do tópico `/cmd_vel`.
- Cinemática inversa para cálculo das velocidades das rodas.
- Odometria publicada em `/odom`.
- Transformação dinâmica entre `odom` e `base_link`.
- Quatro sensores ultrassônicos.
- Transformações dos sensores em relação à base do robô.
- Conversão das leituras dos sensores em pontos nos referenciais `base_link` e `odom`.
- Visualização da nuvem de pontos no RViz.

## 2. Estrutura do projeto

```text
trabalho_robotica/
├── coppeliasim/
│   ├── carrinho.ttt
│   ├── scriptcarro.lua
│   └── scriptsensor.lua
├── ros2/
│   ├── odom_tf.py
│   ├── sonares_tf.py
│   └── sonar_points.py
├── resultados/
│   ├── imagens/
│   └── testes/
├── relatorio/
└── README.md
```

## 3. Requisitos

- Ubuntu no WSL2.
- ROS 2 Lyrical.
- CoppeliaSim com o plugin `simROS2` configurado.
- RViz2.
- Python 3 e dependências ROS 2 utilizadas pelos scripts.

## 4. Execução

### 4.1. Abrir a simulação

1. Abrir o CoppeliaSim.
2. Carregar `coppeliasim/carrinho.ttt`.
3. Iniciar a simulação.

### 4.2. Iniciar os nós ROS 2

Abrir três terminais WSL diferentes.

**Terminal 1 — Odometria e TF**

```bash
source /opt/ros/lyrical/setup.bash
python3 ~/trabalho_robotica/ros2/odom_tf.py
```

**Terminal 2 — Transformações dos sonares**

```bash
source /opt/ros/lyrical/setup.bash
python3 ~/trabalho_robotica/ros2/sonares_tf.py
```

**Terminal 3 — Nuvem de pontos**

```bash
source /opt/ros/lyrical/setup.bash
python3 ~/trabalho_robotica/ros2/sonar_points.py
```

Manter os três terminais abertos durante a execução.

### 4.3. Abrir o RViz

Em outro terminal:

```bash
source /opt/ros/lyrical/setup.bash
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 rviz2
```

Configurar o RViz:
- Fixed Frame: `odom`.
- Adicionar o display `PointCloud2`.
- Topic: `/sonar/points_odom`.
- Style: `Points`.
- Size: `0.05 m`.
- Color Transformer: `FlatColor`.

## 5. Tópicos ROS 2

| Tópico | Tipo | Função |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Comando de velocidade |
| `/odom` | `nav_msgs/msg/Odometry` | Odometria |
| `/pioneer/jointState` | `sensor_msgs/msg/JointState` | Estado das rodas |
| `/sonar/us_frente_meio` | `sensor_msgs/msg/Range` | Sensor frontal central |
| `/sonar/us_frente_esquerda` | `sensor_msgs/msg/Range` | Sensor frontal esquerdo |
| `/sonar/us_frente_direita` | `sensor_msgs/msg/Range` | Sensor frontal direito |
| `/sonar/us_atras` | `sensor_msgs/msg/Range` | Sensor traseiro |
| `/sonar/points_base` | `sensor_msgs/msg/PointCloud2` | Pontos no referencial do robô |
| `/sonar/points_odom` | `sensor_msgs/msg/PointCloud2` | Pontos no referencial de odometria |

## 6. Teste de movimento

Exemplo de comando para movimentar o robô em linha reta:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}"
```

Para interromper a publicação, pressionar `Ctrl+C`.

## 7. Verificação

Para verificar os nós ativos:

```bash
ros2 node list
```

Para listar os tópicos:

```bash
ros2 topic list
```

Para consultar a odometria:

```bash
ros2 topic echo /odom --once
```

Para verificar a transformação:

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

## 8. Observações

Os scripts Python devem permanecer em execução enquanto a simulação estiver ativa. A cena do CoppeliaSim contém os scripts Lua responsáveis pelo controle do robô e pela publicação das leituras dos sensores.
