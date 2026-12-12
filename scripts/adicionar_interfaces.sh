#!/usr/bin/env bash
# Adiciona ao plugin simROS2 as interfaces usadas no trabalho, recompila e
# instala o libsimROS2.so no CoppeliaSim (procedimento da aula
# "ROS2 - Integração com o CoppeliaSim").
set -euo pipefail
: "${COPPELIASIM_ROOT_DIR:?Defina COPPELIASIM_ROOT_DIR (pasta do coppeliaSim.sh)}"
WS="${ROS2_WS:-$HOME/ros2_ws}"
LISTA="$WS/src/sim_ros2_interface/meta/interfaces.txt"
[ -f "$LISTA" ] || { echo "Nao achei $LISTA (clone o fork simROS2 em $WS/src/sim_ros2_interface)"; exit 1; }

INTERFACES=(
  builtin_interfaces/msg/Time
  std_msgs/msg/Header
  geometry_msgs/msg/Vector3
  geometry_msgs/msg/Point
  geometry_msgs/msg/Quaternion
  geometry_msgs/msg/Pose
  geometry_msgs/msg/PoseWithCovariance
  geometry_msgs/msg/Twist
  geometry_msgs/msg/TwistWithCovariance
  geometry_msgs/msg/Transform
  geometry_msgs/msg/TransformStamped
  nav_msgs/msg/Odometry
  sensor_msgs/msg/Range
  tf2_msgs/msg/TFMessage
  rosgraph_msgs/msg/Clock
)
novas=0
for i in "${INTERFACES[@]}"; do
  if ! grep -qx "$i" "$LISTA"; then echo "$i" >> "$LISTA"; echo "+ $i"; novas=1; fi
done

set +u; source /opt/ros/lyrical/setup.bash; set -u
cd "$WS"
if [ "$novas" = 1 ]; then rm -rf build/sim_ros2_interface install/sim_ros2_interface; fi
colcon build --packages-select sim_ros2_interface \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
[ "$WS/build/sim_ros2_interface/libsimROS2.so" -ef "$COPPELIASIM_ROOT_DIR/libsimROS2.so" ] || cp "$WS/build/sim_ros2_interface/libsimROS2.so" "$COPPELIASIM_ROOT_DIR/libsimROS2.so"
if ldd "$COPPELIASIM_ROOT_DIR/libsimROS2.so" | grep "not found"; then
  echo "ATENCAO: dependencias nao encontradas (carregue o ambiente do ROS 2)"; exit 1
fi
echo "Plugin instalado. No console do CoppeliaSim confira: simROS2.supportedInterfaces()"
