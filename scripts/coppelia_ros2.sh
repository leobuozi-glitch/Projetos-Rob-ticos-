#!/usr/bin/env bash
# Abre o CoppeliaSim com o ambiente ROS 2 carregado e a cena do trabalho.
# Uso: scripts/coppelia_ros2.sh [opções extras do coppeliaSim.sh]
#   Variáveis opcionais (sobrescrevem config/params.yaml no script Lua):
#   ROBO_RUIDO=0|1  ROBO_DECIM=N  ROBO_RUN=nome  ROBO_METODO=euler|ponto_medio
#   ROBO_CENA=<arquivo .ttt> (padrão: coppeliasim/carrinho.ttt)
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${COPPELIASIM_ROOT_DIR:?Defina COPPELIASIM_ROOT_DIR (pasta do coppeliaSim.sh)}"
source /opt/ros/lyrical/setup.bash
WS="${ROS2_WS:-$HOME/ros2_ws}"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
export ROBO_TF_DIR="$REPO"
# add-on que roda coppeliasim/robo_tf.lua sem editar a cena (desativa scriptcarro/scriptsensor)
if [ "${ROBO_TF_ADDON:-1}" = "1" ]; then
  mkdir -p "$COPPELIASIM_ROOT_DIR/addOns"
  cp "$REPO/coppeliasim/robo_tf_addon.lua" "$COPPELIASIM_ROOT_DIR/addOns/Robo TF trabalho final.lua"
  export ROBO_TF_ADDON=1
fi
CENA="${ROBO_CENA:-$REPO/coppeliasim/carrinho.ttt}"
cd "$COPPELIASIM_ROOT_DIR"
exec ./coppeliaSim.sh "$@" "$CENA"
