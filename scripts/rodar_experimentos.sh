#!/usr/bin/env bash
# Executa automaticamente todos os experimentos do relatório (sem interface
# gráfica) e gera gráficos/tabelas em resultados/ e relatorio/figuras/.
#   - reta e quadrado, ruído desligado e ligado (verificação + deriva)
#   - quadrado sem ruído com decimação 1, 5, 10, 20 (influência de Δt)
# Requisitos: pacote robo_tf compilado no workspace (colcon build).
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/lyrical/setup.bash
WS="${ROS2_WS:-$HOME/ros2_ws}"
source "$WS/install/setup.bash"
export ROBO_TF_DIR="$REPO"
mkdir -p "$REPO/resultados"

V=${V:-0.15}; W=${W:-0.8}; LADO=${LADO:-1.0}
rodar () {  # nome trajetoria ruido decim duracao_s
  local nome=$1 traj=$2 ruido=$3 dec=$4 dur=$5
  if [ -s "$REPO/resultados/$nome.csv" ] && [ "${REFAZER:-0}" != 1 ]; then
    echo "=== $nome: ja existe, pulando (REFAZER=1 para refazer) ==="; return
  fi
  echo "=== $nome (trajetoria=$traj ruido=$ruido decim=$dec) ==="
  ros2 run robo_tf trajetoria --ros-args -p use_sim_time:=true \
      -p tipo:=$traj -p v:=$V -p w:=$W -p lado:=$LADO &
  local pid_traj=$!
  ros2 run robo_tf pontos_sonar --ros-args -p use_sim_time:=true &
  local pid_pts=$!
  ros2 run robo_tf tf_sonares --ros-args -p use_sim_time:=true &
  local pid_tf=$!
  sleep 2
  # -h: sem interface; -s<ms>: inicia e para a simulação após <ms> de tempo simulado; -q: sai ao final
  ROBO_RUN=$nome ROBO_RUIDO=$ruido ROBO_DECIM=$dec \
    timeout -k 5 $((dur+30)) "$REPO/scripts/coppelia_ros2.sh" -h -s$((dur*1000)) -q || true
  pkill -f "coppeliaSim.*-h" 2>/dev/null || true
  kill $pid_traj $pid_pts $pid_tf 2>/dev/null || true
  wait 2>/dev/null || true
}

rodar reta_ruido0_dec1      reta     0 1  10
rodar reta_ruido1_dec1      reta     1 1  10
rodar quadrado_ruido0_dec1  quadrado 0 1  40
rodar quadrado_ruido1_dec1  quadrado 1 1  40
for d in 5 10 20; do
  rodar quadrado_ruido0_dec$d quadrado 0 $d 40
done

python3 "$REPO/analise/analisar.py" "$REPO/resultados"
echo "Pronto: veja relatorio/figuras/ e relatorio/resultados.md"
