#!/usr/bin/env bash
# Instala/atualiza o projeto no WSL a partir desta cópia:
#   1) copia para ~/trabalho_robotica (faz backup do que existir)
#   2) prepara o git (e-mail, remoto do GitHub) e faz o commit
#   3) liga o pacote ao ~/ros2_ws, adiciona as interfaces ao simROS2 e compila
# Uso (no Ubuntu/WSL):  bash "<pasta desta cópia>/scripts/instalar.sh"
set -eo pipefail
ORIGEM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$HOME/trabalho_robotica"
WS="${ROS2_WS:-$HOME/ros2_ws}"
REMOTO="https://github.com/leobuozi-glitch/Projetos-Rob-ticos-.git"
EMAIL="leobuozi@aluno.ufsj.edu.br"

echo ">> 1/5 Copiando $ORIGEM -> $DEST"
if [ -d "$DEST" ] && [ "$(realpath "$DEST")" != "$ORIGEM" ]; then
  BKP="$HOME/trabalho_robotica_backup_$(date +%Y%m%d_%H%M%S)"
  cp -a "$DEST" "$BKP" && echo "   backup em $BKP"
fi
mkdir -p "$DEST"
if [ "$(realpath "$DEST")" != "$ORIGEM" ]; then
  # copia tudo menos o .git da origem (mantém o .git que já existir no destino)
  (cd "$ORIGEM" && tar --exclude=.git -cf - .) | (cd "$DEST" && tar -xf -)
  # remove a estrutura antiga, agora guardada em legado/
  rm -rf "$DEST/ros2" "$DEST/coppeliasim/scriptcarro.lua" "$DEST/coppeliasim/scriptsensor.lua"
fi
find "$DEST" -name '*.sh' -exec chmod +x {} +

echo ">> 2/5 Git"
cd "$DEST"
[ -d .git ] || git init -b main
git config user.email "$EMAIL"
git config user.name >/dev/null || git config user.name "leobuozi"
git remote get-url origin >/dev/null 2>&1 || git remote add origin "$REMOTO"
git add -A
git commit -m "Trabalho final: cmd_vel, odometria, TF, sonares, analise e relatorio" || echo "   (nada novo para commitar)"
git log --oneline | head -3

echo ">> 3/5 Ligando o pacote ao workspace $WS"
mkdir -p "$WS/src"
# versão anterior copiada para o workspace (mesmo pacote robo_tf) sai do src para não duplicar
if [ -d "$WS/src/trabalho_final" ]; then
  mv "$WS/src/trabalho_final" "$HOME/trabalho_final_antigo_$(date +%H%M%S)"
  echo "   ~/ros2_ws/src/trabalho_final movido para fora do workspace"
fi
[ -e "$WS/src/trabalho_robotica" ] || ln -s "$DEST" "$WS/src/trabalho_robotica"
rm -rf "$WS/build/robo_tf" "$WS/install/robo_tf"

echo ">> 4/5 Interfaces do simROS2"
if [ -z "$COPPELIASIM_ROOT_DIR" ]; then
  COPPELIASIM_ROOT_DIR="$(dirname "$(find "$HOME" -maxdepth 5 -name coppeliaSim.sh 2>/dev/null | head -1)")"
  export COPPELIASIM_ROOT_DIR
fi
echo "   COPPELIASIM_ROOT_DIR=$COPPELIASIM_ROOT_DIR"
"$DEST/scripts/adicionar_interfaces.sh"

echo ">> 5/5 Compilando robo_tf"
set +u; source /opt/ros/lyrical/setup.bash
cd "$WS"
colcon build --symlink-install --packages-select robo_tf
grep -q ROBO_TF_DIR "$HOME/.bashrc" || echo "export ROBO_TF_DIR=$DEST" >> "$HOME/.bashrc"
grep -q "COPPELIASIM_ROOT_DIR=" "$HOME/.bashrc" || echo "export COPPELIASIM_ROOT_DIR=$COPPELIASIM_ROOT_DIR" >> "$HOME/.bashrc"

cat <<EOF

Pronto. Próximos passos:
  1) Feche o CoppeliaSim e abra de novo com:  $DEST/scripts/coppelia_ros2.sh
     No scriptcarro, troque o código pelo de coppeliasim/stub_cena.lua; apague o scriptsensor; salve (Ctrl+S).
  2) Teste: dê Play, e em outro terminal:  source $WS/install/setup.bash && ros2 launch robo_tf robo.launch.py
            ros2 run teleop_twist_keyboard teleop_twist_keyboard
  3) Experimentos + gráficos (feche o CoppeliaSim antes):  $DEST/scripts/rodar_experimentos.sh
  4) git add -A && git commit -m "Resultados" && git push -u origin main
EOF
