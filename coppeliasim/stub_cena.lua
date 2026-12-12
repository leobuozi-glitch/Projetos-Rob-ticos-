-- =====================================================================
-- Script da cena (Simulation script > non threaded > lua), filho de /chassi_dyn.
-- Apenas carrega o script versionado no repositório, para que o código
-- fique no Git e não somente dentro do arquivo .ttt.
--
-- O caminho do repositório vem da variável ROBO_TF_DIR (definida pelo
-- scripts/coppelia_ros2.sh); se ela não existir, usa a pasta-pai da cena
-- (a cena fica em <repo>/coppeliasim/).
-- =====================================================================
sim = require('sim')
local repo = os.getenv('ROBO_TF_DIR')
if repo == nil or repo == '' then
    repo = sim.getStringParam(sim.stringparam_scene_path) .. '/..'
end
dofile(repo .. '/coppeliasim/robo_tf.lua')
