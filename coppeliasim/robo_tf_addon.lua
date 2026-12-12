--[[
  Add-on do CoppeliaSim que executa coppeliasim/robo_tf.lua sem precisar editar a cena.
  Copiado automaticamente para $COPPELIASIM_ROOT_DIR/addOns/ por scripts/coppelia_ros2.sh.
  Só age quando ROBO_TF_ADDON=1 (definido pelo coppelia_ros2.sh).

  Ao iniciar a simulação: desativa os scripts antigos da cena (scriptcarro, scriptsensor),
  para não haver dois controladores nem tópicos duplicados, e roda o robo_tf.lua.
  Ao parar: reativa os scripts antigos (a cena não é alterada).
]]
sim = require('sim')

local ATIVO = os.getenv('ROBO_TF_ADDON') == '1'
local ANTIGOS = {'/chassi_dyn/scriptcarro', '/chassi_dyn/scriptsensor', '/scriptcarro', '/scriptsensor'}
local R, rodando, desativados = nil, false, {}

local function habilitar(h, v)
    pcall(sim.setObjectInt32Param, h, sim.scriptintparam_enabled, v and 1 or 0)
end

function sysCall_init()
    if not ATIVO then return {cmd = 'cleanup'} end
end

function sysCall_beforeSimulation()
    local repo = os.getenv('ROBO_TF_DIR') or ''
    desativados = {}
    for _, p in ipairs(ANTIGOS) do
        local h = sim.getObject(p, {noError = true})
        if h and h >= 0 then
            habilitar(h, false)
            desativados[#desativados + 1] = h
        end
    end
    R = setmetatable({}, {__index = _G})
    local chunk, err = loadfile(repo .. '/coppeliasim/robo_tf.lua', 't', R)
    if not chunk then
        sim.addLog(sim.verbosity_errors, '[robo_tf addon] ' .. tostring(err))
        return
    end
    chunk()
    rodando = true
    sim.addLog(sim.verbosity_scriptinfos, '[robo_tf addon] scripts antigos desativados: ' .. #desativados)
end

function sysCall_actuation()
    if rodando then
        if not R._iniciado then R.sysCall_init(); R._iniciado = true end
        R.sysCall_actuation()
    end
end

function sysCall_sensing()
    if rodando and R._iniciado then R.sysCall_sensing() end
end

function sysCall_afterSimulation()
    if rodando and R._iniciado then pcall(R.sysCall_cleanup) end
    rodando = false
    for _, h in ipairs(desativados) do habilitar(h, true) end
    desativados = {}
end
