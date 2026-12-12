--[[
  Trabalho Final - Projetos Robóticos (EMT0118 / UFSJ)
  Script principal do robô diferencial no CoppeliaSim 4.10 + simROS2 (Lyrical).

  Script de simulação NÃO-threaded em Lua. Ele é carregado pelo "stub"
  (coppeliasim/stub_cena.lua) colado como filho do chassi do robô na cena.

  Funções:
    (i)  /cmd_vel (geometry_msgs/Twist) -> cinemática inversa -> saturação -> juntas
         timeout de segurança (para o robô sem comandos)
         odometria discreta a partir das velocidades MEDIDAS das rodas (+ ruído opcional)
         /odom (nav_msgs/Odometry) e TF dinâmico odom -> base_link
         /ground_truth (nav_msgs/Odometry, pose real expressa no frame odom)
    (ii) sonares US-100 (sensores de proximidade em cone), /sonar/<nome> (sensor_msgs/Range)
    Extra: /clock (use_sim_time), CSV com odometria x ground truth x sonares,
           CSV com as paredes/obstáculos reais (ground truth do mapa).
]]

---------------------------------------------------------------------------
-- Utilidades
---------------------------------------------------------------------------
local function dirDoRepositorio()
    local d = os.getenv('ROBO_TF_DIR')
    if d and #d > 0 then return d end
    -- padrão: a cena fica em <repo>/coppeliasim/
    return sim.getStringParam(sim.stringparam_scene_path) .. '/..'
end

-- leitor mínimo de YAML (2 níveis, "chave: valor", listas [a, b])
local function converterValor(s)
    s = s:gsub('^%s+', ''):gsub('%s+$', '')
    if s == 'true' then return true end
    if s == 'false' then return false end
    if s:sub(1, 1) == '[' then
        local lista = {}
        for item in s:sub(2, -2):gmatch('[^,]+') do
            lista[#lista + 1] = converterValor(item)
        end
        return lista
    end
    local q = s:match('^"(.*)"$') or s:match("^'(.*)'$")
    if q then return q end
    return tonumber(s) or s
end

local function lerConfig(caminho)
    local cfg, secao = {}, nil
    local f = io.open(caminho, 'r')
    if not f then error('Nao abriu o arquivo de configuracao: ' .. caminho) end
    for linha in f:lines() do
        -- remove comentários fora de aspas
        local semComent = linha:gsub('%s+#.*$', ''):gsub('^#.*$', '')
        if semComent:match('%S') then
            local indent, chave, valor = semComent:match('^(%s*)([%w_]+)%s*:%s*(.-)%s*$')
            if chave then
                if #indent == 0 and valor == '' then
                    secao = chave
                    cfg[secao] = cfg[secao] or {}
                elseif secao then
                    cfg[secao][chave] = converterValor(valor)
                end
            end
        end
    end
    f:close()
    return cfg
end

-- sobrescritas por variável de ambiente (usadas pelo script de experimentos)
local function envBool(nome, padrao)
    local v = os.getenv(nome)
    if v == nil or v == '' then return padrao end
    return v == '1' or v == 'true'
end
local function envNum(nome, padrao)
    local v = tonumber(os.getenv(nome) or '')
    return v or padrao
end
local function envStr(nome, padrao)
    local v = os.getenv(nome)
    if v == nil or v == '' then return padrao end
    return v
end

-- gaussiana (Box-Muller)
local function randn()
    local u1 = math.max(math.random(), 1e-12)
    local u2 = math.random()
    return math.sqrt(-2 * math.log(u1)) * math.cos(2 * math.pi * u2)
end

local function normalizarAng(a)
    return math.atan(math.sin(a), math.cos(a))
end

local function stampDe(t)
    local s = math.floor(t)
    return {sec = s, nanosec = math.floor((t - s) * 1e9 + 0.5)}
end

local function quatYaw(th)
    return {x = 0, y = 0, z = math.sin(th / 2), w = math.cos(th / 2)}
end

-- matrizes do CoppeliaSim: 12 elementos, linha a linha [R | t]
local function matriz(R, t)
    return {R[1][1], R[1][2], R[1][3], t[1],
            R[2][1], R[2][2], R[2][3], t[2],
            R[3][1], R[3][2], R[3][3], t[3]}
end
local function rotZ(a) local c, s = math.cos(a), math.sin(a); return {{c, -s, 0}, {s, c, 0}, {0, 0, 1}} end
local function rotY(a) local c, s = math.cos(a), math.sin(a); return {{c, 0, s}, {0, 1, 0}, {-s, 0, c}} end
local function rotX(a) local c, s = math.cos(a), math.sin(a); return {{1, 0, 0}, {0, c, -s}, {0, s, c}} end
local function mulR(A, B)
    local C = {}
    for i = 1, 3 do
        C[i] = {}
        for j = 1, 3 do C[i][j] = A[i][1] * B[1][j] + A[i][2] * B[2][j] + A[i][3] * B[3][j] end
    end
    return C
end
local function mulM(A, B) return sim.multiplyMatrices(A, B) end
local function invM(A) return sim.getMatrixInverse(A) end
local function aplicar(M, v) return sim.multiplyVector(M, v) end
local function yawDe(M) return math.atan(M[5], M[1]) end
local function sub3(a, b) return {a[1] - b[1], a[2] - b[2], a[3] - b[3]} end
local function dot3(a, b) return a[1] * b[1] + a[2] * b[2] + a[3] * b[3] end
local function norm3(a) local n = math.sqrt(dot3(a, a)); return {a[1] / n, a[2] / n, a[3] / n} end
local function cross3(a, b)
    return {a[2] * b[3] - a[3] * b[2], a[3] * b[1] - a[1] * b[3], a[1] * b[2] - a[2] * b[1]}
end

-- pose planar (x, y, th) -> matriz 4x3 (z = 0)
local function matrizPlanar(x, y, th) return matriz(rotZ(th), {x, y, 0}) end

-- extrínseco [x y z roll pitch yaw(graus)] -> matriz base_link -> sonar (convenção ROS: eixo x do sonar)
local function matrizExtrinseco(e)
    local d = math.pi / 180
    local R = mulR(rotZ(e[6] * d), mulR(rotY(e[5] * d), rotX(e[4] * d)))
    return matriz(R, {e[1], e[2], e[3]})
end

local function fmt(v)
    if v ~= v or v == math.huge or v == -math.huge then return 'nan' end
    return string.format('%.6f', v)
end

---------------------------------------------------------------------------
-- Inicialização
---------------------------------------------------------------------------
function sysCall_init()
    sim = require('sim')
    simROS2 = require('simROS2')

    REPO = dirDoRepositorio()
    C = lerConfig(os.getenv('ROBO_TF_CONFIG') or (REPO .. '/config/params.yaml'))
    local R, O, S, SN = C.robo, C.odometria, C.simulacao, C.sonares

    -- parâmetros (com sobrescritas por variáveis de ambiente)
    P = {
        r = R.r,
        wMax = R.w_roda_max,
        tauMax = R.torque_max,
        timeout = R.timeout_cmd,
        metodo = envStr('ROBO_METODO', O.metodo),
        decim = math.max(1, math.floor(envNum('ROBO_DECIM', O.decimacao))),
        ruido = envBool('ROBO_RUIDO', O.ruido_ligado),
        sigma = envNum('ROBO_SIGMA', O.ruido_sigma),
        kRuido = O.ruido_k or 0,
        frameOdom = O.frame_odom,
        frameBase = O.frame_base,
        clock = S.publicar_clock,
        gravar = envBool('ROBO_GRAVAR', S.gravar_csv),
        execucao = envStr('ROBO_RUN', S.nome_execucao),
        sonarRuido = SN.ruido_ligado,
        rMin = SN.min_range,
        rMax = SN.max_range,
        fov = SN.fov_graus * math.pi / 180,
    }
    math.randomseed(O.semente or 42)
    if S.tempo_real then pcall(sim.setBoolParam, sim.boolparam_realtime_simulation, true) end

    -- objetos
    hChassi = sim.getObject(R.obj_chassi)
    hL = sim.getObject(R.obj_junta_esq)
    hR = sim.getObject(R.obj_junta_dir)

    -- frame base_link: ponto médio entre as juntas, y para a roda esquerda, z para cima
    local pl = sim.getObjectPosition(hL, hChassi)
    local pr = sim.getObjectPosition(hR, hChassi)
    local Mw = sim.getObjectMatrix(hChassi, sim.handle_world)
    local up = {Mw[9], Mw[10], Mw[11]}               -- z do mundo no frame do chassi
    local y = sub3(pl, pr)
    local Lmed = math.sqrt(dot3(y, y))
    local k = dot3(y, up)
    y = norm3({y[1] - k * up[1], y[2] - k * up[2], y[3] - k * up[3]})
    local z = norm3(up)
    local x = cross3(y, z)
    local mid = {(pl[1] + pr[1]) / 2, (pl[2] + pr[2]) / 2, (pl[3] + pr[3]) / 2}
    T_cb = {x[1], y[1], z[1], mid[1], x[2], y[2], z[2], mid[2], x[3], y[3], z[3], mid[3]}

    P.L = (R.L and R.L > 0) and R.L or ((Lmed > 0.01) and Lmed or R.L_padrao)

    -- sinal de cada junta: rodar para frente = rotação em torno de +y do base_link
    -- (v_centro = w x (r z) = +x  =>  w = +y)
    local T_wb = mulM(Mw, T_cb)
    local function sinal(h)
        local Mbj = mulM(invM(T_wb), sim.getObjectMatrix(h, sim.handle_world))
        local zy = Mbj[7]                               -- componente y do eixo z da junta
        if math.abs(zy) < 0.5 then
            sim.addLog(sim.verbosity_scriptwarnings, 'Eixo da junta nao esta alinhado com y do base_link!')
        end
        return (zy > 0) and 1 or -1
    end
    sL, sR = sinal(hL), sinal(hR)

    for _, h in ipairs({hL, hR}) do
        pcall(sim.setJointTargetForce, h, P.tauMax, true)
        sim.setJointTargetVelocity(h, 0)
    end

    -- pose inicial define o frame odom
    T0 = T_wb
    T0inv = invM(T0)
    odo = {x = 0, y = 0, th = 0, v = 0, w = 0}
    passo, wAcumL, wAcumR = 0, 0, 0
    cmd = {v = 0, w = 0, t = -1e9}
    wCmd = {l = 0, r = 0}

    -- sonares
    criarSonares()

    -- ROS 2
    subCmd = simROS2.createSubscription('/cmd_vel', 'geometry_msgs/msg/Twist', cb_cmdVel)
    pubOdom = simROS2.createPublisher('/odom', 'nav_msgs/msg/Odometry')
    pubGT = simROS2.createPublisher('/ground_truth', 'nav_msgs/msg/Odometry')
    if P.clock then pubClock = simROS2.createPublisher('/clock', 'rosgraph_msgs/msg/Clock') end
    for _, s in ipairs(sonares) do
        s.pub = simROS2.createPublisher('/sonar/' .. s.nome, 'sensor_msgs/msg/Range')
    end

    -- arquivos de saída
    if P.gravar then abrirCSV() end

    sim.addLog(sim.verbosity_scriptinfos, string.format(
        '[robo_tf] r=%.4f m  L=%.4f m (medido na cena: %.4f)  w_max=%.1f rad/s  ruido=%s  decim=%d  metodo=%s  sinais=(%d,%d)',
        P.r, P.L, Lmed, P.wMax, tostring(P.ruido), P.decim, P.metodo, sL, sR))
end

---------------------------------------------------------------------------
-- Sonares (sensores de proximidade em cone, eixo z do CoppeliaSim = eixo x do ROS)
---------------------------------------------------------------------------
function criarSonares()
    sonares = {}
    local SN = C.sonares
    local T_wb = mulM(sim.getObjectMatrix(hChassi, sim.handle_world), T_cb)
    local Ry90 = matriz(rotY(math.pi / 2), {0, 0, 0})

    -- coleção "tudo menos o próprio robô" para os sensores não detectarem o chassi
    local colecao = nil
    pcall(function()
        colecao = sim.createCollection(0)
        sim.addItemToCollection(colecao, sim.handle_all, -1, 0)
        sim.addItemToCollection(colecao, sim.handle_tree, hChassi, 1)
    end)

    local Ry90inv = invM(Ry90)
    local linhasYaml = {'# Gerado automaticamente por coppeliasim/robo_tf.lua a partir da cena',
                        '# extrinsecos base_link -> sonar: [x, y, z, roll, pitch, yaw] (m, graus)',
                        'sonares:'}
    for _, nome in ipairs(SN.nomes) do
        local s = {nome = nome, frame = 'sonar_' .. nome, criado = false}
        local h = sim.getObject(C.robo.obj_chassi .. '/' .. nome, {noError = true})
        if h and h >= 0 and SN.extrinsecos_da_cena then
            -- sensor da cena (posicionado pelo CAD): extrínseco medido, sem mover o objeto
            s.h = h
            s.T_bs = mulM(mulM(invM(T_wb), sim.getObjectMatrix(h, sim.handle_world)), Ry90inv)
        else
            s.T_bs = matrizExtrinseco(SN[nome])
            if h and h >= 0 then
                s.h = h
            else
                local intP = {32, 32, 1, 1, 0, 0, 0, 0}
                local fltP = {P.rMin, P.rMax - P.rMin, 0, 0, 0, 0, 0, 0, 0, P.fov, 0, 0, 0.005, 0, 0}
                s.h = sim.createProximitySensor(sim.proximitysensor_cone_subtype, 16, 0, intP, fltP)
                sim.setObjectAlias(s.h, nome)
                s.criado = true
            end
            sim.setObjectMatrix(s.h, mulM(T_wb, mulM(s.T_bs, Ry90)), sim.handle_world)
            sim.setObjectParent(s.h, hChassi, true)
        end
        if colecao then pcall(sim.setObjectInt32Param, s.h, sim.proxintparam_entity_to_detect, colecao) end
        local T = s.T_bs
        local g = 180 / math.pi
        local e = {T[4], T[8], T[12], math.atan(T[10], T[11]) * g,
                   math.asin(math.max(-1, math.min(1, -T[9]))) * g, math.atan(T[5], T[1]) * g}
        linhasYaml[#linhasYaml + 1] = string.format('  %s: [%.4f, %.4f, %.4f, %.2f, %.2f, %.2f]',
            nome, e[1], e[2], e[3], e[4], e[5], e[6])
        sim.addLog(sim.verbosity_scriptinfos, string.format(
            '[robo_tf] base_link -> sonar_%s: xyz=(%.3f, %.3f, %.3f) rpy=(%.1f, %.1f, %.1f) graus%s',
            nome, e[1], e[2], e[3], e[4], e[5], e[6], s.criado and ' (criado)' or ''))
        sonares[#sonares + 1] = s
    end
    local f = io.open(REPO .. '/config/extrinsecos_cena.yaml', 'w')
    if f then
        f:write(table.concat(linhasYaml, '\n'), '\n')
        f:close()
    end
end

-- modelo US-100: faixa útil e ruído ~ (0.3 cm + 1%) como 2 sigma
function lerSonar(s)
    local res, dist, pt = sim.readProximitySensor(s.h)
    if res <= 0 or dist < P.rMin or dist > P.rMax then
        return math.huge, nil
    end
    local d = dist
    if P.sonarRuido then
        local sigma = (0.003 + 0.01 * dist) / 2
        d = math.min(math.max(dist + sigma * randn(), P.rMin), P.rMax)
    end
    -- ponto real (ground truth) no mundo -> frame odom
    local Mws = sim.getObjectMatrix(s.h, sim.handle_world)
    local gt = aplicar(T0inv, aplicar(Mws, pt))
    return d, gt
end

---------------------------------------------------------------------------
-- ROS: comando de velocidade do chassi
---------------------------------------------------------------------------
function cb_cmdVel(msg)
    cmd.v = msg.linear.x
    cmd.w = msg.angular.z
    cmd.t = sim.getSimulationTime()
end

-- cinemática inversa do robô diferencial + saturação proporcional
function cinematicaInversa(v, w)
    local wr = (v + w * P.L / 2) / P.r
    local wl = (v - w * P.L / 2) / P.r
    local m = math.max(math.abs(wr), math.abs(wl))
    if m > P.wMax then
        wr = wr * P.wMax / m        -- preserva a curvatura (razão w/v)
        wl = wl * P.wMax / m
    end
    return wl, wr
end

function sysCall_actuation()
    simROS2.spinSome()
    local t = sim.getSimulationTime()
    local v, w = cmd.v, cmd.w
    if t - cmd.t > P.timeout then v, w = 0, 0 end    -- timeout de segurança
    wCmd.l, wCmd.r = cinematicaInversa(v, w)
    sim.setJointTargetVelocity(hL, sL * wCmd.l)
    sim.setJointTargetVelocity(hR, sR * wCmd.r)
    vCmd, omCmd = v, w
end

---------------------------------------------------------------------------
-- Sensoriamento: odometria, TF, ground truth, sonares, CSV
---------------------------------------------------------------------------
function sysCall_sensing()
    if pubOdom == nil then return end
    local t = sim.getSimulationTime()
    local dt = sim.getSimulationTimeStep()
    local stamp = stampDe(t)

    if pubClock then simROS2.publish(pubClock, {clock = stamp}) end

    -- velocidades medidas das rodas (+ ruído configurável)
    local wl = sL * sim.getJointVelocity(hL)
    local wr = sR * sim.getJointVelocity(hR)
    if P.ruido then
        wl = wl + (P.sigma + P.kRuido * math.abs(wl)) * randn()
        wr = wr + (P.sigma + P.kRuido * math.abs(wr)) * randn()
    end
    wMedL, wMedR = wl, wr

    -- odometria discreta (amostrada a cada 'decim' passos => Δt = decim*dt)
    passo = passo + 1
    if passo % P.decim == 0 then
        local Dt = P.decim * dt
        local v = P.r * (wr + wl) / 2
        local w = P.r * (wr - wl) / P.L
        local th = odo.th
        if P.metodo == 'euler' then
            odo.x = odo.x + v * math.cos(th) * Dt
            odo.y = odo.y + v * math.sin(th) * Dt
        else -- ponto médio
            local thm = th + w * Dt / 2
            odo.x = odo.x + v * math.cos(thm) * Dt
            odo.y = odo.y + v * math.sin(thm) * Dt
        end
        odo.th = normalizarAng(th + w * Dt)
        odo.v, odo.w = v, w
    end

    -- /odom (pose e velocidades no referencial inercial odom)
    local q = quatYaw(odo.th)
    simROS2.publish(pubOdom, {
        header = {stamp = stamp, frame_id = P.frameOdom},
        child_frame_id = P.frameBase,
        pose = {pose = {position = {x = odo.x, y = odo.y, z = 0}, orientation = q}},
        twist = {twist = {linear = {x = odo.v * math.cos(odo.th), y = odo.v * math.sin(odo.th), z = 0},
                          angular = {x = 0, y = 0, z = odo.w}}},
    })

    -- TF dinâmico odom -> base_link (recurso de TF do simROS2)
    simROS2.sendTransform({
        header = {stamp = stamp, frame_id = P.frameOdom},
        child_frame_id = P.frameBase,
        transform = {translation = {x = odo.x, y = odo.y, z = 0}, rotation = q},
    })

    -- ground truth (sim.getObjectPose / matriz do chassi) expresso no frame odom
    local T_ob = mulM(T0inv, mulM(sim.getObjectMatrix(hChassi, sim.handle_world), T_cb))
    local gx, gy, gth = T_ob[4], T_ob[8], yawDe(T_ob)
    simROS2.publish(pubGT, {
        header = {stamp = stamp, frame_id = P.frameOdom},
        child_frame_id = 'base_link_gt',
        pose = {pose = {position = {x = gx, y = gy, z = 0}, orientation = quatYaw(gth)}},
    })

    -- sonares
    local T_oe = matrizPlanar(odo.x, odo.y, odo.th)
    for _, s in ipairs(sonares) do
        local d, gt = lerSonar(s)
        s.d, s.gt = d, gt
        if gt then
            s.est = aplicar(mulM(T_oe, s.T_bs), {d, 0, 0})
        else
            s.est = nil
        end
        simROS2.publish(s.pub, {
            header = {stamp = stamp, frame_id = s.frame},
            radiation_type = 0,               -- ULTRASOUND
            field_of_view = P.fov,
            min_range = P.rMin,
            max_range = P.rMax,
            range = d,                        -- +inf = nada detectado / fora da faixa
        })
    end

    if arq then
        local campos = {fmt(t), fmt(vCmd or 0), fmt(omCmd or 0), fmt(wCmd.l), fmt(wCmd.r), fmt(wMedL), fmt(wMedR),
                        fmt(odo.x), fmt(odo.y), fmt(odo.th), fmt(gx), fmt(gy), fmt(gth)}
        for _, s in ipairs(sonares) do
            local nan = 0 / 0
            campos[#campos + 1] = fmt(s.d)
            campos[#campos + 1] = fmt(s.gt and s.gt[1] or nan)
            campos[#campos + 1] = fmt(s.gt and s.gt[2] or nan)
            campos[#campos + 1] = fmt(s.est and s.est[1] or nan)
            campos[#campos + 1] = fmt(s.est and s.est[2] or nan)
        end
        arq:write(table.concat(campos, ','), '\n')
    end
end

---------------------------------------------------------------------------
-- CSV: execução e mapa real (paredes) no frame odom
---------------------------------------------------------------------------
function abrirCSV()
    local pasta = REPO .. '/resultados'
    pcall(os.execute, 'mkdir -p "' .. pasta .. '"')
    arq = io.open(pasta .. '/' .. P.execucao .. '.csv', 'w')
    if not arq then
        sim.addLog(sim.verbosity_scriptwarnings, 'Nao foi possivel criar o CSV em ' .. pasta)
        return
    end
    local cab = {'t', 'v_cmd', 'w_cmd', 'wl_cmd', 'wr_cmd', 'wl_med', 'wr_med',
                 'x_odom', 'y_odom', 'th_odom', 'x_gt', 'y_gt', 'th_gt'}
    for _, s in ipairs(sonares) do
        for _, c in ipairs({'r_', 'gtx_', 'gty_', 'ox_', 'oy_'}) do cab[#cab + 1] = c .. s.nome end
    end
    arq:write(string.format('# r=%.5f L=%.5f ruido=%s sigma=%.4f k=%.4f decim=%d dt=%.4f metodo=%s\n',
        P.r, P.L, tostring(P.ruido), P.sigma, P.kRuido, P.decim, sim.getSimulationTimeStep(), P.metodo))
    arq:write(table.concat(cab, ','), '\n')

    -- obstáculos reais: retângulos (bounding boxes) das shapes estáticas que não são do robô
    local doRobo = {}
    for _, h in ipairs(sim.getObjectsInTree(hChassi)) do doRobo[h] = true end
    local fp = io.open(pasta .. '/paredes_' .. P.execucao .. '.csv', 'w')
    if fp then
        fp:write('id,x1,y1,x2,y2,x3,y3,x4,y4\n')
        for _, h in ipairs(sim.getObjectsInTree(sim.handle_scene, sim.sceneobject_shape)) do
            if not doRobo[h] then
                local ok, bb = pcall(sim.getShapeBB, h)
                if ok and bb and bb[3] > 0.02 and bb[1] * bb[2] < 25 then
                    local M = mulM(T0inv, sim.getObjectMatrix(h, sim.handle_world))
                    local c = {}
                    for _, sg in ipairs({{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}) do
                        local p = aplicar(M, {sg[1] * bb[1] / 2, sg[2] * bb[2] / 2, 0})
                        c[#c + 1] = fmt(p[1]); c[#c + 1] = fmt(p[2])
                    end
                    fp:write(h, ',', table.concat(c, ','), '\n')
                end
            end
        end
        fp:close()
    end
end

---------------------------------------------------------------------------
-- Limpeza
---------------------------------------------------------------------------
function sysCall_cleanup()
    if hL then sim.setJointTargetVelocity(hL, 0) end
    if hR then sim.setJointTargetVelocity(hR, 0) end
    if subCmd then simROS2.shutdownSubscription(subCmd); subCmd = nil end
    for _, p in ipairs({pubOdom, pubGT, pubClock}) do simROS2.shutdownPublisher(p) end
    pubOdom, pubGT, pubClock = nil, nil, nil
    for _, s in ipairs(sonares or {}) do
        if s.pub then simROS2.shutdownPublisher(s.pub) end
        if s.criado then pcall(sim.removeObjects, {s.h}) end
    end
    if arq then arq:close(); arq = nil end
end
