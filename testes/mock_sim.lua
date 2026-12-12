--[[
  Simulador FALSO (mock) da API do CoppeliaSim/simROS2 usado SOMENTE para
  testar a lógica do script coppeliasim/robo_tf.lua fora do simulador
  (cinemática ideal, sala retangular, sonar por traçado de raios).
  Os resultados oficiais do relatório devem vir do CoppeliaSim.
]]
local M = {}

local function I() return {1,0,0,0, 0,1,0,0, 0,0,1,0} end
local function mul(A, B)
    local C = {}
    for i = 0, 2 do
        for j = 0, 3 do
            local s = 0
            for k = 0, 2 do s = s + A[i*4+k+1] * B[k*4+j+1] end
            if j == 3 then s = s + A[i*4+4] end
            C[i*4+j+1] = s
        end
    end
    return C
end
local function inv(A)
    local C = {}
    for i = 0, 2 do for j = 0, 2 do C[i*4+j+1] = A[j*4+i+1] end end
    for i = 0, 2 do
        C[i*4+4] = -(C[i*4+1]*A[4] + C[i*4+2]*A[8] + C[i*4+3]*A[12])
    end
    return C
end
local function vec(A, v)
    return {A[1]*v[1]+A[2]*v[2]+A[3]*v[3]+A[4], A[5]*v[1]+A[6]*v[2]+A[7]*v[3]+A[8],
            A[9]*v[1]+A[10]*v[2]+A[11]*v[3]+A[12]}
end
local function rz(a) local c, s = math.cos(a), math.sin(a); return {c,-s,0,0, s,c,0,0, 0,0,1,0} end
local function tr(x, y, z) return {1,0,0,x, 0,1,0,y, 0,0,1,z} end

-- estado do "mundo"
M.t, M.dt = 0, 0.05
M.pose = {x = 0.3, y = -0.2, th = 0.4}     -- pose real do chassi no mundo
M.R, M.L = 0.034, 0.188
M.paredes = {{-1, -1.5, 3.5, -1.5}, {3.5, -1.5, 3.5, 2.5}, {3.5, 2.5, -1, 2.5}, {-1, 2.5, -1, -1.5},
             {1.5, 0.6, 2.0, 0.6}}        -- segmentos (x1,y1,x2,y2)
-- frame do chassi girado +90 graus em relação ao robô (testa o cálculo do base_link)
local CH_OFF = rz(math.pi / 2)
-- juntas no frame do CHASSI: robô-esquerda = chassi -x ; eixo z da junta esquerda aponta para robô +y
-- (=> sinal +1) e o da direita aponta para robô -y (=> sinal -1)
local Rx90 = {1,0,0,0, 0,0,-1,0, 0,1,0,0}          -- leva z para -y
local Rxm90 = {1,0,0,0, 0,0,1,0, 0,-1,0,0}         -- leva z para +y
M.obj = {
    [1] = {nome = '/chassi_dyn', parent = -1},
    [2] = {nome = '/chassi_dyn/j_roda_r', parent = 1, rel = mul(inv(CH_OFF), mul(tr(0, M.L/2, 0), Rxm90)), vel = 0},
    [3] = {nome = '/chassi_dyn/j_roda_l', parent = 1, rel = mul(inv(CH_OFF), mul(tr(0, -M.L/2, 0), Rx90)), vel = 0},
    [4] = {nome = '/Floor', parent = -1, rel = tr(0, 0, 0), shape = true, bb = {10, 10, 0.001}},
    [5] = {nome = '/Wall', parent = -1, rel = mul(tr(1.75, 0.6, 0.1), rz(0)), shape = true, bb = {0.5, 0.02, 0.2}},
}
M.prox = 100

local function matrizMundo(h)
    if h == 1 then
        return mul(mul(tr(M.pose.x, M.pose.y, M.R), rz(M.pose.th)), CH_OFF)
    end
    local o = M.obj[h]
    if o.parent == -1 then return o.rel end
    return mul(matrizMundo(o.parent), o.rel)
end

-- traçado de raio contra os segmentos de parede
local function raio(px, py, dx, dy)
    local best = math.huge
    for _, w in ipairs(M.paredes) do
        local ex, ey = w[3] - w[1], w[4] - w[2]
        local den = dx * ey - dy * ex
        if math.abs(den) > 1e-12 then
            local t = ((w[1] - px) * ey - (w[2] - py) * ex) / den
            local u = ((w[1] - px) * dy - (w[2] - py) * dx) / den
            if t > 0 and u >= 0 and u <= 1 and t < best then best = t end
        end
    end
    return best
end

sim = {
    handle_world = -1, handle_scene = -12, handle_all = -2, handle_tree = -3,
    stringparam_scene_path = 1, boolparam_realtime_simulation = 1,
    verbosity_scriptinfos = 1, verbosity_scriptwarnings = 2,
    proximitysensor_cone_subtype = 33, proxintparam_entity_to_detect = 1, sceneobject_shape = 0,
    logs = {},
}
function sim.getStringParam() return '.' end
function sim.setBoolParam() end
function sim.addLog(_, s) sim.logs[#sim.logs + 1] = s; print(s) end
function sim.getObject(p, opt)
    for h, o in pairs(M.obj) do if o.nome == p then return h end end
    if opt and opt.noError then return -1 end
    error('objeto nao existe: ' .. p)
end
function sim.getObjectMatrix(h, rel)
    local W = matrizMundo(h)
    if rel == nil or rel == -1 then return W end
    return mul(inv(matrizMundo(rel)), W)
end
function sim.getObjectPosition(h, rel)
    local m = sim.getObjectMatrix(h, rel); return {m[4], m[8], m[12]}
end
function sim.setObjectMatrix(h, m, rel) M.obj[h].rel = m; M.obj[h].parent = -1 end
function sim.setObjectParent(h, p, keep)
    local W = matrizMundo(h)
    M.obj[h].parent = p
    M.obj[h].rel = mul(inv(matrizMundo(p)), W)
end
function sim.setObjectAlias(h, a) M.obj[h].nome = '/chassi_dyn/' .. a end
function sim.multiplyMatrices(a, b) return mul(a, b) end
function sim.getMatrixInverse(a) return inv(a) end
function sim.multiplyVector(m, v) return vec(m, v) end
function sim.setJointTargetForce() end
function sim.setJointTargetVelocity(h, v) M.obj[h].vel = v end
function sim.getJointVelocity(h) return M.obj[h].vel end
function sim.getSimulationTime() return M.t end
function sim.getSimulationTimeStep() return M.dt end
function sim.createCollection() return 77 end
function sim.addItemToCollection() end
function sim.setObjectInt32Param() end
function sim.removeObjects() end
function sim.createProximitySensor(tipo, sub, opt, ip, fp)
    M.prox = M.prox + 1
    M.obj[M.prox] = {nome = 'sensor', parent = -1, rel = I(), sensor = true, off = fp[1], range = fp[2], ang = fp[10]}
    return M.prox
end
function sim.readProximitySensor(h)
    local o = M.obj[h]
    local W = matrizMundo(h)
    local px, py = W[4], W[8]
    local ax, ay = W[3], W[7]                  -- eixo z do sensor (direção de medida)
    local a0 = math.atan(ay, ax)
    local best, bestA = math.huge, 0
    for k = -6, 6 do
        local a = a0 + k / 6 * o.ang / 2
        local d = raio(px, py, math.cos(a), math.sin(a))
        if d < best then best, bestA = d, a - a0 end
    end
    if best > o.off + o.range then return 0, 0, {0, 0, 0}, -1, {0, 0, 0} end
    -- ponto no frame do sensor (z para frente; o desvio angular fica no plano x-z)
    local pt = vec(inv(W), {px + best * math.cos(a0 + bestA), py + best * math.sin(a0 + bestA), W[12]})
    return 1, best, pt, 5, {0, 0, 1}
end
function sim.getObjectsInTree(base, tipo)
    if base == 1 then return {1, 2, 3} end
    return {4, 5}
end
function sim.getShapeBB(h) return M.obj[h].bb end

-- simROS2 falso
M.pubs, M.subs, M.tf = {}, {}, {}
simROS2 = {}
function simROS2.createPublisher(topico) M.pubs[topico] = {}; return topico end
function simROS2.publish(p, msg) local l = M.pubs[p]; l[#l + 1] = msg end
function simROS2.createSubscription(topico, tipo, cb) M.subs[topico] = cb; return topico end
function simROS2.spinSome() end
function simROS2.sendTransform(t) M.tf[#M.tf + 1] = t end
function simROS2.shutdownPublisher() end
function simROS2.shutdownSubscription() end
package.preload['sim'] = function() return sim end
package.preload['simROS2'] = function() return simROS2 end

-- física ideal: integra a pose real com as velocidades das juntas
function M.fisica()
    local sLreal = 1    -- junta esquerda com z para +y do robô (frente = rotação em +y)
    local sRreal = -1
    local wl = sLreal * M.obj[2].vel
    local wr = sRreal * M.obj[3].vel
    local v = M.R * (wl + wr) / 2
    local w = M.R * (wr - wl) / M.L
    local n = 20
    for _ = 1, n do
        M.pose.x = M.pose.x + v * math.cos(M.pose.th) * M.dt / n
        M.pose.y = M.pose.y + v * math.sin(M.pose.th) * M.dt / n
        M.pose.th = M.pose.th + w * M.dt / n
    end
    M.t = M.t + M.dt
end

function M.cmd(v, w)
    local cb = M.subs['/cmd_vel']
    if cb then cb({linear = {x = v, y = 0, z = 0}, angular = {x = 0, y = 0, z = w}}) end
end

return M
