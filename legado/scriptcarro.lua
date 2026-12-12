function sysCall_init()
    sim = require('sim')
    simROS2 = require('simROS2')

    -- JUNTAS DAS RODAS
    h_roda_l = sim.getObject('/chassi_dyn/j_roda_l')
    h_roda_r = sim.getObject('/chassi_dyn/j_roda_r')

    -- GEOMETRIA DO CARRINHO
    raioRoda = 0.034
    distanciaRodas = 0.188

    -- MOTOR MDC800R (6 V)
    maxWheelVel = 20.94 -- rad/s

    -- RESPOSTA DOS MOTORES
    acceleration = 40.0
    deceleration = 80.0

    -- INVERSAO DAS RODAS
    invertL = false
    invertR = false

    -- SEGURANCA CONTRA COLISOES
    distParar = 0.30
    permiteGirar = false
    timeout = 0.5

    -- ODOMETRIA
    usarRuidoOdom = false
    sigmaRoda = 0.02

    -- ESTADO DO CONTROLADOR
    cmdV = 0
    cmdW = 0
    lastCmdTime = -1

    currentLeft = 0
    currentRight = 0

    -- ESTADO DA ODOMETRIA
    odomX = 0
    odomY = 0
    odomTheta = 0

    -- PUBLICADOR JOINT STATE
    pubJointState = simROS2.createPublisher(
        '/pioneer/jointState',
        'sensor_msgs/msg/JointState'
    )

    -- PUBLICADOR ODOMETRIA
    pubOdom = simROS2.createPublisher(
        '/odom',
        'nav_msgs/msg/Odometry'
    )

    -- ASSINANTE CMD_VEL
    subCmdVel = simROS2.createSubscription(
        '/cmd_vel',
        'geometry_msgs/msg/Twist',
        cb_cmd_vel
    )
end


-- =====================================
-- FUNCOES AUXILIARES
-- =====================================

local function clamp(v, min, max)
    return math.max(min, math.min(max, v))
end


local function smooth(current, target, rate, dt)
    local difference = target - current
    local maxChange = rate * dt

    if math.abs(difference) <= maxChange then
        return target
    end

    return current + (difference > 0 and maxChange or -maxChange)
end


-- RUIDO GAUSSIANO
local function gaussianNoise(sigma)
    if sigma <= 0 then
        return 0
    end

    local u1 = math.max(math.random(), 0.000001)
    local u2 = math.random()

    return sigma * math.sqrt(-2 * math.log(u1))
        * math.cos(2 * math.pi * u2)
end


-- COVARIANCIA DA ODOMETRIA
local function makeCovariance()
    local cov = {}

    for i = 1, 36 do
        cov[i] = 0
    end

    cov[1] = 0.01
    cov[8] = 0.01
    cov[36] = 0.02

    return cov
end


-- =====================================
-- RECEBIMENTO DE CMD_VEL
-- =====================================

function cb_cmd_vel(msg)

    cmdV = msg.linear.x
    cmdW = msg.angular.z

    lastCmdTime = sim.getSystemTime()

end


-- =====================================
-- CONTROLE DO CARRINHO
-- =====================================

function sysCall_actuation()

    local v = cmdV
    local w = cmdW

    local now = sim.getSystemTime()

    -- FAILSAFE
    if lastCmdTime < 0 or (now - lastCmdTime) > timeout then
        v = 0
        w = 0
    end

    -- LEITURA DOS SENSORES
    local df = sim.getFloatSignal('dist_frente') or 99
    local dt = sim.getFloatSignal('dist_tras') or 99

    local bloqFrente = df < distParar
    local bloqTras = dt < distParar

    -- PROTECAO FRONTAL
    if bloqFrente and v > 0 then
        v = 0
    end

    -- PROTECAO TRASEIRA
    if bloqTras and v < 0 then
        v = 0
    end

    -- BLOQUEIO DA ROTACAO
    if (bloqFrente or bloqTras) and not permiteGirar then
        w = 0
    end

    -- CINEMATICA INVERSA
    local targetLeft =
        (v - (distanciaRodas / 2) * w) / raioRoda

    local targetRight =
        (v + (distanciaRodas / 2) * w) / raioRoda

    -- SATURACAO PROPORCIONAL
    local maior = math.max(
        math.abs(targetLeft),
        math.abs(targetRight)
    )

    if maior > maxWheelVel then
        local escala = maxWheelVel / maior

        targetLeft = targetLeft * escala
        targetRight = targetRight * escala
    end

    -- ACELERACAO E FRENAGEM
    local dtSim = sim.getSimulationTimeStep()

    currentLeft = smooth(
        currentLeft,
        targetLeft,
        acceleration,
        dtSim
    )

    currentRight = smooth(
        currentRight,
        targetRight,
        acceleration,
        dtSim
    )

    -- INVERSAO DAS RODAS
    local left = currentLeft
    local right = currentRight

    if invertL then
        left = -left
    end

    if invertR then
        right = -right
    end

    -- APLICACAO NAS JUNTAS
    sim.setJointTargetVelocity(h_roda_l, left)
    sim.setJointTargetVelocity(h_roda_r, right)

end


-- =====================================
-- ODOMETRIA E PUBLICACAO ROS 2
-- =====================================

function sysCall_sensing()

    local dtSim = sim.getSimulationTimeStep()

    -- VELOCIDADES REAIS DAS RODAS
    local wl = sim.getJointVelocity(h_roda_l)
    local wr = sim.getJointVelocity(h_roda_r)

    if invertL then
        wl = -wl
    end

    if invertR then
        wr = -wr
    end

    -- OPCIONAL: RUIDO NAS MEDICOES
    local wlOdom = wl
    local wrOdom = wr

    if usarRuidoOdom then
        wlOdom = wlOdom + gaussianNoise(sigmaRoda)
        wrOdom = wrOdom + gaussianNoise(sigmaRoda)
    end

    -- CINEMATICA DIRETA
    local v = raioRoda * (wrOdom + wlOdom) / 2

    local w = raioRoda * (wrOdom - wlOdom)
        / distanciaRodas

    -- INTEGRACAO NUMERICA
    local thetaMeio = odomTheta + w * dtSim / 2

    odomX = odomX + v * math.cos(thetaMeio) * dtSim
    odomY = odomY + v * math.sin(thetaMeio) * dtSim

    odomTheta = odomTheta + w * dtSim

    -- NORMALIZACAO ANGULAR
    odomTheta = math.atan2(
        math.sin(odomTheta),
        math.cos(odomTheta)
    )

    -- QUATERNION
    local qz = math.sin(odomTheta / 2)
    local qw = math.cos(odomTheta / 2)

    -- TEMPO DE SIMULACAO
    local stamp = simROS2.getSimulationTime()

    -- =================================
    -- PUBLICACAO JOINT STATE
    -- =================================

    simROS2.publish(pubJointState, {
        header = {
            stamp = stamp,
            frame_id = 'base_link'
        },

        name = {
            'j_roda_l',
            'j_roda_r'
        },

        velocity = {
            wl,
            wr
        }
    })

    -- =================================
    -- PUBLICACAO ODOM
    -- =================================

    simROS2.publish(pubOdom, {
        header = {
            stamp = stamp,
            frame_id = 'odom'
        },

        child_frame_id = 'base_link',

        pose = {
            pose = {
                position = {
                    x = odomX,
                    y = odomY,
                    z = 0
                },

                orientation = {
                    x = 0,
                    y = 0,
                    z = qz,
                    w = qw
                }
            },

            covariance = makeCovariance()
        },

        twist = {
            twist = {
                linear = {
                    x = v,
                    y = 0,
                    z = 0
                },

                angular = {
                    x = 0,
                    y = 0,
                    z = w
                }
            },

            covariance = makeCovariance()
        }
    })

    -- PROCESSAMENTO DAS MENSAGENS
    simROS2.spinSome()

end


-- =====================================
-- FINALIZACAO
-- =====================================

function sysCall_cleanup()

    if h_roda_l then
        sim.setJointTargetVelocity(h_roda_l, 0)
    end

    if h_roda_r then
        sim.setJointTargetVelocity(h_roda_r, 0)
    end

    if subCmdVel then
        simROS2.shutdownSubscription(subCmdVel)
        subCmdVel = nil
    end

    if pubJointState then
        simROS2.shutdownPublisher(pubJointState)
        pubJointState = nil
    end

    if pubOdom then
        simROS2.shutdownPublisher(pubOdom)
        pubOdom = nil
    end

end
