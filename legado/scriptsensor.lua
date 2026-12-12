sim = require('sim')
simROS2 = require('simROS2')

local SENSORES = {
    {
        nome = 'us_frente_meio',
        frame = 'sonar_frente_centro',
        topic = '/sonar/us_frente_meio'
    },
    {
        nome = 'us_frente_esquerda',
        frame = 'sonar_frente_esquerda',
        topic = '/sonar/us_frente_esquerda'
    },
    {
        nome = 'us_frente_direita',
        frame = 'sonar_frente_direita',
        topic = '/sonar/us_frente_direita'
    },
    {
        nome = 'us_atras',
        frame = 'sonar_tras',
        topic = '/sonar/us_atras'
    }
}

local FRENTE = {
    us_frente_meio = true,
    us_frente_esquerda = true,
    us_frente_direita = true
}

local VCC = 5.0
local US_MIN = 0.02
local US_MAX = 3.0
local FOV = 0.26

-- Ativa ou desativa o ruido dos sensores
local usarRuidoSonar = true

local sensores = {}
local publishers = {}

-- Gerador de ruido gaussiano
local function ruidoGaussiano(sigma)
    local u1 = math.max(math.random(), 0.000001)
    local u2 = math.random()

    local z = math.sqrt(-2 * math.log(u1)) *
        math.cos(2 * math.pi * u2)

    return z * sigma
end

local function limitar(valor, minimo, maximo)
    return math.max(minimo, math.min(maximo, valor))
end

function sysCall_init()

    math.randomseed(os.time())

    for i, sensor in ipairs(SENSORES) do

        sensores[i] = sim.getObject(
            '/chassi_dyn/' .. sensor.nome
        )

        publishers[i] = simROS2.createPublisher(
            sensor.topic,
            'sensor_msgs/msg/Range'
        )

    end

    sim.addLog(
        sim.verbosity_scriptinfos,
        'Sensores ultrassonicos inicializados'
    )

end

function sysCall_sensing()

    local dist_frente = US_MAX
    local dist_tras = US_MAX

    -- Usa o tempo numerico da simulacao
    local tempo = sim.getSimulationTime()

    local segundos = math.floor(tempo)
    local nanossegundos = math.floor(
        (tempo - segundos) * 1000000000
    )

    -- Garante que nanosec fique no intervalo correto
    if nanossegundos >= 1000000000 then
        segundos = segundos + 1
        nanossegundos = 0
    end

    for i, sensor in ipairs(SENSORES) do

        local resultado, distancia = sim.readProximitySensor(
            sensores[i]
        )

        local distanciaReal = US_MAX

        if resultado > 0 and distancia <= US_MAX then
            distanciaReal = limitar(
                distancia,
                US_MIN,
                US_MAX
            )
        end

        -- Distancia usada pelo sistema de seguranca
        if FRENTE[sensor.nome] then

            dist_frente = math.min(
                dist_frente,
                distanciaReal
            )

        else

            dist_tras = math.min(
                dist_tras,
                distanciaReal
            )

        end

        -- Distancia publicada pelo sensor
        local distanciaPublicada = US_MAX

        if resultado > 0 then

            local d = limitar(
                distancia,
                US_MIN,
                US_MAX
            )

            if usarRuidoSonar then

                local sigma = (
                    0.003 + 0.01 * d
                ) / 2

                d = d + ruidoGaussiano(sigma)

            end

            distanciaPublicada = limitar(
                d,
                US_MIN,
                US_MAX
            )

        end

        -- Mensagem ROS 2 Range
        local mensagem = {
            header = {
                stamp = {
                    sec = segundos,
                    nanosec = nanossegundos
                },
                frame_id = sensor.frame
            },

            radiation_type = 0,
            field_of_view = FOV,
            min_range = US_MIN,
            max_range = US_MAX,
            range = distanciaPublicada
        }

        simROS2.publish(
            publishers[i],
            mensagem
        )

        -- Simulacao da saida analogica em volts
        if resultado > 0 and distancia >= US_MIN
            and distancia <= US_MAX then

            local volts = (
                distanciaPublicada * 100.0
            ) * VCC / 512.0

            sim.setFloatSignal(
                sensor.nome,
                volts
            )

        else

            sim.setFloatSignal(
                sensor.nome,
                0.0
            )

        end

    end

    -- Sinais usados pelo controlador para evitar colisoes
    sim.setFloatSignal(
        'dist_frente',
        dist_frente
    )

    sim.setFloatSignal(
        'dist_tras',
        dist_tras
    )

end

function sysCall_cleanup()

    for i, pub in ipairs(publishers) do

        if pub then
            simROS2.shutdownPublisher(pub)
        end

    end

end
