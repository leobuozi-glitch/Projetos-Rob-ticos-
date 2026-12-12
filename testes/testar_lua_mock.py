"""Teste do script Lua (coppeliasim/robo_tf.lua) com um CoppeliaSim FALSO.

Uso: python3 testes/testar_lua_mock.py <pasta_saida>
Gera CSVs no mesmo formato do simulador real, em <pasta_saida>/resultados,
apenas para verificar a lógica (cinemática, sinais das rodas, odometria,
saturação, timeout, sonares) e o script de análise. NÃO são os resultados
do trabalho: esses vêm do CoppeliaSim (scripts/rodar_experimentos.sh).
"""
import math
import os
import shutil
import sys

import lupa

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def trechos(tipo, v=0.15, w=0.8, lado=1.0, espera=1.0):
    t = [(espera, 0.0, 0.0)]
    if tipo == 'reta':
        t.append((lado / v, v, 0.0))
    else:
        for _ in range(4):
            t += [(lado / v, v, 0.0), ((math.pi / 2) / w, 0.0, w)]
    return t


def cmd_em(tr, t):
    acc = 0.0
    for d, v, w in tr:
        if t < acc + d:
            return v, w
        acc += d
    return 0.0, 0.0


def rodar(saida, nome, tipo, ruido, decim, dur, checar=False):
    os.environ.update(ROBO_TF_DIR=saida, ROBO_RUN=nome, ROBO_RUIDO=str(ruido), ROBO_DECIM=str(decim))
    lua = lupa.LuaRuntime(unpack_returned_tuples=True)
    lua.execute(f'package.path = "{REPO}/testes/?.lua;" .. package.path')
    mock = lua.eval('(require("mock_sim"))')
    with open(os.path.join(REPO, 'coppeliasim', 'robo_tf.lua'), encoding='utf-8') as f:
        lua.execute(f.read())
    g = lua.globals()
    g.sysCall_init()
    tr = trechos(tipo)
    n = int(dur / mock.dt)
    for k in range(n):
        t = mock.t
        v, w = cmd_em(tr, t)
        if not (checar and 3.0 < t < 4.0):    # simula perda de comandos (teste do timeout)
            mock.cmd(v, w)
        g.sysCall_actuation()
        mock.fisica()
        g.sysCall_sensing()
        if checar and abs(t - 3.8) < 1e-6:
            assert abs(mock.obj[2].vel) < 1e-9, 'timeout nao parou o robo'
    g.sysCall_cleanup()
    return lua, mock, g


def main():
    saida = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else '/tmp/mock_robo')
    os.makedirs(os.path.join(saida, 'config'), exist_ok=True)
    shutil.copy(os.path.join(REPO, 'config', 'params.yaml'), os.path.join(saida, 'config'))

    # 1) checagens unitárias
    lua, mock, g = rodar(saida, 'teste_timeout', 'reta', 0, 1, 6.0, checar=True)
    print('timeout OK')
    wl, wr = g.cinematicaInversa(10.0, 0.0)          # pede 10 m/s -> deve saturar
    assert abs(wl - g.P.wMax) < 1e-9 and abs(wr - g.P.wMax) < 1e-9
    wl, wr = g.cinematicaInversa(0.3, 2.0)
    assert max(abs(wl), abs(wr)) <= g.P.wMax + 1e-9 and wr > wl
    print('saturacao OK: (0.3 m/s, 2 rad/s) ->', round(wl, 3), round(wr, 3))
    print('sinais das juntas:', g.sL, g.sR, '| L =', g.P.L)
    assert g.sL == -1 and g.sR == 1

    # 2) execuções completas (mesmos nomes do script real)
    for nome, tipo, ruido, dec, dur in [
            ('reta_ruido0_dec1', 'reta', 0, 1, 10), ('reta_ruido1_dec1', 'reta', 1, 1, 10),
            ('quadrado_ruido0_dec1', 'quadrado', 0, 1, 40), ('quadrado_ruido1_dec1', 'quadrado', 1, 1, 40),
            ('quadrado_ruido0_dec5', 'quadrado', 0, 5, 40), ('quadrado_ruido0_dec10', 'quadrado', 0, 10, 40),
            ('quadrado_ruido0_dec20', 'quadrado', 0, 20, 40)]:
        lua, mock, g = rodar(saida, nome, tipo, ruido, dec, dur)
        o = g.odo
        print(f'{nome}: odom=({o.x:.3f},{o.y:.3f},{math.degrees(o.th):.1f}) '
              f'pubs odom={len(mock.pubs["/odom"])} tf={len(mock.tf)}')


if __name__ == '__main__':
    main()
