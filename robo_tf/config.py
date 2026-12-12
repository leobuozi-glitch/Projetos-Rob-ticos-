"""Leitura do arquivo de configuração compartilhado com o script Lua."""
import math
import os

import numpy as np
import yaml


def caminho_padrao():
    """config/params.yaml do repositório (ROBO_TF_DIR) ou do pacote instalado."""
    repo = os.environ.get('ROBO_TF_DIR')
    if repo and os.path.exists(os.path.join(repo, 'config', 'params.yaml')):
        return os.path.join(repo, 'config', 'params.yaml')
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('robo_tf'), 'config', 'params.yaml')
    except Exception:  # fora do ROS (ex.: scripts de análise)
        return os.path.join(os.path.dirname(__file__), '..', 'config', 'params.yaml')


def carregar(caminho=None):
    with open(caminho or caminho_padrao(), 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def rot_rpy(roll, pitch, yaw):
    """R = Rz(yaw) Ry(pitch) Rx(roll) (ângulos em rad)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rz @ ry @ rx


def quat_rpy(roll, pitch, yaw):
    """Quaternion (x, y, z, w) de roll-pitch-yaw (rad)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def arquivo_extrinsecos_cena(caminho_config):
    """config/extrinsecos_cena.yaml (gerado pelo Lua) ao lado do params.yaml real."""
    return os.path.join(os.path.dirname(os.path.realpath(caminho_config)), 'extrinsecos_cena.yaml')


def extrinsecos(cfg, caminho_config=None):
    """{nome: (x, y, z, roll, pitch, yaw[rad])} dos sonares.

    Se sonares.extrinsecos_da_cena for true e o arquivo gerado pelo CoppeliaSim
    existir, usa os valores medidos na cena; senão usa os do params.yaml.
    """
    s = cfg['sonares']
    fonte = dict(s)
    if s.get('extrinsecos_da_cena') and caminho_config:
        arq = arquivo_extrinsecos_cena(caminho_config)
        if os.path.exists(arq):
            with open(arq, encoding='utf-8') as f:
                fonte.update((yaml.safe_load(f) or {}).get('sonares', {}))
    out = {}
    for nome in s['nomes']:
        x, y, z, r, p, yw = fonte[nome]
        out[nome] = (x, y, z, math.radians(r), math.radians(p), math.radians(yw))
    return out


def matriz_homogenea(x, y, z, roll, pitch, yaw):
    T = np.eye(4)
    T[:3, :3] = rot_rpy(roll, pitch, yaw)
    T[:3, 3] = (x, y, z)
    return T
