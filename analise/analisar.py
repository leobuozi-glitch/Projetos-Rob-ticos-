#!/usr/bin/env python3
"""Análise dos experimentos: odometria x ground truth e deriva no mapa de sonares.

Uso: python3 analise/analisar.py [pasta_resultados] [pasta_relatorio]

Lê os CSVs gravados pelo script Lua do CoppeliaSim (resultados/<execucao>.csv
e resultados/paredes_<execucao>.csv) e gera:
  relatorio/figuras/*.png  e  relatorio/resultados.md (tabelas com os números)
"""
import glob
import math
import os
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def carregar(caminho):
    with open(caminho, encoding='utf-8') as f:
        meta = f.readline().lstrip('# ').strip()
        cab = f.readline().strip().split(',')
    dados = np.genfromtxt(caminho, delimiter=',', skip_header=2, invalid_raise=False)
    d = {c: dados[:, i] for i, c in enumerate(cab)}
    d['_meta'] = meta
    d['ep'] = np.hypot(d['x_odom'] - d['x_gt'], d['y_odom'] - d['y_gt'])
    d['eth'] = wrap(d['th_odom'] - d['th_gt'])
    d['dist'] = np.concatenate([[0], np.cumsum(np.hypot(np.diff(d['x_gt']), np.diff(d['y_gt'])))])
    return d


def carregar_paredes(pasta, nome):
    p = os.path.join(pasta, f'paredes_{nome}.csv')
    if not os.path.exists(p):
        return []
    a = np.genfromtxt(p, delimiter=',', skip_header=1, ndmin=2)
    return [r[1:].reshape(4, 2) for r in a if r.size == 9]


def metricas(d):
    return dict(ep_final=d['ep'][-1], ep_max=d['ep'].max(), ep_rms=math.sqrt(np.mean(d['ep'] ** 2)),
                eth_final=math.degrees(abs(d['eth'][-1])), eth_max=math.degrees(np.abs(d['eth']).max()),
                dist=d['dist'][-1])


def sonares_de(d):
    return [c[2:] for c in d if c.startswith('r_')]


def extrinsecos():
    with open(os.path.join(REPO, 'config', 'params.yaml'), encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    fonte = dict(cfg['sonares'])
    arq = os.path.join(REPO, 'config', 'extrinsecos_cena.yaml')
    if cfg['sonares'].get('extrinsecos_da_cena') and os.path.exists(arq):
        with open(arq, encoding='utf-8') as f:
            fonte.update((yaml.safe_load(f) or {}).get('sonares', {}))
    out = {}
    for n in cfg['sonares']['nomes']:
        x, y, _, _, _, yw = fonte[n]
        out[n] = (x, y, math.radians(yw))
    return out


def decomposicao_mapa(d, ext):
    """Erro de cada ponto = (cone: eixo x obstáculo real) + (deriva: pose odom x pose real)."""
    cone, deriva, total = [], [], []
    for n in sonares_de(d):
        ok = np.isfinite(d['gtx_' + n]) & np.isfinite(d['ox_' + n])
        if not ok.any():
            continue
        xs, ys, ys_yaw = ext.get(n, (0, 0, 0))
        r = d['r_' + n][ok]
        th = d['th_gt'][ok]
        # ponto no eixo do sonar usando a pose REAL (só erro do cone + ruído do sensor)
        ax = d['x_gt'][ok] + np.cos(th) * (xs + r * np.cos(ys_yaw)) - np.sin(th) * (ys + r * np.sin(ys_yaw))
        ay = d['y_gt'][ok] + np.sin(th) * (xs + r * np.cos(ys_yaw)) + np.cos(th) * (ys + r * np.sin(ys_yaw))
        gx, gy = d['gtx_' + n][ok], d['gty_' + n][ok]
        ox, oy = d['ox_' + n][ok], d['oy_' + n][ok]
        cone.append(np.hypot(ax - gx, ay - gy))
        deriva.append(np.hypot(ox - ax, oy - ay))
        total.append(np.hypot(ox - gx, oy - gy))
    if not total:
        return None
    c, dv, t = map(np.concatenate, (cone, deriva, total))
    return dict(n=t.size, cone_med=c.mean(), cone_p95=np.percentile(c, 95),
                deriva_med=dv.mean(), deriva_max=dv.max(), total_med=t.mean(), total_p95=np.percentile(t, 95))


def main():
    pasta = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(REPO, 'resultados'))
    rel = os.path.abspath(sys.argv[2] if len(sys.argv) > 2 else os.path.join(REPO, 'relatorio'))
    figs = os.path.join(rel, 'figuras')
    os.makedirs(figs, exist_ok=True)

    runs = {}
    for c in sorted(glob.glob(os.path.join(pasta, '*.csv'))):
        nome = os.path.basename(c)[:-4]
        if re.match(r'^(reta|quadrado|circulo)_ruido\d_dec\d+$', nome):
            runs[nome] = carregar(c)
    if not runs:
        sys.exit(f'Nenhum CSV de experimento em {pasta}')
    ext = extrinsecos()
    md = ['# Resultados quantitativos (gerado por analise/analisar.py)\n',
          f'Execuções: {", ".join(runs)}\n']

    # ---------------- 1) erro ao longo do tempo: reta e quadrado, com/sem ruído
    md.append('## Verificação da odometria contra o ground truth\n')
    md.append('| Execução | Distância (m) | e_pos final (m) | e_pos máx (m) | e_pos RMS (m) | e_θ final (°) | e_θ máx (°) |')
    md.append('|---|---|---|---|---|---|---|')
    imgs = []
    for traj in ('reta', 'quadrado', 'circulo'):
        casos = [(k, runs[k]) for k in (f'{traj}_ruido0_dec1', f'{traj}_ruido1_dec1') if k in runs]
        if not casos:
            continue
        fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
        for k, d in casos:
            rot = 'ruído ligado' if 'ruido1' in k else 'ruído desligado'
            ax[0].plot(d['x_gt'], d['y_gt'], 'k-', lw=2.5, alpha=.35, label=f'ground truth ({rot})')
            ax[0].plot(d['x_odom'], d['y_odom'], '--', label=f'odometria ({rot})')
            ax[1].plot(d['t'], d['ep'], label=rot)
            ax[2].plot(d['t'], np.degrees(d['eth']), label=rot)
            m = metricas(d)
            md.append(f"| {k} | {m['dist']:.2f} | {m['ep_final']:.4f} | {m['ep_max']:.4f} | {m['ep_rms']:.4f} | "
                      f"{m['eth_final']:.2f} | {m['eth_max']:.2f} |")
        ax[0].set(xlabel='x [m]', ylabel='y [m]', title=f'Trajetória ({traj}) no frame odom')
        ax[0].axis('equal')
        ax[1].set(xlabel='t [s]', ylabel='erro de posição [m]', title='Erro de posição')
        ax[2].set(xlabel='t [s]', ylabel='erro de orientação [°]', title='Erro de orientação')
        for a in ax:
            a.grid(alpha=.3)
            a.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(figs, f'erro_{traj}.png'), dpi=130)
        plt.close(fig)
        imgs.append(f'![Erro {traj}](figuras/erro_{traj}.png)\n')
    md.append('')
    md += imgs

    # ---------------- 2) influência do passo de integração
    decs = sorted((int(k.split('dec')[1]), k) for k in runs if k.startswith('quadrado_ruido0_dec'))
    if len(decs) > 1:
        md.append('## Influência do passo de integração Δt (quadrado, sem ruído)\n')
        md.append('| Decimação N | Δt (s) | e_pos final (m) | e_pos máx (m) | e_θ final (°) |')
        md.append('|---|---|---|---|---|')
        fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
        for n, k in decs:
            d = runs[k]
            dt_sim = float(re.search(r'dt=([\d.]+)', d['_meta']).group(1)) if 'dt=' in d['_meta'] else float('nan')
            m = metricas(d)
            rot = f'Δt = {n * dt_sim:.2f} s'
            ax[0].plot(d['x_odom'], d['y_odom'], label=rot)
            ax[1].plot(d['t'], d['ep'], label=rot)
            ax[2].plot(d['t'], np.degrees(d['eth']), label=rot)
            md.append(f"| {n} | {n * dt_sim:.3f} | {m['ep_final']:.4f} | {m['ep_max']:.4f} | {m['eth_final']:.2f} |")
        d0 = runs[decs[0][1]]
        ax[0].plot(d0['x_gt'], d0['y_gt'], 'k-', lw=2.5, alpha=.3, label='ground truth')
        ax[0].set(xlabel='x [m]', ylabel='y [m]', title='Odometria para diferentes Δt')
        ax[0].axis('equal')
        ax[1].set(xlabel='t [s]', ylabel='erro de posição [m]', title='Erro de posição')
        ax[2].set(xlabel='t [s]', ylabel='erro de orientação [°]', title='Erro de orientação')
        for a in ax:
            a.grid(alpha=.3)
            a.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(figs, 'influencia_dt.png'), dpi=130)
        plt.close(fig)
        md.append('')
        md.append('![Influência de Δt](figuras/influencia_dt.png)\n')

    # ---------------- 3) mapa de sonares: deriva e cone
    md.append('## Pontos dos sonares no referencial odom: cone e deriva\n')
    md.append('Erro de cada ponto decomposto em: **cone** (ponto no eixo do sonar com a pose real × ponto '
              'realmente detectado, inclui o ruído do sensor) e **deriva** (ponto com a pose da odometria × '
              'ponto no eixo com a pose real).\n')
    md.append('| Execução | Nº leituras | cone médio (m) | cone p95 (m) | deriva média (m) | deriva máx (m) | '
              'erro total médio (m) | erro total p95 (m) |')
    md.append('|---|---|---|---|---|---|---|---|')
    for traj in ('reta', 'quadrado', 'circulo'):
        casos = [(k, runs[k]) for k in (f'{traj}_ruido0_dec1', f'{traj}_ruido1_dec1') if k in runs]
        if not casos:
            continue
        fig, ax = plt.subplots(1, len(casos), figsize=(7 * len(casos), 6), squeeze=False)
        for a, (k, d) in zip(ax[0], casos):
            for poly in carregar_paredes(pasta, k):
                p = np.vstack([poly, poly[:1]])
                a.fill(p[:, 0], p[:, 1], color='0.75', zorder=0)
                a.plot(p[:, 0], p[:, 1], color='0.4', lw=.8, zorder=0)
            for n in sonares_de(d):
                a.plot(d['gtx_' + n], d['gty_' + n], '.', ms=3, color='tab:green', alpha=.6)
                a.plot(d['ox_' + n], d['oy_' + n], '.', ms=3, color='tab:red', alpha=.6)
            a.plot([], [], '.', color='tab:green', label='obstáculo real detectado (ground truth)')
            a.plot([], [], '.', color='tab:red', label='ponto estimado (odometria + eixo do sonar)')
            a.plot(d['x_gt'], d['y_gt'], 'k-', lw=1, label='trajetória real')
            a.plot(d['x_odom'], d['y_odom'], 'b--', lw=1, label='trajetória odometria')
            a.set(xlabel='x [m]', ylabel='y [m]',
                  title=f"{traj} – {'ruído ligado' if 'ruido1' in k else 'ruído desligado'}")
            xs_ = np.concatenate([d['x_gt'], d['x_odom']] + [d[c] for c in d if c[:4] in ('gtx_', 'ox_u', 'ox_f')])
            ys_ = np.concatenate([d['y_gt'], d['y_odom']] + [d[c] for c in d if c[:4] in ('gty_', 'oy_u', 'oy_f')])
            xs_, ys_ = xs_[np.isfinite(xs_)], ys_[np.isfinite(ys_)]
            a.set_aspect('equal', adjustable='datalim')
            a.set_xlim(xs_.min() - .3, xs_.max() + .3)
            a.set_ylim(ys_.min() - .3, ys_.max() + .3)
            a.grid(alpha=.3)
            a.legend(fontsize=7, loc='upper left', framealpha=.8)
            dm = decomposicao_mapa(d, ext)
            if dm:
                md.append(f"| {k} | {dm['n']} | {dm['cone_med']:.3f} | {dm['cone_p95']:.3f} | "
                          f"{dm['deriva_med']:.3f} | {dm['deriva_max']:.3f} | {dm['total_med']:.3f} | "
                          f"{dm['total_p95']:.3f} |")
        fig.tight_layout()
        fig.savefig(os.path.join(figs, f'mapa_{traj}.png'), dpi=130)
        plt.close(fig)
    md.append('')
    for traj in ('reta', 'quadrado', 'circulo'):
        if os.path.exists(os.path.join(figs, f'mapa_{traj}.png')):
            md.append(f'![Mapa {traj}](figuras/mapa_{traj}.png)\n')

    with open(os.path.join(rel, 'resultados.md'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(md) + '\n')
    print('\n'.join(md))


if __name__ == '__main__':
    main()
