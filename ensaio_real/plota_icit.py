"""Figuras de ensaios reais (o .mat do baixa_ensaio.py) no template das Figs. 2 e 3 do artigo ICIT 27
(qlpv_nn_furuta/analise/graficos/cenario_icit.py). Com vários ensaios, as curvas ficam sobrepostas.

    python pc/plota_icit.py ensaios/<a>.mat [ensaios/<b>.mat ...] [--rotulos A B] [--saida prefixo] [--coluna]
                            [--t0 0] [--t1 30] [--ref_step 15]

Legenda: com um ensaio, "Experiment (<solver>)"; com vários, os parâmetros da linha mpc: do ini que mudam entre eles (ex.: Rdu=1200,
Rdu=1000); --rotulos troca por textos dados. Fig. 2: θ1, θ2 e u (a série lenta, como o controle vê: θ2 = 0 no topo).
Fig. 3: tempo de cálculo do MPC e QPs por período (o ensaio não tem ‖P_k‖; as iterações do solver são 10 por QP).
Pontilhados verticais: o MPC ligando (1o u != 0; antes só há o impulso de abertura) e --ref_step, onde a referência
de θ1 vai de 0 a --ref_graus (45° por padrão). Limites de θ1 e u em vermelho tracejado.
Saída padrão: <1o ensaio>_fig2/_fig3 (.png e .pdf), com _comp no nome quando há mais de um.
"""
import os
import re
import argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.io import loadmat

CORES = ['#1b2f6e', '#f28a1e', '#3a9a3a', '#8e3bb0', '#c2185b']   # as do artigo (Warm, Iterative, Taylor, RTI, SQP)
COR_LIM = '#d62728'                                                # limites (θ1 e u)
LW_X, LW_U = 0.9, 0.7                                              # espessura das curvas (estados, u e t_c)

ap = argparse.ArgumentParser()
ap.add_argument('mats', nargs='+')
ap.add_argument('--rotulos', nargs='+', default=None)
ap.add_argument('--saida', default=None)
ap.add_argument('--coluna', action='store_true', help='tamanho final de uma coluna IEEE (3,5 pol), fonte 7 pt')
ap.add_argument('--t0', type=float, default=None)
ap.add_argument('--t1', type=float, default=None)
ap.add_argument('--ref_step', type=float, default=None, help='instante [s] do degrau na referência de θ1 (pontilhado)')
ap.add_argument('--ref_graus', type=float, default=45.0, help='valor da referência de θ1 depois do degrau [graus]')
args = ap.parse_args()
prefixo = args.saida or os.path.splitext(args.mats[0])[0] + ('_comp' if len(args.mats) > 1 else '')

TAM = dict(fig2=(3.5, 3.2), fig3=(3.5, 2.3), fonte=7, texto=5.5, E=0.6) if args.coluna else \
      dict(fig2=(7.5, 8.5), fig3=(7.5, 6), fonte=9, texto=7, E=1.0)
E = TAM['E']
plt.rcParams.update({'axes.grid': True, 'grid.color': '#e6e5e1', 'grid.linewidth': 0.6 * E, 'font.size': TAM['fonte'],
                     'axes.linewidth': 0.8 * E, 'xtick.major.width': 0.8 * E, 'ytick.major.width': 0.8 * E,
                     'axes.titlepad': 3 if args.coluna else 6})


def le(arq):
    m = loadmat(arq, simplify_cells=True)
    info = m['info']
    cfg = info['cfg'] if isinstance(info['cfg'], str) else '\n'.join(info['cfg'])
    L = m['lenta']
    liga = np.flatnonzero(L['u'] != 0)
    return dict(L=L, cfg=cfg, Ts=float(info['Ts']), t=L['t'], t_mpc=L['t'][liga[0]] if len(liga) else None,
                par=dict(re.findall(r'(\w+)=(\S+)', next((l for l in cfg.splitlines() if l.startswith('mpc:')), cfg))))


D = [le(a) for a in args.mats]
d0 = D[0]
if args.rotulos:
    ROT = args.rotulos
elif len(D) == 1:
    ROT = [f"Experiment ({d0['par'].get('solver', 'MPC')})"]
else:
    difere = [k for k in d0['par'] if len({d['par'].get(k) for d in D}) > 1]
    ROT = [', '.join(f"{k}={d['par'].get(k)}" for k in difere) or os.path.basename(a) for d, a in zip(D, args.mats)]
Ts = d0['Ts']
t0 = min(d['t'][0] for d in D) if args.t0 is None else args.t0
t1 = max(d['t'][-1] for d in D) + Ts if args.t1 is None else args.t1
for d in D:
    d['sel'] = (d['t'] >= t0) & (d['t'] <= t1)


def limites(nome, padrao):
    r = re.search(rf'\b{nome}=\[([-+\d.]+),([-+\d.]+)\]', d0['cfg'])
    return (float(r.group(1)), float(r.group(2))) if r else padrao


U_LIM = limites('u', (-2.5, 2.5))
TH1_LIM = limites('theta1', (-1.481, 1.481))
t_mpc = d0['t_mpc']


def rotulo_pi(n):
    if n == 0:
        return '0'
    s = '−' if n < 0 else ''
    n = abs(n)
    return s + ('π' if n == 2 else f'{n // 2}π' if n % 2 == 0 else ('π/2' if n == 1 else f'{n}π/2'))


def eixo_pi(a, sinais):
    v = np.concatenate([np.ravel(x) for x in sinais])
    folga = 0.05 * (v.max() - v.min())
    a.set_ylim(v.min() - folga, v.max() + folga)
    n = np.arange(np.ceil((v.min() - folga) / (np.pi / 2)), np.floor((v.max() + folga) / (np.pi / 2)) + 1).astype(int)
    a.set_yticks(n * np.pi / 2, [rotulo_pi(k) for k in n])


def eventos(a):
    for te in (t_mpc, args.ref_step):
        if te is not None and t0 <= te <= t1:
            a.axvline(te, color='0.4', ls=':', lw=1 * E)


def ncol_leg(a):
    # uma linha até 5 itens (3 na largura de coluna, senão a legenda sai cortada); acima disso, duas linhas
    n = len(a.get_legend_handles_labels()[0])
    return n if n <= (3 if args.coluna else 5) else int(np.ceil(n / 2))


def folga_leg(a):
    # espaço a mais no topo quando a legenda tem duas linhas
    n = len(a.get_legend_handles_labels()[0])
    return 0 if ncol_leg(a) >= n else (0.035 if args.coluna else 0.025)


def serie(d, nome):
    return d['t'][d['sel']], d['L'][nome][d['sel']]


fig, ax = plt.subplots(3, 1, figsize=TAM['fig2'], sharex=True)
for i, (d, rot) in enumerate(zip(D, ROT)):
    c = CORES[i % len(CORES)]
    ax[0].plot(*serie(d, 'theta1'), color=c, lw=LW_X * E, label=rot)
    ax[1].plot(*serie(d, 'theta2'), color=c, lw=LW_X * E)
    ax[2].step(*serie(d, 'u'), where='post', color=c, lw=LW_U * E)
if args.ref_step is not None:                  # 0 até o degrau, depois --ref_graus
    ref_t = [t0, args.ref_step, args.ref_step, t1]
    ref_v = [0, 0, np.radians(args.ref_graus), np.radians(args.ref_graus)]
else:
    ref_t, ref_v = [t0, t1], [0, 0]
ax[0].plot(ref_t, ref_v, 'k:', lw=1.2 * E, label='Reference')
ax[0].set_title('(a) Arm angle θ1'); ax[1].set_title('(b) Pendulum angle θ2'); ax[2].set_title('(c) Control input u')
ax[0].set_ylabel('θ1 [rad]'); ax[1].set_ylabel('θ2 [rad]'); ax[2].set_ylabel('u')
for i, lim in enumerate(TH1_LIM):
    ax[0].axhline(lim, color=COR_LIM, ls='--', lw=1 * E, label='Upper/lower limits' if i == 0 else None)
eixo_pi(ax[0], [serie(d, 'theta1')[1] for d in D] + [np.array(TH1_LIM), np.array(ref_v)])
eixo_pi(ax[1], [serie(d, 'theta2')[1] for d in D])
ax[2].set_ylim(1.12 * U_LIM[0], 1.12 * U_LIM[1])
for lim in U_LIM:
    ax[2].axhline(lim, color=COR_LIM, ls='--', lw=1 * E)
y_txt = ax[0].get_ylim()[0] + 0.84 * np.diff(ax[0].get_ylim())[0]     # no alto do 1o painel, abaixo do limite
for te, txt in ((t_mpc, 'MPC on'), (args.ref_step, 'θ1 step')):
    if te is not None and t0 <= te <= t1:
        ax[0].text(te + 0.35, y_txt, txt, fontsize=TAM['texto'])
for a in ax:
    eventos(a)
ax[2].set_xlim(t0, t1); ax[2].set_xlabel('Time [s]')
fig.legend(*ax[0].get_legend_handles_labels(), loc='upper center', ncol=ncol_leg(ax[0]), frameon=False,
           handlelength=1.5 if args.coluna else 2.0, borderpad=0.1 if args.coluna else 0.4)
fig.tight_layout(rect=(0, 0, 1, (0.95 if args.coluna else 0.97) - folga_leg(ax[0])), pad=0.3 if args.coluna else 1.08,
                 h_pad=0.4 if args.coluna else None)
fig.savefig(prefixo + '_fig2.png', dpi=150)
fig.savefig(prefixo + '_fig2.pdf')

fig, ax = plt.subplots(2, 1, figsize=TAM['fig3'], sharex=True)
for i, (d, rot) in enumerate(zip(D, ROT)):
    c = CORES[i % len(CORES)]
    ax[0].semilogy(*serie(d, 't_calc'), color=c, lw=LW_U * E, label=rot)
    ax[1].step(*serie(d, 'n_qp'), where='post', color=c, lw=LW_U * E)
ax[0].axhline(1e3 * Ts, color='0.5', ls='--', lw=1 * E, label='Ts')
ax[0].set_title('(a) Computation time'); ax[0].set_ylabel('t_c [ms]')
ax[0].set_ylim(1, 100)
ax[1].set_title('(b) QPs per sample'); ax[1].set_ylabel('QPs')
ax[1].set_ylim(0, max(serie(d, 'n_qp')[1].max() for d in D) + 0.5)
for a in ax:
    eventos(a)
ax[1].set_xlim(t0, t1); ax[1].set_xlabel('Time [s]')
fig.legend(*ax[0].get_legend_handles_labels(), loc='upper center', ncol=ncol_leg(ax[0]), frameon=False,
           handlelength=1.5 if args.coluna else 2.0, borderpad=0.1 if args.coluna else 0.4)
fig.tight_layout(rect=(0, 0, 1, (0.92 if args.coluna else 0.96) - folga_leg(ax[0])), pad=0.3 if args.coluna else 1.08,
                 h_pad=0.4 if args.coluna else None)
fig.savefig(prefixo + '_fig3.png', dpi=150)
fig.savefig(prefixo + '_fig3.pdf')

for d, rot in zip(D, ROT):
    L, s = d['L'], d['sel']
    print(f'{rot}: t_c médio {L["t_calc"][s].mean():.2f} ms, máx {L["t_calc"][s].max():.2f} ms, '
          f'estouros {int(L["estouros"][s].max())}, QPs/amostra {L["n_qp"][s].mean():.2f}, '
          f'MPC ligado em {d["t_mpc"] if d["t_mpc"] is None else round(float(d["t_mpc"]), 2)} s')
print(prefixo + '_fig2.png', prefixo + '_fig3.png')
