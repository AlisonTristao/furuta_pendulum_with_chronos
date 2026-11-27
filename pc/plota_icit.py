"""Figuras de um ensaio real (o .mat do baixa_ensaio.py) no template das Figs. 2 e 3 do artigo ICIT 27
(qlpv_nn_furuta/analise/graficos/cenario_icit.py).

    python pc/plota_icit.py ensaios/<ensaio>.mat [--saida prefixo] [--coluna] [--t0 0] [--t1 30] [--ref_step 15]

Fig. 2: θ1, θ2 e u (a série lenta, como o controle vê: θ2 = 0 no topo); pontilhado vertical = MPC ligado. Fig. 3: tempo de cálculo do MPC por período e
QPs / iterações por período (o ensaio não tem ‖P_k‖). Saída padrão: <ensaio>_fig2.png/.pdf e _fig3.png/.pdf.
"""
import os
import re
import argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.io import loadmat

COR = '#1b2f6e'                            # a cor do Warm-start no artigo
COR2 = '#f28a1e'                           # a do Iterative

ap = argparse.ArgumentParser()
ap.add_argument('mat')
ap.add_argument('--saida', default=None)
ap.add_argument('--coluna', action='store_true', help='tamanho final de uma coluna IEEE (3,5 pol), fonte 7 pt')
ap.add_argument('--t0', type=float, default=None)
ap.add_argument('--t1', type=float, default=None)
ap.add_argument('--ref_step', type=float, default=None, help='instante [s] do degrau de referência (pontilhado)')
args = ap.parse_args()
prefixo = args.saida or os.path.splitext(args.mat)[0]

TAM = dict(fig2=(3.5, 3.2), fig3=(3.5, 2.3), fonte=7, texto=5.5, E=0.6) if args.coluna else \
      dict(fig2=(7.5, 8.5), fig3=(7.5, 6), fonte=9, texto=7, E=1.0)
E = TAM['E']
plt.rcParams.update({'axes.grid': True, 'grid.color': '#e6e5e1', 'grid.linewidth': 0.6 * E, 'font.size': TAM['fonte'],
                     'axes.linewidth': 0.8 * E, 'xtick.major.width': 0.8 * E, 'ytick.major.width': 0.8 * E,
                     'axes.titlepad': 3 if args.coluna else 6})

m = loadmat(args.mat, simplify_cells=True)
L, info = m['lenta'], m['info']
cfg = info['cfg'] if isinstance(info['cfg'], str) else '\n'.join(info['cfg'])
Ts = float(info['Ts'])
t = L['t']
t0 = t[0] if args.t0 is None else args.t0
t1 = t[-1] + Ts if args.t1 is None else args.t1
sel = (t >= t0) & (t <= t1)


def limites(nome, padrao):
    r = re.search(rf'\b{nome}=\[([-+\d.]+),([-+\d.]+)\]', cfg)
    return (float(r.group(1)), float(r.group(2))) if r else padrao


U_LIM = limites('u', (-2.5, 2.5))
TH1_LIM = limites('theta1', (-1.481, 1.481))
solver = (re.search(r'solver=(\w+)', cfg) or [None, 'MPC'])[1]
NOME = f'Experiment ({solver})'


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


# MPC ligado: 1o período com u != 0 (antes dele o firmware só aplica o impulso de abertura, com u = 0)
liga = np.flatnonzero(L['u'] != 0)
t_mpc = t[liga[0]] if len(liga) else None


def eventos(a):
    for te in (t_mpc, args.ref_step):
        if te is not None and t0 <= te <= t1:
            a.axvline(te, color='0.4', ls=':', lw=1 * E)


fig, ax = plt.subplots(3, 1, figsize=TAM['fig2'], sharex=True)
ax[0].plot(t[sel], L['theta1'][sel], color=COR, lw=1.4 * E, label=NOME)
ax[1].plot(t[sel], L['theta2'][sel], color=COR, lw=1.4 * E)
ax[2].step(t[sel], L['u'][sel], where='post', color=COR, lw=1.0 * E)
ax[0].plot(t[sel], 0 * t[sel], 'k:', lw=1.2 * E, label='Reference')
ax[0].set_title('(a) Arm angle θ1'); ax[1].set_title('(b) Pendulum angle θ2'); ax[2].set_title('(c) Control input u')
ax[0].set_ylabel('θ1 [rad]'); ax[1].set_ylabel('θ2 [rad]'); ax[2].set_ylabel('u')
for lim in TH1_LIM:
    ax[0].axhline(lim, color='0.6', ls='--', lw=1 * E)
eixo_pi(ax[0], [L['theta1'][sel], np.array(TH1_LIM)])
eixo_pi(ax[1], [L['theta2'][sel]])
ax[2].set_ylim(1.12 * U_LIM[0], 1.12 * U_LIM[1])
for lim in U_LIM:
    ax[2].axhline(lim, color='0.6', ls='--', lw=1 * E)
if t_mpc is not None and t0 <= t_mpc <= t1:
    y_txt = ax[2].get_ylim()[0] + 0.85 * np.diff(ax[2].get_ylim())[0]     # no alto do painel de u: livre
    ax[2].text(t_mpc + 0.2, y_txt, 'MPC on', fontsize=TAM['texto'])
if args.ref_step is not None and t0 <= args.ref_step <= t1:
    y_txt = ax[2].get_ylim()[0] + 0.85 * np.diff(ax[2].get_ylim())[0]
    ax[2].text(args.ref_step + 0.2, y_txt, 'Reference step', fontsize=TAM['texto'])
for a in ax:
    eventos(a)
ax[2].set_xlim(t0, t1); ax[2].set_xlabel('Time [s]')
fig.legend(*ax[0].get_legend_handles_labels(), loc='upper center', ncol=4, frameon=False,
           handlelength=1.5 if args.coluna else 2.0, borderpad=0.1 if args.coluna else 0.4)
fig.tight_layout(rect=(0, 0, 1, 0.95 if args.coluna else 0.97), pad=0.3 if args.coluna else 1.08,
                 h_pad=0.4 if args.coluna else None)
fig.savefig(prefixo + '_fig2.png', dpi=150)
fig.savefig(prefixo + '_fig2.pdf')

fig, ax = plt.subplots(2, 1, figsize=TAM['fig3'], sharex=True)
ax[0].semilogy(t[sel], L['t_calc'][sel], color=COR, lw=1.0 * E, label=NOME)
ax[0].axhline(1e3 * Ts, color='0.5', ls='--', lw=1 * E, label='Ts')
ax[0].set_title('(a) Computation time'); ax[0].set_ylabel('t_c [ms]')
ax[0].set_ylim(1, 100)
ax[1].step(t[sel], L['n_it'][sel], where='post', color=COR, lw=1.0 * E)
ax[1].set_ylabel('solver iterations', color=COR)
b = ax[1].twinx()
b.step(t[sel], L['n_qp'][sel], where='post', color=COR2, lw=1.0 * E)
b.set_ylabel('QPs per sample', color=COR2); b.grid(False)
b.set_ylim(0, max(1, L['n_qp'][sel].max()) + 0.5)
ax[1].set_title('(b) Solver effort')
for a in ax:
    eventos(a)
ax[1].set_xlim(t0, t1); ax[1].set_xlabel('Time [s]')
fig.legend(*ax[0].get_legend_handles_labels(), loc='upper center', ncol=4, frameon=False,
           handlelength=1.5 if args.coluna else 2.0, borderpad=0.1 if args.coluna else 0.4)
fig.tight_layout(rect=(0, 0, 1, 0.92 if args.coluna else 0.96), pad=0.3 if args.coluna else 1.08,
                 h_pad=0.4 if args.coluna else None)
fig.savefig(prefixo + '_fig3.png', dpi=150)
fig.savefig(prefixo + '_fig3.pdf')

tc = L['t_calc'][sel]
print(f'{NOME}: t_c médio {tc.mean():.2f} ms, máx {tc.max():.2f} ms, estouros {int(L["estouros"][sel].max())}, '
      f'QPs/amostra {L["n_qp"][sel].mean():.2f}, MPC ligado em {t_mpc if t_mpc is None else round(float(t_mpc), 2)} s')
print(prefixo + '_fig2.png', prefixo + '_fig3.png')
