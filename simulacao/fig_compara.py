"""Figuras da comparação CHRONOS x acados (simulação) no template das Figs. 2 e 3 do artigo ICIT 27
(ensaio_real/plota_icit.py). Lê os CSVs que o compara.py deixa em resultados/csv/.

    python fig_compara.py [--semente 1] [--t1 8] [--coluna]

Saída em resultados/: compara_fig2 (θ1, θ2, u de uma semente, os dois solvers sobrepostos), compara_fig3 (tempo de
cálculo por passo) e compara_swingup (tempo de swing-up de cada semente). .png e .pdf.
"""
import argparse, glob, os, re, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, '..', 'ensaio_real'))
import graficos as G  # noqa: E402

CORES = ['#1b2f6e', '#f28a1e']          # as do artigo
COR_LIM = '#d62728'
LW_X, LW_U = 0.9, 0.7
SOLVERS = [('CHRONOS', 'sim'), ('acados', 'sim_acados_N40')]
U_LIM, TH1_LIM, TS = (-2.5, 2.5), (-1.46, 1.46), 0.02

ap = argparse.ArgumentParser()
ap.add_argument('--semente', default='1', help='número, ou "melhor": a de menor tempo de swing-up de cada solver')
ap.add_argument('--t1', type=float, default=8.0)
ap.add_argument('--coluna', action='store_true', help='uma coluna IEEE (3,5 pol), fonte 7 pt')
args = ap.parse_args()
TAM = dict(fig2=(3.5, 3.2), fig3=(3.5, 1.6), fig4=(3.5, 1.8), fonte=7, E=0.6) if args.coluna else \
      dict(fig2=(7.5, 8.5), fig3=(7.5, 3.2), fig4=(7.5, 3.6), fonte=9, E=1.0)
E = TAM['E']
plt.rcParams.update({'axes.grid': True, 'grid.color': '#e6e5e1', 'grid.linewidth': 0.6 * E, 'font.size': TAM['fonte'],
                     'axes.linewidth': 0.8 * E, 'xtick.major.width': 0.8 * E, 'ytick.major.width': 0.8 * E})
CSV, OUT = os.path.join(AQUI, 'resultados', 'csv'), os.path.join(AQUI, 'resultados')


def rotulo_pi(n):
    if n == 0:
        return '0'
    s, n = ('−' if n < 0 else ''), abs(n)
    return s + ('π' if n == 2 else f'{n // 2}π' if n % 2 == 0 else ('π/2' if n == 1 else f'{n}π/2'))


def eixo_pi(a, v):
    v = np.concatenate([np.ravel(x) for x in v])
    n = np.arange(np.ceil((v.min() - .3) / (np.pi / 2)), np.floor((v.max() + .3) / (np.pi / 2)) + 1).astype(int)
    a.set_yticks(n * np.pi / 2, [rotulo_pi(k) for k in n])


def salva(fig, nome):
    fig.savefig(os.path.join(OUT, nome + '.png'), dpi=150); fig.savefig(os.path.join(OUT, nome + '.pdf'))


# ---- Fig. 2: uma semente, os dois solvers
def melhor(arq):
    best = (np.inf, None)
    for f in glob.glob(os.path.join(CSV, f'{arq}_[0-9]*.csv')):
        M = G.metricas(G.le(f))
        if M and not np.isnan(M['captura']) and M['captura'] < best[0]:
            best = (M['captura'], int(re.search(r'_(\d+)\.csv$', f).group(1)))
    return best[1]


SEM = [melhor(arq) if args.semente == 'melhor' else int(args.semente) for _, arq in SOLVERS]
D = [G.le(os.path.join(CSV, f'{arq}_{k}.csv')) for (_, arq), k in zip(SOLVERS, SEM)]
print('sementes da fig2:', dict(zip([r for r, _ in SOLVERS], SEM)))
fig, ax = plt.subplots(3, 1, figsize=TAM['fig2'], sharex=True)
for d, (rot, _), c in zip(D, SOLVERS, CORES):
    s = d['t'] <= args.t1
    th2 = np.unwrap(d['theta2'][s]); th2 -= 2 * np.pi * np.round(th2[-1] / (2 * np.pi))   # 0 no topo no fim
    ax[0].plot(d['t'][s], d['theta1'][s], color=c, lw=LW_X * E, label=rot if args.semente != 'melhor' else f'{rot} (best seed)')
    ax[1].plot(d['t'][s], th2, color=c, lw=LW_X * E)
    ax[2].step(d['t'][s], d['u'][s], where='post', color=c, lw=LW_U * E)
ax[0].plot([0, args.t1], [0, 0], 'k:', lw=1.2 * E, label='Reference')
for i, lim in enumerate(TH1_LIM):
    ax[0].axhline(lim, color=COR_LIM, ls='--', lw=1 * E, label='Upper/lower limits' if i == 0 else None)
for lim in U_LIM:
    ax[2].axhline(lim, color=COR_LIM, ls='--', lw=1 * E)
ax[0].set_title('(a) Arm angle θ1'); ax[1].set_title('(b) Pendulum angle θ2'); ax[2].set_title('(c) Control input u')
ax[0].set_ylabel('θ1 [rad]'); ax[1].set_ylabel('θ2 [rad]'); ax[2].set_ylabel('u')
eixo_pi(ax[0], [d['theta1'] for d in D] + [np.array(TH1_LIM)])
eixo_pi(ax[1], [ax[1].lines[i].get_ydata() for i in range(len(D))])
ax[2].set_ylim(1.12 * U_LIM[0], 1.12 * U_LIM[1])
ax[2].set_xlim(0, args.t1); ax[2].set_xlabel('Time [s]')
fig.legend(*ax[0].get_legend_handles_labels(), loc='upper center', ncol=4, frameon=False)
fig.tight_layout(rect=(0, 0, 1, 0.95 if args.coluna else 0.97))
salva(fig, 'compara_fig2')

# ---- Fig. 3: tempo de cálculo e iterações por passo. As sementes da fig2 são rodadas de novo, uma por vez: no
# compara.py elas rodam em paralelo e disputam a CPU, o que infla o t_c
import compara as CMP  # noqa: E402
SOLV_CMP = list(CMP.SOLVERS.values())
D3 = []
for (exe, extra), k in zip(SOLV_CMP, SEM):
    CMP.roda(exe, extra, k, 15, CSV + '_serial') if os.path.isdir(CSV + '_serial') else (os.makedirs(CSV + '_serial'), CMP.roda(exe, extra, k, 15, CSV + '_serial'))
    D3.append(G.le(os.path.join(CSV + '_serial', f'{exe[:-4]}_{k}.csv')))
fig, ax = plt.subplots(3, 1, figsize=(TAM['fig3'][0], TAM['fig3'][1] * 2.4), sharex=True)
for d, (rot, _), c in zip(D3, SOLVERS, CORES):
    s = d['t'] <= args.t1
    ax[0].semilogy(d['t'][s], d['t_calc_ms'][s], color=c, lw=LW_U * E, label=rot)
    ax[1].step(d['t'][s], d['n_qp'][s], where='post', color=c, lw=LW_U * E)
    ax[2].step(d['t'][s], d['n_it'][s], where='post', color=c, lw=LW_U * E)
    print(f"{rot}: t_c médio {d['t_calc_ms'].mean():.2f} ms, máx {d['t_calc_ms'].max():.2f} ms, acima de Ts "
          f"{100 * (d['t_calc_ms'] > 1e3 * TS).mean():.1f}% | iterações externas méd {d['n_qp'].mean():.2f} | "
          f"internas méd {d['n_it'].mean():.1f}, máx {d['n_it'].max():.0f}")
ax[0].axhline(1e3 * TS, color='0.5', ls='--', lw=1 * E, label='Ts')
ax[0].set_title('(a) Computation time'); ax[0].set_ylabel('t_c [ms]')
ax[1].set_title('(b) Outer iterations per sample (CHRONOS: ρ loop, acados: SQP)'); ax[1].set_ylabel('iterations')
ax[2].set_title('(c) Inner iterations per sample (CHRONOS: interior point, acados: HPIPM)'); ax[2].set_ylabel('iterations')
ax[1].set_ylim(0, max(d['n_qp'].max() for d in D3) + 0.5)
ax[2].set_xlim(0, args.t1); ax[2].set_xlabel('Time [s]')
fig.legend(*ax[0].get_legend_handles_labels(), loc='upper center', ncol=3, frameon=False)
fig.tight_layout(rect=(0, 0, 1, 0.95 if args.coluna else 0.96))
salva(fig, 'compara_fig3')

# ---- Fig. 4: tempo de swing-up por semente (1º trecho de >= 1 s com |θ2| < 0,35 rad)
fig, a = plt.subplots(1, 1, figsize=TAM['fig4'])
print('tempo de swing-up [s] (captura):')
for j, ((rot, arq), c) in enumerate(zip(SOLVERS, CORES)):
    sem = sorted(int(re.search(r'_(\d+)\.csv$', f).group(1)) for f in glob.glob(os.path.join(CSV, f'{arq}_[0-9]*.csv')))
    caps = []
    for k in sem:
        M = G.metricas(G.le(os.path.join(CSV, f'{arq}_{k}.csv')))
        caps.append(np.nan if M is None else M['captura'])
    caps = np.array(caps); ok = ~np.isnan(caps)
    x = j + 0.12 * (np.random.default_rng(0).random(len(caps)) - 0.5)
    a.plot(x[ok], caps[ok], 'o', color=c, ms=4 * E, alpha=0.8)
    if ok.any():
        a.plot([j - 0.25, j + 0.25], [np.median(caps[ok])] * 2, color=c, lw=2 * E)
    nf = (~ok).sum()
    a.text(j, 0.02, f'failed {nf}/{len(caps)}' if nf else f'{len(caps)}/{len(caps)} up', transform=a.get_xaxis_transform(),
           ha='center', fontsize=TAM['fonte'] - 1, color=COR_LIM if nf else '0.3')
    print(f'  {rot}: mediana {np.nanmedian(caps):.2f}, faixa {np.nanmin(caps):.2f}-{np.nanmax(caps):.2f}, falhas {nf}/{len(caps)}')
a.set_xticks(range(len(SOLVERS)), [r for r, _ in SOLVERS]); a.set_xlim(-0.6, len(SOLVERS) - 0.4)
a.set_ylabel('Swing-up time [s]'); a.set_title('Swing-up time per seed (line: median)'); a.set_ylim(bottom=0)
fig.tight_layout()
salva(fig, 'compara_swingup')
print('figuras em', OUT)
