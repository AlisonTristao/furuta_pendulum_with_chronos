"""Refaz as figuras de gráficos do artigo CHRONOS (LPVS27) num padrão único.

Fontes dos dados:
  - Simulação e validação (figs. 4 a 8): curvas extraídas dos PDFs vetoriais originais (extrair.py),
    em dados/<figura>.mat (+ .json com eixos, ticks e erro de calibração).
  - Ensaios reais (figs. 9 e 10): .mat brutos da campanha de 14/12/2026 (ensaios/campanha/2026-12-14),
    mesma escolha de rodada do make_experiment_figures.m (subida mais perto da mediana).

    python figuras_artigo.py   ->  out/<figura>.pdf (vetorial) e out/<figura>.png (prévia)
"""
import os, csv
import numpy as np
import matplotlib
matplotlib.use('agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from scipy.io import loadmat

AQUI = os.path.dirname(os.path.abspath(__file__))
DADOS = os.environ.get('FIG_DADOS', os.path.join(AQUI, 'dados'))   # outra pasta de dados (ex.: simulação refeita)
OUT = os.environ.get('FIG_OUT', os.path.join(AQUI, 'out'))
# campanha da Seç. 5 refeita em 14/12/2026 (ensaio_real/campanha/run_campaign.py, J2/mu2 do furuta -ident de 14/12)
EXP = os.environ.get('FURUTA_EXP', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ensaios', 'campanha', '2026-12-14'))
os.makedirs(OUT, exist_ok=True)

# ---------------- padrão único ----------------
W = 3.4                      # largura [in] ~ \columnwidth do ifacconf (84 mm); entra em escala ~1:1
FS, FS_TICK, FS_LEG = 8, 7.5, 7
plt.rcParams.update({
    'text.usetex': True, 'font.family': 'serif', 'font.size': FS,
    'text.latex.preamble': r'\usepackage{amsmath}',
    'axes.labelsize': FS, 'axes.titlesize': FS, 'xtick.labelsize': FS_TICK, 'ytick.labelsize': FS_TICK,
    'legend.fontsize': FS_LEG, 'legend.frameon': False, 'legend.handlelength': 2.2,
    'legend.columnspacing': 0.7, 'legend.handletextpad': 0.5, 'legend.borderaxespad': 0.2,
    'axes.linewidth': 0.5, 'axes.edgecolor': '#212121', 'axes.grid': True, 'axes.axisbelow': True,
    'grid.color': '#dedede', 'grid.linewidth': 0.5, 'grid.linestyle': '-',
    'xtick.direction': 'in', 'ytick.direction': 'in', 'xtick.top': True, 'ytick.right': True,
    'xtick.major.size': 2.5, 'ytick.major.size': 2.5, 'xtick.major.width': 0.5, 'ytick.major.width': 0.5,
    'xtick.minor.size': 1.5, 'ytick.minor.size': 1.5, 'xtick.minor.width': 0.4, 'ytick.minor.width': 0.4,
    'axes.titlepad': 3, 'savefig.pad_inches': 0.02,
})
LW_X, LW_U, LW_TC, LW_CDF = 0.9, 0.7, 0.7, 0.9
REF = dict(color='k', ls=(0, (1, 2)), lw=0.9, zorder=5)      # referência: pontilhada preta, por cima
TS = dict(color='#4d4d4d', ls=(0, (1, 2)), lw=0.7, zorder=1)   # linha do Ts
DASH = (0, (6, 3))   # tracejado longo (acados, P̂)
DOT = (0, (1, 1.6))  # pontilhado (CHRONOS N6 no PC)
TS_MS = 20.0


def estilo(d):
    d = (d or '').replace(' ', '')
    if d.startswith('[6'):
        return DASH
    if d.startswith('[.6'):
        return DOT
    return '-'


def curvas(nome):
    m = loadmat(os.path.join(DADOS, nome + '.mat'), simplify_cells=True)
    cs = [m[k] for k in sorted(k for k in m if k.startswith('c'))]
    for c in cs:
        c['axes'] = int(c['axes']) - 1
        c['color'] = tuple(np.atleast_1d(c['color']).tolist())
        c['label'] = str(c['label']) if not isinstance(c['label'], np.ndarray) else ''
    return cs


def pi_ticks(ax, ks):
    lab = {0: r'$0$', 1: r'$\pi$', -1: r'$-\pi$'}
    ax.set_yticks([k * np.pi for k in ks])
    ax.set_yticklabels([lab.get(k, rf'${k}\pi$') for k in ks])


def log_ticks(axis):
    axis.set_major_locator(matplotlib.ticker.FixedLocator([0.1, 1, 10]))
    axis.set_major_formatter(matplotlib.ticker.FixedFormatter(['0.1', '1', '10']))
    axis.set_minor_locator(matplotlib.ticker.LogLocator(subs=np.arange(2, 10)))
    axis.set_minor_formatter(matplotlib.ticker.NullFormatter())


def painel(ax, titulo):
    ax.set_title(titulo)
    for eixo, esc in ((ax.xaxis, ax.get_xscale()), (ax.yaxis, ax.get_yscale())):
        if esc == 'linear':   # 0, -0.5, 1500 (sem ".0"), mesmo formato em todas as figuras
            eixo.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f'${v:g}$'))
    ax.grid(True, which='major')
    ax.grid(True, which='minor', color='#efefef', lw=0.4)


def legenda_topo(ax, handles, labels, ncol):
    """Legenda acima do painel de cima, logo acima do título, fora das curvas."""
    fig = ax.figure
    tr = matplotlib.transforms.blended_transform_factory(
        fig.transFigure, matplotlib.transforms.offset_copy(ax.transAxes, fig=fig, y=12, units='points'))
    ax.legend(handles, labels, loc='lower center', ncol=ncol, bbox_to_anchor=(0.5, 1.0), bbox_transform=tr)


def salvar(fig, nome):
    """Largura fixa W (mesma escala de fonte em todas no artigo); altura justa ao conteúdo."""
    fig.canvas.draw()
    tb = fig.get_tightbbox(fig.canvas.get_renderer())
    if tb.x0 < -0.01 or tb.x1 > W + 0.01:
        print(f'  AVISO {nome}: conteúdo sai da largura ({tb.x0:.2f}..{tb.x1:.2f} in)')
    bb = matplotlib.transforms.Bbox.from_extents(0, tb.y0 - 0.02, W, tb.y1 + 0.02)
    fig.savefig(os.path.join(OUT, nome + '.pdf'), bbox_inches=bb)
    fig.savefig(os.path.join(OUT, nome + '.png'), dpi=220, bbox_inches=bb)
    plt.close(fig)
    print('ok', nome)


def plot_c(ax, c, lw, **kw):
    return ax.plot(c['x'], c['y'], color=c['color'], ls=estilo(c['dashes']), lw=lw, **kw)[0]


# ---------------- figuras de estados (sim. e ensaio) ----------------
def series_sim(nome):
    cs = curvas(nome)
    labs = []
    for c in cs:
        if c['label'] and c['label'] not in labs and not c['label'].startswith('Reference'):
            labs.append(c['label'])
    out = []
    for lab in labs:
        g = {c['axes']: c for c in cs if c['label'] == lab}
        out.append((lab, g[0]['color'], estilo(g[0]['dashes']), g[0]['x'], g[0]['y'],
                    (g[1]['x'], g[1]['y']), (g[2]['x'], g[2]['y'])))
    ref = [c for c in cs if c['label'].startswith('Reference') and c['axes'] == 0][0]
    return out, ref


def th2_eixo(x2s):
    """Eixo do θ2: de -π a π; se alguma curva passa disso, abre até o múltiplo de π seguinte."""
    v = np.concatenate([np.asarray(x, float).ravel() for x in x2s])
    v = v[np.isfinite(v)]
    lo = min(-1, int(np.floor(v.min() / np.pi + 0.1))); hi = max(1, int(np.ceil(v.max() / np.pi - 0.1)))
    ticks = list(range(lo, hi + 1))
    if len(ticks) > 5:
        ticks = [k for k in ticks if k % 2 == 0 or k == lo]
    folga = 0.1 * np.pi
    return ticks, (min(lo * np.pi, v.min()) - folga, max(hi * np.pi, v.max()) + folga)


def fig_estados_xy(nome, series, ref, ncol, ref_label='Reference', tfim=15.0):
    fig, ax = plt.subplots(3, 1, figsize=(W, 3.0), sharex=True,
                           gridspec_kw=dict(hspace=0.42, top=0.95, bottom=0.11, left=0.135, right=0.95))
    hs = []
    for lab, cor, ls, (t1, x1), (t2, x2), (tu, u) in series:
        h = ax[0].plot(t1, x1, color=cor, ls=ls, lw=LW_X)[0]
        ax[1].plot(t2, x2, color=cor, ls=ls, lw=LW_X)
        ax[2].plot(tu, u, color=cor, ls=ls, lw=LW_U)
        hs.append((h, lab))
    hr = ax[0].plot(ref[0], ref[1], **REF)[0]
    ax[1].axhline(0.0, **REF)
    hs.append((hr, ref_label))
    ax[0].set_ylabel(r'$\theta_1$ [rad]')
    ax[1].set_ylabel(r'$\theta_2$ [rad]')
    ax[2].set_ylabel(r'$u$ [N\,m]')
    ax[2].set_xlabel('Time [s]')
    for a, tt in zip(ax, ('(a) Arm angular position', '(b) Pendulum angular position', '(c) Virtual torque')):
        painel(a, tt)
    ax[0].set_ylim(-2, 2); ax[0].set_yticks([-2, 0, 2])
    th2_ticks, th2_lim = th2_eixo([x2 for _, _, _, _, (_, x2), _ in series])
    pi_ticks(ax[1], th2_ticks); ax[1].set_ylim(*th2_lim)
    ax[2].set_ylim(-2.75, 2.75); ax[2].set_yticks([-2, 0, 2])
    ax[2].set_xlim(0, tfim); ax[2].set_xticks(np.arange(0, tfim + 0.1, 2))
    fig.align_ylabels(ax)
    legenda_topo(ax[0], [h for h, _ in hs], [l for _, l in hs], ncol)
    salvar(fig, nome)


# ---------------- figuras de tempo de cálculo ----------------
def fig_tempo(nome, serie_a, cdf_b, titulo_b, ncol, ymax_a=30):
    """serie_a: (rótulo, cor, estilo, t, tc); cdf_b: (cor, estilo, x, F)."""
    fig, ax = plt.subplots(2, 1, figsize=(W, 2.5),
                           gridspec_kw=dict(hspace=0.65, top=0.95, bottom=0.13, left=0.135, right=0.95))
    hs = []
    for lab, cor, ls, t, tc in serie_a:
        hs.append((ax[0].plot(t, tc, color=cor, ls=ls, lw=LW_TC)[0], lab))
    a = ax[0]
    a.set_yscale('log'); a.set_ylim(0.1, ymax_a); log_ticks(a.yaxis)
    a.set_xlim(0, 15); a.set_xticks(np.arange(0, 15.1, 2))
    a.set_xlabel('Time [s]'); a.set_ylabel(r'$t_c$ [ms]')
    painel(a, r'(a) Computational time per sample')
    if ymax_a > TS_MS:
        a.axhline(TS_MS, **TS)
        a.text(1.012, TS_MS, r'$T_s$', ha='left', va='center', fontsize=FS_LEG,
               transform=matplotlib.transforms.blended_transform_factory(a.transAxes, a.transData))
    # (b) com t_c no eixo y, como em (a) (15/12/2026): curva de quantis, fração das amostras no x
    b = ax[1]
    for cor, ls, x, F in cdf_b:
        b.plot(F, x, color=cor, ls=ls, lw=LW_CDF)
    b.set_yscale('log'); b.set_ylim(0.1, ymax_a); log_ticks(b.yaxis)
    b.set_xlim(0, 1.0); b.set_xticks([0, 0.25, 0.5, 0.75, 1]); b.set_xticklabels(['0', '0.25', '0.5', '0.75', '1'])
    if ymax_a > TS_MS:
        b.axhline(TS_MS, **TS)
        b.text(1.012, TS_MS, r'$T_s$', ha='left', va='center', fontsize=FS_LEG,
               transform=matplotlib.transforms.blended_transform_factory(b.transAxes, b.transData))
    b.set_xlabel('Fraction of samples'); b.set_ylabel(r'$t_c$ [ms]')
    painel(b, titulo_b)
    fig.align_ylabels(ax)
    legenda_topo(ax[0], [h for h, _ in hs], [l for _, l in hs], ncol)
    salvar(fig, nome)


# ======================= figuras =======================
def f_validacao():
    cs = curvas('model_validation')
    fig, ax = plt.subplots(2, 1, figsize=(W, 2.2), sharex=True,
                           gridspec_kw=dict(hspace=0.45, top=0.95, bottom=0.15, left=0.135, right=0.95))
    arm = [c for c in cs if c['axes'] == 0][0]
    mea = [c for c in cs if c['label'] == 'Measured'][0]
    mod = [c for c in cs if c['label'] == 'Model'][0]
    ax[0].plot(arm['x'], arm['y'], color='#595959', lw=LW_X)
    h1 = ax[1].plot(mea['x'], mea['y'], color='k', lw=LW_X)[0]
    h2 = ax[1].plot(mod['x'], mod['y'], color=mod['color'], ls=DASH, lw=LW_X)[0]
    ax[0].set_ylabel(r'$\theta_1$ [rad]'); ax[1].set_ylabel(r'$\theta_2-\pi$ [rad]')
    ax[1].set_xlabel('Time [s]')
    fit = loadmat(os.path.join(DADOS, 'model_validation.mat'), squeeze_me=True).get('fit', 92)
    painel(ax[0], '(a) Arm (input)'); painel(ax[1], rf'(b) Pendulum (fit {float(fit):.0f}\%)')
    ax[0].set_ylim(-1, 0.4); ax[0].set_yticks([-1, -0.5, 0])
    ax[1].set_ylim(-0.8, 0.8); ax[1].set_yticks([-0.5, 0, 0.5])
    ax[1].set_xlim(0, float(arm['x'].max())); ax[1].set_xticks(np.arange(0, 10.1, 2))
    fig.align_ylabels(ax)
    legenda_topo(ax[0], [h1, h2], ['Measured', 'Model'], 2)
    salvar(fig, 'model_validation')


def f_sim_metodos_estados():
    ss, ref = series_sim('sim_methods_states')
    ser = [(lab, cor, ls, (t, x1), x2, u) for lab, cor, ls, t, x1, x2, u in ss]
    fig_estados_xy('sim_methods_states', ser, (ref['x'], ref['y']), 2)


def f_sim_metodos_tempo():
    cs = curvas('sim_methods_timing')
    a = [c for c in cs if c['axes'] == 0]
    b = [c for c in cs if c['axes'] == 1]
    fig, ax = plt.subplots(2, 1, figsize=(W, 2.5),
                           gridspec_kw=dict(hspace=0.65, top=0.95, bottom=0.13, left=0.15, right=0.95))
    hs = []
    for c in a:
        hs.append((plot_c(ax[0], c, LW_TC), c['label']))
    ax[0].set_yscale('log'); ax[0].set_ylim(0.1, 10); log_ticks(ax[0].yaxis)
    ax[0].set_xlim(0, 15); ax[0].set_xticks(np.arange(0, 15.1, 2))
    ax[0].set_xlabel('Time [s]'); ax[0].set_ylabel(r'$t_c$ [ms]')
    painel(ax[0], '(a) Computational time per sample')
    for c in b:
        plot_c(ax[1], c, LW_X)
    ax[1].set_xlim(0, 4); ax[1].set_xticks(range(5)); ax[1].set_ylim(1300, 1650); ax[1].set_yticks([1300, 1400, 1500, 1600])
    ax[1].set_xlabel('Time [s]'); ax[1].set_ylabel(r'$\|P_k\|_2,\ \|\hat{P}_k\|_2$')
    painel(ax[1], r'(b) Scheduling trajectory norms (first 4 s)')
    hk = [Line2D([], [], color='k', lw=LW_X), Line2D([], [], color='k', ls=DASH, lw=LW_X)]
    ax[1].legend(hk, [r'$\|P_k\|_2$', r'$\|\hat{P}_k\|_2$'], loc='lower right', ncol=1,
                 frameon=True, framealpha=1, edgecolor='none', facecolor='white', borderpad=0.3)
    fig.align_ylabels(ax)
    legenda_topo(ax[0], [h for h, _ in hs], [l for _, l in hs], 3)
    salvar(fig, 'sim_methods_timing')


def f_sim_chronos_acados_estados():
    ss, ref = series_sim('sim_chronos_acados_states')
    ser = [(lab, cor, ls, (t, x1), x2, u) for lab, cor, ls, t, x1, x2, u in ss]
    fig_estados_xy('sim_chronos_acados_states', ser, (ref['x'], ref['y']), 2)


def f_sim_chronos_acados_tempo():
    cs = curvas('sim_chronos_acados_timing')
    a = [(c['label'], c['color'], estilo(c['dashes']), c['x'], c['y']) for c in cs
         if c['axes'] == 0 and c['label']]
    b = [(c['color'], estilo(c['dashes']), c['x'], c['y']) for c in cs if c['axes'] == 1 and c['label']]
    fig_tempo('sim_chronos_acados_timing', a, b, r'(b) Distribution of $t_c$ over all 16 runs', 2)


# ---------------- ensaios reais ----------------
ARMS = ['esp32', 'chronos_pc6', 'chronos_pc', 'acados_pc']
LAB = {'esp32': r'CHRONOS (ESP32), $N_p=6$', 'chronos_pc6': r'CHRONOS (PC), $N_p=6$',
       'chronos_pc': r'CHRONOS (PC), $N_p=40$', 'acados_pc': r'acados (PC), $N_p=40$'}
COR = {'esp32': '#7b5cd6', 'chronos_pc6': '#7b5cd6', 'chronos_pc': '#257de0', 'acados_pc': '#f47230'}
LS = {'esp32': '-', 'chronos_pc6': DOT, 'chronos_pc': '-', 'acados_pc': DASH}


def ensaios():
    with open(os.path.join(EXP, 'runs.csv'), newline='') as f:
        rows = [r for r in csv.DictReader(f) if r['file']]
    R = []
    for r in rows:
        S = loadmat(os.path.join(EXP, r['file']), simplify_cells=True)
        th2 = np.asarray(S['theta2_ctl'], float)
        th2 = th2 - 2 * np.pi * np.round(th2[-1] / (2 * np.pi))
        dur = float(S['duracao']) if np.isfinite(S['duracao']) else float(S['t'][-1])
        R.append(dict(arm=r['arm'], rnd=int(r['round']), cap=float(r['capture_s']), t=np.asarray(S['t'], float),
                      th1=np.asarray(S['theta1'], float), th2=th2, u=np.asarray(S['u'], float),
                      tc=np.asarray(S['t_calc_ms'], float), dur=dur))
    # rodada representativa: a subida mais perto da mediana do braço (critério do make_experiment_figures.m);
    # empate -> a primeira rodada
    rep = {}
    for arm in ARMS:
        q = [z for z in R if z['arm'] == arm and np.isfinite(z['cap'])]
        med = np.median([z['cap'] for z in q])
        rep[arm] = min(q, key=lambda z: (abs(z['cap'] - med), z['rnd']))
        print(f"  rodada {arm}: {rep[arm]['rnd']} (subida {rep[arm]['cap']:.2f} s, mediana {med:.2f} s)")
    return R, rep


ARQ_EXP = os.path.join(DADOS, 'exp_dados_usados.mat')


def dados_exp():
    """Com os .mat brutos (repositório furuta-chronos-acados), refaz dados/exp_dados_usados.mat;
    sem eles, usa só esse arquivo (assim a pasta funciona sozinha, por exemplo no Overleaf)."""
    if os.path.isfile(os.path.join(EXP, 'runs.csv')):
        R, rep = ensaios()
        from scipy.io import savemat
        savemat(ARQ_EXP, {
            **{f'rep_{k}': dict(t=rep[k]['t'], theta1=rep[k]['th1'], theta2=rep[k]['th2'], u=rep[k]['u'],
                                t_calc_ms=rep[k]['tc'], round=rep[k]['rnd'], capture_s=rep[k]['cap'],
                                duracao=rep[k]['dur']) for k in ARMS},
            **{f'tc_all_{k}': np.concatenate([z['tc'] for z in R if z['arm'] == k]) for k in ARMS},
            'n_rodadas': len(R), 'fonte': 'ensaios/campanha/2026-12-14 (14/12/2026)'},
            do_compression=True)
    else:
        print('  sem os .mat brutos: usando', os.path.basename(ARQ_EXP))
    M = loadmat(ARQ_EXP, simplify_cells=True)
    rep = {k: dict(t=np.asarray(M[f'rep_{k}']['t'], float), th1=np.asarray(M[f'rep_{k}']['theta1'], float),
                   th2=np.asarray(M[f'rep_{k}']['theta2'], float), u=np.asarray(M[f'rep_{k}']['u'], float),
                   tc=np.asarray(M[f'rep_{k}']['t_calc_ms'], float), dur=float(M[f'rep_{k}']['duracao']))
           for k in ARMS}
    tc_all = {k: np.asarray(M[f'tc_all_{k}'], float) for k in ARMS}
    return rep, tc_all, int(M['n_rodadas'])


def f_exp():
    rep, tc_all, n_rod = dados_exp()
    ser = [(LAB[a], COR[a], LS[a], (rep[a]['t'], rep[a]['th1']), (rep[a]['t'], rep[a]['th2']),
            (rep[a]['t'], rep[a]['u'])) for a in ARMS]
    e = rep['esp32']
    ref = (e['t'], np.where(e['t'] >= e['dur'] / 2, np.pi / 4, 0.0))
    fig_estados_xy('exp_states', ser, ref, 2,
                   ref_label='Reference (ESP32)', tfim=float(e['t'][-1]))
    a = [(LAB[k], COR[k], LS[k], rep[k]['t'], rep[k]['tc']) for k in ARMS]
    b = []
    for k in ARMS:
        tc = np.sort(tc_all[k][np.isfinite(tc_all[k])])
        b.append((COR[k], LS[k], tc, np.arange(1, len(tc) + 1) / len(tc)))
    fig_tempo('exp_timing', a, b, rf'(b) Distribution of $t_c$ over all {n_rod} runs', 2)


if __name__ == '__main__':
    import sys
    so_sim = 'sim' in sys.argv[1:]   # python figuras_artigo.py sim: só as figuras de simulação (figs. 5 a 8)
    if not so_sim:
        f_validacao()
    f_sim_metodos_estados()
    f_sim_metodos_tempo()
    f_sim_chronos_acados_estados()
    f_sim_chronos_acados_tempo()
    if not so_sim:
        f_exp()
