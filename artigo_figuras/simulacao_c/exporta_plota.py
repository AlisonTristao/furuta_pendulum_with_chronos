"""CSVs do rodar.py (csv/) -> .mat no formato de artigo_figuras/dados -> figuras com o MESMO código do artigo
(figuras_artigo.py), para as duas plantas. Saída: <planta>/dados/*.mat, <planta>/out/*.png|pdf e
comparacao_<figura>.png (artigo | NMPC 3e-4 e planta 1,2e-4 | atrito medido 1,17e-4 nos dois). Só as figs. 5, 7 e 8: o simulador em C não tem Taylor nem
grava as normas de P_k da fig. 6.

    python artigo_figuras/simulacao_c/exporta_plota.py
"""
import os, sys, glob, csv
import numpy as np
from scipy.io import savemat
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import figuras_artigo as F
import matplotlib.pyplot as plt, matplotlib.image as im

AQUI = os.path.dirname(os.path.abspath(__file__))
CSV = os.path.join(AQUI, 'csv')
ORIG_DADOS, ORIG_OUT = F.DADOS, F.OUT

# cores/estilos/rótulos iguais aos do artigo
EST = {'chronos_iter': ((0.15, 0.49, 0.881), '[] 0'), 'chronos_warm': ((0.0, 0.721, 0.58), '[] 0'),
       'acados_rti': ((0.961, 0.45, 0.19), '[ 6 3.6 ] 0'), 'acados_sqp': ((0.949, 0.65, 0.0), '[ 6 3.6 ] 0')}
LAB_CA = {'chronos_iter': 'CHRONOS iterative', 'chronos_warm': 'CHRONOS warm-start',
          'acados_rti': 'acados RTI', 'acados_sqp': 'acados SQP'}
LAB_M = {'chronos_warm': 'Warm-start', 'chronos_iter': 'Iterative'}


def le(arq):
    with open(arq) as f:
        r = list(csv.DictReader(f))
    return {k: np.array([float(x[k]) for x in r]) for k in r[0]}


def runs(sol, pl):
    return {int(os.path.basename(a)[-6:-4]): le(a) for a in sorted(glob.glob(os.path.join(CSV, f'{sol}_{pl}_*.csv')))}


def captura(D):
    w = D['theta2'] - 2 * np.pi * np.floor((D['theta2'] + np.pi) / (2 * np.pi))
    up = np.abs(w) < 0.35
    t = D['t']
    i = 0
    while i < len(t):
        if up[i]:
            j = i
            while j < len(t) and up[j]: j += 1
            if t[j - 1] - t[i] >= 1.0: return t[i]
            i = j
        i += 1
    return np.nan


def curva(axes, x, y, label, cor, dashes):
    return dict(x=np.asarray(x, float), y=np.asarray(y, float), axes=axes + 1, label=label,
                color=np.array(cor, float), width=1.0, dashes=dashes)


def estados(sols, labs, R, seed):
    cs = []
    for s in sols:
        D = R[s][seed]
        cor, d = EST[s]
        th2 = np.unwrap(D['theta2'])
        cs += [curva(0, D['t'], D['theta1'], labs[s], cor, d), curva(1, D['t'], th2, labs[s], cor, d),
               curva(2, D['t'], D['u'], labs[s], cor, d)]
    D = R[sols[0]][seed]
    cs.append(curva(0, D['t'], D['theta1_ref'], 'Reference', (0, 0, 0), '[ .6 1.8 ] 0'))
    return cs


def salva(pasta, nome, cs):
    savemat(os.path.join(pasta, nome + '.mat'), {f'c{i:02d}': c for i, c in enumerate(cs)}, do_compression=True)


PLANTAS = ['nmpc3e-4_planta1.2e-4', 'medido_1.17e-4']   # casos do rodar.py (os dois da comparação)
for pl in PLANTAS:
    R = {s: runs(s, pl) for s in EST}
    caps = {s: {k: captura(D) for k, D in R[s].items()} for s in EST}
    # corrida representativa: a semente com o swing-up do CHRONOS iterativo mais perto da mediana (empate: menor semente)
    c = caps['chronos_iter']; med = np.nanmedian(list(c.values()))
    seed = min(c, key=lambda k: (abs(c[k] - med) if np.isfinite(c[k]) else 99, k))
    print(f'{pl}: semente {seed}', {s: round(caps[s][seed], 2) for s in EST})
    pasta = os.path.join(AQUI, pl); dados = os.path.join(pasta, 'dados'); out = os.path.join(pasta, 'out')
    os.makedirs(dados, exist_ok=True); os.makedirs(out, exist_ok=True)
    salva(dados, 'sim_chronos_acados_states', estados(['chronos_iter', 'acados_rti', 'acados_sqp'], LAB_CA, R, seed))
    salva(dados, 'sim_methods_states', estados(['chronos_warm', 'chronos_iter'], LAB_M, R, seed))
    cs = []
    for s in ['chronos_warm', 'chronos_iter', 'acados_rti', 'acados_sqp']:
        cor, d = EST[s]; D = R[s][seed]
        cs.append(curva(0, D['t'], D['t_calc_ms'], LAB_CA[s], cor, d))
        tc = np.sort(np.concatenate([X['t_calc_ms'] for X in R[s].values()]))
        cs.append(curva(1, tc, np.arange(1, len(tc) + 1) / len(tc), LAB_CA[s], cor, d))
    salva(dados, 'sim_chronos_acados_timing', cs)
    F.DADOS, F.OUT = dados, out
    F.f_sim_metodos_estados()
    F.f_sim_chronos_acados_estados()
    F.f_sim_chronos_acados_tempo()

for n in ['sim_methods_states', 'sim_chronos_acados_states', 'sim_chronos_acados_timing']:
    alto = n != 'sim_chronos_acados_timing'
    f, ax = plt.subplots(1, 3, figsize=(18, 7.8 if alto else 6.2), dpi=110)
    for a, p, t in [(ax[0], ORIG_OUT, 'Artigo (MATLAB)'),
                    (ax[1], os.path.join(AQUI, PLANTAS[0], 'out'), r'C: NMPC 3e-4, planta 1,2e-4 (artigo submetido)'),
                    (ax[2], os.path.join(AQUI, PLANTAS[1], 'out'), r'C: NMPC e planta com 1,17e-4 (atrito medido)')]:
        a.imshow(im.imread(os.path.join(p, n + '.png'))); a.set_title(t, fontsize=12, usetex=False); a.axis('off')
    f.tight_layout(); f.savefig(os.path.join(AQUI, f'comparacao_{n}.png')); plt.close(f)
    print('ok comparacao', n)
