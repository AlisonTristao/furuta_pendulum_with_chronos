"""Simulações da Seç. 4 do artigo no simulador em C deste repositório (simulacao/sim.exe e sim_acados_N40.exe).

Serve de prévia e de conferência: o swing-up reproduz a simulação em MATLAB do artigo (CHRONOS iterativo 1,52 s),
mas os tempos de cálculo NÃO são os do artigo (outro código do CHRONOS, outro PC, acados sem AVX2). Os números
finais vêm do MATLAB (ver artigo_figuras/SIMULACAO_MATLAB.md). Não tem as estimações frozen e Taylor (só existem no MATLAB).

    cd simulacao && mingw32-make sim.exe sim_acados_N40.exe      (uma vez)
    python artigo_figuras/simulacao_c/rodar.py [n_sementes=16] [filtro=chronos,acados]

    python artigo_figuras/simulacao_c/rodar.py 16 chronos,acados nmpc3e-4_planta1.2e-4   (outro caso)

Roda uma simulação por vez (em paralelo os tempos sobem de 3 a 6 vezes; NPAR=8 só para os estados). Casos (atrito
viscoso do pêndulo no modelo do NMPC e na planta simulada):
  medido_1.17e-4         o padrão desde 12/12: o valor identificado no teste multiseno (Seç. 3.3), nos dois
  nmpc3e-4_planta1.2e-4  como no artigo submetido: NMPC com 3e-4 (sintonia) e planta com 1,2e-4; o braço satura
                         em θ1 e o pêndulo passa do topo
  nmpc3e-4_planta3e-4    os dois com 3e-4
Grava os CSVs em csv/ (ignorado pelo git) e o resumo em resumo.json. Depois: python exporta_plota.py.
"""
import os, sys, subprocess, json
from concurrent.futures import ThreadPoolExecutor
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.normpath(os.path.join(AQUI, '..', '..'))
SIM = os.path.join(RAIZ, 'simulacao')
sys.path.insert(0, SIM); sys.path.insert(0, os.path.join(RAIZ, 'ensaio_real'))
import compara as C   # noqa: E402  (CUSTO: problema N40 comum; PLANTA: planta sem atrito seco, ruído etc.)
import graficos as G  # noqa: E402

TMP = os.path.join(AQUI, 'csv'); os.makedirs(TMP, exist_ok=True)
N = int(sys.argv[1]) if len(sys.argv) > 1 else 16
FILTRO = sys.argv[2] if len(sys.argv) > 2 else 'chronos,acados'
SO_CASO = sys.argv[3] if len(sys.argv) > 3 else 'medido_1.17e-4'

ART = {'fisico.L1': '0.073', 'fisico.I2': '3.30e-5'}   # modelo do artigo (01/12)
CASOS = {   # atrito do NMPC (fisico.mu2) e da planta simulada (sim.mu2_planta)
    'medido_1.17e-4': {'fisico.mu2': '1.17e-4', 'sim.mu2_planta': '1.17e-4'},
    'nmpc3e-4_planta1.2e-4': {'fisico.mu2': '3e-4', 'sim.mu2_planta': '1.2e-4'},
    'nmpc3e-4_planta3e-4': {'fisico.mu2': '3e-4', 'sim.mu2_planta': '3e-4'},
}
SOLVERS = {   # max_iter 100 como no CHRONOS do MATLAB (furuta_config.m)
    'chronos_iter': ('sim.exe', {'mpc.solver': 'chronos', 'mpc.l_max': '5', 'mpc.max_iter': '100'}),
    'chronos_warm': ('sim.exe', {'mpc.solver': 'chronos', 'mpc.l_max': '1', 'mpc.max_iter': '100'}),
    'acados_rti':   ('sim_acados_N40.exe', {'mpc.solver': 'acados', 'mpc.l_max': '1', 'mpc.acados_lm': '1'}),
    'acados_sqp':   ('sim_acados_N40.exe', {'mpc.solver': 'acados', 'mpc.l_max': '5', 'mpc.acados_lm': '10'}),
}


def roda(sol, pl, s):
    exe, ext = SOLVERS[sol]
    csv = os.path.join(TMP, f'{sol}_{pl}_{s:02d}.csv')
    kv = {**C.CUSTO, **C.PLANTA, **ART, **CASOS[pl], **ext}
    args = [os.path.join(SIM, exe), C.INI, csv, 'ensaio.duracao=15', f'sim.semente={s}']
    args += [f'{k}={v}' for k, v in kv.items()]
    r = subprocess.run(args, cwd=SIM, capture_output=True, text=True, encoding='utf-8', errors='replace')
    if not os.path.exists(csv):
        return None
    D = G.le(csv)
    M = G.metricas(D) or {}
    tc = D.get('t_calc_ms', np.array([np.nan]))
    return dict(cap=M.get('captura', np.nan), sub=M.get('subida', np.nan), quedas=M.get('quedas', -1),
                topo=M.get('topo', np.nan), rms=M.get('rms_t2', np.nan), tc=tc.tolist(),
                nqp=float(np.mean(D['n_qp'])) if 'n_qp' in D else np.nan,
                nit=float(np.mean(D['n_it'])) if 'n_it' in D else np.nan, rc=r.returncode)


if __name__ == '__main__':
    arq = os.path.join(AQUI, 'resumo.json')
    res = json.load(open(arq)) if os.path.exists(arq) else {}   # acumula: rodar um caso não apaga os outros
    for sol in SOLVERS:
        if not any(f in sol for f in FILTRO.split(',')):
            continue
        for pl in [SO_CASO]:
            with ThreadPoolExecutor(int(os.environ.get('NPAR', '1'))) as ex:
                R = list(ex.map(lambda s: roda(sol, pl, s), range(1, N + 1)))
            R = [r for r in R if r]
            cap = np.array([r['cap'] for r in R])
            bal = np.isfinite(cap)
            limpa = sum(1 for r in R if np.isfinite(r['cap']) and r['quedas'] == 0 and r['cap'] - r['sub'] < 0.3)
            tc = np.concatenate([np.array(r['tc']) for r in R]) if R else np.array([np.nan])
            tc = tc[np.isfinite(tc)]
            lin = dict(sol=sol, planta=pl, n=len(R), equilibrou=int(bal.sum()), limpa=limpa,
                       cap_med=float(np.median(cap[bal])) if bal.any() else np.nan,
                       cap_min=float(cap[bal].min()) if bal.any() else np.nan,
                       cap_max=float(cap[bal].max()) if bal.any() else np.nan,
                       topo=float(np.nanmedian([r['topo'] for r in R])), rms=float(np.nanmedian([r['rms'] for r in R])),
                       tc_mean=float(tc.mean()), tc_med=float(np.median(tc)), tc_p99=float(np.percentile(tc, 99)),
                       tc_max=float(tc.max()), nqp=float(np.nanmean([r['nqp'] for r in R])),
                       nit=float(np.nanmean([r['nit'] for r in R])))
            res[f'{sol}_{pl}'] = lin
            print(json.dumps(lin), flush=True)
    with open(arq, 'w') as f:
        json.dump(res, f, indent=1)
