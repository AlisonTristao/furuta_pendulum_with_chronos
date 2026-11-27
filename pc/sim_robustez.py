"""Robustez do controlador: cada candidato contra N plantas sorteadas diferentes do modelo (sim.esc_L1/l2/I2,
mu2_planta, tc2, atraso, atraso do braço 5-25 ms, degrau de 45°; controlador em float com 4 iterações, como
no ESP32). Sucesso = >= 90% no topo e no máximo 1 queda.

    N=60 OFF=1000 python sim_robustez.py "base#" "nome#secao.chave=valor ..."
(OFF muda o sorteio das plantas: valide o vencedor num sorteio diferente do usado para escolher.)
"""
import os, sys, tempfile, numpy as np
sys.path.insert(0, os.getcwd())
from concurrent.futures import ThreadPoolExecutor
import sim_estat as S
N = int(os.environ.get("N", 36)); DUR = 25
def planta(i):
    r = np.random.default_rng(int(os.environ.get("OFF",1000)) + i)
    return [f"sim.esc_L1={r.uniform(0.85,1.20):.4f}", f"sim.esc_l2={r.uniform(0.93,1.07):.4f}",
            f"sim.esc_I2={np.exp(r.uniform(np.log(0.1),np.log(3))):.4f}",
            f"sim.mu2_planta={np.exp(r.uniform(np.log(5e-5),np.log(3e-4))):.3e}",
            f"sim.tc2={r.uniform(1e-4,1e-3):.3e}", f"sim.atraso_ms={r.uniform(0,10):.1f}",
            f"sim.tau_braco={r.uniform(0.005,0.025):.4f}", "exe=sim_f.exe", "mpc.l_max=4",
            f"sim.semente={i+1}", "ensaio.lado=1", "sim.degrau_graus=45"]
tmp = tempfile.mkdtemp(prefix="mc_")
def um(args):
    cand, ex, i = args
    M = S.roda(os.path.join(tmp, f"{abs(hash(cand))}_{i}.csv"), ex + planta(i), DUR)
    if M is None: return (0, 100, 99)
    ok = M["topo"] >= 90 and M["quedas"] <= 1
    return (1 if ok else 0, M["topo"], M["quedas"])
for c in sys.argv[1:]:
    nome, _, extra = c.partition("#")
    with ThreadPoolExecutor(6) as ex:
        R = list(ex.map(um, [(nome, extra.split(), i) for i in range(N)]))
    ok = sum(r[0] for r in R); topo = np.median([r[1] for r in R]); ruim = sum(1 for r in R if r[1] < 50)
    print(f"{nome:28s} sucesso {ok}/{N} | topo mediano {topo:.0f}% | <50% no topo: {ruim}", flush=True)
