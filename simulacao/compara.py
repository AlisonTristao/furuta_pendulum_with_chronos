"""Comparação CHRONOS x acados em simulação, com o MESMO problema de otimização (custo, N, passo, limites).

    python compara.py [-n 16] [-d 15]

Roda o sim.exe (NMPC qLPV + CHRONOS, nossa versão em C) e o sim_acados_N40.exe (NLP com o modelo não linear completo,
SQP + HPIPM) com as mesmas sementes e a mesma planta, e grava a tabela em resultados/comparacao.md.
Antes: mingw32-make sim.exe sim_acados_N40.exe   (acados_N40 = gera.py --N 40 --nsub 1 --saida simulacao/acados_N40)

O custo comum fica todo em CUSTO, abaixo: é a única fonte para os dois solvers (o resto vem do comum/furuta.ini).
"""
import os, re, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, "..", "ensaio_real"))
import graficos as G  # noqa: E402

INI = os.path.join(AQUI, "..", "comum", "furuta.ini")

# Problema comum (N40 uniforme, ICIT): passo de 20 ms em 0,8 s, sem peso exponencial, |θ̈1| <= a_max
CUSTO = {
    "mpc.Np": "40", "mpc.horizonte": "0.8", "mpc.Q": "10,100,10,1", "mpc.Rdu": "750",
    "mpc.peso_exp": "0", "mpc.a_max": "300", "mpc.tau_max": "0.41",
}
# Planta simples: o mesmo modelo do MPC, sem atrito seco, sem mesa torta (nem a compensação dela no controle), sem
# atraso, sem quantização (passo do motor, encoder) e sem ruído. A semente só muda o θ2 inicial.
PLANTA = {"sim.tc2": "0", "sim.inclinacao": "0", "inclinacao.seno": "0", "inclinacao.cosseno": "0",
          "sim.atraso_ms": "0", "sim.passos_rev": "0", "sim.bits_enc": "0", "sim.ruido_enc": "0",
          # sem a banda morta / modo repouso do topo (feitos para o atrito do pivô real: sem atrito, θ1 andava em degraus)
          "ensaio.banda_th2": "0"}
SOLVERS = {
    "CHRONOS (C)": ("sim.exe", ["mpc.solver=chronos"]),
    # acados_lm 10: com o LM de 1 do furuta.ini o QP do HPIPM falha (MINSTEP) e o sim aborta em 6/16; com 10, 16/16
    "acados":      ("sim_acados_N40.exe", ["mpc.solver=acados", "mpc.acados_lm=10"]),
}


def roda(exe, extra, semente, dur, tmp):
    csv = os.path.join(tmp, f"{exe[:-4]}_{semente}.csv")
    args = [os.path.join(AQUI, exe), INI, csv, f"ensaio.duracao={dur}", f"sim.semente={semente}"]
    args += [f"{k}={v}" for k, v in {**CUSTO, **PLANTA}.items()] + extra
    out = subprocess.run(args, cwd=AQUI, capture_output=True, text=True, encoding="utf-8", errors="replace").stdout
    m = re.search(r"t_calc: médio ([\d.]+) ms, máx ([\d.]+) ms", out)
    M = G.metricas(G.le(csv)) if os.path.exists(csv) else None
    return M, (float(m.group(1)), float(m.group(2))) if m else (np.nan, np.nan)


def main(argv):
    n, dur = 16, 15.0
    it = iter(argv)
    for a in it:
        if a == "-n": n = int(next(it))
        elif a == "-d": dur = float(next(it))
    tmp = os.path.join(AQUI, "resultados", "csv"); os.makedirs(tmp, exist_ok=True)   # fig_compara.py lê daqui
    linhas = ["| solver | subiu | captura [s] | topo [%] | rms θ2 [°] | rms Δu | t_calc médio [ms] | t_calc máx [ms] |",
              "|---|---|---|---|---|---|---|---|"]
    for nome, (exe, extra) in SOLVERS.items():
        if not os.path.exists(os.path.join(AQUI, exe)):
            print(f"{exe} não existe: mingw32-make {exe}"); return 1
        with ThreadPoolExecutor(6) as ex:
            res = list(ex.map(lambda s: roda(exe, extra, s, dur, tmp), range(1, n + 1)))
        ok = [M for M, _ in res if M]
        tc = np.array([t for _, t in res])

        def f(k, fmt):
            v = np.array([M[k] for M in ok], float)
            return f"{fmt.format(np.nanmedian(v))} ({fmt.format(np.nanmin(v))}–{fmt.format(np.nanmax(v))})" if len(v) else "–"
        linha = (f"| {nome} | {len(ok)}/{n} | {f('captura', '{:.2f}')} | {f('topo', '{:.0f}')} | {f('rms_t2', '{:.2f}')} | "
                 f"{f('rms_du', '{:.3f}')} | {np.nanmedian(tc[:, 0]):.2f} | {np.nanmax(tc[:, 1]):.2f} |")
        print(linha); linhas.append(linha)
    os.makedirs(os.path.join(AQUI, "resultados"), exist_ok=True)
    with open(os.path.join(AQUI, "resultados", "comparacao.md"), "w", encoding="utf-8") as fh:
        fh.write(f"# CHRONOS x acados em simulação\n\n{n} sementes, {dur:g} s. Problema comum: "
                 + ", ".join(f"`{k}={v}`" for k, v in CUSTO.items())
                 + ". Mediana (mín–máx).\n\n" + "\n".join(linhas) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
