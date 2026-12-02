#!/usr/bin/env python3
"""Série de ensaios do controlador no PC com a temperatura do driver controlada: antes de cada ensaio espera o
driver cair abaixo de --abaixo (ou subir acima de --acima, com o motor parado não sobe: use para começar já quente).

    python pc/serie_temp.py --abaixo 38 --n 2 --nome frio [secao.chave=valor ...]

Alterna chronos e acados (n de cada), com o mesmo custo (os pares), pelo ensaio_real/ensaio_ext.py.
"""
import argparse, os, subprocess, sys, time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from ensaio_ext import temperatura  # noqa: E402


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--abaixo", type=float, default=38.0)
    ap.add_argument("--n", type=int, default=2)
    ap.add_argument("--nome", default="serie")
    ap.add_argument("--duracao", type=float, default=15)
    ap.add_argument("pares", nargs="*")
    a = ap.parse_intermixed_args()
    for i in range(1, a.n + 1):
        for solver in ("chronos", "acados"):
            while True:
                t = temperatura()
                if t == t and t <= a.abaixo:
                    break
                print(f"esperando o driver esfriar: {t:.1f} °C (alvo {a.abaixo:g})", flush=True)
                time.sleep(30)
            r = subprocess.run([sys.executable, os.path.join(AQUI, "ensaio_ext.py"), solver, "--duracao", f"{a.duracao:g}",
                                "--nome", f"{a.nome}{i}", *a.pares], capture_output=True, text=True,
                               encoding="utf-8", errors="replace")
            linha = [l for l in r.stdout.splitlines() if l.startswith("salvo")]
            print(linha[0] if linha else f"{solver} {i}: falhou\n{r.stdout[-400:]}{r.stderr[-400:]}", flush=True)


if __name__ == "__main__":
    main()
