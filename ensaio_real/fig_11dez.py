"""Ensaios de 11/12/2026 com o modelo do -excita (β novo): embarcado x CHRONOS no PC (2 rodadas).

    python ensaio_real/fig_11dez.py   ->  ensaio_real/resultados/2026-12-11_embarcado_vs_pc.png
"""
import os
import numpy as np
import matplotlib.pyplot as plt
from scipy.io import loadmat

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
E = os.path.join(RAIZ, "ensaios")
ENSAIOS = [
    ("Embarcado (16:33): 100 %, 0 quedas", "2026-12-11_1632_modelo_excita.mat", "#2a78d6"),
    ("PC, 1ª rodada: 66 %, 13 quedas", "2026-12-11_1633_ext_chronos_modelo_excita.mat", "#d6452a"),
    ("PC, 2ª rodada: 100 %, 0 quedas", "2026-12-11_1635_ext_chronos_modelo_excita_2.mat", "#2a9d5c"),
]


def le(arq):
    m = loadmat(os.path.join(E, arq), simplify_cells=True)
    d = m.get("lenta", m)
    th = d["theta2"]
    w = th - 2 * np.pi * np.floor((th + np.pi) / (2 * np.pi))   # 0 = topo, em (-π, π]
    return d["t"], np.degrees(w), d["theta1"], d["a"]


fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
for rot, arq, cor in ENSAIOS:
    t, w, t1, a = le(arq)
    ax[0].plot(t, w, color=cor, lw=0.9, label=rot)
    ax[1].plot(t, t1, color=cor, lw=0.9)
    ax[2].plot(t, a, color=cor, lw=0.6, alpha=0.8)
ax[0].set_ylabel("θ2 [°] (0 = topo)")
ax[0].set_ylim(-30, 30)
ax[0].axhspan(-20, 20, color="#eeeeea", zorder=0)
ax[1].set_ylabel("θ1 [rad]")
ax[1].axhline(1.35, color="#888", ls="--", lw=0.8)
ax[1].axhline(-1.35, color="#888", ls="--", lw=0.8)
ax[2].set_ylabel("θ̈1 pedida [rad/s²]")
ax[2].set_xlabel("t [s]")
ax[0].legend(loc="upper right", fontsize=8, frameon=False)
for a_ in ax:
    a_.grid(True, color="#e4e3df", lw=0.6)
    for s in ("top", "right"):
        a_.spines[s].set_visible(False)
fig.suptitle("11/12/2026: modelo do -excita (L1 71,5 mm, I2 2,49e-5, μ2 9,06e-5, β = I2 + m2 l2²)", fontsize=10)
fig.tight_layout()
saida = os.path.join(RAIZ, "ensaio_real", "resultados", "2026-12-11_embarcado_vs_pc.png")
fig.savefig(saida, dpi=130)
print(saida)
