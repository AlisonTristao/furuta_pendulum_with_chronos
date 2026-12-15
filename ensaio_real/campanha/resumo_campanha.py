"""Números da Tab. de resultados experimentais (Seç. 5) a partir de ensaios/campanha/<tag>/runs.csv.

    python ensaio_real/campanha/resumo_campanha.py [tag]

Mesmas definições do run_campaign.metrics (= sim/furuta_metrics.m). Subida, saídas, % no topo e RMS: medianas
sobre os ensaios equilibrados; t_c: todas as amostras de todos os ensaios.
"""
import csv, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_campaign import metrics, ROOT

tag = sys.argv[1] if len(sys.argv) > 1 else "2026-12-14"
D = os.path.join(ROOT, "ensaios", "campanha", tag)
rows = [r for r in csv.DictReader(open(os.path.join(D, "runs.csv"), encoding="utf-8")) if r["file"]]
from scipy.io import loadmat
for arm in ["esp32", "chronos_pc6", "chronos_pc", "acados_pc"]:
    R, tc, nqp, atr, th1max, degr, t1s = [], [], [], [], [], [], []
    for r in rows:
        if r["arm"] != arm: continue
        f = os.path.join(D, r["file"]); m = loadmat(f, squeeze_me=True); M = metrics(f)
        R.append(M); tc.append(m["t_calc_ms"]); nqp.append(m["n_qp"]); atr.append(m["atraso_ms"])
        t = m["t"]; th1 = m["theta1"]
        th1max.append(np.abs(th1[t < 3]).max())
        ref0 = th1[(t > 6.5) & (t < 7.5)].mean(); fim = th1[t > 13].mean()
        degr.append(100 * fim / (np.pi / 4))   # θ1 final / referência de 45°
    cap = np.array([z["capture"] for z in R]); ok = np.isfinite(cap)
    falls = np.array([z["falls"] for z in R])
    T = np.concatenate(tc); T = T[np.isfinite(T)]; Q = np.concatenate(nqp); A = np.concatenate(atr)
    med = lambda k: np.nanmedian([z[k] for z, o in zip(R, ok) if o])
    print(f"== {arm}: n={len(R)}")
    print(f"  equilibrados {ok.sum()}/{len(R)} | limpos {np.sum(ok & (falls == 0))}/{len(R)}")
    print(f"  subida mediana {np.median(cap[ok]):.2f} ({cap[ok].min():.2f}-{cap[ok].max():.2f}) | saídas mediana {med('falls'):.0f}"
          f" | topo {med('upright'):.0f}% | RMS {med('rms_t2'):.2f}°")
    print(f"  t_c média {T.mean():.2f} mediana {np.median(T):.2f} p99 {np.percentile(T, 99):.1f} máx {T.max():.1f} ms"
          f" | >Ts {100 * np.mean(T > 20):.2f}% | QPs/amostra {np.nanmean(Q):.2f}, 1 QP em {100 * np.nanmean(Q == 1):.0f}%")
    print(f"  atraso amostra->comando médio {np.nanmean(A) if np.isfinite(A).any() else float('nan'):.2f} máx {np.nanmax(A) if np.isfinite(A).any() else float('nan'):.1f} ms | |θ1| máx na subida "
          f"{max(th1max):.2f} | degrau: chega a {min(degr):.0f}-{max(degr):.0f}% de 45°")
