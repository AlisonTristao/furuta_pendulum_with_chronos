"""Validação do β do modelo com ensaios reais (.mat do baixa_ensaio.py ou do ext_ctl).

    python valida_beta.py ../ensaios/arq1.mat [...]

Prediz θ2 em malha aberta (RK4, subpassos de 1 ms) com o θ̇1/θ̈1 que o braço fez de verdade, a partir do estado
medido, e compara com o θ2 medido 0,1/0,2/0,4/0,8 s depois (rms em graus, janelas a cada 20 ms; "subida" = de 0,5 s
antes a 2 s depois da partida do MPC). Dois modelos: β antigo = m2 l2², β novo = I2 + m2 l2² (= δ). Também ajusta
c_c (termo centrífugo) livre por mínimos quadrados: o modelo novo diz 0,5. Parâmetros: [fisico] do comum/furuta.ini.
11/12/2026 (8 ensaios de 01/12): β novo erra menos em quase todos (0,2 s na subida: 22,5° -> 18,6°); c_c medido
0,53 e 0,57 nos dois ensaios de 1 kHz (antigo: 0,37).
"""
import configparser
import os
import sys
import numpy as np
from scipy.io import loadmat
from scipy.signal import savgol_filter

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")
_cp = configparser.ConfigParser(inline_comment_prefixes=(";",), strict=False)
_cp.optionxform = str
_cp.read(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "comum", "furuta.ini"), encoding="utf-8")
f = {k: float(_cp["fisico"][k]) for k in ("L1", "l2", "m2", "I2", "mu2", "g")}
de = f["I2"] + f["m2"] * f["l2"] ** 2
ga = f["m2"] * f["L1"] * f["l2"]
et = f["m2"] * f["g"] * f["l2"]
BETAS = {"antigo": f["m2"] * f["l2"] ** 2, "novo": de}
HOR = (0.1, 0.2, 0.4, 0.8)   # [s]


def le(arq):
    m = loadmat(arq, simplify_cells=True)
    L = m.get("lenta", m)            # ensaios pelo PC (ext_*): tudo no topo, a 50 Hz
    R = m.get("rapida", L)
    t = R["t"]; dt = np.median(np.diff(t))
    liga = np.flatnonzero(L["u"] != 0)
    t_mpc = L["t"][liga[0]] if len(liga) else t[0]
    th2 = R["theta2"]
    jan = 31 if dt < 5e-3 else 7
    w2 = savgol_filter(th2, jan, 3, deriv=1, delta=dt)
    al2 = savgol_filter(th2, jan, 3, deriv=2, delta=dt)
    v1 = R["dtheta1"]
    a = np.append(np.diff(v1) / dt, 0.0)
    return dict(t=t, dt=dt, th2=th2, w2=w2, al2=al2, v1=v1, a=a, t_mpc=t_mpc)


def prediz(D, i0, n, be, mu2):
    """RK4 com subpassos de ~1 ms; θ̈1 constante na amostra (o medido), θ̇1 integrado dentro dela."""
    x, w, dt = D["th2"][i0], D["w2"][i0], D["dt"]
    ns = max(1, int(round(dt / 1e-3))); h = dt / ns

    def F(x, w, v1, a):
        return w, (-mu2 * w + 0.5 * be * v1 ** 2 * np.sin(2 * x) + et * np.sin(x) - ga * np.cos(x) * a) / de
    for k in range(n):
        i = i0 + k
        a, v1 = D["a"][i], D["v1"][i]
        for _ in range(ns):
            k1 = F(x, w, v1, a)
            k2 = F(x + h / 2 * k1[0], w + h / 2 * k1[1], v1 + h / 2 * a, a)
            k3 = F(x + h / 2 * k2[0], w + h / 2 * k2[1], v1 + h / 2 * a, a)
            k4 = F(x + h * k3[0], w + h * k3[1], v1 + h * a, a)
            x += h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
            w += h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
            v1 += h * a
    return x


def avalia(D, be, mu2, hor, faixa):
    n = int(round(hor / D["dt"]))
    passo = int(round(0.02 / D["dt"]))
    i_ini = np.searchsorted(D["t"], faixa[0]); i_fim = min(np.searchsorted(D["t"], faixa[1]), len(D["t"]) - n - 1)
    i0 = np.arange(max(i_ini, 0), i_fim, passo)
    p = prediz(D, i0, n, be, mu2)          # vetorizado: todas as janelas de uma vez
    e = p - D["th2"][i0 + n]
    return np.sqrt(np.mean(e ** 2)) * 180 / np.pi, len(e)


def regressao(D):
    """θ̈2 = c_g sin θ2 + c_c θ̇1² sin 2θ2 − c_a cos θ2 θ̈1 − c_v θ̇2: c_c livre (modelo antigo m2 l2²/2δ, novo 1/2)."""
    th, k = D["th2"], np.arange(40, len(D["th2"]) - 40)
    am = np.convolve(D["a"], np.ones(3) / 3, "same")
    X = np.column_stack([np.sin(th[k]), D["v1"][k] ** 2 * np.sin(2 * th[k]), -np.cos(th[k]) * am[k], -D["w2"][k]])
    y = D["al2"][k]
    m = (np.abs(D["v1"][k]) > 2)
    c, *_ = np.linalg.lstsq(X[m], y[m], rcond=None)
    return c


def main(arqs):
    print("β antigo %.3e, novo %.3e (+%.0f %%)" % (BETAS["antigo"], BETAS["novo"], 100 * (BETAS["novo"] / BETAS["antigo"] - 1)))
    tot = {}
    for arq in arqs:
        D = le(arq)
        nome = arq.split("/")[-1].split("\\")[-1][:-4]
        c = regressao(D)
        print("%-40s regressão: c_g %.1f (modelo %.1f)  c_c %.3f (antigo %.3f, novo 0.500)  c_a %.3f (modelo %.3f)" % (
            nome, c[0], et / de, c[1], BETAS["antigo"] / (2 * de), c[2], ga / de))
        for trecho, faixa in (("subida", (D["t_mpc"] - 0.5, D["t_mpc"] + 2.0)), ("tudo", (D["t"][0], D["t"][-1]))):
            linha = []
            for hor in HOR:
                r = {k: avalia(D, be, f["mu2"], hor, faixa)[0] for k, be in BETAS.items()}
                linha.append("%4.1f→%4.1f" % (r["antigo"], r["novo"]))
                tot.setdefault((trecho, hor), []).append((r["antigo"], r["novo"]))
            print("%-40s %-6s | " % (nome, trecho) + " | ".join(linha))
    print("\nmédia rms do erro de θ2 [°], antigo → novo (horizontes %s s)" % (HOR,))
    for trecho in ("subida", "tudo"):
        print("%-6s | " % trecho + " | ".join("%4.1f→%4.1f" % tuple(np.mean(tot[(trecho, h)], axis=0)) for h in HOR))


if __name__ == "__main__":
    main(sys.argv[1:])
