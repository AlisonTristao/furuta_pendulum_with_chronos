#!/usr/bin/env python3
"""Ensaio do pêndulo real com o controlador no PC (furuta -ext), pela ponte TCP do TraceView, salvo em .mat.

    python ensaio_real/ensaio_ext.py chronos [--duracao 10] [--nome teste] [secao.chave=valor ...]
    python ensaio_real/ensaio_ext.py acados  [--duracao 10] [--nome teste] [secao.chave=valor ...]

Antes: TraceView com a ponte ligada (Settings > Connections > Scripts), furuta conectado pelo link Serial,
painel leve (o desenho dos gráficos atrasa as amostras) e o pêndulo pendurado parado.
Faz o furuta -home, espera o READY (o driver desliga 10 s depois), roda o ensaio_real/ext_ctl(.exe | _acados.exe) e salva
ensaios/<data>_<hora>_ext_<solver>[_nome].mat com as colunas do CSV do ext_ctl (vetores), a saída dele e o log.
Os pares secao.chave=valor vão para o ext_ctl (por cima do furuta.ini e do que a placa manda), não para a placa.
"""
import argparse, csv, datetime, json, os, re, socket, subprocess, sys, time

import numpy as np
from scipy.io import savemat

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)


def pede(texto, espera_ms=600, porta=5170):
    s = socket.create_connection(("127.0.0.1", porta), timeout=15)
    f = s.makefile("rb")
    f.readline()   # hello
    s.sendall((json.dumps({"id": 1, "op": "command", "device": "furuta", "text": texto, "wait_ms": espera_ms}) + "\n").encode())
    while True:
        r = json.loads(f.readline())
        if r.get("id") == 1:
            s.close()
            return re.sub(r"\x1b\[[0-9;]*m", "", r.get("output") or r.get("error") or "").replace("\r", "")


def temperatura(porta=5170):
    """Temperatura do driver [°C] (tópico temperatura, campo driver; NaN se não chegar)."""
    try:
        s = socket.create_connection(("127.0.0.1", porta), timeout=5)
        f = s.makefile("rb")
        f.readline()
        s.sendall(b'{"id":1,"op":"subscribe","device":"furuta","topic":"temperatura","rate":2}\n')
        fim = time.time() + 4
        while time.time() < fim:
            m = json.loads(f.readline())
            if m.get("topic") == "temperatura":
                s.close()
                return float(m["v"]["driver"])
    except Exception:
        pass
    return float("nan")


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("solver", choices=["chronos", "acados"])
    ap.add_argument("--duracao", type=float, default=None, help="ensaio.duracao na placa [s] (ini -set)")
    ap.add_argument("--nome", default="")
    ap.add_argument("--sem-home", action="store_true", help="a placa já está em READY")
    ap.add_argument("pares", nargs="*", help="secao.chave=valor para o ext_ctl")
    a = ap.parse_intermixed_args()

    temp_ini = temperatura()   # antes do homing: o READY dura só 10 s (o driver desliga)
    if a.duracao is not None:
        # ini -reset antes: a placa guarda todo ini -set da sessão para o -ext_cfg, e um por ensaio estoura a lista
        pede("ini -reset")
        print(pede(f"ini -set ensaio.duracao={a.duracao:g}").strip().splitlines()[0])
    # O [fisico] da placa volta no ext_cfg e o ext_ctl o aplica POR CIMA dos pares (14/12: depois do ini -reset os
    # braços do PC rodaram com o I2/mu2 do firmware, não com os pares). Então os fisico.* vão também para a placa.
    for p in a.pares:
        if p.startswith("fisico."):
            r = pede(f"ini -set {p}").strip()
            if "success" not in r and "ok:" not in r:
                sys.exit(f"ini -set {p} falhou: {r}")
    if not a.sem_home:
        print(pede("furuta -home").strip().splitlines()[0])
        for _ in range(60):
            time.sleep(0.5)
            if "malha READY" in pede("furuta -status", 300):
                break
        else:
            sys.exit("o homing não chegou em READY (veja o log da placa)")
        print("READY")

    agora = datetime.datetime.now()
    base = f"{agora:%Y-%m-%d_%H%M}_ext_{a.solver}" + (f"_{a.nome}" if a.nome else "")
    csv_path = os.path.join(AQUI, base + ".csv")
    np_ = next((p.split("=")[1] for p in a.pares if p.startswith("mpc.Np=")), "6")
    exe = os.path.join(AQUI, ("ext_ctl_acados.exe" if np_ == "6" else f"ext_ctl_acados_N{np_}.exe") if a.solver == "acados" else "ext_ctl.exe")
    cmd = [exe, os.path.join(AQUI, "..", "comum", "furuta.ini"), csv_path, f"mpc.solver={a.solver}", *a.pares]
    print("rodando:", " ".join(os.path.basename(c) for c in cmd))
    p = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", cwd=AQUI, timeout=600)
    saida = p.stdout + p.stderr
    resumo = [l for l in saida.splitlines() if re.match(r"(partida|fim|\d+ amostras|k = 0|ext_cfg|o firmware|furuta -)", l)]
    print("\n".join(resumo))
    if not os.path.exists(csv_path):
        sys.exit("sem CSV: o ensaio não começou")

    with open(csv_path, newline="") as f:   # linha final cortada (ext_ctl morto no meio) fica de fora
        linhas = [r for r in csv.DictReader(f) if None not in r.values() and "" not in r.values()]
    if not linhas:
        sys.exit("CSV vazio: o ensaio não começou")
    dados = {k: np.array([float(r[k]) for r in linhas]) for k in linhas[0]}
    time.sleep(0.5)   # o resumo do firmware sai no fim do ensaio
    log = pede("furuta -status", 300)
    temp_fim = temperatura()
    mat = dict(dados)
    mat.update(solver=a.solver, data=agora.isoformat(timespec="seconds"), pares=" ".join(a.pares),
               temp_driver_ini=temp_ini, temp_driver_fim=temp_fim,
               duracao=a.duracao if a.duracao is not None else np.nan, saida_ext_ctl=saida, status_placa=log,
               colunas=list(linhas[0].keys()))
    os.makedirs(os.path.join(RAIZ, "ensaios"), exist_ok=True)
    mat_path = os.path.join(RAIZ, "ensaios", base + ".mat")
    savemat(mat_path, mat, do_compression=True)
    os.remove(csv_path)
    th2 = dados["theta2_ctl"]
    topo = np.mean(np.abs(th2) < 0.15) * 100
    print(f"salvo {os.path.relpath(mat_path, RAIZ)}: {len(linhas)} amostras, {topo:.0f}% com |θ2| < 0,15 rad, "
          f"atraso médio {np.nanmean(dados['atraso_ms'][1:]):.2f} ms (máx {np.nanmax(dados['atraso_ms'][1:]):.2f}), "
          f"driver {temp_ini:.1f} -> {temp_fim:.1f} °C")


if __name__ == "__main__":
    main()
