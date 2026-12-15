#!/usr/bin/env python3
"""Lote de ensaios do controlador embarcado (furuta -auto) pela USB, cada um salvo em .mat.

    python ensaio_real/lote_embarcado.py COM34 --n 5 --nome ident14 [--baixa-atual] [--pausa 20]

O TraceView precisa soltar a placa antes (Desconectar no card do dispositivo): ela atende um cliente por vez.
--baixa-atual: antes do lote, baixa o ensaio que já está na PSRAM (o último rodado pelo TraceView).
Para cada ensaio: furuta -auto (zera + homing + calibração + lado + start), espera "fim do ensaio", baixa as duas
séries (como o baixa_ensaio.py) e salva ensaios/<data>_<hora>_embarcado_<nome>_<i>.mat, com o resumo do firmware
(subida, % no topo, quedas) em info.resumo. Entre os ensaios espera --pausa s (o motor esfria e o pêndulo para).
"""
import argparse
import datetime
import os
import re
import sys
import time

import numpy as np
from scipy.io import savemat

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, AQUI)
from baixa_ensaio import Placa, baixa_serie, le_info, limpa  # noqa: E402
import btp_term  # noqa: E402


def espera(placa, padrao, timeout):
    """Junta a saída do terminal até achar `padrao` (regex) ou o tempo acabar."""
    txt, fim = "", time.monotonic() + timeout
    while time.monotonic() < fim:
        for tipo, obj, carga in placa.s.frames(0.1):
            # o andamento das operações (subida, equilíbrio, fim do ensaio) chega como LOG, não como terminal
            if tipo == btp_term.TYPE_TERMINAL and obj == btp_term.TERMINAL_OUT:
                txt += carga.decode("utf-8", "replace")
            elif tipo != btp_term.TYPE_TERMINAL:
                s = carga.decode("utf-8", "replace")
                if any(p in s for p in ("subida", "equilíbrio", "fim do ensaio", "queda", "ERRO", "erro")):
                    txt += "\n" + re.sub(r"^[^A-Za-zÀ-ú]*", "", s) + "\n"
        txt = limpa(txt)
        if re.search(padrao, txt):
            return txt
    return txt


def baixa(placa, nome, resumo=""):
    for _ in range(4):   # logo depois do ensaio a resposta às vezes vem vazia (log ainda saindo): de novo
        r = placa.comando("furuta -grava_info", lambda t: "G fim" in t or "G erro" in t, espera=5)
        if "G fim" in r or "G erro" in r:
            break
        time.sleep(2)
    info = le_info(r)
    if info.get("gravando"):
        sys.exit("a placa ainda está gravando")
    rap = baixa_serie(placa, 0, info["n_rapida"], len(info["campos_rapida"])) if info["n_rapida"] else None
    len_ = baixa_serie(placa, 1, info["n_lenta"], len(info["campos_lenta"]))
    agora = datetime.datetime.now()
    saida = os.path.join(RAIZ, "ensaios", agora.strftime("%Y-%m-%d_%H%M%S") + f"_embarcado_{nome}.mat")
    mat = {"lenta": {c: len_[:, j] for j, c in enumerate(info["campos_lenta"])},
           "info": {"hz_rapida": float(info["hz"]), "Ts": info["Ts"], "data": agora.isoformat(timespec="seconds"),
                    "cfg": "\n".join(info["cfg"]), "alvo": "usb", "resumo": resumo}}
    if rap is not None:
        mat["rapida"] = {c: rap[:, j] for j, c in enumerate(info["campos_rapida"])}
    savemat(saida, mat, do_compression=True, oned_as="column")
    print(f"salvo {os.path.relpath(saida, RAIZ)}")
    return saida


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("alvo", help="COMx (USB) ou furuta.local")
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--primeiro", type=int, default=1, help="número do primeiro ensaio (para continuar um lote)")
    ap.add_argument("--nome", default="lote")
    ap.add_argument("--baixa-atual", metavar="NOME", help="baixa antes o ensaio que está na PSRAM, com este nome")
    ap.add_argument("--resumo-atual", default="", help="resumo do firmware do ensaio da PSRAM (texto)")
    ap.add_argument("--pausa", type=float, default=20)
    ap.add_argument("--chave")
    ap.add_argument("--set", nargs="*", default=[], help="secao.chave=valor aplicados (ini -set) antes do lote")
    a = ap.parse_args()

    placa = Placa(a.alvo, a.chave)
    try:
        for par in a.set:
            r = placa.comando(f"ini -set {par}", lambda t: "ini -set: " in t)
            if "success" not in r:
                sys.exit(f"ini -set {par} falhou:\n{r}")
        cfg = placa.comando("ini -show", lambda t: "ini -show: " in t)
        print("\n".join(ln for ln in cfg.splitlines() if ln.startswith(("fisico", "mpc"))))
        if a.baixa_atual:
            baixa(placa, a.baixa_atual, a.resumo_atual)
        for i in range(a.primeiro, a.primeiro + a.n):
            print(f"\n=== ensaio {i}: furuta -auto")
            if i > a.primeiro or a.baixa_atual:   # depois de um download a sessão fica muda: conexão nova
                placa.fecha()
                time.sleep(2)
                placa = Placa(a.alvo, a.chave)
            for _ in range(4):   # a placa às vezes descarta o comando ("busy, command dropped"): manda de novo
                txt = placa.comando("furuta -auto", lambda t: "auto: iniciado" in t or "dropped" in t, espera=5)
                if "auto: iniciado" in txt:
                    break
                print("  -auto não pegou, de novo:", txt.strip()[-80:])
                time.sleep(3)
            else:
                print("o -auto não foi aceito; parando o lote")
                break
            txt += espera(placa, r"fim do ensaio[^\n]*\n|auto: (erro|falhou)|ERRO", 120)
            linhas = [ln for ln in txt.splitlines() if re.match(r"\s*(subida|equilíbrio|fim do ensaio|auto|erro)", ln)]
            resumo = "\n".join(linhas)
            print(resumo)
            if "fim do ensaio" not in txt:
                print("ensaio não terminou como esperado; parando o lote")
                print(txt[-1500:])
                break
            # na mesma sessão, logo depois do ensaio, o -grava_info vem vazio: reabre a conexão para baixar
            placa.fecha()
            time.sleep(2)
            placa = Placa(a.alvo, a.chave)
            baixa(placa, f"{a.nome}_{i}", resumo)
            if i < a.primeiro + a.n - 1:
                time.sleep(a.pausa)
    finally:
        placa.fecha()


if __name__ == "__main__":
    main()
