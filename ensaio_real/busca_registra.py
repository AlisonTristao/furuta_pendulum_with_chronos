"""Registra um ensaio da busca de sintonia: lê a transcrição que o TraceView gravou (run_terminal_script com o
furuta -auto) e acrescenta uma linha em ensaios/busca_noite.csv.

    python ensaio_real/busca_registra.py <transcricao.txt> "<rótulo da configuração>"

Tira das mensagens do firmware: passos perdidos no homing, temperatura do driver no início e no fim, tempo de subida,
tempo e % no topo, faixa de θ1, rms θ2, quedas e o motivo do fim. Imprime a linha registrada.
"""
import csv
import datetime
import os
import re
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
CSV = os.path.join(AQUI, "..", "ensaios", "busca_noite.csv")
ANSI = re.compile(r"\x1b\[[0-9;]*m")
CAMPOS = ["hora", "config", "passos_perdidos", "driver_ini", "driver_fim", "subida_s", "topo_s", "topo_pct",
          "theta1_min", "theta1_max", "rms_th2_graus", "quedas", "fim"]


def num(padrao, txt, conv=float):
    m = re.search(padrao, txt)
    return conv(m.group(1)) if m else ""


def le(txt):
    txt = ANSI.sub("", txt)
    faixa = re.search(r"faixa ([-+\d.]+)\.\.([-+\d.]+)", txt)
    return {
        "passos_perdidos": num(r"passos perdidos desde o último homing: ([-+\d]+)", txt, int),
        "driver_ini": num(r"controle ligado.*?driver ([\d.]+) °C", txt),
        "driver_fim": num(r"equilíbrio:.*driver ([\d.]+) °C", txt),
        "subida_s": num(r"topo em ([\d.]+) s", txt),
        "topo_s": num(r"equilíbrio: ([\d.]+) s no topo", txt),
        "topo_pct": num(r"no topo \((\d+)%\)", txt, int),
        "theta1_min": float(faixa.group(1)) if faixa else "",
        "theta1_max": float(faixa.group(2)) if faixa else "",
        "rms_th2_graus": num(r"rms θ2 ([\d.]+)°", txt),
        "quedas": num(r"(\d+) quedas", txt, int),
        "fim": num(r"fim do ensaio: ([^(\n]+)", txt, str).strip(),
    }


def main():
    arq, rotulo = sys.argv[1], sys.argv[2]
    with open(arq, encoding="utf-8", errors="replace") as f:
        linha = {"hora": datetime.datetime.now().strftime("%H:%M:%S"), "config": rotulo, **le(f.read())}
    novo = not os.path.exists(CSV)
    with open(CSV, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=CAMPOS)
        if novo:
            w.writeheader()
        w.writerow(linha)
    print(", ".join(f"{k}={v}" for k, v in linha.items()))


if __name__ == "__main__":
    main()
