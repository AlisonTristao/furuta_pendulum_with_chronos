"""Baixa o último ensaio gravado na PSRAM do ESP32 (firmware/components/furuta/gravador.c) e salva um .mat.

    python ensaio_real/baixa_ensaio.py [alvo] [-o saida.mat]

alvo: furuta.local (padrão; TCP, cifrado com a chave firmware/data/furuta.key) ou a porta serial (COM8). O TraceView
precisa soltar o link antes (Desconectar no card do dispositivo): a placa atende um cliente por vez.

Como gravar: furuta -grava 1000 (padrão já é 1000 Hz), rode o ensaio (-start, -auto, -dry ou -sim) e, quando acabar,
rode este script. Ele pede furuta -grava_info e depois os blocos (furuta -dump <série> <i0>, base64 com CRC32).

O .mat tem:
  rapida  struct, a malha de 1 kHz (ou a taxa do -grava): t [s], theta1, theta2 (o do firmware: contínuo, π = embaixo),
          dtheta1 (velocidade mandada ao motor), dtheta2 (observador do encoder), a_cmd (θ̈1 pedida pelo controle)
  lenta   struct, cada período do MPC (o tópico controle): t, theta1, theta2 (como o controle vê: 0 = topo), dtheta1,
          dtheta2 (estimado), u, a, t_calc [ms], n_qp, n_it, estouros, trim
  info    struct: hz da rápida, Ts, data da gravação, configuração do ensaio (texto do ini -show)
t = 0 nas duas séries é a 1ª amostra do controle.

Pelo TraceView, sem desconectá-lo (a ferramenta MCP run_terminal_script manda os comandos pela conexão dele e grava as
respostas num arquivo, cada uma depois de uma linha "### <comando>"):
  1. run_terminal_script lines ["furuta -grava_info"], until "G fim|G erro", path <info.txt>
  2. python ensaio_real/baixa_ensaio.py --comandos <info.txt>   -> a lista JSON dos furuta -dump (lines do passo 3)
  3. run_terminal_script com essa lista, until "dump: (success|fail)", path <dump.txt> (em partes de algumas centenas de
     linhas, append true a partir da 2ª)
  4. python ensaio_real/baixa_ensaio.py --transcricao <info.txt>,<dump.txt> -o saida.mat
"""
import json
import argparse
import base64
import datetime
import os
import re
import struct
import sys
import time
import zlib

import numpy as np
from scipy.io import savemat

AQUI = os.path.dirname(os.path.abspath(__file__))
TK = os.path.join(AQUI, "..", "firmware", "components", "TraceKit", "tools")
sys.path.insert(0, TK)
import btp_term  # noqa: E402  (TraceKit: sessão BTP, terminal)


class Placa:
    def __init__(self, alvo, chave):
        serial = re.match(r"^(COM\d+|/dev/)", alvo, re.IGNORECASE)
        self.link = btp_term.SerialPort(alvo, 921600) if serial else btp_term.TcpPort(alvo)
        key = None
        if not serial or chave:
            import btp_ota
            key = btp_ota.key_from_file(chave or os.path.join(AQUI, "..", "firmware", "data", "furuta.key"))
        self.s = btp_term.Session(self.link, key, timeout_ms=10000)
        if not self.s.hello():
            sys.exit("sem resposta da placa (o TraceView ainda está conectado? Desconecte-o e tente de novo)")

    def comando(self, linha, fim, espera=3.0):
        """Manda a linha e junta a saída até `fim(texto)` dar True (ou o tempo acabar)."""
        self.s.send(btp_term.TYPE_TERMINAL, btp_term.TERMINAL_IN, (linha + "\n").encode())
        txt, t_fim = "", time.monotonic() + espera
        while time.monotonic() < t_fim:
            for tipo, obj, carga in self.s.frames(0.05):
                if tipo == btp_term.TYPE_TERMINAL and obj == btp_term.TERMINAL_OUT:
                    txt += carga.decode("utf-8", "replace")
            txt = limpa(txt)
            if fim(txt):
                return txt
        return txt

    def fecha(self):
        self.link.close()


ANSI = re.compile(r"\[[0-9;]*m")


class Transcricao:
    """As respostas que o TraceView gravou (run_terminal_script), no lugar da placa: comando(linha) devolve a resposta
    gravada para aquela linha. Num link lento (BLE) a resposta de um comando pode acabar depois do tempo de espera e
    cair na seção do comando seguinte: os blocos do -dump são procurados no fluxo inteiro (as seções emendadas, sem
    as linhas ###), pelo cabeçalho; o CRC confere."""

    def __init__(self, arquivos):
        self.resp, fluxo = {}, ""
        for arq in arquivos:
            with open(arq, encoding="utf-8", errors="replace") as f:
                txt = f.read()
            partes = re.split(r"(?m)^### (.*)\n", txt)
            for linha, resp in zip(partes[1::2], partes[2::2]):
                self.resp[linha.strip()] = limpa(resp)
            # o TraceView fecha cada seção com "\n": tirar junto com o cabeçalho emenda uma linha cortada no meio
            fluxo += re.sub(r"\n### [^\n]*\n", "", "\n" + txt)
        self.fluxo = limpa(fluxo)

    def comando(self, linha, fim, espera=3.0):
        m = re.match(r"furuta -dump (\d+), (\d+)$", linha)
        if m:
            b = re.search(rf"(?m)^B {m[1]} {m[2]} \d+ [0-9a-f]{{8}}\n[A-Za-z0-9+/=]*\n", self.fluxo)
            if b:
                return b[0]
        if linha not in self.resp:
            sys.exit(f"a transcrição não tem a resposta de {linha!r}")
        return self.resp[linha]

    def fecha(self):
        pass


def comandos_dump(info):
    """As linhas furuta -dump de todos os blocos (gravador.c: BLOCO_BYTES 1344 por resposta)."""
    linhas = []
    for serie, n, campos in ((0, info["n_rapida"], info["campos_rapida"]), (1, info["n_lenta"], info["campos_lenta"])):
        por_bloco = 1344 // (4 * len(campos))
        linhas += [f"furuta -dump {serie}, {i0}" for i0 in range(0, n, por_bloco)]
    return linhas


def limpa(txt):
    """O terminal da TraceKit colore e prefixa as linhas de log com "! ": tira os dois."""
    return re.sub(r"(?m)^! ", "", ANSI.sub("", txt).replace("\r\n", "\n"))


def le_info(txt):
    info = {"cfg": []}
    for ln in txt.splitlines():
        p = ln.split()
        if len(p) < 2 or p[0] != "G":
            continue
        if p[1] == "erro":
            sys.exit("placa: " + ln[8:])
        if p[1] == "gravando":
            info["gravando"] = int(p[2])
        elif p[1] == "rapida":
            info["n_rapida"], info["hz"], info["campos_rapida"] = int(p[2]), int(p[3]), p[4:]
        elif p[1] == "lenta":
            info["n_lenta"], info["Ts"], info["campos_lenta"] = int(p[2]), float(p[3]), p[4:]
        elif p[1] == "cfg":
            info["cfg"].append(ln[6:])
    if "n_rapida" not in info or "n_lenta" not in info:
        sys.exit("resposta inesperada ao furuta -grava_info:\n" + txt)
    return info


BLOCO = re.compile(r"^B (\d) (\d+) (\d+) ([0-9a-f]{8})\n([A-Za-z0-9+/=]*)\n", re.MULTILINE)


def baixa_serie(placa, serie, n, campos):
    dados, i0 = bytearray(), 0
    tam = 4 * campos
    t_ini = time.monotonic()
    while i0 < n:
        for tentativa in range(4):
            txt = placa.comando(f"furuta -dump {serie}, {i0}", lambda t: BLOCO.search(t) or "erro" in t)
            m = BLOCO.search(txt)
            if m and int(m[1]) == serie and int(m[2]) == i0:
                bloco = base64.b64decode(m[5])
                if len(bloco) == int(m[3]) * tam and zlib.crc32(bloco) & 0xFFFFFFFF == int(m[4], 16) and m[3] != "0":
                    break
            print(f"  bloco {serie}/{i0}: falhou, de novo ({txt.strip()[:80]!r})")
        else:
            sys.exit(f"série {serie}: o bloco em {i0} falhou 4 vezes")
        dados += bloco
        i0 += int(m[3])
        print(f"\r  série {'rápida' if serie == 0 else 'lenta'}: {i0}/{n} ({time.monotonic() - t_ini:.0f} s)",
              end="", flush=True)
    print()
    return np.frombuffer(bytes(dados), dtype="<f4").reshape(-1, campos).astype(np.float64)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("alvo", nargs="?", default="furuta.local", help="furuta.local (TCP) ou COMx")
    ap.add_argument("-o", "--saida", help="arquivo .mat (padrão: ensaio_real/ensaios/swingup_<data>.mat)")
    ap.add_argument("--chave", help="arquivo de chave do TCP (padrão firmware/data/furuta.key)")
    ap.add_argument("--sem-rapida", action="store_true", help="só a série lenta (link lento: BLE)")
    ap.add_argument("--comandos", metavar="INFO",
                    help="lê a resposta do furuta -grava_info gravada pelo TraceView e imprime a lista JSON dos -dump")
    ap.add_argument("--transcricao", metavar="ARQS",
                    help="arquivos gravados pelo TraceView (run_terminal_script), separados por vírgula, no lugar "
                         "da placa")
    a = ap.parse_args()

    if a.comandos:
        info = le_info(Transcricao([a.comandos]).comando("furuta -grava_info", None))
        if a.sem_rapida:
            info["n_rapida"] = 0
        print(json.dumps(comandos_dump(info)))
        return
    placa = Transcricao(a.transcricao.split(",")) if a.transcricao else Placa(a.alvo, a.chave)
    try:
        info = le_info(placa.comando("furuta -grava_info", lambda t: "G fim" in t or "G erro" in t))
        if info.get("gravando"):
            sys.exit("a placa ainda está gravando: espere o fim do ensaio")
        print(f"gravado: rápida {info['n_rapida']} amostras a {info['hz']} Hz, lenta {info['n_lenta']} (Ts "
              f"{info['Ts'] * 1e3:.0f} ms)")
        if info["n_lenta"] == 0:
            sys.exit("nada gravado: rode um ensaio primeiro")
        rap = baixa_serie(placa, 0, info["n_rapida"], len(info["campos_rapida"])) if info["n_rapida"] and not a.sem_rapida else None
        len_ = baixa_serie(placa, 1, info["n_lenta"], len(info["campos_lenta"]))
    finally:
        placa.fecha()

    agora = datetime.datetime.now()
    saida = a.saida or os.path.join(AQUI, "ensaios", agora.strftime("swingup_%Y%m%d_%H%M%S.mat"))
    mat = {
        "lenta": {c: len_[:, j] for j, c in enumerate(info["campos_lenta"])},
        "info": {"hz_rapida": float(info["hz"]), "Ts": info["Ts"], "data": agora.isoformat(timespec="seconds"),
                 "cfg": "\n".join(info["cfg"]), "alvo": "traceview" if a.transcricao else a.alvo},
    }
    if rap is not None:
        mat["rapida"] = {c: rap[:, j] for j, c in enumerate(info["campos_rapida"])}
    savemat(saida, mat, do_compression=True, oned_as="column")
    dur = len_[-1, 0] if len(len_) else 0
    print(f"salvo {saida} ({dur:.1f} s de ensaio)")
    if rap is not None and len(rap) > 1:
        dt = np.diff(rap[:, 0])
        print(f"rápida: passo médio {dt.mean() * 1e3:.3f} ms, máx {dt.max() * 1e3:.2f} ms "
              f"({np.sum(dt > 1.5 / info['hz'])} buracos)")


if __name__ == "__main__":
    main()
