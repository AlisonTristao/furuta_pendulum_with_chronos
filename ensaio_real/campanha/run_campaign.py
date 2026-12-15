#!/usr/bin/env python3
"""(Adaptado de furuta-chronos-acados/experiments/run_campaign.py @ b377183 para este repositório: ensaio_real/
ensaio_ext.py e ext_ctl*.exe daqui (β = J2 + m2 l2²), BASE = valores de 14/12 depois de cada ini -reset, dados em
ensaios/campanha/<tag>.)

Experimental campaign on the real Furuta pendulum: CHRONOS on the ESP32 x CHRONOS on the PC x acados on the PC.

    python experiments/run_campaign.py check
    python experiments/run_campaign.py run --runs 10 [--arms esp32,chronos_pc,acados_pc] [--duration 15]
                                           [--esp32-common] [--esp32-set mpc.l_max=1 ...] [--auto 30] [--tag final]
    python experiments/run_campaign.py run --dry ...       (prints the plan, touches nothing)

The board is driven through the local bridge (btp_bridge.py: 127.0.0.1:5170, JSON lines), as
embedded/pc/ensaio_ext.py does:

  esp32       CHRONOS embedded on the ESP32 (the controller of the firmware, float). The `controle` topic is recorded
              here, one sample per Ts (t_calc = time of the NMPC on the ESP32).
  chronos_pc  CHRONOS (C port) on this PC, through ensaio_ext.py / ext_ctl.exe (firmware in `furuta -ext` mode).
  acados_pc   acados on this PC, through ensaio_ext.py / ext_ctl_acados_N40.exe.

The PC arms solve the N40 problem of the simulation study (COMMON below: N40 uniform, Q, Rdu, a_max, tau_max); acados
with a single SQP iteration per sample (RTI). In both PC arms the control input of sample k is applied at
k+1, as on the ESP32, so the USB latency (a few ms) does not change the loop as long as it stays below Ts.

The arms are interleaved and the order rotates every round (A B C, B C A, C A B, ...), so slow drifts (driver and motor
temperature, table) spread over all arms. Before each run the pendulum must hang still: by default the script waits
for Enter; with --auto <s> it waits that many seconds instead. Every run is saved as experiments/data/<tag>/*.mat and
summarised in experiments/data/<tag>/runs.csv. Ctrl+C stops the current run (furuta -stop) and the campaign.
"""
import argparse, csv, datetime, json, os, re, shutil, socket, subprocess, sys, time

import numpy as np
from scipy.io import savemat

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))   # raiz deste repositório
EMBEDDED = os.path.join(ROOT, "ensaio_real")
ENSAIO_EXT = os.path.join(EMBEDDED, "ensaio_ext.py")
PORT, DEVICE = 5170, "furuta"
TS = 0.02

# N40 problem of the simulation study (furuta.ini keys): only for the PC arms (ext_ctl applies them locally)
# a_max/tau_max como na simulação (furuta_config.m). 14/12/2026: testado desligar (a_max 0) porque o CHRONOS N40 real
# não subia de uma vez; a causa era o max_iter do Newton (10 na placa x 100 na simulação), não o a_max: com
# mpc.max_iter=100 ele captura em 0,68 s com 100 % no topo também com a_max 300 / tau_max 0,41.
COMMON = ["mpc.Np=40", "mpc.horizonte=0.8", "mpc.Q=10,100,10,1", "mpc.Rdu=750", "mpc.peso_exp=0",
          "mpc.a_max=300", "mpc.tau_max=0.41"]
# 14/12/2026: J2, mu2 (furuta -ident), sintonia do artigo e impulso 50/300 (= comum/furuta.ini; a placa volta ao
# furuta.ini gravado no firmware a cada ini -reset, então vão no ini -set do braço ESP32 e nos pares dos braços PC)
BASE = ["fisico.I2=2.750e-05", "fisico.mu2=1.113e-04", "mpc.Q=10,100,10,1", "mpc.Rdu=750", "ensaio.impulso_a=50",
        "ensaio.impulso_ms=300"]
# Firmware problem (furuta.ini: N6, variable step) as it swings up on the real plant: without the hard a/tau limits
# (with them the qLPV swing-up fails) and to the +pi side (ini -reset sets lado=-1, which hits the end stop).
FIRMWARE = BASE + ["mpc.a_max=0", "mpc.tau_max=0", "ensaio.lado=1"]
ARMS = {
    "esp32":       dict(label="CHRONOS (ESP32), N6", solver=None,      extra=FIRMWARE),
    "chronos_pc6": dict(label="CHRONOS (PC), N6",    solver="chronos", extra=FIRMWARE),
    "chronos_pc":  dict(label="CHRONOS (PC), N40",   solver="chronos", extra=BASE + COMMON + ["ensaio.lado=1", "mpc.max_iter=100"]),   # Newton <= 100 por QP, como na simulação (chronos.max_iter)
    "acados_pc":   dict(label="acados (PC), N40",    solver="acados",  extra=BASE + COMMON + ["ensaio.lado=1", "mpc.l_max=1"]),
}
UPRIGHT, CAPTURE = 0.35, 0.3


class Bridge:
    """One connection to the TraceView bridge: commands and topic subscriptions (JSON lines)."""

    def __init__(self, timeout=15):
        self.s = socket.create_connection(("127.0.0.1", PORT), timeout=timeout)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.f = self.s.makefile("rb")
        hello = json.loads(self.f.readline())
        if hello.get("hello") != "traceview":
            raise RuntimeError(f"unexpected hello from the bridge: {hello}")
        self.id = 0

    def close(self):
        try:
            self.s.close()
        except OSError:
            pass

    def _send(self, msg):
        self.id += 1
        msg["id"] = self.id
        self.s.sendall((json.dumps(msg) + "\n").encode())
        return self.id

    def _reply(self, i):
        while True:
            m = json.loads(self.f.readline())
            if m.get("id") == i and "topic" not in m:
                return m

    def cmd(self, text, wait_ms=600):
        m = self._reply(self._send({"op": "command", "device": DEVICE, "text": text, "wait_ms": wait_ms}))
        out = m.get("output") or m.get("error") or ""
        return re.sub(r"\x1b\[[0-9;]*m", "", out).replace("\r", "")

    def subscribe(self, topic, rate):
        m = self._reply(self._send({"op": "subscribe", "device": DEVICE, "topic": topic, "rate": rate}))
        if not m.get("ok"):
            raise RuntimeError(f"subscribe {topic} refused: {m}")

    def next_topic(self, timeout):
        """Next topic message (dict) or None after `timeout` s without any line."""
        self.s.settimeout(timeout)
        try:
            while True:
                line = self.f.readline()
                if not line:
                    raise ConnectionError("the bridge closed the connection")
                m = json.loads(line)
                if "topic" in m:
                    return m
        except (socket.timeout, TimeoutError):
            return None
        finally:
            self.s.settimeout(15)


def start_bridge(com):
    """btp_bridge.py on `com` as a child process, once it accepts connections."""
    p = subprocess.Popen([sys.executable, os.path.join(HERE, "btp_bridge.py"), com], cwd=ROOT,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(40):
        try:
            socket.create_connection(("127.0.0.1", PORT), 1).close()
            time.sleep(1.0)
            return p
        except OSError:
            time.sleep(0.5)
    p.kill()
    raise RuntimeError("the bridge did not start")


def driver_temperature():
    """Driver temperature [degC] from the `temperatura` topic (NaN if it does not arrive)."""
    try:
        b = Bridge(timeout=5)
        b.subscribe("temperatura", 2)
        end = time.time() + 4
        while time.time() < end:
            m = b.next_topic(1.0)
            if m and m["topic"] == "temperatura":
                b.close()
                return float(m["v"]["driver"])
        b.close()
    except Exception:
        pass
    return float("nan")


def home(b):
    print("  " + b.cmd("furuta -home").strip().splitlines()[0])
    for _ in range(60):
        time.sleep(0.5)
        if "malha READY" in b.cmd("furuta -status", 300):
            return
    raise RuntimeError("homing did not reach READY (see the board log in TraceView)")


def run_esp32(duration, sets, base):
    """CHRONOS embedded: ini -set, homing, furuta -start, record the `controle` topic until the run ends."""
    t_ini = driver_temperature()
    b = Bridge()
    b.cmd("ini -reset")
    for p in [f"ensaio.duracao={duration:g}"] + sets:
        out = b.cmd(f"ini -set {p.replace(',', ' ')}").strip()   # lists go with spaces: mpc.Q=10 100 10 1
        if re.search(r"(?i)\berr", out):
            raise RuntimeError(f"ini -set {p}: {out}")
    home(b)
    config = b.cmd("ini -show", 1000)
    # Without a new event the board re-sends its last sample at the subscribed rate (all zeros before the first run,
    # the last one of the previous run after it): both are skipped below, as in ext_ctl.c.
    b.subscribe("controle", 1.0 / TS)
    print("  " + b.cmd("furuta -start", 300).strip().splitlines()[0])
    rows, k_last, last_new, started = {}, -1, time.time(), False
    try:
        while True:
            m = b.next_topic(0.5)
            now = time.time()
            if now - last_new > (2.0 if started else 65.0):
                break
            if not m or m["topic"] != "controle":
                continue
            v = m["v"]
            if v["t"] == 0 and v["theta1"] == 0 and v["theta2"] == 0 and v["dtheta1"] == 0:
                continue
            k = int(round(v["t"] / TS))
            if (not started and k > 2) or k <= k_last:
                continue
            started, k_last, last_new = True, k, now
            rows[k] = v
    except KeyboardInterrupt:
        b.cmd("furuta -stop", 300)
        raise
    status = b.cmd("furuta -status", 300)
    b.close()
    if not rows:
        raise RuntimeError("no sample of the `controle` topic: the run did not start")
    ks = np.array(sorted(rows))
    col = lambda n: np.array([float(rows[k][n]) for k in ks])
    th2 = np.unwrap(col("theta2"))   # the topic sends theta2 in [-pi, pi), 0 = upright
    th2 -= 2 * np.pi * np.round((th2[0] + np.pi) / (2 * np.pi))   # hanging at -pi at the start, as ext_ctl
    d = dict(k=ks.astype(float), t=ks * TS, theta1=col("theta1"), theta2=th2 + np.pi, dtheta1=col("dtheta1"),
             dtheta2=col("dtheta2"), theta2_ctl=th2, dtheta2_ctl=col("dtheta2"), u=col("u"), a=col("a"),
             n_qp=col("n_qp"), n_it=col("n_it"), t_calc_ms=col("t_calc"), atraso_ms=np.full(len(ks), np.nan),
             atrasados=col("estouros"))
    missing = int(ks[-1] - ks[0] + 1 - len(ks))
    mat = dict(d, solver="chronos_esp32", data=datetime.datetime.now().isoformat(timespec="seconds"),
               pares=" ".join(sets), duracao=duration, config_placa=config, status_placa=status,
               temp_driver_ini=t_ini, temp_driver_fim=driver_temperature(), amostras_perdidas=missing,
               colunas=list(d.keys()))
    path = base + ".mat"
    savemat(path, mat, do_compression=True)
    if missing:
        print(f"  warning: {missing} samples of the topic did not arrive (gaps in k)")
    return path


def run_pc(solver, duration, extra, base):
    """CHRONOS or acados on the PC: ensaio_ext.py (homing, ext_ctl, .mat in embedded/runs/)."""
    tag = os.path.basename(base)
    cmd = [sys.executable, ENSAIO_EXT, solver, "--duracao", f"{duration:g}", "--nome", tag, *extra]
    p = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=900)
    out = p.stdout + p.stderr
    for line in out.splitlines():
        if re.match(r"(rodando|partida|fim|salvo|READY|\d+ amostras)", line.strip()):
            print("  " + line.strip())
    m = re.search(r"salvo (\S+\.mat)", out)
    if p.returncode or not m:
        raise RuntimeError("ensaio_ext.py failed:\n" + out[-2000:])
    src = os.path.join(ROOT, m.group(1))
    shutil.copy2(src, base + ".mat")
    return base + ".mat"


def metrics(path):
    """Same definitions as sim/furuta_metrics.m (theta2 as the controller saw it, 0 = upright)."""
    from scipy.io import loadmat
    m = loadmat(path, squeeze_me=True)
    t, th, tc = m["t"], m["theta2_ctl"], m["t_calc_ms"]
    w = (th + np.pi) % (2 * np.pi) - np.pi
    up = np.abs(w) < UPRIGHT
    r = dict(capture=np.nan, upright=np.nan, rms_t2=np.nan, falls=np.nan)
    i = np.flatnonzero(np.abs(w) < CAPTURE)
    if i.size:
        t_up = t[i[0]]
        edges = np.diff(np.r_[0, up.astype(int), 0])
        i0, i1 = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1) - 1
        long = np.flatnonzero(t[i1] - t[i0] >= 1.0)
        if long.size:
            r["capture"] = t[i0[long[0]]]
        r["falls"] = int(np.sum((i1 < len(t) - 1) & (t[i1] > t_up)))
        r["upright"] = 100 * np.mean(up[t >= t_up])
        msk = up & (t > t_up + 1.0)
        if msk.any():
            r["rms_t2"] = np.degrees(np.sqrt(np.mean(w[msk] ** 2)))
    r.update(tc_mean=np.nanmean(tc), tc_max=np.nanmax(tc), n=len(t))
    return r


def check():
    ok = True
    for name in ["ext_ctl.exe", "ext_ctl_acados_N40.exe"]:
        p = os.path.join(EMBEDDED, name)
        print(f"{'ok ' if os.path.exists(p) else 'MISSING'} {os.path.relpath(p, ROOT)}")
        ok &= os.path.exists(p)
    try:
        b = Bridge(timeout=5)
        print("ok  bridge at 127.0.0.1:5170")
        print("    " + b.cmd("furuta -status", 300).strip().replace("\n", "\n    "))
        b.close()
        print(f"    driver temperature: {driver_temperature():.1f} degC")
    except Exception as e:
        ok = False
        print(f"NO  bridge: {e}\n    (start it with: python ensaio_real/campanha/btp_bridge.py <COM port>)")
    return 0 if ok else 1


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["check", "run"])
    ap.add_argument("--runs", type=int, default=10, help="runs per arm")
    ap.add_argument("--arms", default="esp32,chronos_pc6,chronos_pc,acados_pc")
    ap.add_argument("--duration", type=float, default=15.0, help="duration of each run [s] (45 deg step at half)")
    ap.add_argument("--esp32-set", nargs="*", default=[], help="ini -set pairs for the embedded arm (default: the "
                    "furuta.ini built into the firmware)")
    ap.add_argument("--esp32-common", action="store_true", help="the embedded arm also solves the N40 problem "
                    "(COMMON), followed by the --esp32-set pairs (e.g. mpc.l_max=1)")
    ap.add_argument("--pc-set", nargs="*", default=[], help="extra pairs for both PC arms, after COMMON "
                    "(e.g. ensaio.lado=1 mpc.a_max=0)")
    ap.add_argument("--pc-firmware", action="store_true", help="the PC arms solve the firmware problem (furuta.ini: "
                    "N6, variable step) instead of COMMON; acados uses ext_ctl_acados.exe (N6)")
    ap.add_argument("--auto", type=float, default=None, help="wait this many seconds between runs instead of Enter")
    ap.add_argument("--tag", default=datetime.date.today().isoformat())
    ap.add_argument("--start", type=int, default=1, help="first round (to resume an interrupted campaign)")
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--fresh-bridge", metavar="COM", default=None, help="start btp_bridge.py on this port for each "
                    "run and stop it after (and retry the run once): the Windows USB link sometimes drops after a run")
    a = ap.parse_args()
    if a.what == "check":
        return check()

    if a.esp32_common:
        a.esp32_set = COMMON + a.esp32_set
    arms = a.arms.split(",")
    if a.pc_firmware:
        for x in ("chronos_pc", "acados_pc"):
            ARMS[x]["extra"] = [p for p in ARMS[x]["extra"] if p not in COMMON]
    for x in arms:
        if x not in ARMS:
            sys.exit(f"unknown arm {x} (known: {', '.join(ARMS)})")
    out = os.path.join(ROOT, "ensaios", "campanha", a.tag)
    plan = []
    for r in range(a.start, a.runs + 1):
        s = (r - 1) % len(arms)
        plan += [(r, x) for x in arms[s:] + arms[:s]]
    print(f"{len(plan)} runs of {a.duration:g} s -> {os.path.relpath(out, ROOT)}")
    for r, x in plan:
        print(f"  round {r:2d}: {ARMS[x]['label']}")
    if a.dry:
        for x in arms:
            print(f"{x}: " + " ".join(ARMS[x]["extra"] + (a.esp32_set if x == "esp32" else a.pc_set)))
        return 0
    os.makedirs(out, exist_ok=True)
    log = os.path.join(out, "runs.csv")
    new = not os.path.exists(log)
    with open(log, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["round", "arm", "file", "capture_s", "upright_pct", "rms_t2_deg", "falls", "tc_mean_ms",
                        "tc_max_ms", "samples", "time"])
        for n, (r, x) in enumerate(plan):
            if n:
                if a.auto is None:
                    input("\npendulum hanging still? Enter to go on (Ctrl+C ends the campaign) ")
                else:
                    print(f"\nwaiting {a.auto:g} s for the pendulum to settle")
                    time.sleep(a.auto)
            arm = ARMS[x]
            stamp = datetime.datetime.now().strftime("%H%M%S")
            base = os.path.join(out, f"r{r:02d}_{x}_{stamp}")
            print(f"\n[{n + 1}/{len(plan)}] round {r}: {arm['label']}")
            path = None
            for attempt in (1, 2) if a.fresh_bridge else (1,):
                bridge = start_bridge(a.fresh_bridge) if a.fresh_bridge else None
                try:
                    if x == "esp32":
                        path = run_esp32(a.duration, arm["extra"] + a.esp32_set, base)
                    else:
                        path = run_pc(arm["solver"], a.duration, arm["extra"] + a.pc_set, base)
                    break
                except KeyboardInterrupt:
                    print("\nstopped")
                    return 1
                except Exception as e:
                    print(f"  FAILED (attempt {attempt}): {str(e)[-300:]}")
                finally:
                    if bridge:
                        bridge.terminate(); bridge.wait(5)
            if path is None:
                w.writerow([r, x, "", "", "", "", "", "", "", "", stamp]); f.flush()
                continue
            M = metrics(path)
            print(f"  capture {M['capture']:.2f} s | upright {M['upright']:.0f}% | rms theta2 {M['rms_t2']:.2f} deg | "
                  f"falls {M['falls']} | t_c {M['tc_mean']:.2f} ms (max {M['tc_max']:.2f}) | {os.path.basename(path)}")
            w.writerow([r, x, os.path.basename(path), f"{M['capture']:.3f}", f"{M['upright']:.1f}",
                        f"{M['rms_t2']:.3f}", M["falls"], f"{M['tc_mean']:.3f}", f"{M['tc_max']:.3f}", M["n"], stamp])
            f.flush()
    print(f"\ndone: {log}\nfigures and table: matlab -batch make_experiment_figures")
    return 0


if __name__ == "__main__":
    sys.exit(main())
