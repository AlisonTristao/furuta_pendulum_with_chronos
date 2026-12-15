#!/usr/bin/env python3
"""Model-validation run on the real pendulum: open-loop multisine of the arm, pendulum hanging free.

    python ensaio_real/campanha/run_validation.py [--runs 3] [--tag validation] [--dry]

Copiado de furuta-chronos-acados/experiments (b377183); 14/12/2026: grava em ensaios/campanha/<tag>.

Uses the firmware operation `furuta -excita <n>` (embedded/firmware/components/furuta/excitacao.c): after the
homing, the arm follows a multisine of velocity (0.5-3 Hz, 10 components, 10 s per run, random phases, arm within
+-0.8 rad) around the middle of its travel and goes back to the middle between runs. The board fits its own
regression at the end (printed in its log); it is not applied (no -excita_usa / -excita_grava), so the controller model
stays as it is. Here the `sensores` topic (125 Hz) is recorded during the whole operation and saved as
experiments/data/<tag>/excita_<time>.mat; make_validation_figure.m then fits the pendulum model driven by the measured
arm and compares theta2.

The bridge must be running (python experiments/btp_bridge.py <COM port>) and the pendulum must hang still.
"""
import argparse, datetime, os, sys, time

import numpy as np
from scipy.io import savemat

from run_campaign import Bridge, home, driver_temperature, HERE, ROOT

DATA = os.path.join(ROOT, "ensaios", "campanha")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", type=int, default=3, help="multisine runs inside one -excita operation (1..20)")
    ap.add_argument("--tag", default="validation")
    ap.add_argument("--dry", action="store_true", help="only show the excitation settings of the board")
    a = ap.parse_args()

    b = Bridge()
    config = b.cmd("ini -show", 1000)
    sec = [l for l in config.splitlines() if l.strip().startswith(("duracao", "amplitude", "f_min", "f_max",
                                                                   "componentes", "curso", "[excita]"))]
    print("board settings (ini -show, excitation lines):\n  " + "\n  ".join(sec))
    if a.dry:
        print(b.cmd("furuta -status", 300))
        return 0

    out_dir = os.path.join(DATA, a.tag)
    os.makedirs(out_dir, exist_ok=True)
    t_ini = driver_temperature()
    home(b)
    b.subscribe("sensores", 125)
    print("  " + b.cmd(f"furuta -excita {a.runs}", 600).strip().replace("\n", "\n  "))

    t0, rows, moved, last_move = time.time(), [], False, time.time()
    cap = a.runs * 25 + 40          # 10 s run + return to the middle + regression, with slack
    try:
        while time.time() - t0 < cap:
            m = b.next_topic(0.5)
            if not m or m["topic"] != "sensores":
                continue
            v = m["v"]
            now = time.time()
            rows.append([now - t0, v["theta1"], v["theta2"], v["theta2_topo"], v["dtheta1"], v["dtheta2"]])
            if abs(v["dtheta1"]) > 1e-3:
                moved, last_move = True, now
            if moved and now - last_move > 8.0:     # arm still for 8 s after moving: the operation is over
                break
    except KeyboardInterrupt:
        b.cmd("furuta -stop", 300)
        raise
    status = b.cmd("furuta -status", 300)
    b.close()

    R = np.array(rows)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    path = os.path.join(out_dir, f"excita_{stamp}.mat")
    savemat(path, dict(t=np.arange(len(R)) * 0.008, t_pc=R[:, 0], theta1=R[:, 1], theta2=R[:, 2], theta2_topo=R[:, 3], dtheta1=R[:, 4],
                       dtheta2=R[:, 5], runs=a.runs, data=datetime.datetime.now().isoformat(timespec="seconds"),
                       config_placa=config, status_placa=status, temp_driver_ini=t_ini,
                       temp_driver_fim=driver_temperature(), topic_rate_hz=125.0), do_compression=True)
    # The board samples the topic every 8 ms (integer period of its 1 ms scheduler) but the bridge does not forward a
    # board time stamp: t = 8 ms x index, and the PC arrival time (t_pc, with USB batching) only checks for gaps.
    span = R[-1, 0] - R[0, 0]
    print(f"saved {os.path.relpath(path, ROOT)}: {len(R)} samples; PC span {span:.2f} s vs "
          f"{(len(R) - 1) * 0.008:.2f} s at 125 Hz (a big difference = lost samples)")
    print("the regression of the board is in its log (TraceView / bridge -v); nothing was applied to the model")
    return 0


if __name__ == "__main__":
    sys.exit(main())
