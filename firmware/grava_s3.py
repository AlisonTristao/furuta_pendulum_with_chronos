# Gravação sem BOOT/RESET (extra_scripts do platformio.ini). Antes do upload:
#   - placa no modo de gravação (USB-Serial-JTAG, 303A:1001): grava nela;
#   - firmware rodando (porta "furuta", 303A:4001): manda "btp -bootloader" pelo btp_term.py da TraceKit (a placa
#     devolve a USB ao USB-Serial-JTAG e reinicia no modo de gravação da ROM, por 30 s) e espera até 20 s a porta do
#     ROM aparecer (o Windows demora mais que a espera do PlatformIO).
# O esptool sai com watchdog_reset (board_upload.after_reset), que limpa o pedido de gravação e roda o app.
import os
import subprocess
import sys
import time

Import("env")  # noqa: F821  (SCons)

ESPRESSIF = 0x303A
PID_JTAG, PID_APP = 0x1001, 0x4001
BTP_TERM = os.path.join(env.subst("$PROJECT_DIR"), "components", "TraceKit", "tools", "btp_term.py")  # noqa: F821


def _porta(pid):
    from serial.tools import list_ports
    achadas = [p for p in list_ports.comports() if p.vid == ESPRESSIF and p.pid == pid]
    if not achadas:
        return None
    # USB-Serial-JTAG tem duas interfaces com COM: a serial é a .0 (MI_00)
    achadas.sort(key=lambda p: (not (p.location or "").endswith(".0"), p.device))
    return achadas[0].device


def _antes_do_upload(source, target, env):
    jtag = _porta(PID_JTAG)
    if not jtag:
        app = _porta(PID_APP)
        if not app:
            print("grava_s3: nenhuma placa (nem 'furuta' nem USB-JTAG). Segure BOOT, aperte RESET, solte BOOT.")
            env.Exit(1)
        print("grava_s3: btp -bootloader em %s (feche o TraceView se a porta estiver ocupada)" % app)
        r = subprocess.run([sys.executable, BTP_TERM, app, "btp -bootloader", "--wait", "0.5"],
                           env=dict(os.environ, PYTHONIOENCODING="utf-8"))
        if r.returncode != 0:
            print("grava_s3: %s não respondeu ao btp -bootloader (TraceView com a porta?)" % app)
            env.Exit(1)
        t0 = time.time()
        while not jtag and time.time() - t0 < 20:
            time.sleep(0.3)
            jtag = _porta(PID_JTAG)
        if not jtag:
            print("grava_s3: a porta do ROM não apareceu em 20 s. Segure BOOT, aperte RESET, solte BOOT.")
            env.Exit(1)
        time.sleep(1.0)   # o driver do Windows termina de subir a porta
    print("grava_s3: gravando em %s" % jtag)
    env.Replace(UPLOAD_PORT=jtag)


env.AddPreAction("upload", _antes_do_upload)  # noqa: F821
env.AddPreAction("uploadfs", _antes_do_upload)  # noqa: F821  (data/ -> LittleFS: furuta.key, wifi.txt)
