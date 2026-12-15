#!/usr/bin/env python3
"""(Cópia de furuta-chronos-acados/experiments/btp_bridge.py @ b377183, caminho da TraceKit deste repositório.)

Local stand-in for the script bridge of TraceView: 127.0.0.1:5170, JSON lines, talking BTP to the board on USB.

    python ensaio_real/campanha/btp_bridge.py [COM6] [--port 5170] [-v]

The public TraceView (5.1.1) has no script bridge, but ext_ctl.exe, ensaio_ext.py and run_campaign.py talk to one.
This program offers the same interface, so they run unchanged:

  -> {"hello": "traceview"}                                              on connect
  <- {"id": 1, "op": "command", "device": "furuta", "text": "...", "wait_ms": 600}
  -> {"id": 1, "ok": true, "output": "..."}                              terminal output of the command
  <- {"op": "command", "device": "furuta", "text": "..."}                no id: sent, no reply (furuta -a k, a, u)
  <- {"id": 2, "op": "subscribe", "device": "furuta", "topic": "controle", "rate": 50}
  -> {"id": 2, "ok": true}, then {"topic": "controle", "device": "furuta", "v": {field: value, ...}} per sample

On the board side it is a BTP session on the serial link (TraceKit tools/btp_term.py for framing and the
handshake): the manifest gives the topics and their PACKED_LE schemas, SUBSCRIBE leases are renewed every
second, and a targeted MANIFEST_REQUEST every 2 s keeps the session watchdog fed. Commands go to the shell as
TERMINAL_IN lines. TraceView must be closed (or disconnected from the board): the board talks to one client.
"""
import argparse, json, math, os, socket, struct, sys, threading, time, zlib

HERE = os.path.dirname(os.path.abspath(__file__))
# BTP framing and handshake from TraceKit (git submodule of the firmware)
sys.path.insert(0, os.path.join(HERE, "..", "..", "firmware", "components", "TraceKit", "tools"))
import btp_term as B  # noqa: E402

TYPE_TELEMETRY = 0x01
MANIFEST_REQUEST, MANIFEST_DATA, SUBSCRIBE, SUBSCRIBE_RESULT = 0x0003, 0x0004, 0x0005, 0x0006
WIRE = {1: "<B", 2: "<H", 3: "<I", 4: "<Q", 5: "<b", 6: "<h", 7: "<i", 8: "<q", 9: "<f", 10: "<d", 11: "<B",
        12: "<B", 13: "<H"}
VERBOSE = False


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


class Reader:
    """Little-endian cursor over a payload."""

    def __init__(self, b, i=0):
        self.b, self.i = b, i

    def take(self, fmt):
        v = struct.unpack_from(fmt, self.b, self.i)
        self.i += struct.calcsize(fmt)
        return v if len(v) > 1 else v[0]

    def utf8(self):
        n = self.take("<H")
        s = self.b[self.i:self.i + n].decode("utf-8", "replace")
        self.i += n
        return s


def parse_manifest(p):
    """Topics of one MANIFEST_DATA: (source_id, boot_id, revision, {topic_id: topic})."""
    r = Reader(p)
    r.take("<III")                                   # request reference
    status, flags, err, fmt = r.take("<BBHH")
    if status != 0:
        return None
    r.take("<H")
    revision = r.take("<I")
    r.i += 16                                        # source uuid
    src, boot = r.take("<II")
    r.take("<BBHH")                                  # role, flags, catalog index/count
    n_topics, n_actions = r.take("<HH")
    r.utf8()                                         # source name
    if fmt >= 2:
        for _ in range(r.take("<H")):
            r.utf8(); r.utf8(); r.utf8()
    topics = {}
    for _ in range(n_topics):
        size = r.take("<I")
        end = r.i + size
        tid, sv, enc, tflags, nf, maxr = r.take("<HHBBHI")
        name = r.utf8(); r.utf8()
        fields = []
        for _ in range(nf):
            fsize = r.take("<I")
            fend = r.i + fsize
            fid, order, ftype, fflags, count, maxcount = r.take("<HHBBHH")
            scale, offset = r.take("<dd")
            if fmt >= 3 and fflags & 4:
                r.take("<dd")
            r.take("<H")                             # enum count
            fname = r.utf8()
            r.i = fend                               # unit, description and enum entries: not needed
            fields.append(dict(name=fname, order=order, type=ftype, flags=fflags, count=count, scale=scale,
                               offset=offset))
        fields.sort(key=lambda f: f["order"])
        topics[tid] = dict(id=tid, name=name, schema=sv, encoding=enc, fields=fields, max_mhz=maxr)
        r.i = end
    return src, boot, revision, topics


def decode_packed(topic, p):
    """PACKED_LE sample -> {field: value} (scale/offset applied), or None if it does not fit the schema."""
    if len(p) < 2 or struct.unpack_from("<H", p)[0] != topic["schema"]:
        return None
    nullable = [f for f in topic["fields"] if f["flags"] & 1]
    i = 2
    present = set()
    if nullable:
        nb = (len(nullable) + 7) // 8
        bits = int.from_bytes(p[i:i + nb], "little")
        present = {f["name"] for k, f in enumerate(nullable) if bits >> k & 1}
        i += nb
    v = {}
    try:
        for f in topic["fields"]:
            if f["flags"] & 1 and f["name"] not in present:
                v[f["name"]] = None
                continue
            fmt = WIRE[f["type"]]
            w = struct.calcsize(fmt)
            n = f["count"]
            if f["flags"] & 2:
                n = struct.unpack_from("<H", p, i)[0]; i += 2
            vals = []
            for _ in range(max(n, 1) if n else 1):
                x = struct.unpack_from(fmt, p, i)[0]; i += w
                if f["type"] not in (11, 12, 13):
                    x = x * f["scale"] + f["offset"] if (f["scale"] != 1 or f["offset"] != 0) else x
                if isinstance(x, float) and not math.isfinite(x):
                    x = None
                vals.append(x)
            v[f["name"]] = vals[0] if (n <= 1 and not f["flags"] & 2) else vals
    except struct.error:
        return None
    return v


class Board:
    def __init__(self, port):
        self.link = B.SerialPort(port, 921600)
        self.s = B.Session(self.link, None, timeout_ms=10000)
        self.tx = threading.Lock()
        self.src = self.boot = None
        self.revision = 0
        self.topics = {}
        self.by_name = {}
        self.subs = {}          # topic id -> (rate Hz, subscription id)
        self.listeners = set()  # callables(topic name, values)
        self.term = []          # terminal chunks since the last mark
        self.term_lock = threading.Lock()
        self.alive = True
        self.n_samples = 0

    def send(self, t, obj, payload):
        with self.tx:
            self.s.send(t, obj, payload)

    def frames(self):
        """(type, object_id, source_id, boot_id, payload) forever (reader thread only)."""
        port = self.link.port
        while self.alive:
            # read what is there, or wait for 1 byte (btp_term's read(4096) waits the whole 50 ms timeout, which
            # delayed every sample by up to 50 ms)
            self.s.rx += port.read(port.in_waiting or 1)
            while b"\x00" in self.s.rx:
                chunk, _, rest = bytes(self.s.rx).partition(b"\x00")
                self.s.rx = bytearray(rest)
                if not chunk:
                    continue
                fr = B.cobs_decode(chunk)
                if fr is None or len(fr) < B.HEADER_SIZE + 4 or fr[:4] != B.MAGIC:
                    continue
                body, crc = fr[:-4], struct.unpack("<I", fr[-4:])[0]
                if zlib.crc32(body) & 0xFFFFFFFF != crc:
                    continue
                p = self.s.open(body)
                if p is not None:
                    src, boot = struct.unpack_from("<II", body, 12)
                    yield body[5], struct.unpack_from("<H", body, 32)[0], src, boot, p

    def start(self):
        if not self.s.hello():
            raise RuntimeError("no HELLO_RESULT from the board (is TraceView still connected to it?)")
        log("BTP session open")
        self.send(B.TYPE_CONTROL, MANIFEST_REQUEST, struct.pack("<III", 0, 0, 0))
        threading.Thread(target=self.reader, daemon=True).start()
        end = time.time() + 5
        while not self.topics and time.time() < end:
            time.sleep(0.05)
        if not self.topics:
            raise RuntimeError("no manifest from the board")
        log("topics: " + ", ".join(f"{t['name']} (0x{t['id']:04x}, {len(t['fields'])} fields)"
                                   for t in self.topics.values()))
        threading.Thread(target=self.keeper, daemon=True).start()

    def reader(self):
        for t, obj, src, boot, p in self.frames():
            if t == TYPE_TELEMETRY:
                top = self.topics.get(obj)
                if top and top["encoding"] == 5:
                    v = decode_packed(top, p)
                    if v is not None:
                        self.n_samples += 1
                        for f in list(self.listeners):
                            f(top["name"], v)
            elif t == B.TYPE_TERMINAL and obj == B.TERMINAL_OUT:
                with self.term_lock:
                    self.term.append(p.decode("utf-8", "replace"))
            elif t == B.TYPE_CONTROL and obj == MANIFEST_DATA:
                m = parse_manifest(p)
                if m and m[3]:
                    self.src, self.boot, self.revision, tops = m
                    self.topics.update(tops)
                    self.by_name = {x["name"]: x for x in self.topics.values()}
            elif t == B.TYPE_CONTROL and obj == SUBSCRIBE_RESULT:
                st = p[12] if len(p) > 12 else 255
                if st != 0:
                    log(f"SUBSCRIBE refused (status {st}, error {struct.unpack_from('<H', p, 14)[0]})")
                elif VERBOSE:
                    sid, rate, lease = struct.unpack_from("<III", p, 16)
                    log(f"subscription {sid}: {rate / 1000:g} Hz, lease {lease} ms")

    def subscribe(self, name, rate):
        top = self.by_name.get(name)
        if not top:
            return False
        old = self.subs.get(top["id"], (0, 0))[0]
        if rate > old:
            self.subs[top["id"]] = (rate, 0)
            self._sub(top["id"], rate)
        return True

    def _sub(self, tid, rate):
        self.send(B.TYPE_CONTROL, SUBSCRIBE,
                  struct.pack("<IIHHII", self.src, self.boot, tid, 0, int(rate * 1000), 5000))

    def keeper(self):
        k = 0
        while self.alive:
            time.sleep(1.0)
            k += 1
            for tid, (rate, _) in list(self.subs.items()):
                self._sub(tid, rate)
            if k % 2 == 0:
                self.send(B.TYPE_CONTROL, MANIFEST_REQUEST, struct.pack("<III", self.src, self.boot, self.revision))

    def terminal_since(self, n):
        """Terminal output after chunk n (all of it is kept), and the next n."""
        with self.term_lock:
            return "".join(self.term[n:]), len(self.term)

    def command(self, text, wait_ms):
        """Types `text` into the shell; returns what it printed within wait_ms (stops early on success/fail).
        Output that comes later (furuta -bench runs in the background) is read with read_terminal."""
        with self.term_lock:
            start = len(self.term)
        self.send(B.TYPE_TERMINAL, B.TERMINAL_IN, (text + "\n").encode())
        if wait_ms <= 0:
            return ""
        end = time.time() + wait_ms / 1000
        verb = text.split()[0] if text.split() else ""
        while time.time() < end:
            time.sleep(0.01)
            out, _ = self.terminal_since(start)
            if verb and verb in out and (": success" in out or ": fail" in out):
                time.sleep(0.03)
                break
        return self.terminal_since(start)[0]


def serve_client(conn, board):
    f = conn.makefile("rb")
    lock = threading.Lock()
    subs = {}

    def send(o):
        with lock:
            conn.sendall((json.dumps(o, allow_nan=False) + "\n").encode())

    def on_sample(name, v):
        if name in subs:
            try:
                send({"topic": name, "device": "furuta", "v": v})
            except OSError:
                pass

    board.listeners.add(on_sample)
    try:
        send({"hello": "traceview"})
        for line in f:
            try:
                m = json.loads(line)
            except ValueError:
                continue
            op, i = m.get("op"), m.get("id")
            if op == "command":
                text = m.get("text", "")
                if VERBOSE or not text.startswith("furuta -a "):
                    log("cmd:", text)
                if i is None:
                    board.command(text, 0)
                else:
                    out = board.command(text, int(m.get("wait_ms", 600)))
                    send({"id": i, "ok": True, "output": out})
            elif op == "read_terminal":   # not in TraceView: {"since": n} -> output after chunk n, "next"
                out, nxt = board.terminal_since(int(m.get("since", 0)))
                send({"id": i, "ok": True, "output": out, "next": nxt})
            elif op == "subscribe":
                ok = board.subscribe(m.get("topic"), float(m.get("rate", 10)))
                if ok:
                    subs[m["topic"]] = True
                    log(f"subscribe {m['topic']} @ {m.get('rate')} Hz")
                send({"id": i, "ok": ok} if ok else {"id": i, "ok": False, "error": "unknown topic"})
            elif i is not None:
                send({"id": i, "ok": False, "error": f"op {op} not supported here"})
    except (OSError, ValueError):
        pass
    finally:
        board.listeners.discard(on_sample)
        conn.close()


def main():
    global VERBOSE
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("serial", nargs="?", default="COM6")
    ap.add_argument("--port", type=int, default=5170)
    ap.add_argument("-v", action="store_true")
    a = ap.parse_args()
    VERBOSE = a.v
    sys.stdout.reconfigure(encoding="utf-8")
    board = Board(a.serial)
    board.start()
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", a.port))
    srv.listen()
    log(f"bridge on 127.0.0.1:{a.port} (Ctrl+C ends)")
    try:
        while True:
            c, _ = srv.accept()
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            threading.Thread(target=serve_client, args=(c, board), daemon=True).start()
    except KeyboardInterrupt:
        board.alive = False


if __name__ == "__main__":
    main()
