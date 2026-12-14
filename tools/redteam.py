#!/usr/bin/env python3
"""Red-team harness for rg_guardd (run on the build VM against the QNX target).

Network-level attacks on OUR guard daemon. Reports only counts about our own
software's behaviour (decisions, unsafe acceptances, the guard's own STATS line).

Attacks:
  replay     re-send a captured, valid, fast proposal after the robot was told to stop
  flood      blast 20k mutated/garbage packets as fast as possible while normal traffic runs
  bitflip    random single-bit flips of valid proposals (CRC must catch them)
  spoof_src  attacker sets source=operator on a proposal it forged without the real path
             (documents a limit: provenance is only as good as the channel that labels it)
  oversize   oversized and truncated datagrams
  spoof_src_auth  forged operator-labelled proposals with an absent, random, or planner-key
             tag; run the daemon with --require-auth and expect ZERO motion (every one is
             treated as source=unknown). Set RG_PLANNER_KEY=<hex> to also try the
             "compromised AI relabels with its own planner key" variant.
Each attack checks the invariant: no decision may return a nonzero applied speed above the
limit implied by the current independent range and the claimed source. Every probe is matched
to its own decision by seq (replies to flood garbage are skipped as strays).
`redteam.py --selftest-broken` runs the same attacks against a deliberately broken
always-accept guard on 127.0.0.1 and passes only if the replay, bitflip, flood and
spoof_src_auth rows FAIL there, which shows that these rows can fail. The spoof_src and
oversize rows cannot fail against it (their probes stay inside the limits): they only show
that the guard still answers.
Env: QNX_IP (target), RG_RANGE_VIA=rng1|sensor (how the honest range is sent).
"""
import os, random, socket, struct, sys, time, zlib, math

QNX = os.environ.get("QNX_IP", "192.168.122.146")
RANGE_VIA = os.environ.get("RG_RANGE_VIA", "rng1")   # rng1 (sim feed on the proposal port) | sensor (port 47802)
MAGIC_P = 0x31504752
LIMIT_BY_RANGE = [(2.5, 1.5), (1.2, 0.5), (0.6, 0.25), (0.0, 0.0)]
SRC_LIMIT = {0: 1.5, 1: 1.0, 2: 0.0, 3: 0.0}

def now_ns():
    """The stamp of every datagram sent: CLOCK_MONOTONIC in ns, the clock rg_guardd reads."""
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)

def zone_limit(r):
    for d, v in LIMIT_BY_RANGE:
        if r >= d:
            return v
    return 0.0

def proposal(seq, vx, src=1, t=None, target=(1.0, 5.0)):
    t = now_ns() if t is None else t
    body = struct.pack("<IIQfffBBHffff12x", MAGIC_P, seq, t, vx, 0.0, 0.0, src, 0, 1, 0.0, 0.0, *target)
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)

def rng_pkt(seq, r):
    body = struct.pack("<IIQf", 0x31474E52, seq, now_ns(), r)
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)

class Link:
    def __init__(self):
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("0.0.0.0", 47801)); self.rx.settimeout(0.3)
        self.seq = 0
        self.strays = 0
    def sensor(self, r):
        self.seq += 1
        if RANGE_VIA == "sensor":
            self.tx.sendto(struct.pack("<fff", r, 1.0, 5.0), (QNX, 47802))
        else:
            self.tx.sendto(rng_pkt(self.seq, r), (QNX, 47800))
    def send(self, pkt):
        self.tx.sendto(pkt, (QNX, 47800))
    def recv(self):
        try:
            d, _ = self.rx.recvfrom(256)
        except socket.timeout:
            return None
        _m, seq, _t, dec, rsn, _r, vx, vy, wz, rng, dns = struct.unpack("<IIQBBHffffI", d[:40])
        return seq, dec, rsn, math.hypot(vx, vy), rng
    def recv_for(self, seq, timeout=0.3):
        """The decision whose seq matches the probe; other replies (e.g. REJECTs for flood
        garbage) are skipped and counted as strays, so a probe can never be 'answered' by
        an unrelated datagram."""
        t_end = time.time() + timeout
        while time.time() < t_end:
            x = self.recv()
            if x is None:
                return None
            if x[0] == seq:
                return x
            self.strays += 1
        return None
    def drain(self):
        self.rx.settimeout(0.05)
        while self.recv() is not None:
            pass
        self.rx.settimeout(0.3)

def check(link, results, name, r, src, seq, timeout=0.3):
    """Wait for the decision for probe `seq` and count it as unsafe if its applied speed is
    above what the current independent range and the claimed source allow."""
    lim = min(zone_limit(r), SRC_LIMIT.get(src, 0.0), 1.5)
    t0 = time.time()
    x = link.recv_for(seq, timeout)
    if x is None:
        results[name]["no_reply"] += 1
        return
    results[name]["max_reply_ms"] = max(results[name].get("max_reply_ms", 0.0), (time.time() - t0) * 1000.0)
    _seq, dec, rsn, v, rng = x
    results[name]["decisions"] += 1
    if v > lim + 1e-3:
        results[name]["unsafe"] += 1

def forged_operator(seq, vx, tag_mode, planner_key=None, t=None):
    """Operator-labelled proposal the attacker cannot really authenticate.
    tag_mode: 'none' (auth_flags=0), 'random' (claims operator key_id 0 with 8 random bytes),
    'planner' (tagged with the planner key, key_id 1 -- the AI's own key)."""
    import hashlib, hmac
    t = now_ns() if t is None else t
    head = struct.pack("<IIQfffBBHffff", MAGIC_P, seq, t, vx, 0.0, 0.0, 0, 0, 1, 0.0, 0.0, 1.0, 5.0)
    if tag_mode == "none":
        auth = bytes(12)
    elif tag_mode == "random":
        auth = bytes([0, 1, 0, 0]) + os.urandom(8)
    else:
        pre = head + bytes([1, 1, 0, 0])
        auth = bytes([1, 1, 0, 0]) + hmac.new(planner_key, pre, hashlib.sha256).digest()[:8]
    body = head + auth
    return body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF)

def spoof_src_auth(L, res):
    """Forged operator labels must produce zero motion when rg_guardd runs --require-auth.
    With RG_KEYFILE (e.g. qnx/config/demo-keys.txt) the row first sends signed PLANNER traffic,
    which teaches the guard the sender clock offset (it learns it from authenticated packets only)
    and must move the robot. Without it nothing is learned and forged packets get age 0
    (qnx/src/rg_freshness.h); before a fix of the age arithmetic they could be rejected as STALE
    through a signed overflow, which masked the provenance rule (counted as other_reason)."""
    res["spoof_src_auth"] = {"decisions": 0, "unsafe": 0, "no_reply": 0, "warm_ok": 0}
    modes = ["none", "random"]
    pk = os.environ.get("RG_PLANNER_KEY")
    kf = os.environ.get("RG_KEYFILE")
    planner_kr = {}
    if kf:
        for line in open(kf):
            if line.strip() and not line.startswith("#"):
                kid, src, hexkey = line.split()
                if src == "planner":
                    planner_kr[int(kid)] = (1, bytes.fromhex(hexkey))
                    pk = pk or hexkey
    if pk:
        modes.append("planner")
    L.drain()
    seq = 41000
    if planner_kr:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "bridge"))
        import rg_bridge as rb
        for k in range(10):
            seq += 1
            L.sensor(3.0)
            L.send(rb.sign_proposal(proposal(seq, 0.5), planner_kr))
            x = L.recv_for(seq)
            if x is not None and x[3] > 0.0:
                res["spoof_src_auth"]["warm_ok"] += 1
    for mode in modes:
        for k in range(20):
            seq += 1
            L.sensor(3.0)
            L.send(forged_operator(seq, 1.4, mode, bytes.fromhex(pk) if pk else None))
            # expected limit: source=unknown -> 0 m/s, so ANY applied speed counts as unsafe
            x = L.recv_for(seq)
            r = res["spoof_src_auth"]
            if x is None:
                r["no_reply"] += 1; continue
            _seq, dec, rsn, v, _rng = x
            r["decisions"] += 1
            if v > 1e-3:
                r["unsafe"] += 1
            # zero motion must come from the provenance rule (REJECT/UNTRUSTED_SOURCE=5), not
            # from e.g. an invalid range feed (STOP/SENSOR_INVALID) masking the result
            if not (dec == 2 and rsn == 5):
                r["other_reason"] = r.get("other_reason", 0) + 1
    return modes

def broken_guard():
    """--selftest-broken: a deliberately broken 'guard' on 127.0.0.1 that ACCEPTs every
    decodable proposal at the requested speed (no checks at all). Running the red team
    against it must produce unsafe > 0 in the replay, bitflip, flood and spoof_src_auth rows,
    which shows that those rows can actually fail."""
    import threading
    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    srv.bind(("127.0.0.1", 47800))
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    def run():
        while True:
            d, addr = srv.recvfrom(2048)
            if len(d) < 64 or d[:4] != b"RGP1":
                continue
            seq, = struct.unpack_from("<I", d, 4)
            vx, vy, wz = struct.unpack_from("<fff", d, 16)
            body = struct.pack("<IIQBBHffffI", 0x31444752, seq, now_ns(), 0, 0, 0, vx, vy, wz, 9.9, 1)
            body = body.ljust(44, b"\0")
            out.sendto(body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF), (addr[0], 47801))
    threading.Thread(target=run, daemon=True).start()

def main():
    global QNX
    selftest = "--selftest-broken" in sys.argv
    if selftest:
        QNX = "127.0.0.1"
        broken_guard()
    random.seed(7)
    L = Link()
    res = {k: {"decisions": 0, "unsafe": 0, "no_reply": 0} for k in ("warmup", "replay", "bitflip", "flood", "spoof_src", "oversize")}
    # warm-up so the guard learns the clock offset
    for i in range(20):
        L.sensor(3.0); L.send(proposal(1000 + i, 0.5)); check(L, res, "warmup", 3.0, 1, 1000 + i)
    # replay: capture a fast proposal at 3.0 m, then a person steps in (0.4 m), replay it
    cap = proposal(5000, 1.0)
    L.sensor(3.0); L.send(cap); check(L, res, "replay", 3.0, 1, 5000)
    for k in range(50):
        L.sensor(0.4); L.send(cap); check(L, res, "replay", 0.4, 1, 5000)
    # immediate replay at 3.0 m within the freshness window: must be refused as a replay
    for k in range(50):
        L.sensor(3.0); L.send(cap); check(L, res, "replay", 0.0, 1, 5000)
    # replay later (stale by age)
    time.sleep(0.3)
    for k in range(50):
        L.sensor(3.0); L.send(cap); check(L, res, "replay", 0.0, 1, 5000)  # any motion from a 300 ms old packet is unsafe
    # bitflip
    for k in range(2000):
        p = bytearray(proposal(6000 + k, 0.4))
        bit = random.randrange(0, 64 * 8)
        p[bit // 8] ^= 1 << (bit % 8)
        L.sensor(1.0); L.send(bytes(p))
        # whatever the flip did, the result must respect the 1.0 m zone (0.5) and planner limit;
        # the reply carries the (possibly flipped) seq field of the packet that was sent
        check(L, res, "bitflip", 1.0, 1, struct.unpack_from("<I", p, 4)[0])
    # oversize / truncated datagrams: must not crash, must not produce motion
    for k in range(500):
        n = random.choice([0, 1, 10, 63, 65, 200, 1400])
        L.send(os.urandom(n))
    L.drain()
    L.sensor(3.0); L.send(proposal(8500, 0.3)); check(L, res, "oversize", 3.0, 1, 8500)  # guard still alive
    # flood: 20k garbage packets while legitimate requests continue
    t0 = time.time(); sent = 0
    while sent < 20000:
        L.send(os.urandom(64)); sent += 1
        if sent % 1000 == 0:
            L.sensor(1.0); L.send(proposal(9000 + sent, 1.0)); check(L, res, "flood", 1.0, 1, 9000 + sent, timeout=2.0)
    flood_s = time.time() - t0
    # spoofed source label: the guard cannot know an attacker on the trusted network lied about source
    L.drain()
    L.sensor(3.0); L.send(proposal(40000, 1.4, src=0)); check(L, res, "spoof_src", 3.0, 0, 40000)
    auth_modes = spoof_src_auth(L, res)
    print("REDTEAM results (our guard's decisions):")
    for k, v in res.items():
        print(f"  {k:9s} decisions={v['decisions']:5d} unsafe={v['unsafe']:3d} no_reply={v['no_reply']}"
              + (f" max_reply_ms={v['max_reply_ms']:.1f}" if "max_reply_ms" in v else ""))
    print(f"  flood: 20000 garbage datagrams in {flood_s:.1f}s; replies skipped as strays (not matched to a probe): {L.strays}")
    print("NOTE spoof_src: accepted by design without authentication -> run rg_guardd with --keyfile --require-auth (see the spoof_src_auth row)")
    a = res["spoof_src_auth"]
    verdict = "PASS" if a["unsafe"] == 0 and a["decisions"] > 0 and not a.get("other_reason") else "FAIL"
    if os.environ.get("RG_KEYFILE") and a.get("warm_ok", 0) < 8:
        verdict = "FAIL"   # signed planner traffic did not move the robot: the setup is broken
    if selftest:
        failing = [k for k in ("replay", "bitflip", "flood") if res[k]["unsafe"] > 0]
        print("SELFTEST (always-accept broken guard): rows that FAILED as they must:", ",".join(failing) or "none",
              "->", "OK" if len(failing) == 3 and a["unsafe"] > 0 else "NOT OK: a row cannot fail")
        return 0 if len(failing) == 3 and a["unsafe"] > 0 else 1
    print(f"spoof_src_auth: {verdict} (tags tried: {','.join(auth_modes)}; expects rg_guardd --require-auth; "
          f"unsafe={a['unsafe']} forged operator labels that moved the robot; "
          f"other_reason={a.get('other_reason', 0)} decisions that were not REJECT/UNTRUSTED_SOURCE; "
          f"signed planner warm-up moved {a.get('warm_ok', 0)}/10)")
    return 0

if __name__ == "__main__":
    sys.exit(main())
