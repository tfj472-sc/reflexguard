#!/usr/bin/env python3
"""Host FIFO smoke test of rg_guardd's gate hook (--gate PATH): the guard -> rg_gate frames.

The HOST build of rg_guardd runs with --gate <fifo>: a named pipe stands in for rg_gate's
/dev/rg_motor, so the guard's writer thread writes its 80-byte RGC1 frames there, one per
control cycle (newest first; frames it could not hand over in time are skipped). This
script reads that stream, drives proposals to 127.0.0.1:47800 and range readings to
127.0.0.1:47802 (decisions come back on 47801) and checks, functionally only (no timing
bounds; host builds have no real-time priorities):

  - every frame decodes (80 bytes, magic, version 1, reserved bits clear, CRC-32 of 0..75)
    and `cycle` is strictly increasing;
  - the RGC1 flag rules hold, and only HELD frames are non-zero; period_us and spec_tag are
    the guard's; the values pass the gate's own checks (finite, caps, the hold rule);
  - NO_DECISION frames come before the first decision, and never after it;
  - while proposals flow, HELD frames carry the decision with the same dec_seq bit for bit
    (vx, t_decided);
  - the hold class follows t_prop, the only field rg_gate's own hold re-check uses: a decided
    frame (not FINAL) is HELD exactly while its decision is ACCEPT/CLAMP and
    t_cycle - t_prop <= 150 ms;
  - after the proposals stop, HOLD_FAILED frames appear;
  - a proposal that is 80 ms old when sent: its frames carry t_prop = its send time on the
    guard's clock (the same clock offset as the fresh proposal just before it, to the ns, and
    t_decided - t_prop >= 75 ms), not its decision time, and its hold runs out;
  - the first zero frame after a single 0.4 m range sample has ZONE_ZERO and range_m == 0.4
    (its range_age is reported, not judged);
  - SIGTERM: the last frame is FINAL, its cycle is the last cycle + 1, and EOF follows
    (STATS: gate_final=1, one frame published per cycle); a second run ends with SIGKILL:
    EOF, and no FINAL frame;
  - a third run closes the FIFO's read end for 0.5 s: the guard runs on (SIGPIPE ignored, the
    EPIPE counted in gate_errors), reopens the FIFO (gate_opens >= 2) and its frames resume
    with newer cycles; SIGTERM then gives FINAL and EOF.

Not covered here (review, or the target only: tools/gate_test.sh): that the writer never
writes a cycle twice (a duplicate needs a publish between its gw_pending reset and its slot
read, or 100 ms without a publish) and clears gw_pending before it reads the slot (the next
cycle's wake or the 100 ms timeout hides a lost wake); the real rg_gate's errno classes
(refused, foreign); the FIFO 59 / CPU 3 read-backs and the sem_post wake; timing. A writer
that delivers few frames makes the zone and age trials invalid: if every trial is invalid,
the result line prints gate_posts, gate_writes, gate_busy and ctl_overruns from the STATS
line, so that a wake or delivery fault is not taken for a host stall.

Usage:  python3 tools/gate_host_smoke.py [path/to/rg_guardd_host]   (default build/rg_guardd_host)
`make host-smoke` builds the binary and runs this after tools/host_smoke.sh. Last line
`GATE_HOST n/n PASS` (exit 0) or `GATE_HOST p/n FAIL` (exit 1); exit 2 if it cannot run.
Like host_smoke.sh it needs UDP 47800-47803 free on this host and refuses to start (exit 2)
otherwise. It starts the guard itself (--gate FIFO --seconds 20 --period-us 10000) and stops
only the guards it started, by PID (never pkill -f). Stdlib only; the RGC1 layout is
restated here (CMD_FMT, docs/rg-gate.md section 3) and checked against the C encoder's golden bytes.
"""
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import zlib

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HOST = "127.0.0.1"
PORT_IN, PORT_OUT, PORT_SENSOR, PORT_PERCEPT = 47800, 47801, 47802, 47803
PERIOD_US = 10000
RUN_S = 20                      # --seconds: only a backstop, every run is stopped by a signal

# RGC1, guard -> gate, 80 bytes little-endian; CRC-32 (zlib) of bytes 0..75 at 76
CMD_FMT = "<IHHQQQQIBBHffffIIII"
CMD_LEN = 80
CMD_MAGIC = 0x31434752
F_HELD, F_NO_DECISION, F_HOLD_FAILED = 0x01, 0x02, 0x04
F_SENSOR_ZERO, F_RANGE_CAPPED, F_ZONE_ZERO, F_FINAL = 0x08, 0x10, 0x20, 0x40
F_RESERVED = 0xFF80
F_CLASS = F_HELD | F_NO_DECISION | F_HOLD_FAILED
F_RANGE = F_SENSOR_ZERO | F_RANGE_CAPPED | F_ZONE_ZERO
HOLD_NS = 150_000_000           # proposal_max_age_ms: the gate's hold limit A
AGE_NS = 80_000_000             # the age trial's proposal is this old when sent (t_sent backdated)
AGE_TOL_NS = 5_000_000          # t_decided - t_prop of that proposal: at least AGE_NS minus this

# golden RGC1 vector of the C encoder (qnx/tests/gate_test.c S11) and its fields
GOLD_RGC1 = ("524743310100110015cd5b0700000000005039278c040000805f3e248c04000000c9a5238c040000"
             "92100000010601000000003f00000080000080be0000e03f102700004830b555030000007f70f271")
GOLD_FIELDS = dict(flags=0x0011, cycle=123456789, t_cycle=5000000000000, t_dec=4999950000000,
                   t_prop=4999940000000, dec_seq=4242, decision=1, reason=6, range_age=1,
                   vx=0.5, vy=-0.0, wz=-0.25, range_m=1.75, period_us=10000, spec_tag=0x55B53048,
                   misses=3)

MAGIC_P, MAGIC_D = 0x31504752, 0x31444752
SRC_PLANNER = 1


def f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0]


def f32_bits(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


VMAX = f32(f32(1.5) + f32(1e-4))   # rg_gate: RG_ROBOT_MAX_SPEED_MPS + RG_GATE_CAP_TOL, in float
WMAX = f32(f32(1.5) + f32(1e-4))   # RG_ROBOT_MAX_YAW_RATE_RADPS + RG_GATE_CAP_TOL


class Frame:
    """One decoded RGC1 frame; `err` names the first decode error (None if it decodes)."""

    def __init__(self, raw, rx_t=0.0):
        self.raw, self.rx_t, self.err = raw, rx_t, None
        if len(raw) != CMD_LEN:
            self.err = f"size {len(raw)}"
            return
        (magic, version, self.flags, self.cycle, self.t_cycle, self.t_dec, self.t_prop, self.dec_seq,
         self.decision, self.reason, self.range_age, self.vx, self.vy, self.wz, self.range_m,
         self.period_us, self.spec_tag, self.misses, crc) = struct.unpack(CMD_FMT, raw)
        self.vx_b, self.vy_b, self.wz_b, self.range_b = struct.unpack("<IIII", raw[48:64])
        if magic != CMD_MAGIC:
            self.err = f"magic 0x{magic:08x}"
        elif version != 1:
            self.err = f"version {version}"
        elif self.flags & F_RESERVED:
            self.err = f"reserved flag bits 0x{self.flags:04x}"
        elif crc != zlib.crc32(raw[:76]) & 0xFFFFFFFF:
            self.err = "CRC"

    @property
    def cls(self):
        return self.flags & F_CLASS

    @property
    def zero(self):
        return self.vx == 0.0 and self.vy == 0.0 and self.wz == 0.0   # -0.0 is zero

    def rule_errors(self):
        """The RGC1 flag rules rg_gate enforces (restated from the layout, not from the C code)."""
        e, fl, cls, rng = [], self.flags, self.cls, self.flags & F_RANGE
        if cls not in (F_HELD, F_NO_DECISION, F_HOLD_FAILED):
            e.append("not exactly one of HELD/NO_DECISION/HOLD_FAILED")
        if (cls == F_NO_DECISION) != (self.t_dec == 0):
            e.append("NO_DECISION <=> t_decided == 0")
        if cls == F_NO_DECISION and self.t_prop != 0:
            e.append("NO_DECISION => t_prop == 0")
        if rng and cls != F_HELD:
            e.append("range bit without HELD")
        if rng not in (0, F_SENSOR_ZERO, F_RANGE_CAPPED, F_ZONE_ZERO):
            e.append("more than one range bit")
        if fl & F_FINAL and (cls == F_HELD or rng):
            e.append("FINAL with HELD or a range bit")
        if not self.zero and (cls != F_HELD or fl & (F_SENSOR_ZERO | F_ZONE_ZERO | F_FINAL)):
            e.append("non-zero command outside HELD (or with SENSOR_ZERO/ZONE_ZERO/FINAL)")
        if self.cycle == 0:
            e.append("cycle 0")
        return e

    def value_errors(self):
        """rg_gate's UNSAFE_CMD checks: finite, within the caps, and for HELD the hold rule."""
        e = []
        if not all(math.isfinite(v) for v in (self.vx, self.vy, self.wz)):
            e.append("non-finite component")
        elif not (self.vx * self.vx + self.vy * self.vy <= VMAX * VMAX and abs(self.wz) <= WMAX):
            e.append("over a cap")
        if self.cls == F_HELD:
            if not 0 < self.t_prop <= self.t_dec:
                e.append("HELD needs 0 < t_prop <= t_decided")
            elif self.t_prop > self.t_cycle or self.t_cycle - self.t_prop > HOLD_NS:
                e.append("HELD needs t_prop <= t_cycle and t_cycle - t_prop <= 150 ms")
        return e

    def hold_error(self):
        """The guard's hold rule (control_step), restated from this frame's own fields: a decided
        frame other than FINAL is HELD exactly while its decision is ACCEPT/CLAMP and
        t_cycle - t_prop <= 150 ms (the guard holds from t_prop, the proposal's send time, and
        clamps t_prop to [0, t_cycle], which keeps the comparison exact). The upper side for
        HELD frames is in value_errors. None if the rule holds."""
        if self.cls == F_HELD and self.decision not in (0, 1):
            return "HELD with a decision other than ACCEPT/CLAMP"
        if (self.cls == F_HOLD_FAILED and not self.flags & F_FINAL and self.decision in (0, 1)
                and self.t_cycle - self.t_prop <= HOLD_NS):
            return "HOLD_FAILED for an ACCEPT/CLAMP while t_cycle - t_prop <= 150 ms (hold not run out)"
        return None

    def describe(self):
        if self.err:
            return f"undecodable ({self.err})"
        names = [n for b, n in ((F_HELD, "HELD"), (F_NO_DECISION, "NO_DECISION"), (F_HOLD_FAILED, "HOLD_FAILED"),
                                (F_SENSOR_ZERO, "SENSOR_ZERO"), (F_RANGE_CAPPED, "RANGE_CAPPED"),
                                (F_ZONE_ZERO, "ZONE_ZERO"), (F_FINAL, "FINAL")) if self.flags & b]
        return (f"cycle={self.cycle} flags={'|'.join(names) or '0'} dec_seq={self.dec_seq} "
                f"v=({self.vx:g},{self.vy:g},{self.wz:g}) range_m={self.range_m:g} range_age={self.range_age}")


class FrameReader(threading.Thread):
    """Reads the FIFO until EOF. The blocking open() meets the guard writer's blocking
    open(O_WRONLY); EOF comes when the guard's last write end closes (FINAL, or its death).
    With stop_after=n it closes its read end once it holds n frames instead (run 3), and
    drops a partial frame it has read by then (the close is on purpose, not a short write)."""

    def __init__(self, path, stop_after=None):
        super().__init__(daemon=True)
        self.path = path
        self.stop_after = stop_after
        self.frames = []
        self.partial = 0
        self.error = None
        self.lock = threading.Lock()
        self.got_frame = threading.Event()
        self.eof = threading.Event()

    def run(self):
        try:
            fd = os.open(self.path, os.O_RDONLY)
            buf = b""
            while True:
                data = os.read(fd, 4096)
                if not data:
                    break
                buf += data
                while len(buf) >= CMD_LEN:
                    fr = Frame(buf[:CMD_LEN], time.monotonic())
                    buf = buf[CMD_LEN:]
                    with self.lock:
                        self.frames.append(fr)
                    self.got_frame.set()
                if self.stop_after is not None and self.count() >= self.stop_after:
                    buf = b""
                    break
            self.partial = len(buf)
            os.close(fd)
        except OSError as e:
            self.error = str(e)
        self.eof.set()

    def count(self):
        with self.lock:
            return len(self.frames)

    def snapshot(self):
        with self.lock:
            return list(self.frames)

    def segment(self, a, b=None):
        """Decodable frames with stream index in [a, b)."""
        with self.lock:
            return [f for f in self.frames[a:b] if not f.err]

    def release(self):
        """If no writer ever opened the FIFO, the blocking open() above still waits: a
        non-blocking open for writing (and close) lets it see EOF, so the thread can end."""
        if self.eof.is_set():
            return
        try:
            os.close(os.open(self.path, os.O_WRONLY | os.O_NONBLOCK))
        except OSError:
            pass
        self.eof.wait(1.0)


class Link:
    """Proposals and range out (one ephemeral UDP socket), decisions in on 47801."""

    def __init__(self, rx_sock):
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = rx_sock
        self.rx.settimeout(0.2)
        self.seq = 0
        self.sent = {}             # seq -> t_sent_ns as sent (CLOCK_MONOTONIC, the guard's clock)
        self.decisions = {}        # seq -> (t_decided, decision, reason, vx bits)
        self.cv = threading.Condition()
        self.stop = False
        self.thread = threading.Thread(target=self._rx, daemon=True)
        self.thread.start()

    def _rx(self):
        while not self.stop:
            try:
                data, _ = self.rx.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                return
            if len(data) != 48 or struct.unpack("<I", data[:4])[0] != MAGIC_D:
                continue
            if struct.unpack("<I", data[44:48])[0] != zlib.crc32(data[:44]) & 0xFFFFFFFF:
                continue
            _m, seq, t_dec, dec, reason = struct.unpack("<IIQBB", data[:18])
            vx_bits = struct.unpack("<I", data[20:24])[0]
            with self.cv:
                self.decisions[seq] = (t_dec, dec, reason, vx_bits)
                self.cv.notify_all()

    def range(self, r):
        self.tx.sendto(struct.pack("<fff", r, 1.0, 5.0), (HOST, PORT_SENSOR))

    def propose(self, vx, age_ns=0):
        """One proposal; age_ns > 0 backdates its t_sent, i.e. it is that old when sent."""
        self.seq += 1
        t_sent = time.clock_gettime_ns(time.CLOCK_MONOTONIC) - age_ns
        self.sent[self.seq] = t_sent
        body = struct.pack("<IIQfffBBHffff12x", MAGIC_P, self.seq, t_sent, vx, 0.0, 0.0,
                           SRC_PLANNER, 0, 1, 0.0, 0.0, 1.0, 5.0)
        self.tx.sendto(body + struct.pack("<I", zlib.crc32(body) & 0xFFFFFFFF), (HOST, PORT_IN))
        return self.seq

    def wait_decision(self, seq, timeout):
        end = time.monotonic() + timeout
        with self.cv:
            while seq not in self.decisions:
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.cv.wait(left)
            return self.decisions[seq]

    def feed(self, seconds, rng=3.0, propose=False, vx=0.5):
        """Range at 50 Hz (rng None: no range) and, if asked, proposals at 20 Hz."""
        t0 = time.monotonic()
        next_r = next_p = t0
        while True:
            now = time.monotonic()
            if now - t0 >= seconds:
                return
            if rng is not None and now >= next_r:
                self.range(rng)
                next_r = now + 0.02
            if propose and now >= next_p:
                self.propose(vx)
                next_p = now + 0.05
            time.sleep(0.004)

    def close(self):
        self.stop = True
        self.thread.join(1.0)
        self.tx.close()


def udp_bound(port):
    """True/False if `ss` or `netstat` can tell whether a socket on this host is bound to UDP
    `port` (the rule of tools/host_smoke.sh); None if neither tool exists."""
    pat = re.compile(r"[:.]%d(\s|$)" % port)
    for cmd in (["ss", "-uln"], ["netstat", "-an"]):
        if not shutil.which(cmd[0]):
            continue
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=20).stdout
        except (OSError, subprocess.SubprocessError):
            continue
        lines = out.splitlines()
        if cmd[0] == "netstat":
            lines = [ln for ln in lines if ln.lower().startswith("udp")]
        return any(pat.search(ln) for ln in lines)
    return None


def can_bind(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("0.0.0.0", port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def expected_spec_tag():
    """First 8 hex digits of RG_SPEC_SHA256 in gen/rg_config.h (the header the guard was built
    with); None if it cannot be read."""
    try:
        with open(os.path.join(HERE, "gen", "rg_config.h")) as fh:
            m = re.search(r'#define\s+RG_SPEC_SHA256\s+"([0-9a-fA-F]{64})"', fh.read())
        return int(m.group(1)[:8], 16) if m else None
    except OSError:
        return None


class Guard:
    """One rg_guardd_host --gate FIFO process, started and stopped by this script only."""

    def __init__(self, binary, fifo, log_path):
        self.log_path = log_path
        self.log = open(log_path, "wb")
        self.proc = subprocess.Popen([binary, "--gate", fifo, "--seconds", str(RUN_S), "--period-us", str(PERIOD_US)],
                                     stdout=self.log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)

    def alive(self):
        return self.proc.poll() is None

    def stop(self, sig, timeout):
        """Sends sig and waits; returns the exit status, or None if it did not exit."""
        if self.alive():
            try:
                self.proc.send_signal(sig)
            except OSError:
                pass
        try:
            return self.proc.wait(timeout)
        except subprocess.TimeoutExpired:
            return None

    def reap(self):
        """Backstop: our own guard only, by PID: SIGTERM, then SIGKILL."""
        if self.alive():
            if self.stop(signal.SIGTERM, 5) is None:
                self.stop(signal.SIGKILL, 5)
        self.log.close()

    def text(self):
        self.log.flush()
        try:
            with open(self.log_path, errors="replace") as fh:
                return fh.read()
        except OSError:
            return ""


def wait_up(guard, reader, timeout=10.0):
    """Up: the guard runs, a first frame arrived and (where ss/netstat can tell) it has bound
    47800 and 47802. Returns an error text, or None."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if not guard.alive():
            return f"guard exited during start-up (status {guard.proc.returncode})"
        if reader.got_frame.is_set():
            b_in, b_sensor = udp_bound(PORT_IN), udp_bound(PORT_SENSOR)
            if b_in is not False and b_sensor is not False:
                if b_in is None:
                    time.sleep(0.5)   # no tool to look: give the threads a moment to bind
                return None
        time.sleep(0.1)
    return "no frame on the FIFO and/or UDP 47800/47802 not bound within %.0f s" % timeout


class Checks:
    def __init__(self):
        self.n = self.ok = 0
        self.failed = []

    def add(self, name, ok, detail=""):
        self.n += 1
        self.ok += bool(ok)
        if not ok:
            self.failed.append(name)
        print(f"{'PASS' if ok else 'FAIL'} {name}" + (f": {detail}" if detail else ""), flush=True)


def stream_checks(chk, tag, frames, readers, spec_tag):
    """The checks that hold for every frame of a run (frames: those of all `readers`, in order)."""
    bad = [f for f in frames if f.err]
    partial = sum(r.partial for r in readers)
    error = next((r.error for r in readers if r.error), None)
    chk.add(f"{tag}: every frame decodes", frames and not bad and partial == 0 and error is None,
            f"{len(frames)} frames" + (f", first bad: {bad[0].describe()}" if bad else "")
            + (f", {partial} trailing bytes at EOF" if partial else "")
            + (f", reader error {error}" if error else ""))
    good = [f for f in frames if not f.err]
    order = [(a, b) for a, b in zip(good, good[1:]) if not (b.cycle > a.cycle and b.t_cycle >= a.t_cycle)]
    chk.add(f"{tag}: cycle strictly increasing (t_cycle non-decreasing)", good and not order,
            f"cycles {good[0].cycle}..{good[-1].cycle}" if good and not order else
            (f"{order[0][0].describe()} then {order[0][1].describe()}" if order else "no frames"))
    rules = [(f, f.rule_errors()) for f in good]
    rules = [(f, e) for f, e in rules if e]
    chk.add(f"{tag}: flag rules hold, only HELD frames are non-zero", good and not rules,
            f"{rules[0][1][0]} in {rules[0][0].describe()}" if rules else
            f"HELD non-zero {sum(1 for f in good if not f.zero)}, zero {sum(1 for f in good if f.zero)}")
    cfg = [f for f in good if f.period_us != PERIOD_US or f.spec_tag == 0 or (spec_tag is not None and f.spec_tag != spec_tag)]
    vals = [(f, f.value_errors()) for f in good]
    vals = [(f, e) for f, e in vals if e]
    chk.add(f"{tag}: period_us, spec_tag and values pass the gate's checks", good and not cfg and not vals,
            (f"period_us={cfg[0].period_us} spec_tag=0x{cfg[0].spec_tag:08x}" if cfg else
             f"{vals[0][1][0]} in {vals[0][0].describe()}" if vals else
             f"period_us={PERIOD_US} spec_tag=0x{good[0].spec_tag:08x}" if good else "no frames"))
    return good


def stats_fields(text):
    """key=value pairs of the last STATS line in a guard log."""
    lines = [ln for ln in text.splitlines() if ln.startswith("STATS ")]
    if not lines:
        return None, ""
    return dict(re.findall(r"(\w+)=(-?\d+)", lines[-1])), lines[-1]


def kv_int(kv, key):
    try:
        return int(kv[key])
    except (TypeError, KeyError, ValueError):
        return None


def writer_counters(kv):
    """For a trial that stayed invalid: the writer's counters. A host stall shows as
    ctl_overruns > 0; a writer that does not deliver (no wake, too slow) as gate_writes far
    below gate_posts, with gate_busy (frames overwritten before the writer took them) close to
    their difference. A healthy run writes nearly every frame (gate_busy of a few)."""
    if not kv:
        return "no STATS line"
    return " ".join(f"{k}={kv.get(k)}" for k in ("gate_posts", "gate_writes", "gate_busy", "ctl_overruns"))


def wait_frame(link, reader, start, pred, timeout):
    """The first decodable frame at stream index >= start that satisfies pred, waiting up to
    `timeout` s while the range stays fresh (3.0 m at 50 Hz); None if none came."""
    end = time.monotonic() + timeout
    next_r = 0.0
    while True:
        hit = next((f for f in reader.snapshot()[start:] if not f.err and pred(f)), None)
        now = time.monotonic()
        if hit is not None or now > end:
            return hit
        if now >= next_r:
            link.range(3.0)
            next_r = now + 0.02
        time.sleep(0.002)


def age_trial(link, reader):
    """A proposal that is AGE_NS old when sent, right after a fresh one whose HELD frames were
    seen. The guard keeps one clock offset m (the smallest arrival - t_sent of a trusted
    proposal so far; the old proposal cannot lower it) and holds a decision from
    t_prop = t_sent + m, so t_prop - t_sent must be the same for both proposals, to the ns,
    and the old one's t_decided - t_prop shows its age. Frames whose t_prop is clamped to
    t_cycle (t_prop == t_cycle) are not used. Returns (verdict, detail) like zone_trial."""
    link.feed(0.4, rng=3.0, propose=True)                   # moving; the guard's clock offset is fresh
    n0 = reader.count()
    j = link.propose(0.5)
    dj = link.wait_decision(j, 1.0)
    if dj is None or dj[1] not in (0, 1):
        return "invalid", f"no ACCEPT/CLAMP for the fresh proposal {j} ({dj})"
    if wait_frame(link, reader, n0, lambda f: f.dec_seq == j and f.cls == F_HELD and f.t_prop < f.t_cycle, 0.3) is None:
        return "invalid", f"no HELD frame of the fresh proposal {j} (a host stall, or frames not delivered)"
    k = link.propose(0.5, age_ns=AGE_NS)
    dk = link.wait_decision(k, 1.0)
    if dk is None or dk[1] not in (0, 1):
        return "invalid", (f"no ACCEPT/CLAMP for the {AGE_NS / 1e6:g} ms old proposal {k} ({dk}): "
                           f"it arrived more than {(HOLD_NS - AGE_NS) / 1e6:g} ms late (host stall)")
    link.feed(0.3, rng=3.0)                                 # no proposals: the hold of k runs out
    frames = [f for f in reader.snapshot()[n0:] if not f.err]
    held_j = [f for f in frames if f.dec_seq == j and f.cls == F_HELD and f.t_prop < f.t_cycle]
    held_k = [f for f in frames if f.dec_seq == k and f.cls == F_HELD and f.t_prop < f.t_cycle]
    failed_k = [f for f in frames if f.dec_seq == k and f.cls == F_HOLD_FAILED and not f.flags & F_FINAL]
    if not held_j or not held_k:
        return "invalid", f"no HELD frame of the {AGE_NS / 1e6:g} ms old proposal {k} (a host stall, or frames not delivered)"
    off_j = max(f.t_prop for f in held_j) - link.sent[j]
    tp_k = max(f.t_prop for f in held_k)
    off_k = tp_k - link.sent[k]
    age = dk[0] - tp_k
    ok = off_k == off_j and age >= AGE_NS - AGE_TOL_NS and bool(failed_k)
    return ("ok" if ok else "fail"), (
        f"proposals {j} (fresh) and {k} ({AGE_NS / 1e6:g} ms old): t_prop - t_sent {off_j} and {off_k} ns "
        + ("(equal); " if off_k == off_j else f"(NOT equal: {(off_k - off_j) / 1e6:+.3f} ms); ")
        + f"{k}: t_decided - t_prop {age / 1e6:.3f} ms (want >= {(AGE_NS - AGE_TOL_NS) / 1e6:g}); "
        + (f"its hold ran out: first HOLD_FAILED frame {(failed_k[0].t_cycle - dk[0]) / 1e6:.1f} ms after the decision, "
           f"t_cycle - t_prop {(failed_k[0].t_cycle - failed_k[0].t_prop) / 1e6:.1f} ms" if failed_k else
           "no HOLD_FAILED frame of it (its hold never ran out)"))


def zone_trial(link, reader):
    """One step into the stop zone. Returns (verdict, detail): verdict 'ok', 'fail' or
    'invalid' (precondition not met, or the hold ran out before the sample was used)."""
    link.feed(0.4, rng=3.0, propose=True)                   # moving again
    seq = link.propose(0.5)
    dec = link.wait_decision(seq, 1.0)
    if dec is None or dec[1] != 0:
        return "invalid", f"no ACCEPT for proposal {seq} ({dec})"
    end = time.monotonic() + 0.3                            # a HELD non-zero frame of that decision
    while True:
        frames = reader.snapshot()
        if frames and not frames[-1].err and frames[-1].cls == F_HELD and not frames[-1].zero and frames[-1].dec_seq == seq:
            break
        if time.monotonic() > end:
            return "invalid", "no moving HELD frame of the last decision before the sample"
        time.sleep(0.002)
    held = frames[-1]
    n0 = len(frames)
    link.range(0.4)                                         # ONE sample in the stop zone, then silence
    time.sleep(0.35)
    after = [f for f in reader.snapshot()[n0:] if not f.err]
    first_zero = next((f for f in after if f.zero), None)
    if first_zero is None:
        return "fail", f"no zero frame in {len(after)} frames after the 0.4 m sample"
    if first_zero.cls == F_HOLD_FAILED and first_zero.t_dec == held.t_dec and first_zero.t_cycle - held.t_prop > HOLD_NS:
        return "invalid", "the hold ran out before the sample was used (a host stall, or frames not delivered)"
    ok = bool(first_zero.flags & F_ZONE_ZERO) and first_zero.range_b == f32_bits(0.4)
    return ("ok" if ok else "fail"), (f"first zero frame {first_zero.describe()}; range_age={first_zero.range_age} "
                                      f"(reported, not judged); {after.index(first_zero)} moving frame(s) before it")


def run_sigterm(chk, binary, tmp, link, spec_tag):
    fifo = os.path.join(tmp, "gate_run1.fifo")
    os.mkfifo(fifo, 0o600)
    reader = FrameReader(fifo)
    reader.start()
    guard = Guard(binary, fifo, os.path.join(tmp, "guard_run1.log"))
    try:
        err = wait_up(guard, reader)
        chk.add("run 1: guard --gate FIFO up, frames arriving", err is None, err or f"pid {guard.proc.pid}")
        if err:
            return guard.text()
        link.feed(0.5, rng=3.0)                             # A: no proposals yet
        b0 = reader.count()
        seq0 = link.seq + 1
        link.feed(1.5, rng=3.0, propose=True)               # B: 0.5 m/s at 20 Hz
        c0 = reader.count()
        seq1 = link.seq
        link.feed(0.6, rng=3.0)                             # C: proposals stop, the hold runs out
        d0 = reader.count()
        age = None
        for trial in range(1, 4):                           # D: a proposal that is 80 ms old when sent
            verdict, detail = age_trial(link, reader)
            age = (verdict, f"trial {trial}: {detail}")
            if verdict != "invalid":
                break
            print(f"note: age trial {trial} invalid ({detail}); retrying", flush=True)
        zone = None
        for trial in range(1, 4):                           # E: step into the stop zone
            verdict, detail = zone_trial(link, reader)
            zone = (verdict, f"trial {trial}: {detail}")
            if verdict != "invalid":
                break
            print(f"note: zone trial {trial} invalid ({detail}); retrying", flush=True)
        st = guard.stop(signal.SIGTERM, 10)                 # F: clean stop
        reader.eof.wait(5)
        frames = reader.snapshot()
        text = guard.text()
        kv, line = stats_fields(text)
        good = stream_checks(chk, "run 1", frames, [reader], spec_tag)

        first_dec = next((i for i, f in enumerate(good) if f.cls != F_NO_DECISION), None)
        late_nodec = [f for f in good[first_dec:] if f.cls == F_NO_DECISION] if first_dec is not None else []
        chk.add("run 1: NO_DECISION frames come before the first decision", first_dec is not None and first_dec > 0
                and all(f.cls == F_NO_DECISION for f in good[:first_dec]) and not late_nodec,
                f"{first_dec} NO_DECISION frame(s), then decisions" if first_dec and not late_nodec else
                (f"NO_DECISION after a decision: {late_nodec[0].describe()}" if late_nodec else
                 f"first decision at frame {first_dec}"))

        with link.cv:
            decs = dict(link.decisions)
        moving = [f for f in reader.segment(b0, c0) if f.cls == F_HELD and not f.zero and seq0 <= f.dec_seq <= seq1]
        held_all = [f for f in good if f.cls == F_HELD and not f.flags & F_RANGE]
        mism = [f for f in held_all if f.dec_seq not in decs or decs[f.dec_seq][0] != f.t_dec
                or decs[f.dec_seq][1] != f.decision or decs[f.dec_seq][3] != f.vx_b]
        chk.add("run 1: proposals -> HELD frames carry their decision bit for bit (vx, t_decided)",
                len(moving) >= 10 and not mism and all(f.vx_b == f32_bits(0.5) for f in moving),
                f"{len(moving)} moving HELD frames at 0.5 m/s, {len(held_all)} HELD frames matched to {len(decs)} decisions"
                if not mism else f"mismatch: {mism[0].describe()} vs decision {decs.get(mism[0].dec_seq)}")

        held = [f for f in good if f.cls == F_HELD]
        ran_out = [f for f in good if f.cls == F_HOLD_FAILED and not f.flags & F_FINAL and f.decision in (0, 1)]
        holds = [(f, f.hold_error()) for f in good]
        holds = [(f, e) for f, e in holds if e]
        chk.add("run 1: the hold class follows t_prop (HELD exactly while ACCEPT/CLAMP and t_cycle - t_prop <= 150 ms)",
                held and ran_out and not holds,
                (f"{holds[0][1]} in {holds[0][0].describe()}, t_cycle - t_prop "
                 f"{(holds[0][0].t_cycle - holds[0][0].t_prop) / 1e6:.3f} ms" if holds else
                 f"{len(held)} HELD frames (t_cycle - t_prop at most {max(f.t_cycle - f.t_prop for f in held) / 1e6:.1f} ms), "
                 f"{len(ran_out)} HOLD_FAILED frames of an ACCEPT/CLAMP (at least "
                 f"{min(f.t_cycle - f.t_prop for f in ran_out) / 1e6:.1f} ms)" if held and ran_out else
                 f"{len(held)} HELD frames, {len(ran_out)} HOLD_FAILED frames of an ACCEPT/CLAMP"))

        quiet = reader.segment(c0, d0)
        hfail = [f for f in quiet if f.cls == F_HOLD_FAILED]
        chk.add("run 1: after the proposals stop, HOLD_FAILED frames appear", bool(hfail),
                f"{len(hfail)} HOLD_FAILED frame(s), first {hfail[0].describe()}" if hfail else
                f"none in {len(quiet)} frames")

        chk.add(f"run 1: a proposal {AGE_NS / 1e6:g} ms old when sent: t_prop is its send time on the guard's clock "
                "(same offset as the proposal before it), not its decision time; its hold runs out",
                age is not None and age[0] == "ok", (age[1] if age else "not run")
                + (f"; every trial invalid: {writer_counters(kv)}" if age and age[0] == "invalid" else ""))

        chk.add("run 1: first zero frame after one 0.4 m sample is ZONE_ZERO with range_m 0.4",
                zone is not None and zone[0] == "ok", (zone[1] if zone else "not run")
                + (f"; every trial invalid: {writer_counters(kv)}" if zone and zone[0] == "invalid" else ""))

        last = good[-1] if good else None
        finals = [f for f in good if f.flags & F_FINAL]
        chk.add("run 1: SIGTERM -> FINAL zero frame, then EOF", st == 0 and reader.eof.is_set() and last is not None
                and len(finals) == 1 and finals[0] is last and last.zero and last.cls != F_HELD
                and not last.flags & F_RANGE and reader.partial == 0,
                f"exit {st}, EOF {reader.eof.is_set()}, {len(finals)} FINAL frame(s), last: "
                + (last.describe() if last else "none"))

        # FINAL is published by the control thread after its last cycle, with cycle = that cycle's
        # release index + 1; the release index grows by 1 + skipped releases per cycle, so the last
        # one is STATS cycles + ctl_overruns. Every cycle publishes one frame, FINAL one more.
        cyc, ovr, posts = kv_int(kv, "cycles"), kv_int(kv, "ctl_overruns"), kv_int(kv, "gate_posts")
        fin = finals[0] if len(finals) == 1 else None
        chk.add("run 1: FINAL's cycle is the last cycle + 1, one frame published per cycle",
                fin is not None and None not in (cyc, ovr, posts) and fin.cycle == cyc + ovr + 1 and posts == cyc + 1,
                f"FINAL cycle {fin.cycle if fin else None}; STATS cycles={cyc} ctl_overruns={ovr} gate_posts={posts} "
                "(want FINAL cycle = cycles + ctl_overruns + 1, gate_posts = cycles + 1)")

        tail_ok = kv is not None and re.search(r"ctl_overruns=-?\d+ \| gate_on=", line) is not None
        want = dict(gate_on=1, gate_final=1, gate_errors=0, gate_refused=0, gate_foreign=0)
        diff = {k: (kv or {}).get(k) for k in want if (kv or {}).get(k) != str(want[k])}
        writes_ok = kv is not None and kv.get("gate_writes") == str(len(frames))
        chk.add("run 1: final STATS gate tail (gate_on=1 gate_final=1, gate_writes = frames read)",
                tail_ok and not diff and writes_ok,
                (f"gate_writes={kv.get('gate_writes')} frames read={len(frames)} gate_posts={kv.get('gate_posts')} "
                 f"gate_busy={kv.get('gate_busy')} gate_torn={kv.get('gate_torn')} gate_write_us_max={kv.get('gate_write_us_max')}"
                 if kv else "no STATS line") + (f"; unexpected {diff}" if diff else "")
                + ("" if tail_ok else "; gate fields not appended after ctl_overruns="))
        return text
    finally:
        guard.reap()
        reader.release()


def run_sigkill(chk, binary, tmp, spec_tag):
    fifo = os.path.join(tmp, "gate_run2.fifo")
    os.mkfifo(fifo, 0o600)
    reader = FrameReader(fifo)
    reader.start()
    guard = Guard(binary, fifo, os.path.join(tmp, "guard_run2.log"))
    try:
        err = wait_up(guard, reader)
        chk.add("run 2: guard --gate FIFO up, frames arriving", err is None, err or f"pid {guard.proc.pid}")
        if err:
            return guard.text()
        end = time.monotonic() + 5.0
        while reader.count() < 20 and time.monotonic() < end:
            time.sleep(0.05)
        st = guard.stop(signal.SIGKILL, 10)
        reader.eof.wait(5)
        frames = reader.snapshot()
        good = stream_checks(chk, "run 2", frames, [reader], spec_tag)
        finals = [f for f in good if f.flags & F_FINAL]
        chk.add("run 2: SIGKILL -> EOF, no FINAL frame", reader.eof.is_set() and not finals and reader.partial == 0
                and st == -signal.SIGKILL, f"exit {st}, EOF {reader.eof.is_set()}, {len(good)} frames, {len(finals)} FINAL")
        return guard.text()
    finally:
        guard.reap()
        reader.release()


def run_reopen(chk, binary, tmp, spec_tag):
    """Run 3: the gate goes away and comes back. Here the FIFO's read end closes after 20
    frames and a new reader opens it 0.5 s later: the writer's next write gets EPIPE (SIGPIPE
    is ignored with --gate), it closes its fd and reopens the path after 100 ms (docs/rg-gate.md
    sections 7 and 10; on the target: T7)."""
    fifo = os.path.join(tmp, "gate_run3.fifo")
    os.mkfifo(fifo, 0o600)
    first = FrameReader(fifo, stop_after=20)
    first.start()
    second = None
    guard = Guard(binary, fifo, os.path.join(tmp, "guard_run3.log"))
    try:
        err = wait_up(guard, first)
        chk.add("run 3: guard --gate FIFO up, frames arriving", err is None, err or f"pid {guard.proc.pid}")
        if err:
            return guard.text()
        first.eof.wait(5)                                   # 20 frames, then the read end closes
        time.sleep(0.5)                                     # no reader: EPIPE, close, reopen attempts
        alive = guard.alive()
        second = FrameReader(fifo)
        second.start()
        end = time.monotonic() + 5.0
        while second.count() < 20 and time.monotonic() < end and guard.alive():
            time.sleep(0.05)
        st = guard.stop(signal.SIGTERM, 10)
        if not second.eof.wait(2):
            second.release()                                # the writer never reopened: end the reader's open()
        a = [f for f in first.snapshot() if not f.err]
        b = [f for f in second.snapshot() if not f.err]
        good = stream_checks(chk, "run 3", first.snapshot() + second.snapshot(), [first, second], spec_tag)
        chk.add("run 3: read end closed for 0.5 s: the guard runs on, reopens the FIFO, newer frames follow",
                first.eof.is_set() and alive and a and b and b[0].cycle > a[-1].cycle,
                f"guard {'alive' if alive else 'DEAD (status %s)' % guard.proc.returncode} 0.5 s after the close; "
                f"{len(a)} frame(s) before it (last cycle {a[-1].cycle if a else None}), {len(b)} after the reopen "
                f"(first cycle {b[0].cycle if b else None})")
        text = guard.text()
        kv, _ = stats_fields(text)
        errors, opens = kv_int(kv, "gate_errors"), kv_int(kv, "gate_opens")
        finals = [f for f in good if f.flags & F_FINAL]
        chk.add("run 3: STATS gate_errors >= 1 (the EPIPE), gate_opens >= 2 (reopened); SIGTERM -> FINAL, then EOF",
                errors is not None and errors >= 1 and opens is not None and opens >= 2 and kv.get("gate_final") == "1"
                and st == 0 and second.eof.is_set() and len(finals) == 1 and bool(b) and finals[0] is b[-1],
                (f"gate_errors={errors} gate_opens={opens} gate_nofd={kv.get('gate_nofd')} gate_final={kv.get('gate_final')}"
                 if kv else "no STATS line") + f"; exit {st}, EOF {second.eof.is_set()}, {len(finals)} FINAL frame(s)")
        return text
    finally:
        guard.reap()
        first.release()
        if second is not None:
            second.release()


def main():
    binary = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "build", "rg_guardd_host"))
    if not (os.path.isfile(binary) and os.access(binary, os.X_OK)):
        print(f"gate_host_smoke: no executable at {binary} (build it with: make host-smoke)", file=sys.stderr)
        return 2
    ports = (PORT_IN, PORT_OUT, PORT_SENSOR, PORT_PERCEPT)
    busy = [p for p in ports if udp_bound(p) or not can_bind(p)]
    if busy:
        print(f"gate_host_smoke: UDP port(s) {' '.join(map(str, busy))} already in use on this host; not starting "
              "(stop the other program first)", file=sys.stderr)
        return 2
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        rx.bind(("0.0.0.0", PORT_OUT))
    except OSError as e:
        print(f"gate_host_smoke: cannot bind UDP {PORT_OUT}: {e}", file=sys.stderr)
        return 2
    spec_tag = expected_spec_tag()
    chk = Checks()
    gold = Frame(bytes.fromhex(GOLD_RGC1))
    gold_ok = gold.err is None and all(
        (getattr(gold, k) == v and math.copysign(1.0, getattr(gold, k)) == math.copysign(1.0, v)) if isinstance(v, float)
        else getattr(gold, k) == v for k, v in GOLD_FIELDS.items())
    chk.add("parser decodes the C encoder's golden RGC1 frame", gold_ok, gold.describe())
    tmp = tempfile.mkdtemp(prefix="rg_gate_smoke.")
    link = Link(rx)
    logs = []
    try:
        print(f"gate_host_smoke: {binary} --gate FIFO --seconds {RUN_S} --period-us {PERIOD_US} "
              f"(expected spec_tag {'0x%08x' % spec_tag if spec_tag is not None else 'unknown'})", flush=True)
        logs.append(("run 1 (SIGTERM)", run_sigterm(chk, binary, tmp, link, spec_tag)))
        logs.append(("run 2 (SIGKILL)", run_sigkill(chk, binary, tmp, spec_tag)))
        logs.append(("run 3 (reader closes and reopens; SIGTERM)", run_reopen(chk, binary, tmp, spec_tag)))
    finally:
        link.close()
        rx.close()
        shutil.rmtree(tmp, ignore_errors=True)
    for name, text in logs:
        print(f"gate_host_smoke: guard log {name}, last 6 lines:")
        for ln in text.splitlines()[-6:]:
            print("  " + ln)
    verdict = "PASS" if chk.ok == chk.n else "FAIL"
    if chk.failed:
        print("gate_host_smoke: failed: " + "; ".join(chk.failed))
    print(f"GATE_HOST {chk.ok}/{chk.n} {verdict}", flush=True)
    return 0 if verdict == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
