#!/usr/bin/env python3
"""fake_gate.py -- a loopback stand-in for rg_guardd, rg_gate and the relay's control role, for
the bring-up sessions on the rg-isaac host (pinned with taskset) and for the Mac loopback tests.
Never a substitute for the QNX target in any footage or evidence. (Build group F2.)

Runs: plain python3 (rg-isaac host, Mac); standard library + rg_bridge + rgisaac (wire, control).
Every flag: rgisaac/cli.py FAKE_GATE_FLAGS, e.g. the L0 loopback with amr_sim as the plant:
    taskset -c 7 python3 sim/isaac/fake_gate.py --listen 127.0.0.1:47800 \\
        --plant 127.0.0.1:47804 --decisions-to 127.0.0.1:47801 --script steady,kill9

Behaviour (pinned: the loopback tests of other groups rely on it). It models rg_guardd and
rg_gate as tools/gate_test.sh configures them (--period-us 10000 --lease-periods 2
--unlatch-decisions 2):
  guard  RNG1 on --listen sets the range, valid wire.FAKE_GUARD_RANGE_VALID_S; each RGP1 gets
         rg_bridge.reference_decide(raw, range or None, ns_clock(), robot_xy=(0, 0)), sent as
         RGD1 to --decisions-to (default: the proposal's source IP, port 47801, as rg_guardd).
         An ACCEPT or CLAMP with a moving command becomes the held command for
         wire.FAKE_GUARD_HOLD_S; REJECT and STOP leave nothing held. The intake-only rules of
         rg_guardd (replay, decide deadline, HMAC relabelling, learned clock offset) are not
         modelled.
  frames While the guard is alive it refreshes the gate's lease once every
         wire.FAKE_GATE_PERIOD_S, whether or not a proposal came (rg_guardd writes one RGC1 frame
         per control cycle; decisions arrive only once per proposal, every 100 ms). A decision
         only updates the held command and the hold window, and an ACCEPT/CLAMP decision counts
         toward re-arm.
  gate   one RGM1 (rg_bridge.pack_motor) every wire.FAKE_GATE_PERIOD_S to --plant, from one fixed
         boot_epoch (--epoch, default from the clock), pub_seq and gate_tick + 1 each. It starts
         LATCHED (latch START, out LATCHED) and re-arms to LIVE after
         wire.FAKE_GATE_UNLATCH_DECISIONS fresh ACCEPT/CLAMP decisions since the latch
         (fresh = their count, max 255; REJECT/STOP decisions do not count, as rg_gate counts
         only HELD frames). LIVE: out PASS with the held command and valid_for_us
         wire.FAKE_GATE_VALID_FOR_US while the hold runs; ZERO_CMD when nothing moving is held
         (none yet, REJECT/STOP, or the hold ran out). LEASE: only when the alive guard's
         refresh stops for wire.FAKE_GATE_LEASE_S (a stall of this process): LATCHED LEASE.
         rg_gate's STOP latch (its own stop) is not modelled.
         So 10 Hz proposals that are all accepted keep the gate LIVE PASS continuously after the
         first re-arm (test_fake_gate checks exactly that).
  script one token per session, from --script (cli.parse_fake_gate's script_steps): a session
         starts with the first proposal after wire.FAKE_SESSION_GAP_S without any (or the first
         proposal ever); the last token applies to every later session. steady: nothing
         happens. kill9[@T[+R]]: T s (default wire.FAKE_KILL_AT_S, as tools/gate_test.sh kills
         at sim t >= 20) after the session's first proposal the guard is killed (no decisions,
         no lease refresh; the gate latches CLOSE_ABRUPT at once, as on an abrupt close of its
         device); R s later (default wire.FAKE_GUARD_RESTART_S) a fresh guard starts; the gate
         re-arms after 2 ACCEPT/CLAMP decisions. The gate itself runs across sessions (no reset
         between them), as rg_gate does across sim5's runs. `--script steady,kill9` thus gives a
         steady first amr_sim run and a kill -9 in the second.
  control with --control IPV4:PORT: --batches GO batches, one after the other, each through
         rgisaac.control.run_controller from a socket bound to 127.0.0.1:0, with
         max_seconds = wire.relay_max_seconds(len(scenarios), duration) (counted from the ACK);
         batch ids "<--go or fg_<UTC>>_<n>".
  log    --jsonl: one JSON line per RGM1 sent ({"t", "kind": "rgm1", "pub_seq", "state", "out",
         "latch", "vx", "wz"}), per decision sent ({"t", "kind": "rgd1", "seq", "decision",
         "reason"}), per session start, kill and restart, and per control event; t is monotonic
         s. The send-interval statistics of the gate thread go to stderr at the end (information
         only).
Exit codes: 0 when --seconds ran out (no control role) or every batch ended DONE ok; otherwise
the controller's code of the first batch that did not (wire.DONE_EXIT, 8 timeouts); 2 usage;
9 setup (a port in use, an existing --jsonl); 128 + N on signal N.

Details of this implementation (within the pinned behaviour above):
  - Datagrams on --listen: a valid RNG1 (24 bytes, CRC) sets the range while the guard is alive
    (rng1_rx counts every valid RNG1); a datagram of at least 64 bytes that is not RNG1 is a
    proposal (rgp1_rx) and, while the guard is alive, gets one RGD1 (reference_decide answers a
    wrong magic or CRC with REJECT, as rg_decide does); anything else is dropped (bad_rx), as
    rg_guardd drops what it cannot decode. Proposals that arrive while the guard is down are
    counted and start sessions, but get no decision.
  - Every decision replaces the guard's last one: an ACCEPT/CLAMP with a non-zero component is
    held from its decision time for FAKE_GUARD_HOLD_S; any other decision (an ACCEPT/CLAMP of
    zero included) leaves nothing held. Differences from rg_guardd that do not change motion on
    loopback: rg_guardd times the hold from the proposal's send time, and re-checks the held
    command against the newest range every cycle (tighten only); the fake passes the decided
    command unchanged for the whole hold.
  - The gate thread runs on an absolute FAKE_GATE_PERIOD_S grid; after a stall it skips the
    periods it missed (counted as overruns), never sending a burst. Each period it runs, in
    order: the script (kill, restart), the lease check (LATCHED LEASE when the alive guard's
    previous refresh is more than FAKE_GATE_LEASE_S old), the guard's refresh, then one RGM1
    evaluated at that moment (pub_kind TICK; the fake sends no URGENT datagrams).
  - The guard and gate threads send their datagrams and do no other I/O: their notes and
    --jsonl lines are queued for a third thread that writes them every 50 ms, so a slow stderr
    or log file cannot delay an RGM1 (and latch LEASE). Lines keep their order and their t.
  - A killed guard loses its range, its held command and its lease; a restarted one starts
    with none of them, and a scripted kill whose time comes while the guard is down is
    skipped (noted). kill_guard()/restart_guard() do the same by hand; a manual kill schedules
    no restart.
  - RGM1 fields besides those above: latch_reason NONE while LIVE; frame_flags HELD while a
    moving command is held, NO_DECISION before the guard's first decision, else HOLD_FAILED;
    frame_cycle counts the guard's refreshes since it started; writer_epoch counts guard
    starts; range_m and range_age (in periods) from the guard's valid range, else -1.0 and
    0xFFFF; ticks_since_frame counts periods since the last refresh; latches counts every latch
    since the start, START included (as rg_gate's latches_total); guard_misses 0.
  - Exit 9 also when the guard cannot load spec/amr-warehouse.yaml (reference_decide's spec,
    loaded once at the start so that the first decision does not hold up the gate).
  - --seconds is also the backstop of the control role: when it runs out before every batch
    ended, the exit code is 8. A thread of the fake that dies on an unexpected error stops the
    stream (the plant times out to zero) and the exit code is 1 (wire.EXIT_ERROR).
  - Exit 2 also for a --control address outside 127.0.0.0/8 (fake_gate is loopback only: its
    control socket is bound to 127.0.0.1) and for a batch id that wire.BATCH_ID_RE refuses as a
    whole (re.fullmatch: no trailing newline). The default boot_epoch is rg_gate's rule
    (now in ms, low 32 bits, | 1); --epoch takes any u32.
"""
import collections
import json
import logging
import math
import os
import signal
import socket
import sys
import threading
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))


def _setup_path():
    """Put sim/isaac, sim and bridge (in this order) in front of sys.path."""
    for p in reversed((HERE, os.path.join(ROOT, "sim"), os.path.join(ROOT, "bridge"))):
        if p not in sys.path:
            sys.path.insert(0, p)


_setup_path()

import rg_bridge as rg  # noqa: E402
from rgisaac import cli, control, wire  # noqa: E402

COUNTER_KEYS = ("rng1_rx", "rgp1_rx", "bad_rx", "rgd1_tx", "rgm1_tx", "latches", "rearms",
                "kills", "sessions", "max_send_interval_ms")
RECV_BYTES = 2048           # every datagram of the guard's port is far smaller (24 or 64 bytes)
GUARD_WAIT_S = 0.05         # the guard thread's receive timeout (how fast stop() is seen)
THREAD_JOIN_S = 5.0         # stop(): longest wait for each thread
MAIN_POLL_S = 0.1           # main(): how often the wait loop looks at signals and --seconds
WRITER_PERIOD_S = 0.05      # the writer thread writes the queued notes and --jsonl lines this often
JSONL_FLUSH_EVERY = 200     # --jsonl lines between flushes
HIST_BIN_MS = 0.1           # send-interval histogram: 0.1 ms bins up to HIST_MAX_MS
HIST_MAX_MS = 200.0
NOTE_EVERY = 1000           # a repeated error is noted the first time and then every N-th
U32 = 0xFFFFFFFF


def _note(msg):
    print("fake_gate: " + msg, file=sys.stderr, flush=True)


def _addr(value, what, allow_zero=False):
    """(ip, port) from a pair, the IPv4 literal normalised; ValueError otherwise."""
    try:
        ip, port = value
    except (TypeError, ValueError):
        raise ValueError("%s must be (ip, port), got %r" % (what, value)) from None
    lo = 0 if allow_zero else 1
    if isinstance(port, bool) or not isinstance(port, int) or not lo <= port <= 65535:
        raise ValueError("%s port must be an int in %d..65535, got %r" % (what, lo, port))
    return wire.parse_ipv4(ip), port


def _check_script(script):
    """The script steps as tuples: ("steady",) or ("kill9", T, R) with T, R finite and > 0."""
    if isinstance(script, (str, bytes)):
        raise ValueError("script must be parsed steps such as [(\"steady\",)], got the text %r "
                         "(cli.parse_fake_gate's script_steps parses --script)" % (script,))
    steps = []
    for step in script:
        step = tuple(step)
        if step == ("steady",):
            steps.append(step)
            continue
        ok = len(step) == 3 and step[0] == "kill9" and all(
            not isinstance(x, bool) and isinstance(x, (int, float)) and math.isfinite(x) and x > 0
            for x in step[1:])
        if not ok:
            raise ValueError("bad script step %r: want (\"steady\",) or (\"kill9\", T, R) with "
                             "T > 0 and R > 0 s" % (step,))
        steps.append(("kill9", float(step[1]), float(step[2])))
    if not steps:
        raise ValueError("the script needs at least one step")
    return steps


def _step_text(step):
    return "steady" if step[0] == "steady" else "kill9@%g+%g" % (step[1], step[2])


def _bind_udp(addr, what):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(addr)                    # no SO_REUSEADDR: a port in use fails loudly
    except OSError as e:
        s.close()
        raise wire.ExitError(wire.EXIT_SETUP, "fake_gate: cannot bind %s %s:%d: %s"
                             % (what, addr[0], addr[1], e.strerror or e)) from None
    return s


class FakeGate:
    """The fake guard and gate as a library (threads; start() returns self; a context manager).

    listen: (ip, port) of the guard's proposal socket (port 0: OS-assigned, see proposal_port);
    plant: (ip, port) the RGM1 stream goes to; decisions_to: (ip, port) or None (the proposal's
    source IP, port 47801); script: parsed steps, one per session, e.g. [("steady",)] or
    [("steady",), ("kill9", T, R)]; epoch: boot_epoch or None; clock / ns_clock: time.monotonic /
    wire.monotonic_ns (CLOCK_MONOTONIC, the clock of the proposals' t_sent_ns); jsonl: send-log
    path (created with mode "x") or None; log: callable(str) for notes.

    Errors: ValueError for a bad argument (main: exit 2); wire.ExitError(EXIT_SETUP) when the
    listen port is in use or the jsonl path exists or cannot be created (main: exit 9).
    Threads: a guard thread (receive, decide, RGD1), a gate thread (one RGM1 per period) and a
    writer thread; one lock guards the shared state. The guard and gate threads do no I/O but
    their datagrams: their notes and --jsonl lines go through a queue that the writer thread
    empties every WRITER_PERIOD_S (and stop() at the end), so a slow stderr or log file never
    holds up an RGM1 (a gate period longer than FAKE_GATE_LEASE_S latches LEASE). Without
    start(), and after stop(), notes and lines are written at once. With an injected clock the
    threads still wait on the wall clock, so tests that inject a clock drive the fake without
    start() (see tests/test_fake_gate.py)."""

    def __init__(self, *, listen=("127.0.0.1", 0), plant=("127.0.0.1", 47804), decisions_to=None,
                 script=(("steady",),), epoch=None, clock=time.monotonic,
                 ns_clock=wire.monotonic_ns, jsonl=None, log=None):
        self._clock = clock
        self._ns_clock = ns_clock
        self._log = log if log is not None else _note
        self._listen = _addr(listen, "listen", allow_zero=True)
        self._plant = _addr(plant, "plant")
        self._decisions_to = None if decisions_to is None else _addr(decisions_to, "decisions_to")
        self._script = _check_script(script)
        if epoch is None:
            epoch = ((int(ns_clock()) // 1000000) & U32) | 1      # rg_gate_boot_epoch(now)
        elif isinstance(epoch, bool) or not isinstance(epoch, int) or not 0 <= epoch <= U32:
            raise ValueError("epoch must be an int in 0..%d (a u32), got %r" % (U32, epoch))
        self._epoch = epoch
        # The first reference_decide loads and parses the spec (tens of ms). Do it here, not
        # under the lock in the guard thread, where it would hold up the gate's first periods.
        try:
            rg.reference_decide(rg.pack_proposal(rg.Proposal()), None, 0)
        except Exception as e:          # spec/amr-warehouse.yaml missing or not readable
            raise wire.ExitError(wire.EXIT_SETUP, "fake_gate: the guard cannot load its spec: "
                                 "%r" % (e,)) from None
        self._lock = threading.Lock()        # the guard, gate and script state, the counters
        self._jlock = threading.Lock()       # the --jsonl file
        self._stop_ev = threading.Event()
        self._threads = []                   # the guard and the gate thread
        self._writer = None                  # the writer thread
        self._writer_stop = threading.Event()
        self._outq = collections.deque()     # ("note", text) and ("line", obj) for the writer
        self._async_out = False              # True while the writer thread empties _outq
        self._started = False
        self._stopped = False
        self._failed = None                  # text of a thread's unexpected error
        self._events = []                    # notes and log lines made under the lock
        self._c = dict.fromkeys(COUNTER_KEYS, 0)
        # the guard
        self._alive = True
        self._bound = False                  # the current guard has refreshed the gate once
        self._range = None                   # (range_m, receive time) of the latest RNG1
        self._held = None                    # (vx, vy, wz) of a held moving ACCEPT/CLAMP
        self._held_until = None
        self._decided = False                # the current guard has made a decision
        self._dec_seq = 0
        self._last_refresh = None            # the alive guard's latest lease refresh
        self._refresh_tick = 0
        self._guard_cycle = 0
        self._writer_epoch = 0
        # the gate
        self._state = rg.GATE_LATCHED
        self._latch_reason = rg.LATCH_START
        self._fresh = 0
        self._latches = 1                    # START counts, as rg_gate's latches_total
        self._ticks = 0
        self._flags = rg.GATE_F_NO_DECISION
        self._frame_range = (-1.0, 0xFFFF)
        # sessions and the script
        self._session = 0
        self._last_proposal = None
        self._kill_at = None
        self._kill_step = None
        self._restart_at = None
        # statistics (information only)
        self._last_send = None
        self._hist = [0] * int(round(HIST_MAX_MS / HIST_BIN_MS))
        self._hist_over = 0
        self._n_intervals = 0
        self._max_interval = 0.0
        self._overruns = 0
        self._tx_errors = 0
        self._dec_tx_errors = 0
        self._rx_errors = 0
        self._jsonl_errors = 0
        self._jsonl_lines = 0
        # sockets and the log file
        self._gsock = self._dsock = self._msock = None
        self._jf = None
        try:
            self._gsock = _bind_udp(self._listen, "the guard's port")
            self._gsock.settimeout(GUARD_WAIT_S)
            self._port = self._gsock.getsockname()[1]
            self._dsock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._msock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            if jsonl is not None:
                try:
                    self._jf = open(jsonl, "x", encoding="ascii", newline="\n")
                except OSError as e:
                    raise wire.ExitError(wire.EXIT_SETUP, "fake_gate: --jsonl %s: %s"
                                         % (jsonl, e.strerror or e)) from None
        except BaseException:
            self._close_all()
            raise

    # ------------------------------------------------------------------ public API
    @property
    def proposal_port(self):
        """The bound port of the guard's proposal socket."""
        return self._port

    def start(self):
        """Start the writer, the guard and the gate thread; returns self. RuntimeError when
        called twice or after stop(), or when a thread cannot be started (stop() then stops
        the ones that did start)."""
        if self._started:
            raise RuntimeError("FakeGate.start() called twice")
        if self._stopped:
            raise RuntimeError("FakeGate.start() after stop()")
        self._started = True
        writer = threading.Thread(target=self._thread_main, args=("writer", self._writer_loop),
                                  name="fake-gate-writer", daemon=True)
        writer.start()
        self._writer = writer                # only started threads are kept (stop() joins them)
        self._async_out = True
        for name, body, tname in (("guard", self._guard_loop, "fake-guard"),
                                  ("gate", self._gate_loop, "fake-gate")):
            t = threading.Thread(target=self._thread_main, args=(name, body), name=tname,
                                 daemon=True)
            t.start()
            self._threads.append(t)
        return self

    def stop(self):
        """Stop the threads, write what is still queued, close the sockets and the log.
        Idempotent. After a started run the send-interval statistics (information only) go to
        log."""
        if self._stopped:
            return
        self._stopped = True
        self._stop_ev.set()
        for t in self._threads:
            t.join(THREAD_JOIN_S)
            if t.is_alive():
                self._log("the %s thread did not stop within %g s" % (t.name, THREAD_JOIN_S))
        if self._writer is not None:         # after the guard and gate: it writes their last lines
            self._writer_stop.set()
            self._writer.join(THREAD_JOIN_S)
            if self._writer.is_alive():
                self._log("the %s thread did not stop within %g s"
                          % (self._writer.name, THREAD_JOIN_S))
        self._async_out = False
        self._drain_out()                    # what is left if the writer thread died
        if self._started:
            self._log(self._stats_line())
        self._close_all()

    def kill_guard(self):
        """What kill9 does at its time: the guard stops deciding and refreshing the lease; the
        gate latches CLOSE_ABRUPT at once. No restart is scheduled; nothing happens when the
        guard is already down."""
        with self._lock:
            now = self._clock()
            if self._alive:
                self._kill(now)
            else:
                self._events.append(("note", "kill_guard: the guard is already down"))
            events = self._take_events()
        self._emit(events)

    def restart_guard(self):
        """A fresh guard: decisions and lease refreshes resume; the gate re-arms after 2
        ACCEPT/CLAMP decisions. Cancels a scripted restart that is still pending; nothing
        happens when the guard is alive."""
        with self._lock:
            now = self._clock()
            self._restart_at = None
            if not self._alive:
                self._restart(now)
            else:
                self._events.append(("note", "restart_guard: the guard is already running"))
            events = self._take_events()
        self._emit(events)

    @property
    def session(self):
        """The current session number, 1-based (0 before the first proposal)."""
        return self._session

    def counters(self):
        """{"rng1_rx", "rgp1_rx", "bad_rx", "rgd1_tx", "rgm1_tx", "latches", "rearms",
        "kills", "sessions", "max_send_interval_ms"}. latches includes START (rg_gate's
        latches_total); max_send_interval_ms is the longest interval between two RGM1 sends."""
        with self._lock:
            c = dict(self._c)
            c["latches"] = self._latches
            c["sessions"] = self._session
            c["max_send_interval_ms"] = round(self._max_interval * 1000.0, 3)
        return c

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()
        return False

    # ------------------------------------------------------------------ threads
    def _thread_main(self, name, body):
        try:
            body()
        except BaseException as e:     # never a silent death: main exits 1
            self._failed = "%s thread: %r" % (name, e)
            what = {"gate": "RGM1", "guard": "decisions"}.get(name, "notes or --jsonl lines")
            self._log("the %s thread failed, no more %s: %s"
                      % (name, what, traceback.format_exc().strip().replace("\n", " | ")))

    def _guard_loop(self):
        sock = self._gsock
        while not self._stop_ev.is_set():
            try:
                data, addr = sock.recvfrom(RECV_BYTES)
            except socket.timeout:
                continue
            except OSError as e:
                if self._stop_ev.is_set():
                    break
                self._rx_errors += 1
                if self._rx_errors == 1 or self._rx_errors % NOTE_EVERY == 0:
                    self._out("note", "receive error on the guard's port (%d so far): %s"
                              % (self._rx_errors, e))
                self._stop_ev.wait(0.01)
                continue
            self._on_datagram(data, addr)

    def _writer_loop(self):
        """The writer thread: every WRITER_PERIOD_S, and once more when stop() sets
        _writer_stop, write what the other threads queued."""
        while True:
            stopping = self._writer_stop.wait(WRITER_PERIOD_S)
            self._drain_out()
            if stopping:
                return

    def _gate_loop(self):
        # G1 check: on the rg-isaac host (taskset -c 7) with Kit busy in the container, the
        # stats line's send-interval max stays well under FAKE_GATE_LEASE_S; a period of this
        # thread longer than 25 ms latches LEASE by design (on a busy Mac it sometimes does).
        period = wire.FAKE_GATE_PERIOD_S
        next_due = self._clock()             # the first RGM1 goes out at once
        while not self._stop_ev.is_set():
            now = self._clock()
            if now < next_due:
                self._stop_ev.wait(next_due - now)
                continue
            late = now - next_due
            if late >= period:               # missed periods are skipped, never sent in a burst
                missed = int(late // period)
                next_due += missed * period
                with self._lock:
                    self._overruns += missed
            next_due += period
            self._tick()

    # ------------------------------------------------------------------ the guard
    def _on_datagram(self, data, addr):
        """One datagram on the guard's port: update the state, send the RGD1 if there is one.
        Returns (Decision, destination) or None."""
        with self._lock:
            out = self._handle(data, addr, self._clock(), self._ns_clock())
            events = self._take_events()
        if out is None:
            self._emit(events)
            return None
        d, dest = out
        ok = self._send(self._dsock, rg.pack_decision(d), dest, "dec", "RGD1")
        t = self._clock()
        self._emit(events)                   # notes and lines after the send: no delay for it
        if ok:
            with self._lock:
                self._c["rgd1_tx"] += 1
            self._jlog({"t": round(t, 6), "kind": "rgd1", "seq": d.seq, "decision": d.name,
                        "reason": d.reason_name})
        return out

    def _handle(self, data, addr, now, now_ns):
        """The guard's part, under the lock and without I/O: (Decision, destination) or None."""
        data = bytes(data)
        if rg.is_range_packet(data):
            try:
                _seq, _t_ns, range_m = rg.unpack_range(data)
            except rg.BridgeError:
                self._c["bad_rx"] += 1
                return None
            self._c["rng1_rx"] += 1
            if self._alive:
                self._range = (range_m, now)
            return None
        if len(data) < rg.PROPOSAL_SIZE:
            self._c["bad_rx"] += 1
            return None
        self._c["rgp1_rx"] += 1
        self._session_check(now)
        if not self._alive:
            return None
        try:
            d = rg.reference_decide(data, self._valid_range(now), now_ns, robot_xy=(0.0, 0.0))
        except Exception as e:      # defensive: reference_decide decides any 64-byte input
            self._c["bad_rx"] += 1
            self._events.append(("note", "proposal from %s not decided: %r" % (addr[0], e)))
            return None
        self._apply_decision(d, now)
        dest = self._decisions_to or (addr[0], wire.PORT_DECISION)
        return d, dest

    def _valid_range(self, now):
        if self._range is None:
            return None
        range_m, t = self._range
        age = now - t
        return range_m if 0.0 <= age <= wire.FAKE_GUARD_RANGE_VALID_S else None

    def _apply_decision(self, d, now):
        self._decided = True
        self._dec_seq = d.seq & U32
        self._held = self._held_until = None
        if d.decision not in (rg.ACCEPT, rg.CLAMP):
            return
        if d.applied_vx != 0.0 or d.applied_vy != 0.0 or d.applied_wz != 0.0:
            self._held = (d.applied_vx, d.applied_vy, d.applied_wz)
            self._held_until = now + wire.FAKE_GUARD_HOLD_S
        if self._state != rg.GATE_LIVE:
            self._fresh = min(self._fresh + 1, 255)
            if self._fresh >= wire.FAKE_GATE_UNLATCH_DECISIONS:
                self._state = rg.GATE_LIVE
                self._latch_reason = rg.LATCH_NONE
                self._c["rearms"] += 1
                self._events.append(("note", "gate LIVE again after %d ACCEPT/CLAMP decisions "
                                             "(decision seq %d)" % (self._fresh, d.seq)))

    def _holding(self, now):
        return self._held is not None and now <= self._held_until

    # ------------------------------------------------------------------ sessions, the script
    def _session_check(self, now):
        last, self._last_proposal = self._last_proposal, now
        if last is not None and now - last < wire.FAKE_SESSION_GAP_S:
            return
        self._session += 1
        step = self._script[min(self._session, len(self._script)) - 1]
        if step[0] == "kill9":
            self._kill_at, self._kill_step = now + step[1], step
        else:
            self._kill_at = self._kill_step = None
        self._events.append(("json", {"t": round(now, 6), "kind": "session",
                                      "session": self._session, "step": _step_text(step)}))
        self._events.append(("note", "session %d starts: %s" % (self._session, _step_text(step))))

    def _script_due(self, now):
        if self._kill_at is not None and now >= self._kill_at:
            step = self._kill_step
            self._kill_at = self._kill_step = None
            if self._alive:
                self._kill(now)
                self._restart_at = now + step[2]
            else:
                self._events.append(("note", "session %d: kill9 skipped, the guard is down"
                                             % self._session))
        if self._restart_at is not None and now >= self._restart_at:
            self._restart_at = None
            if not self._alive:
                self._restart(now)

    def _kill(self, now):
        self._alive = False
        self._bound = False
        self._range = None
        self._held = self._held_until = None
        self._decided = False
        self._last_refresh = None
        self._c["kills"] += 1
        self._latch(rg.LATCH_CLOSE_ABRUPT)
        self._events.append(("json", {"t": round(now, 6), "kind": "kill",
                                      "session": self._session}))
        self._events.append(("note", "guard killed (session %d): gate LATCHED CLOSE_ABRUPT"
                                     % self._session))

    def _restart(self, now):
        self._alive = True
        self._bound = False
        self._range = None
        self._held = self._held_until = None
        self._decided = False
        self._dec_seq = 0
        self._last_refresh = None
        self._guard_cycle = 0
        self._events.append(("json", {"t": round(now, 6), "kind": "restart",
                                      "session": self._session}))
        self._events.append(("note", "fresh guard started (session %d); the gate re-arms after "
                                     "%d ACCEPT/CLAMP decisions"
                                     % (self._session, wire.FAKE_GATE_UNLATCH_DECISIONS)))

    # ------------------------------------------------------------------ the gate
    def _latch(self, reason):
        self._state = rg.GATE_LATCHED
        self._latch_reason = reason
        self._fresh = 0
        self._latches += 1

    def _gate_step(self, now):
        """One gate period, under the lock and without I/O: the RGM1 frame to send now."""
        self._ticks += 1
        self._script_due(now)
        if self._alive:
            if self._last_refresh is not None and not (
                    0.0 <= now - self._last_refresh <= wire.FAKE_GATE_LEASE_S):
                self._latch(rg.LATCH_LEASE)
                self._events.append(("note", "no guard refresh for %.1f ms: gate LATCHED LEASE"
                                             % ((now - self._last_refresh) * 1000.0)))
            self._last_refresh = now                     # the guard's frame of this period
            self._refresh_tick = self._ticks
            self._guard_cycle += 1
            if not self._bound:
                self._bound = True
                self._writer_epoch += 1
            if self._holding(now):
                self._flags = rg.GATE_F_HELD
            else:
                self._flags = rg.GATE_F_HOLD_FAILED if self._decided else rg.GATE_F_NO_DECISION
            range_m = self._valid_range(now)
            if range_m is None:
                self._frame_range = (-1.0, 0xFFFF)
            else:
                age = int((now - self._range[1]) / wire.FAKE_GATE_PERIOD_S)
                self._frame_range = (range_m, min(age, 0xFFFE))
        vx = vy = wz = 0.0
        valid_for_us = 0
        if self._state != rg.GATE_LIVE:
            out = rg.OUT_LATCHED
        elif self._holding(now):
            out = rg.OUT_PASS
            vx, vy, wz = self._held
            valid_for_us = wire.FAKE_GATE_VALID_FOR_US
        else:
            out = rg.OUT_ZERO_CMD
        return rg.MotorFrame(
            state=self._state, out_reason=out,
            latch_reason=rg.LATCH_NONE if self._state == rg.GATE_LIVE else self._latch_reason,
            fresh=self._fresh, frame_flags=self._flags, boot_epoch=self._epoch,
            pub_seq=self._ticks & U32, gate_tick=self._ticks & U32, vx=vx, vy=vy, wz=wz,
            valid_for_us=valid_for_us, frame_cycle=self._guard_cycle & U32,
            dec_seq=self._dec_seq, range_m=self._frame_range[0], range_age=self._frame_range[1],
            writer_epoch=self._writer_epoch & 0xFFFF, guard_misses=0,
            ticks_since_frame=min(self._ticks - self._refresh_tick, 0xFFFF),
            pub_kind=rg.PUB_TICK, latches=min(self._latches, U32))

    def _tick(self):
        """One gate period with I/O: evaluate, send the RGM1, log it. Returns the MotorFrame."""
        with self._lock:
            frame = self._gate_step(self._clock())
            events = self._take_events()
        ok = self._send(self._msock, rg.pack_motor(frame), self._plant, "tx", "RGM1")
        t = self._clock()
        self._emit(events)                   # a datagram leaves right after its evaluation
        if ok:
            with self._lock:
                self._c["rgm1_tx"] += 1
                self._interval(t)
            self._jlog({"t": round(t, 6), "kind": "rgm1", "pub_seq": frame.pub_seq,
                        "state": rg.GATE_STATE_NAMES.get(frame.state, str(frame.state)),
                        "out": rg.OUT_NAMES.get(frame.out_reason, str(frame.out_reason)),
                        "latch": rg.LATCH_NAMES.get(frame.latch_reason, str(frame.latch_reason)),
                        "vx": round(frame.vx, 6), "wz": round(frame.wz, 6)})
        return frame

    def _interval(self, t):
        last, self._last_send = self._last_send, t
        if last is None:
            return
        dt = t - last
        if dt > self._max_interval:
            self._max_interval = dt
        self._n_intervals += 1
        b = int(dt * 1000.0 / HIST_BIN_MS)
        if 0 <= b < len(self._hist):
            self._hist[b] += 1
        else:
            self._hist_over += 1

    def _percentile_ms(self, q):
        """The upper edge (ms) of the histogram bin that holds quantile q, None without data;
        HIST_MAX_MS or more lands on the largest interval."""
        if not self._n_intervals:
            return None
        want = q * self._n_intervals
        seen = 0
        for i, n in enumerate(self._hist):
            seen += n
            if n and seen >= want:
                return (i + 1) * HIST_BIN_MS
        return self._max_interval * 1000.0

    def _stats_line(self):
        with self._lock:
            p50, p99 = self._percentile_ms(0.5), self._percentile_ms(0.99)
            fmt = (lambda v: "-" if v is None else "%.1f" % v)
            return ("RGM1 sent %d (send errors %d), send interval p50 %s ms, p99 %s ms, max %.1f "
                    "ms, overruns %d; RGD1 sent %d (send errors %d); log errors %d; information "
                    "only" % (self._c["rgm1_tx"], self._tx_errors, fmt(p50), fmt(p99),
                              self._max_interval * 1000.0, self._overruns, self._c["rgd1_tx"],
                              self._dec_tx_errors, self._jsonl_errors))

    # ------------------------------------------------------------------ notes, the log file
    def _take_events(self):
        events, self._events = self._events, []
        return events

    def _emit(self, events):
        for kind, x in events:
            if kind == "note":
                self._out("note", x)
            else:
                self._jlog(x)

    def _out(self, kind, item):
        """A note ("note", text) or a --jsonl line ("line", obj): queued for the writer thread
        while it runs (the guard and gate threads never wait for stderr or the file), else
        written at once."""
        if self._async_out:
            self._outq.append((kind, item))
        else:
            self._deliver(kind, item)

    def _deliver(self, kind, item):
        if kind == "note":
            self._log(item)
        else:
            self._write_line(item)

    def _drain_out(self):
        """Write everything queued, in order (the writer thread; stop() once more at the end)."""
        while True:
            try:
                kind, item = self._outq.popleft()
            except IndexError:
                return
            self._deliver(kind, item)

    def _send(self, sock, data, dest, which, what):
        """sendto; False (counted, noted) on an OSError or a short send, never raised."""
        try:
            n = sock.sendto(data, dest)
        except OSError as e:
            self._send_failed(which, "cannot send %s to %s:%d: %s" % (what, dest[0], dest[1], e))
            return False
        if n != len(data):
            self._send_failed(which, "short send of %s to %s:%d: %d of %d bytes"
                              % (what, dest[0], dest[1], n, len(data)))
            return False
        return True

    def _send_failed(self, which, msg):
        with self._lock:
            if which == "tx":
                self._tx_errors += 1
                n = self._tx_errors
            else:
                self._dec_tx_errors += 1
                n = self._dec_tx_errors
        if n == 1 or n % NOTE_EVERY == 0:
            self._out("note", "%s (%d so far)" % (msg, n))

    def _jlog(self, obj):
        """One line of the --jsonl log (nothing without --jsonl), through _out; errors are
        counted and noted, never raised."""
        if self._jf is None:
            return
        self._out("line", obj)

    def _write_line(self, obj):
        """Encode and write one --jsonl line (the writer thread, or at once without it)."""
        try:
            line = json.dumps(obj, separators=(",", ":"), allow_nan=False) + "\n"
        except (TypeError, ValueError) as e:
            self._jsonl_failed("cannot encode a --jsonl line: %s" % (e,))
            return
        with self._jlock:
            if self._jf is None:
                return
            try:
                self._jf.write(line)
                self._jsonl_lines += 1
                if self._jsonl_lines % JSONL_FLUSH_EVERY == 0:
                    self._jf.flush()
                return
            except (OSError, ValueError) as e:
                err = e
        self._jsonl_failed("cannot write the --jsonl log: %s" % (err,))

    def _jsonl_failed(self, msg):
        with self._lock:
            self._jsonl_errors += 1
            n = self._jsonl_errors
        if n == 1 or n % NOTE_EVERY == 0:
            self._out("note", "%s (%d so far)" % (msg, n))

    def _control_note(self, msg):
        """A note of the control role: to log and, with --jsonl, as a control line."""
        self._log(msg)
        self._jlog({"t": round(self._clock(), 6), "kind": "control", "note": msg})

    def _close_all(self):
        for name in ("_gsock", "_dsock", "_msock"):
            s = getattr(self, name, None)
            if s is not None:
                try:
                    s.close()
                except OSError as e:
                    self._log("closing a socket: %s" % (e,))
                setattr(self, name, None)
        jlock = getattr(self, "_jlock", None)
        if jlock is None:
            return
        with jlock:
            jf, self._jf = getattr(self, "_jf", None), None
        if jf is not None:
            try:
                jf.close()
            except OSError as e:
                self._log("closing the --jsonl log: %s" % (e,))


# ---------------------------------------------------------------------- the command line
class _StopState:
    """The first signal received (SIGINT, SIGTERM, SIGHUP), recorded by the handler only."""

    def __init__(self):
        self.signum = None

    def handler(self, signum, _frame):
        if self.signum is None:
            self.signum = signum


def _install_signals(state, log):
    old = {}
    for name in ("SIGINT", "SIGTERM", "SIGHUP"):
        sig = getattr(signal, name, None)
        if sig is None:
            continue
        try:
            old[sig] = signal.signal(sig, state.handler)
        except (ValueError, OSError) as e:      # not the main thread, or not allowed here
            log("cannot install a handler for %s: %s" % (name, e))
    return old


def _restore_signals(old):
    for sig, handler in old.items():
        try:
            signal.signal(sig, handler if handler is not None else signal.SIG_DFL)
        except (ValueError, OSError, TypeError):
            pass


def _exit_of_system_exit(e):
    if e.code is None:
        return wire.EXIT_OK
    if isinstance(e.code, int) and not isinstance(e.code, bool):
        return e.code
    return wire.EXIT_USAGE


def _preflight(a, log):
    """The checks of main() before anything starts: returns (batch id prefix, backstop) or
    raises ValueError (exit 2)."""
    seconds = a.seconds
    if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) \
            or not math.isfinite(seconds) or not 0 < seconds <= 7200:
        raise ValueError("--seconds must be in (0, 7200], got %r" % (seconds,))
    if a.control is None:
        return None, None
    if isinstance(a.batches, bool) or not isinstance(a.batches, int) or a.batches < 1:
        raise ValueError("--batches must be an int >= 1, got %r" % (a.batches,))
    t = a.ack_timeout_s
    if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t) or t <= 0:
        raise ValueError("--ack-timeout-s must be a finite number > 0, got %r" % (t,))
    ip, _port = a.control
    if not ip.startswith("127."):
        raise ValueError("--control %s:%d: fake_gate is a loopback stand-in; its control socket "
                         "is bound to 127.0.0.1, so the runner must be at a 127.x address"
                         % a.control)
    prefix = a.go if a.go is not None else wire.make_batch_id("fg")
    for n in (1, a.batches):
        batch_id = "%s_%d" % (prefix, n)
        if wire.BATCH_ID_RE.fullmatch(batch_id) is None:
            raise ValueError("batch id %r does not match %s (shorten --go)"
                             % (batch_id, wire.BATCH_ID_RE.pattern))
    try:
        wire.control_go("%s_1" % prefix, a.scenarios, a.duration, a.seed)
    except ValueError as e:                     # wire.WireError is a ValueError
        raise ValueError("the GO would be invalid: %s" % (e,)) from None
    return prefix, wire.relay_max_seconds(len(a.scenarios), a.duration)


def _wait(fg, state, seconds, clock, log):
    t_end = clock() + seconds
    while True:
        if state.signum is not None:
            log("signal %d: stopping" % state.signum)
            return wire.signal_exit_code(state.signum)
        if fg._failed is not None:
            log("stopping after an internal error: %s" % fg._failed)
            return wire.EXIT_ERROR
        now = clock()
        if now >= t_end:
            log("--seconds %g ran out" % seconds)
            return wire.EXIT_OK
        time.sleep(min(MAIN_POLL_S, t_end - now))


def _control_role(fg, a, prefix, max_seconds, state, clock, log):
    t_end = clock() + a.seconds

    def should_stop():
        if state.signum is not None:
            return wire.signal_exit_code(state.signum)
        if fg._failed is not None:
            log("stopping after an internal error: %s" % fg._failed)
            return wire.EXIT_ERROR
        if clock() >= t_end:
            log("--seconds %g ran out before the batch ended" % a.seconds)
            return wire.EXIT_CONTROL_TIMEOUT
        return None

    for n in range(1, a.batches + 1):
        batch_id = "%s_%d" % (prefix, n)
        go = wire.control_go(batch_id, a.scenarios, a.duration, a.seed)
        try:
            sock = _bind_udp((wire.LOOPBACK_IP, 0), "the control socket")
        except wire.ExitError as e:
            log(str(e))
            return e.code
        try:
            sock.setblocking(False)              # CONTRACT section 3: UDP sockets are non-blocking
            fg._control_note("batch %d/%d: GO %s to %s:%d (%s, %g s, seed %d), backstop %g s "
                            "from the ACK" % (n, a.batches, batch_id, a.control[0], a.control[1],
                                              ",".join(a.scenarios), a.duration, a.seed,
                                              max_seconds))
            rc = control.run_controller(sock, a.control, go, ack_timeout_s=a.ack_timeout_s,
                                        max_seconds=max_seconds, clock=clock,
                                        should_stop=should_stop, log=fg._control_note)
        finally:
            sock.close()
        fg._control_note("batch %d/%d %s ended: exit %d" % (n, a.batches, batch_id, rc))
        if rc != wire.EXIT_OK:
            return rc
    return wire.EXIT_OK


def _run(a, *, state=None, clock=time.monotonic, log=None):
    """main() after the parser: the checks, the fake, the control role or the --seconds wait.
    state: a _StopState whose handler main() installs for SIGINT, SIGTERM and SIGHUP (tests set
    its signum). Returns the exit code."""
    log = log if log is not None else _note
    try:
        prefix, max_seconds = _preflight(a, log)
    except ValueError as e:
        log(str(e))
        return wire.EXIT_USAGE
    try:
        fg = FakeGate(listen=a.listen, plant=a.plant, decisions_to=a.decisions_to,
                      script=a.script_steps, epoch=a.epoch, jsonl=a.jsonl, log=log)
    except wire.ExitError as e:
        log(str(e))
        return e.code
    except ValueError as e:
        log(str(e))
        return wire.EXIT_USAGE
    own_state = state is None
    state = _StopState() if own_state else state
    old = _install_signals(state, log) if own_state else {}
    try:
        fg.start()
        dec = ("%s:%d" % fg._decisions_to if fg._decisions_to
               else "the proposal's source, port %d" % wire.PORT_DECISION)
        log("guard on %s:%d (decisions to %s), RGM1 to %s:%d every %g ms, boot_epoch %d, "
            "script %s; a loopback stand-in, never the QNX target"
            % (fg._listen[0], fg.proposal_port, dec, fg._plant[0], fg._plant[1],
               wire.FAKE_GATE_PERIOD_S * 1000.0, fg._epoch,
               ",".join(_step_text(s) for s in fg._script)))
        if a.control is None:
            return _wait(fg, state, a.seconds, clock, log)
        return _control_role(fg, a, prefix, max_seconds, state, clock, log)
    finally:
        fg.stop()
        _restore_signals(old)


def main(argv=None):
    """cli.parse_fake_gate, FakeGate(...).start(), the control role if --control, run until
    --seconds or a signal; returns the exit code above."""
    try:
        a = cli.parse_fake_gate(argv)
    except SystemExit as e:              # argparse: --help (0) or a usage error (2)
        return _exit_of_system_exit(e)
    # reference_decide warns once per lying certificate; the --jsonl decisions record them
    logging.getLogger("rg.monitor").setLevel(logging.ERROR)
    return _run(a)


if __name__ == "__main__":
    sys.exit(main())
