"""GO / ACK / DONE: the runner side (Control, Batch) and the controller side (Controller,
run_controller), shared by rg_isaac_run.py, rgisaac.relay and fake_gate.py (build group F2).

The runner waits for a GO while pumping Kit and draining the RGM1 and RGD1 sockets, answers it
with an ACK, requires an RGM1 datagram from --qnx-ip within 30 s, runs the batch's takes with 3 s
of quiet before each (as sim5), aborts on the 2 s fail-fast, and ends every batch with DONE; in
serve mode it then waits for the next GO. The wire format, statuses, periods, backstops and exit
codes are wire.py's section 5; nothing here may differ from it.

Runs: the Isaac container (runner), the rg-isaac host (runner --world 2d, fake_gate) and the
qnx-dev host (relay). Mac-testable: yes (tests/test_control.py, OS-assigned ports, FakeClock).
Imports: the standard library, `from . import wire`, rg_bridge (unpack_motor, for the RGM1 check).
Never numpy or an Isaac module.

Clocks: monotonic seconds (the injected `clock`, default time.monotonic). Threading: none; every
call is made from the caller's thread. Sockets: UDP, non-blocking; the runner's socket binds
bind:port without SO_REUSEADDR (a second runner on the port fails: wire.ExitError(EXIT_SETUP)).
Every datagram the runner sends (ACK, DONE) leaves through that one bound socket (sendto), so
its source port is the runner's --control-port: the relay and fake_gate's Controller accept
control datagrams only from exactly (runner ip, control port). tests/test_control.py asserts
the source address of ACK and DONE.

Batch ids. wire.BATCH_ID_RE is matched with re.match, and its `$` also matches before a trailing
newline; this module accepts a batch id only when the whole string matches
(_batch_id_ok, re.fullmatch), so an id with a newline never reaches a file or a log line.

Wait loops (the GO wait, the RGM1 wait and Batch.quiet) run about every LOOP_S = 10 ms: they
poll the control socket, drain every object of `drain` and call pump() about every
wire.KIT_PUMP_S (at once when a wait starts). Notes go to `log` (default: stderr with the prefix
"control: "); refusals of one kind are logged the first time and then every NOTE_EVERY-th time.
"""
from __future__ import annotations

import collections
import copy
import json
import math
import os
import select
import socket
import sys
import time
from typing import Callable, Iterator, Sequence

import rg_bridge

from . import wire

LOOP_S = wire.TICK_S                      # the wait loops run about this often (10 ms)
POLL_LIMIT = 256                          # datagrams read per poll(); the rest stay queued
RECV_BYTES = wire.CONTROL_MAX_BYTES + 1   # one byte more than any valid datagram: oversize shows
SELECT_MAX_S = 0.05                       # run_controller: longest single wait in select()
NOTE_EVERY = 100                          # a repeated refusal is logged once per this many
CONTROL_COUNTERS = ("go_rx", "go_dup", "go_ignored", "ack_tx", "done_tx", "bad_go", "invalid",
                    "send_errors", "batches")
CONTROLLER_COUNTERS = ("go_tx", "ack_rx", "done_rx", "done_dup", "drop_src", "invalid",
                       "send_errors")


def _stderr_log(prefix):
    def log(msg):
        print(prefix + msg, file=sys.stderr, flush=True)
    return log


def _batch_id_ok(batch_id):
    """True when `batch_id` is a str that matches wire.BATCH_ID_RE as a whole (no newline)."""
    return isinstance(batch_id, str) and wire.BATCH_ID_RE.fullmatch(batch_id) is not None


def _bad_go_batch(data):
    """The batch id of a datagram that looks like a GO (a JSON object with "type": "GO" and a
    valid batch id) although it failed wire.control_decode, else None."""
    try:
        obj = json.loads(bytes(data).decode("ascii"))
    except (UnicodeDecodeError, ValueError, RecursionError):
        return None
    if isinstance(obj, dict) and obj.get("type") == "GO" and _batch_id_ok(obj.get("batch")):
        return obj["batch"]
    return None


def _addr_text(addr):
    return "%s:%s" % (addr[0], addr[1])


def _finite_seconds(value, what, allow_zero=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) \
            or value < 0 or (value == 0 and not allow_zero):
        raise ValueError("%s must be a finite number of s %s 0, got %r"
                         % (what, ">=" if allow_zero else ">", value))
    return float(value)


def _status_for(exc):
    """(DONE status, detail) for an exception that ends a batch (see Batch.__exit__)."""
    if isinstance(exc, wire.Abort):
        return exc.status, str(exc)
    if isinstance(exc, Exception):
        return "error", repr(exc)
    return "interrupted", ""          # KeyboardInterrupt, SystemExit and any other BaseException


class _Notes:
    """Rate-limited notes: the first of a key, then every NOTE_EVERY-th."""

    def __init__(self, log):
        self.log = log
        self.seen = collections.Counter()

    def __call__(self, key, msg):
        self.seen[key] += 1
        n = self.seen[key]
        if n == 1 or n % NOTE_EVERY == 0:
            self.log(msg if n == 1 else "%s (%d so far)" % (msg, n))


class Batch:
    """One batch: the takes of one accepted GO (or of --start-on now), as the runner sees it.

    Attributes, set by Control.batches() before the batch is yielded:
      n         batch number in the process, 1-based (names the directory wire.batch_dir_name(n))
      batch_id  the GO's batch id; --start-on now: wire.make_batch_id("now")
      go        the GO message (dict), None for --start-on now
      peer      (ip, port) the GO came from: ACK and DONE go there, from the Control socket;
                None for --start-on now
      args      a copy of the runner's namespace with scenarios, duration, seed, steps and ticks
                taken from the GO (unchanged for --start-on now); the runner uses batch.args, not
                its own namespace, for everything inside the batch
      dir       absolute path of <outdir>/batchNN, created (os.mkdir; never reused)
      planned   len(args.scenarios)
      takes     takes completed so far (take_done)
      status    the DONE status once done() ran, else None

    Use it as a context manager around the batch's takes:
        with batch:                      # DONE goes out on exit (see __exit__)
            for scn in batch.args.scenarios: ...; batch.take_done(scn)
    Batches are made by Control.batches() only.
    """

    def __init__(self, ctl: "Control", n: int, batch_id: str, go, peer, args, path: str,
                 serve: bool) -> None:
        self._ctl = ctl
        self._serve = bool(serve)
        self._completed = []            # scenarios whose take completed, in order
        self.n = n
        self.batch_id = batch_id
        self.go = go
        self.peer = peer
        self.args = args
        self.dir = path
        self.planned = len(args.scenarios)
        self.takes = 0
        self.status = None

    def __repr__(self):
        return "<Batch %d %s takes %d/%d status %s>" % (self.n, self.batch_id, self.takes,
                                                         self.planned, self.status)

    def quiet(self, seconds: float, *, pump: Callable[[], None],
              drain: Sequence[object]) -> None:
        """Spend `seconds` (monotonic) quietly before a take (wire.QUIET_S, as sim5's 3 s sleep):
        call .drain() on every object of `drain` about every 10 ms and discard what it returns,
        call pump() about every wire.KIT_PUMP_S, and poll the control socket (a resent GO of this
        batch is ACKed again; anything else is ignored and counted). Never raises for traffic.
        The last action before it returns is a drain, so a take starts with empty queues.
        ValueError for a negative or non-finite `seconds`."""
        ctl = self._ctl
        seconds = _finite_seconds(seconds, "quiet seconds", allow_zero=True)
        drain = tuple(drain)
        end = ctl._clock() + seconds
        next_pump = None
        while True:
            for d in drain:
                d.drain()
            ctl._serve_running(self)
            now = ctl._clock()
            if now >= end:
                return
            if next_pump is None or now >= next_pump:
                pump()
                next_pump = now + wire.KIT_PUMP_S
                continue
            ctl._sleep(min(LOOP_S, end - now))

    def _check_scenario(self, scenario, what):
        if scenario not in self.args.scenarios:
            raise ValueError("%s: scenario %r is not in batch %s (%s)"
                             % (what, scenario, self.batch_id, ", ".join(self.args.scenarios)))
        if scenario in self._completed:
            raise ValueError("%s: the take %r of batch %s already completed"
                             % (what, scenario, self.batch_id))

    def take_dir(self, scenario: str) -> str:
        """The directory for take `scenario`'s files: the batch directory (self.dir). Files are
        named per scenario inside it (wire.take_file, wire.bench_file). ValueError for a scenario
        not in args.scenarios or already completed in this batch."""
        self._check_scenario(scenario, "take_dir")
        return self.dir

    def take_done(self, scenario: str) -> None:
        """Record that take `scenario` completed and its files are closed (takes += 1).
        ValueError for a scenario not in args.scenarios, one already completed, or a batch that
        already ended (done() ran)."""
        if self.status is not None:
            raise ValueError("take_done(%r): batch %s already ended with %s"
                             % (scenario, self.batch_id, self.status))
        self._check_scenario(scenario, "take_done")
        self._completed.append(scenario)
        self.takes += 1

    def done(self, status: str, *, detail: str = "") -> None:
        """End the batch with `status` (wire.DONE_STATUSES): send DONE (wire.control_done with
        takes, planned, detail) to peer from the Control socket, wire.DONE_REPEAT times,
        wire.DONE_REPEAT_GAP_S apart (blocking about 0.1 s); --start-on now sends nothing.
        Records status. Idempotent: a second call does nothing. Send errors are counted, never
        raised. ValueError for a status outside wire.DONE_STATUSES (a caller's bug).

        Signals (paths.install_signals turns them into KeyboardInterrupt): the status is recorded
        before the first send, so a later done() (Batch.__exit__ with "interrupted") sends
        nothing and the DONE datagrams of a batch are always identical. An exception that cuts
        the sends short before one DONE went out first sends one (a duplicate is harmless), so
        the controller still learns this status instead of waiting for its backstop. The note
        about the batch's end is logged after the sends."""
        if status not in wire.DONE_STATUSES:
            raise ValueError("unknown DONE status %r (known: %s)"
                             % (status, ", ".join(wire.DONE_STATUSES)))
        if self.status is not None:
            return
        ctl = self._ctl
        msg = None
        if self.peer is not None:
            msg = wire.control_done(self.batch_id, status, self.takes, self.planned, detail)
        sent = 0
        try:
            self.status = status
            ctl._finished.add(self.batch_id)
            if msg is not None:
                for i in range(wire.DONE_REPEAT):
                    if i:
                        ctl._sleep(wire.DONE_REPEAT_GAP_S)
                    if ctl.send(msg, self.peer):
                        sent += 1
        except BaseException:
            if msg is not None and not sent:
                ctl.send(msg, self.peer)
            raise
        text = "batch %d %s ended: %s, takes %d/%d%s" % (
            self.n, self.batch_id, status, self.takes, self.planned,
            " (%s)" % detail if detail else "")
        if msg is None:
            ctl._log(text + "; --start-on now: no DONE is sent")
        else:
            ctl._log("%s; DONE to %s (%d of %d sent)"
                     % (text, _addr_text(self.peer), sent, wire.DONE_REPEAT))

    def __enter__(self) -> "Batch":
        return self

    def __exit__(self, exc_type, exc, tb) -> bool:
        """DONE on the way out, unless done() already ran:
          no exception                 -> done("ok") (takes as counted); returns False
          wire.Abort                   -> done(exc.status, detail=str(exc)); returns True (the
                                          abort is swallowed) in serve mode when exc.status is in
                                          wire.SERVE_CONTINUES, else False (it propagates)
          another Exception            -> done("error", detail=repr(exc)); returns False
          KeyboardInterrupt/SystemExit -> done("interrupted"); returns False (the runner then
                                          exits with 128 + N through paths.run_main)
        The return value follows this table also when done() had already run."""
        if exc is None:
            self.done("ok")
            return False
        status, detail = _status_for(exc)
        self.done(status, detail=detail)
        return bool(isinstance(exc, wire.Abort) and self._serve
                    and exc.status in wire.SERVE_CONTINUES)


class Control:
    """The runner's control endpoint: UDP bind:port (default 0.0.0.0:47821), non-blocking.

    sock: an already bound socket to use instead (tests); port then reads its port. Bind errors
    raise wire.ExitError(wire.EXIT_SETUP); a bad port or bind address raises ValueError. log:
    callable(str) for one-line notes (default: stderr, prefixed "control: "); never a line
    starting with "t="."""

    def __init__(self, port: int = wire.PORT_CONTROL, bind: str = "0.0.0.0", *, sock=None,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep,
                 log: Callable[[str], None] | None = None) -> None:
        self._clock = clock
        self._sleep = sleep
        self._log = log if log is not None else _stderr_log("control: ")
        self._notes = _Notes(self._log)
        self._c = dict.fromkeys(CONTROL_COUNTERS, 0)
        self._invalid_kinds = collections.Counter()   # refusals by WireError kind (and "unexpected")
        self._rx_errors = 0
        self._backlog = collections.deque()  # datagrams read but not handled yet
        self._finished = set()               # batch ids that ended: their GOs are ignored
        self._history = []                   # every Batch made, in order (see history)
        self._stopped_idle = False
        self._closed = False
        if sock is None:
            if isinstance(port, bool) or not isinstance(port, int) or not 0 <= port <= 65535:
                raise ValueError("control port must be an int in 0..65535, got %r" % (port,))
            ip = wire.parse_ipv4(bind)
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                s.bind((ip, port))           # no SO_REUSEADDR: a second runner fails loudly
            except OSError as e:
                s.close()
                raise wire.ExitError(wire.EXIT_SETUP, "control: cannot bind %s:%d: %s"
                                     % (ip, port, e.strerror or e)) from None
            sock = s
        self._sock = sock
        try:
            sock.setblocking(False)
            self._port = sock.getsockname()[1]
        except BaseException:
            self.close()
            raise

    @property
    def port(self) -> int:
        """The bound port (an OS-assigned one when constructed with port 0)."""
        return self._port

    @property
    def stopped_idle(self) -> bool:
        """True when batches() ended because a signal (KeyboardInterrupt) arrived while no batch
        was accepted (waiting for a GO, also between serve-mode batches): the runner then
        returns 0."""
        return self._stopped_idle

    @property
    def history(self) -> tuple:
        """Every Batch this Control made, in order (a new tuple each time), also those that ended
        before batches() could yield them: a serve-mode batch without RGM1 (status no-rgm1), a
        batch whose directory could not be made (status error, dir None) and a batch ended by a
        signal or an error during the RGM1 wait. A batch's status is None until it ends. Each
        has the attributes of meta.json's "batches" entries (n, batch_id, dir, go, peer, status,
        takes, planned), so the runner can record every batch, not only the yielded ones."""
        return tuple(self._history)

    # ------------------------------------------------------------------ the batch generator
    def batches(self, a, *, pump: Callable[[], None],
                drain: Sequence[object]) -> Iterator[Batch]:
        """Yield the batches of this process. Reads a.serve, a.start_on, a.qnx_ip, a.scenarios,
        a.duration, a.seed and a.outdir (the namespace of cli.parse).

        a.start_on == "now": one batch at once (no control messages); then the RGM1 wait below.
        a.start_on == "go": wait for a GO (indefinitely), calling pump() about every
          wire.KIT_PUMP_S and draining `drain` meanwhile. A valid GO of a new batch: ACK to its
          source (from this socket), a Batch with args from the GO (scenarios, duration, seed).
          A GO that fails wire.control_validate but carries a valid batch id: DONE bad-go, no
          batch. Other datagrams: counted and dropped.
        Idle signal: a KeyboardInterrupt raised while waiting for a GO (no batch accepted yet, or
          between serve-mode batches) ends the generator normally and sets stopped_idle; from
          the ACK on, it propagates (the batch sends DONE interrupted).
        RGM1 wait: within wire.RGM1_WAIT_S of the ACK (or of the start), drain[0] (a
          plant.RxBuffer) must deliver an item whose src == a.qnx_ip and whose data
          rg_bridge.unpack_motor accepts; every other object of `drain` is drained and its items
          discarded. None: DONE no-rgm1, then in serve mode wait for the next GO, otherwise raise
          wire.Abort("no-rgm1").
        After the consumer resumes the generator: a batch without a status gets done("ok").
        Serve mode (a.serve): loop for the next GO; otherwise stop after one batch.

        Details of this implementation:
          - the batch directory is created before the ACK; if that fails, the GO's source gets
            DONE error and wire.ExitError(EXIT_SETUP) is raised (outputs cannot be written);
          - an exception other than KeyboardInterrupt during the RGM1 wait sends DONE with the
            status of Batch.__exit__'s table and propagates;
          - on resume, a status that ends the process (not "ok", and in serve mode not in
            wire.SERVE_CONTINUES) raises wire.Abort(status), so the exit code is DONE_EXIT's even
            when the consumer called done() itself instead of raising;
          - a batch the consumer abandons without a status (the generator is closed) gets DONE
            error.
        ValueError for an empty `drain`, a start_on other than "go" and "now", or --serve with
        --start-on now."""
        drain = tuple(drain)
        if not drain:
            raise ValueError("drain must hold the RxBuffer first (the RGM1 check)")
        serve = bool(getattr(a, "serve", False))
        start_on = a.start_on
        if start_on not in ("go", "now"):
            raise ValueError("start_on must be 'go' or 'now', got %r" % (start_on,))
        if serve and start_on != "go":
            raise ValueError("serve mode needs start_on 'go'")
        qnx_ip = wire.parse_ipv4(a.qnx_ip)
        while True:
            batch = None
            try:
                if start_on == "now":
                    batch = self._new_batch(a, wire.make_batch_id("now"), None, None, serve)
                else:
                    go, peer = self._wait_go(pump, drain)
                    batch = self._new_batch(a, go["batch"], go, peer, serve)
                    self.send(wire.control_ack(go["batch"], go["n"]), peer)
                    self._log("batch %d %s: GO n %d from %s ACKed; waiting for RGM1 from %s"
                              % (batch.n, batch.batch_id, go["n"], _addr_text(peer), qnx_ip))
                seen = self._wait_rgm1(batch, qnx_ip, pump, drain)
            except KeyboardInterrupt:
                # G1 check: a SIGINT/SIGTERM sent with `docker exec isaac-sim kill -INT <pid>`
                # reaches the runner as KeyboardInterrupt (paths.install_signals) while it waits
                # here, so a serve-mode runner ends with stopped_idle and exit 0.
                if batch is None:
                    self._stopped_idle = True
                    self._log("signal while waiting for a GO: stopping (idle)")
                    return
                batch.done("interrupted")
                raise
            except BaseException as e:
                if batch is not None:
                    status, detail = _status_for(e)
                    batch.done(status, detail=detail)
                raise
            if not seen:
                detail = ("no RGM1 from %s within %g s of the %s"
                          % (qnx_ip, wire.RGM1_WAIT_S, "start" if batch.peer is None else "ACK"))
                batch.done("no-rgm1", detail=detail)
                if serve:
                    continue
                raise wire.Abort("no-rgm1", detail)
            try:
                yield batch
            except GeneratorExit:
                if batch.status is None:
                    batch.done("error", detail="the runner left the batch without DONE")
                raise
            except BaseException as e:   # thrown into the generator: the batch still gets DONE
                if batch.status is None:
                    status, detail = _status_for(e)
                    batch.done(status, detail=detail)
                raise
            if batch.status is None:
                batch.done("ok")
            if batch.status != "ok" and not (serve and batch.status in wire.SERVE_CONTINUES):
                raise wire.Abort(batch.status, "batch %s ended with DONE %s"
                                 % (batch.batch_id, batch.status))
            if not serve:
                return

    def _new_batch(self, a, batch_id, go, peer, serve):
        n = self._c["batches"] + 1
        args = copy.copy(a)
        if go is not None:
            args.scenarios = list(go["scenarios"])
            args.duration = float(go["duration"])
            args.seed = go["seed"]
            args.steps = wire.take_steps(args.duration)
            args.ticks = wire.take_ticks(args.duration)
        batch = Batch(self, n, batch_id, go, peer, args, None, serve)
        try:
            path = os.path.join(os.path.abspath(a.outdir), wire.batch_dir_name(n))
            os.mkdir(path)                    # never reused: an existing directory is an error
        except (OSError, ValueError) as e:
            why = "cannot create the batch directory for batch %d: %s" % (n, e)
            self._history.append(batch)
            batch.done("error", detail=why)
            raise wire.ExitError(wire.EXIT_SETUP, "control: " + why) from None
        batch.dir = path
        self._c["batches"] = n
        self._history.append(batch)
        return batch

    def _wait_go(self, pump, drain):
        """Block until a valid GO of a new batch arrives; returns (go, peer). Datagrams read
        after it stay in the backlog for the batch."""
        next_pump = None
        while True:
            items = self._read()
            while items:
                kind, payload, src = items.popleft()
                if kind == "bad_go":
                    batch_id, why = payload
                    if batch_id in self._finished:
                        self._notes(("bad_go_finished", batch_id),
                                    "invalid GO of finished batch %s from %s ignored"
                                    % (batch_id, _addr_text(src)))
                        continue
                    self._c["bad_go"] += 1
                    self._log("invalid GO of batch %s from %s: %s; DONE bad-go"
                              % (batch_id, _addr_text(src), why))
                    self._send_repeated(wire.control_done(batch_id, "bad-go", 0, 0, why), src)
                    continue
                msg = payload
                if msg["type"] != "GO":
                    self._unexpected(msg, src)
                    continue
                self._c["go_rx"] += 1
                if msg["batch"] in self._finished:
                    self._c["go_ignored"] += 1
                    self._notes(("go_finished", msg["batch"]),
                                "GO of finished batch %s from %s ignored"
                                % (msg["batch"], _addr_text(src)))
                    continue
                self._backlog.extendleft(reversed(items))   # the rest waits for the batch
                return msg, src
            for d in drain:
                d.drain()
            now = self._clock()
            if next_pump is None or now >= next_pump:
                # G1 check: one render() every KIT_PUMP_S keeps Kit responsive (and the timeline
                # playing) through a serve-mode wait of many minutes between GOs.
                pump()
                next_pump = now + wire.KIT_PUMP_S
                continue
            self._sleep(LOOP_S)

    def _wait_rgm1(self, batch, qnx_ip, pump, drain):
        """True once drain[0] delivered a valid RGM1 datagram from qnx_ip, False after
        wire.RGM1_WAIT_S without one."""
        rx, others = drain[0], drain[1:]
        t0 = self._clock()
        next_pump = None
        while True:
            seen = False
            for item in rx.drain():
                if not seen and self._is_rgm1_from(item, qnx_ip):
                    seen = True
            for d in others:
                d.drain()
            self._serve_running(batch)
            now = self._clock()
            if seen:
                self._log("batch %d %s: RGM1 from %s seen %.2f s after the %s"
                          % (batch.n, batch.batch_id, qnx_ip, now - t0,
                             "start" if batch.peer is None else "ACK"))
                return True
            if now - t0 >= wire.RGM1_WAIT_S:
                self._log("batch %d %s: no RGM1 from %s within %g s"
                          % (batch.n, batch.batch_id, qnx_ip, wire.RGM1_WAIT_S))
                return False
            if next_pump is None or now >= next_pump:
                pump()
                next_pump = now + wire.KIT_PUMP_S
                continue
            self._sleep(LOOP_S)

    @staticmethod
    def _is_rgm1_from(item, qnx_ip):
        if getattr(item, "src", None) != qnx_ip:
            return False
        try:
            rg_bridge.unpack_motor(item.data)
        except (rg_bridge.BridgeError, TypeError, AttributeError):
            return False
        return True

    def _serve_running(self, batch):
        """Handle the control traffic queued while `batch` runs: a GO of this batch (resent
        because an ACK was lost) gets another ACK; any other GO is ignored and counted."""
        items = self._read()
        while items:
            kind, payload, src = items.popleft()
            if kind == "bad_go":            # counted as invalid in _read; never answered here
                continue
            msg = payload
            if msg["type"] != "GO":
                self._unexpected(msg, src)
                continue
            self._c["go_rx"] += 1
            if batch.go is not None and msg["batch"] == batch.batch_id:
                self._c["go_dup"] += 1
                self._notes(("go_dup", batch.batch_id),
                            "batch %d %s: GO n %d from %s again; ACK again"
                            % (batch.n, batch.batch_id, msg["n"], _addr_text(src)))
                self.send(wire.control_ack(msg["batch"], msg["n"]), src)
            else:
                self._c["go_ignored"] += 1
                self._notes(("go_ignored", msg["batch"]),
                            "GO of batch %s from %s ignored: batch %s is running"
                            % (msg["batch"], _addr_text(src), batch.batch_id))

    def _unexpected(self, msg, src):
        self._c["invalid"] += 1
        self._invalid_kinds["unexpected"] += 1
        self._notes(("unexpected", msg["type"]), "unexpected %s from %s dropped (a runner takes "
                    "only GO)" % (msg["type"], _addr_text(src)))

    # ------------------------------------------------------------------ datagrams
    def _read(self):
        """The backlog, then every datagram queued on the socket (at most POLL_LIMIT read here),
        as a deque of ("msg", message, src) and ("bad_go", (batch id, why), src). Every refusal
        is counted in "invalid" and by kind."""
        out = collections.deque(self._backlog)
        self._backlog.clear()
        for _ in range(POLL_LIMIT):
            try:
                data, addr = self._sock.recvfrom(RECV_BYTES)
            except (BlockingIOError, InterruptedError):
                break
            except OSError as e:
                self._rx_errors += 1
                self._notes("rx_error", "receive error on the control socket: %s" % (e,))
                break
            src = (addr[0], addr[1])
            try:
                msg = wire.control_decode(data)
            except wire.WireError as e:
                self._refused(e.kind, src, str(e))
                batch_id = _bad_go_batch(data)
                if batch_id is not None:
                    out.append(("bad_go", (batch_id, str(e)), src))
                continue
            if not _batch_id_ok(msg["batch"]):
                self._refused("range", src, "batch id %r is not allowed" % (msg["batch"],))
                continue
            out.append(("msg", msg, src))
        return out

    def _refused(self, kind, src, why):
        self._c["invalid"] += 1
        self._invalid_kinds[kind] += 1
        self._notes(("invalid", kind), "invalid control datagram from %s dropped: %s"
                    % (_addr_text(src), why))

    def _send_repeated(self, msg, peer):
        """msg to peer wire.DONE_REPEAT times, wire.DONE_REPEAT_GAP_S apart (the bad-go DONE). As
        in Batch.done, an exception that cuts the repeats short before one went out first sends
        one."""
        sent = 0
        try:
            for i in range(wire.DONE_REPEAT):
                if i:
                    self._sleep(wire.DONE_REPEAT_GAP_S)
                if self.send(msg, peer):
                    sent += 1
        except BaseException:
            if not sent:
                self.send(msg, peer)
            raise

    def poll(self) -> list[tuple[dict, tuple[str, int]]]:
        """Every valid control message queued on the socket, with its source address, in arrival
        order (non-blocking; at most POLL_LIMIT datagrams are read per call, the rest stay
        queued). Invalid datagrams are counted by WireError kind and dropped. The batch
        generator and Batch.quiet poll by themselves; this is for callers outside them."""
        return [(payload, src) for kind, payload, src in self._read() if kind == "msg"]

    def send(self, msg: dict, peer: tuple[str, int]) -> bool:
        """wire.control_encode(msg) sent with sendto from this socket; False (counted
        send_errors) on an OSError, never raised. ACK and DONE use it (counted in ack_tx and
        done_tx when sent). An invalid `msg` raises wire.WireError (a caller's bug)."""
        data = wire.control_encode(msg)
        try:
            n = self._sock.sendto(data, (peer[0], int(peer[1])))
        except OSError as e:
            self._c["send_errors"] += 1
            self._notes(("send_error", msg["type"]), "cannot send %s to %s: %s"
                        % (msg["type"], _addr_text(peer), e))
            return False
        if n != len(data):
            self._c["send_errors"] += 1
            self._notes(("send_short", msg["type"]), "short send of %s to %s: %d of %d bytes"
                        % (msg["type"], _addr_text(peer), n, len(data)))
            return False
        if msg["type"] == "ACK":
            self._c["ack_tx"] += 1
        elif msg["type"] == "DONE":
            self._c["done_tx"] += 1
        return True

    def counters(self) -> dict:
        """{"go_rx", "go_dup", "go_ignored", "ack_tx", "done_tx", "bad_go", "invalid",
        "send_errors", "batches"} (ints). go_rx counts valid GOs, go_dup the GOs of the running
        batch answered again, go_ignored the GOs of another or a finished batch, bad_go the
        invalid GOs answered with DONE bad-go, invalid every datagram refused (bad GOs
        included, and valid ACK/DONE, which a runner never takes)."""
        return dict(self._c)

    def close(self) -> None:
        """Close the socket (idempotent)."""
        if self._closed:
            return
        self._closed = True
        try:
            self._sock.close()
        except OSError as e:
            self._log("closing the control socket: %s" % (e,))


class Controller:
    """The controller side (relay socket C, fake_gate's control role): GO until ACK, then wait
    for DONE. Event-driven, so the relay can run it inside its own select loop.

    sock: a bound UDP socket (the relay's socket C, or fake_gate's own); peer: (ip, port) of the
    runner's control endpoint; only datagrams from exactly that address are handled, others are
    counted (drop_src). go: the GO message (wire.control_go with n = 1); resends carry
    n = 2, 3, ... and are otherwise identical. ValueError for an invalid GO, a GO with n other
    than 1 or a batch id that is not allowed, or a bad peer. GO resends stop at the first ACK
    or DONE of the batch."""

    def __init__(self, sock, peer: tuple[str, int], go: dict, *,
                 clock: Callable[[], float] = time.monotonic,
                 log: Callable[[str], None] | None = None) -> None:
        try:
            wire.control_validate(go)
        except wire.WireError as e:
            raise ValueError("invalid GO: %s" % (e,)) from None
        if go["type"] != "GO" or go["n"] != 1:
            raise ValueError("the controller starts from a GO with n = 1, got %s n %r"
                             % (go["type"], go.get("n")))
        if not _batch_id_ok(go["batch"]):
            raise ValueError("batch id %r is not allowed" % (go["batch"],))
        try:
            ip, port = peer
        except (TypeError, ValueError):
            raise ValueError("peer must be (ip, port), got %r" % (peer,)) from None
        if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
            raise ValueError("peer port must be an int in 1..65535, got %r" % (port,))
        self._sock = sock
        self._peer = (wire.parse_ipv4(ip), port)
        self._go = dict(go)
        self._batch = go["batch"]
        self._clock = clock
        self._log = log if log is not None else _stderr_log("control: ")
        self._notes = _Notes(self._log)
        self._c = dict.fromkeys(CONTROLLER_COUNTERS, 0)
        self._started = False
        self._t_start = None
        self._n = 0
        self._next_go = None
        self._acked = False
        self._ack_time = None
        self._done_msg = None

    def _now(self, now):
        return self._clock() if now is None else now

    def _send_go(self, now):
        self._n += 1
        msg = dict(self._go, n=self._n)
        self._next_go = now + wire.GO_RESEND_S
        data = wire.control_encode(msg)
        try:
            sent = self._sock.sendto(data, self._peer)
        except OSError as e:
            self._c["send_errors"] += 1
            self._notes("send_error", "cannot send GO %s n %d to %s: %s"
                        % (self._batch, self._n, _addr_text(self._peer), e))
            return
        if sent != len(data):
            self._c["send_errors"] += 1
            self._notes("send_short", "short send of GO %s n %d" % (self._batch, self._n))
            return
        self._c["go_tx"] += 1
        if self._n == 1 or self._n % 10 == 0:
            self._log("GO %s n %d to %s" % (self._batch, self._n, _addr_text(self._peer)))

    def start(self, now: float | None = None) -> None:
        """Send GO n = 1 now; the next one is due wire.GO_RESEND_S later. RuntimeError when
        called twice."""
        if self._started:
            raise RuntimeError("Controller.start() called twice")
        now = self._now(now)
        self._started = True
        self._t_start = now
        self._send_go(now)

    def handle(self, data: bytes, addr: tuple[str, int], now: float | None = None) -> None:
        """One datagram received on sock: an ACK of this batch sets acked and ack_time (GO resends
        stop); the first DONE of this batch sets done_msg (later ones are counted as
        duplicates); anything else is counted and dropped. Never raises for traffic.
        Counters: drop_src (another source), invalid (not a control message, or not an ACK or
        DONE of this batch), ack_rx (every ACK of this batch), done_rx (the first DONE),
        done_dup (later DONEs)."""
        now = self._now(now)
        if (addr[0], addr[1]) != self._peer:
            self._c["drop_src"] += 1
            self._notes("drop_src", "control datagram from %s dropped (only %s is accepted)"
                        % (_addr_text(addr), _addr_text(self._peer)))
            return
        try:
            msg = wire.control_decode(data)
        except wire.WireError as e:
            self._c["invalid"] += 1
            self._notes(("invalid", e.kind), "invalid control datagram from %s dropped: %s"
                        % (_addr_text(addr), e))
            return
        if msg["type"] == "GO" or msg["batch"] != self._batch:
            self._c["invalid"] += 1
            self._notes(("other", msg["type"]), "%s of batch %r dropped (this is batch %s)"
                        % (msg["type"], msg["batch"], self._batch))
            return
        if msg["type"] == "ACK":
            self._c["ack_rx"] += 1
            if not self._acked:
                self._acked = True
                self._ack_time = now
                since = "" if self._t_start is None else " %.2f s after the first GO" % (
                    now - self._t_start)
                self._log("ACK of %s n %d%s" % (self._batch, msg["n"], since))
            return
        if self._done_msg is None:              # DONE
            self._c["done_rx"] += 1
            self._done_msg = msg
            self._log("DONE %s of %s: takes %d/%d%s"
                      % (msg["status"], self._batch, msg["takes"], msg["planned"],
                         " (%s)" % msg["detail"] if msg["detail"] else ""))
        else:
            self._c["done_dup"] += 1

    def tick(self, now: float | None = None) -> None:
        """Resend GO when due and not yet acked (one per wire.GO_RESEND_S; after a stall the next
        is due GO_RESEND_S after the late one, never a burst). Nothing before start() or after
        an ACK or DONE."""
        now = self._now(now)
        if not self._started or self._acked or self._done_msg is not None:
            return
        if now >= self._next_go:
            self._send_go(now)

    @property
    def acked(self) -> bool:
        return self._acked

    @property
    def ack_time(self) -> float | None:
        """The clock() value when the first ACK arrived (the backstop counts from here)."""
        return self._ack_time

    @property
    def done_msg(self) -> dict | None:
        return self._done_msg

    def exit_code(self) -> int | None:
        """wire.done_exit_code(done_msg["status"]) once DONE arrived, else None."""
        if self._done_msg is None:
            return None
        return wire.done_exit_code(self._done_msg["status"])

    def counters(self) -> dict:
        """{"go_tx", "ack_rx", "done_rx", "done_dup", "drop_src", "invalid", "send_errors"}."""
        return dict(self._c)


def _verdict(c: Controller, t_start: float, now: float, ack_timeout_s: float,
             max_seconds: float, log) -> int | None:
    """run_controller's decision at `now`: the exit code when the batch is over, else None."""
    if c.done_msg is not None:
        return c.exit_code()
    if not c.acked:
        if now - t_start > ack_timeout_s:
            log("no ACK of %s within %g s of the first GO: exit %d"
                % (c._batch, ack_timeout_s, wire.EXIT_CONTROL_TIMEOUT))
            return wire.EXIT_CONTROL_TIMEOUT
    elif now - c.ack_time > max_seconds:
        log("no DONE of %s within %g s of the ACK: exit %d"
            % (c._batch, max_seconds, wire.EXIT_CONTROL_TIMEOUT))
        return wire.EXIT_CONTROL_TIMEOUT
    return None


def run_controller(sock, peer: tuple[str, int], go: dict, *,
                   ack_timeout_s: float = wire.ACK_TIMEOUT_S, max_seconds: float,
                   clock: Callable[[], float] = time.monotonic,
                   should_stop: Callable[[], int | None] | None = None,
                   log: Callable[[str], None] | None = None) -> int:
    """Blocking controller for one batch (fake_gate, tests): start a Controller, then wait on
    sock (select with a short timeout) until:
      DONE arrives                                -> its exit code (wire.done_exit_code);
      no ACK within ack_timeout_s of the first GO -> wire.EXIT_CONTROL_TIMEOUT;
      no DONE within max_seconds of the ACK       -> wire.EXIT_CONTROL_TIMEOUT
                                                     (default for callers:
                                                     wire.relay_max_seconds(takes, duration));
      should_stop() returns an int                -> that int (e.g. 128 + signal).
    Returns the exit code; never raises for traffic. A DONE that has arrived wins over a signal
    and over a timeout seen in the same round. select() waits at most SELECT_MAX_S at a time
    (wall clock), so `clock` must advance on its own (time.monotonic, or a test clock that
    steps per call). sock is read with MSG_DONTWAIT, so a blocking socket never holds the loop
    up (a socket with a timeout can wait up to that timeout on a spurious readiness).
    ValueError for a non-positive ack_timeout_s or max_seconds, and for the Controller's
    argument errors."""
    ack_timeout_s = _finite_seconds(ack_timeout_s, "ack_timeout_s")
    max_seconds = _finite_seconds(max_seconds, "max_seconds")
    log = log if log is not None else _stderr_log("control: ")
    c = Controller(sock, peer, go, clock=clock, log=log)
    c.start()
    t_start = c._t_start
    while True:
        if c.done_msg is not None:
            return c.exit_code()
        if should_stop is not None:
            code = should_stop()
            if code is not None:
                log("stopping the controller of %s: exit %d" % (c._batch, code))
                return code
        code = _verdict(c, t_start, clock(), ack_timeout_s, max_seconds, log)
        if code is not None:
            return code
        timeout = SELECT_MAX_S
        if not c.acked:
            timeout = min(timeout, max(0.0, c._next_go - clock()))
        _receive(sock, c, clock, timeout, log)
        c.tick(clock())


def _receive(sock, c: Controller, clock, timeout: float, log) -> None:
    """Hand every datagram that arrives on sock within `timeout` s (wall clock) to c.handle.
    Reads use MSG_DONTWAIT: select() may report a socket ready whose datagram the kernel then
    drops (select(2), BUGS), and a blocking recvfrom would then wait for the next datagram while
    should_stop and the timeouts go unseen (a signal handler that only records the signal does
    not end the wait: PEP 475 retries it)."""
    for _ in range(POLL_LIMIT):
        ready, _w, _x = select.select([sock], [], [], timeout)
        if not ready:
            return
        try:
            data, addr = sock.recvfrom(RECV_BYTES, socket.MSG_DONTWAIT)
        except (BlockingIOError, InterruptedError, socket.timeout):
            return
        except OSError as e:
            c._notes("rx_error", "receive error on the control socket: %s" % (e,))
            return
        c.handle(data, addr, clock())
        timeout = 0.0
