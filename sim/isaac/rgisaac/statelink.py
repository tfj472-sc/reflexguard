"""The RGS1 state link: the sink of the mirror (receive, log to state50.jsonl, interpolate on
arrival time, count per run) (build group F3).

The mirror drains port 47820, appends every valid record to state50.jsonl, and shows the state
with a fixed display delay, interpolated between records. A new run id starts a new segment.
tests/test_statelink.py covers the round trip and the detection of run ids and seq gaps. The
RGS1 v1 format, its decoder and validator are wire.py's section 4 (rgs1_decode, rgs1_validate,
rgs1_encode, rgs1_record); this module adds the sink and never redefines the format.

Producers: amr_sim's inline tap (L0, RG_STATE_UDP) and the runner's --state-udp (L1s). Both send
one record per 20 ms substep, with seq 1, 2, ... per run; a run id is compared for equality only.

What the sink keeps for display. A record is shown (kept in the arrival history that at()
interpolates in) when it is the next one of the current run (seq above every seq seen of that
run; a jump forward counts a gap) or the first record of a new run id (which becomes the current
run). Every valid record is logged and counted, but these are not kept: a duplicate or an older
seq of a run (counted as seq_back; showing it would make the robot jump back) and a record of an
earlier run that arrives after a newer run started (showing it would flip the scene between two
runs). at() interpolates only between kept records of one run with at most wire.MIRROR_HOLD_S
of sim time between them; the newest record, and the last one before a run change or a longer
hole, is shown for wire.MIRROR_HOLD_S after its arrival and then nothing (idle: not recorded).

Counting, per run: seq starts at 1, so the first record of a run with seq s counts s - 1 records
lost before it (one gap); later, a seq s above the highest seq h seen counts one gap and s - h - 1
lost; a seq at or below h counts seq_back (a record that arrives after a gap was counted lost is
not taken back: the count stays conservative). Lost records at the end of a run cannot be seen.
Each run also keeps the source address of its first record ("sender"), so the mirror's meta.json
shows whether a run came from the QNX VM's host or from a loopback bring-up test.

Runs: the Isaac container (rg_isaac_mirror.py) and the Mac. Mac-testable: yes (OS-assigned
ports, FakeClock). Imports: the standard library and `from . import wire`. Never numpy or an
Isaac module.

Clocks: arrival times are the sink's clock (monotonic s, read in drain(), one stamp per
datagram as it is read; the mirror drains every few ms while it waits for a frame slot, so the
stamps resolve the 20 ms record period). Display time is an arrival time: the mirror asks
at(now - delay). Threading: none (the mirror's loop drains it).

Errors: ValueError for bad arguments; wire.ExitError(wire.EXIT_SETUP) when the port is taken or
state50.jsonl cannot be created (it exists, no permission); wire.ExitError(wire.EXIT_ERROR) when
state50.jsonl cannot be written (a full disk) in drain(). Receive errors are counted
(rx_errors) and noted once on stderr, never raised. Notes start with "statelink: ".
"""
from __future__ import annotations

import bisect
import errno
import math
import os
import socket
import sys
import time
from typing import Callable

from . import wire

DRAIN_LIMIT = 64            # datagrams read per drain() at most; the rest stay queued for the
                            # next call (the mirror drains every POLL_S while it waits for a
                            # slot). Decoding and checking this many valid records stays well
                            # inside a 40 ms frame slot (a wall-clock test in
                            # tests/test_statelink.py: under half a slot), so a flooded port
                            # cannot hold up the slots; 64 per call is still far above the one
                            # record per 20 ms of a producer.
_INTERPOLATED = ("t", "x", "y", "v_robot")      # linear in interpolate(); th on the short arc
_RUN_COUNTER_KEYS = ("records", "seq_gaps", "seq_lost", "seq_back")


def sender_text(addr) -> str | None:
    """An (ip, port) source address as "ip:port"; None for anything else."""
    if (isinstance(addr, (tuple, list)) and len(addr) >= 2 and isinstance(addr[0], str)
            and isinstance(addr[1], int) and not isinstance(addr[1], bool)):
        return "%s:%d" % (addr[0], addr[1])
    return None


def decode(data: bytes) -> dict:
    """wire.rgs1_decode(data) (canonical): the one RGS1 decoder."""
    return wire.rgs1_decode(data)


def _copy(st: dict) -> dict:
    """A copy of a record or scene state whose lists (people, goal) are new lists too."""
    out = dict(st)
    if isinstance(out.get("people"), list):
        out["people"] = [list(p) for p in out["people"]]
    if isinstance(out.get("goal"), list):
        out["goal"] = list(out["goal"])
    return out


def interpolate(a: dict, b: dict, frac: float) -> dict:
    """Between two records of the same run, 0 <= frac <= 1: x, y, v_robot and the people
    coordinates linear, th along the shorter arc (wrapped with wire.wrap_angle), t linear; every
    other field from a (frac < 1) or b (frac == 1). Pure; the result is a scene state
    (wire.SCENE_KEYS and the other RGS1 keys), not necessarily a valid RGS1 record.

    The endpoints are exact: frac 0 gives a copy of a, frac 1 a copy of b (no rounding, no
    wrapping). The result never shares a list with a or b. ValueError for a frac that is not a
    number in [0, 1] (NaN, a bool), for records with different keys or different run ids, and
    for people lists of different lengths."""
    if isinstance(frac, bool) or not isinstance(frac, (int, float)) or not 0.0 <= frac <= 1.0:
        raise ValueError("frac must be a number in [0, 1], got %r" % (frac,))
    if not isinstance(a, dict) or not isinstance(b, dict) or set(a) != set(b):
        raise ValueError("interpolate() needs two records with the same keys")
    missing = [k for k in _INTERPOLATED + ("th", "people") if k not in a]
    if missing:
        raise ValueError("interpolate() needs the keys %s" % ", ".join(missing))
    if a.get("run") != b.get("run"):
        raise ValueError("interpolate() between two runs (%r, %r): show the earlier record "
                         "instead" % (a.get("run"), b.get("run")))
    if len(a["people"]) != len(b["people"]):
        raise ValueError("people lists of different lengths (%d, %d)"
                         % (len(a["people"]), len(b["people"])))
    if frac == 1:
        return _copy(b)
    out = _copy(a)
    if frac == 0:
        return out
    for key in _INTERPOLATED:
        out[key] = a[key] + (b[key] - a[key]) * frac
    out["th"] = wire.wrap_angle(a["th"] + wire.wrap_angle(b["th"] - a["th"]) * frac)
    out["people"] = [[ax + (bx - ax) * frac, ay + (by - ay) * frac]
                     for (ax, ay), (bx, by) in zip(a["people"], b["people"])]
    return out


def _note(msg: str) -> None:
    try:
        sys.stderr.write("statelink: %s\n" % msg)
        sys.stderr.flush()
    except Exception:           # noqa: BLE001 - stderr itself is gone: nothing could carry it
        pass


def _bind(bind: str, port: int):
    """The sink's own socket: UDP, bound to (bind, port), non-blocking, no SO_REUSEADDR (a second
    sink on the port fails loudly). It asks for a wire.RCVBUF_REQUEST receive buffer, so a long
    render stall of the mirror does not drop records (a refusal is noted, never fatal)."""
    ip = wire.parse_ipv4(bind)
    if isinstance(port, bool) or not isinstance(port, int) or not 0 <= port <= 65535:
        raise ValueError("port must be an int in 0..65535 (0: OS-assigned), got %r" % (port,))
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, wire.RCVBUF_REQUEST)
    except OSError as e:
        _note("SO_RCVBUF %d refused (%s): the system default buffer is used"
              % (wire.RCVBUF_REQUEST, e))
    try:
        s.bind((ip, port))
        s.setblocking(False)
    except OSError as e:
        s.close()
        hint = " (another mirror or tool holds it)" if e.errno == errno.EADDRINUSE else ""
        raise wire.ExitError(wire.EXIT_SETUP, "statelink: cannot bind the RGS1 port %s:%d: %s%s"
                             % (ip, port, e, hint)) from None
    return s


def _open_log(log_dir: str):
    """<log_dir>/wire.FILE_STATE50, created with mode "x" (binary): (file, path)."""
    path = os.path.join(log_dir, wire.FILE_STATE50)
    try:
        return open(path, "xb"), path
    except FileExistsError:
        raise wire.ExitError(wire.EXIT_SETUP, "statelink: %s exists: another process wrote it "
                                              "(outputs are never overwritten)" % path) from None
    except OSError as e:
        raise wire.ExitError(wire.EXIT_SETUP, "statelink: cannot create %s: %s"
                             % (path, e)) from None


class StateSink:
    """RGS1 receiver: UDP bind:port (default 0.0.0.0:47820), non-blocking, no SO_REUSEADDR (a
    second sink fails with wire.ExitError(wire.EXIT_SETUP)); datagrams read with a
    wire.RGS1_RECV_BUF buffer.

    log_dir: the take directory; every valid record is appended there to wire.FILE_STATE50 (one
    line per datagram, its bytes verbatim, then "\\n"; arrival order; the file is created with
    mode "x" and flushed every drain). None: no log. sock: an already bound socket (tests).
    keep_s: how much arrival history at() can interpolate in.

    port 0 binds an OS-assigned port (see .port). A given sock (anything with recvfrom,
    getsockname, setblocking and close) is made non-blocking and belongs to the sink from then
    on (close() closes it); port and bind are then not used. When the constructor fails, it
    closes the socket it bound itself, never a given one. keep_s: a finite number > 0 that
    exceeds the display delay (records older than the newest arrival - keep_s are dropped from
    the history). ValueError for bad arguments."""

    def __init__(self, port: int = wire.PORT_STATE, log_dir: str | None = None, *,
                 bind: str = "0.0.0.0", sock=None,
                 clock: Callable[[], float] = time.monotonic, keep_s: float = 5.0) -> None:
        if not callable(clock):
            raise ValueError("clock must be callable, got %r" % (clock,))
        if isinstance(keep_s, bool) or not isinstance(keep_s, (int, float)) \
                or not math.isfinite(keep_s) or keep_s <= 0:
            raise ValueError("keep_s must be a finite number > 0, got %r" % (keep_s,))
        own = sock is None
        if own:
            sock = _bind(bind, port)
        self._sock = sock
        self._log = None
        self._log_path = None
        try:
            if not own:
                sock.setblocking(False)
            self._port = int(sock.getsockname()[1])
            if log_dir is not None:
                self._log, self._log_path = _open_log(log_dir)
        except BaseException:
            if own:
                sock.close()
            raise
        self._clock = clock
        self._keep_s = float(keep_s)
        self._closed = False
        self._arr = []              # arrival stamps of the kept records, non-decreasing
        self._kept = []             # the kept records, in arrival order
        self._latest = None         # the newest kept record
        self._current = None        # the run id of the newest kept record
        self._runs = {}             # run id -> per-run counters, first-appearance order
        self._high = {}             # run id -> highest seq seen
        self._records = 0           # valid records, kept or not
        self._oversize = 0
        self._invalid = dict.fromkeys(wire.WIRE_ERROR_KINDS, 0)
        self._rx_errors = 0
        self._noted = set()
        self._last_stamp = None     # the last arrival stamp given (kept non-decreasing)
        self._last_valid = None     # arrival of the newest valid record, kept or not
        self._t_created = clock()

    @property
    def port(self) -> int:
        """The bound port (the OS-assigned one for port 0)."""
        return self._port

    def drain(self) -> int:
        """Read every queued datagram (non-blocking), stamp it with clock(), decode it; valid
        records are kept (with their arrival time) and logged; invalid ones are counted by
        WireError kind ("invalid_<kind>"). Per run: a seq that is not the previous + 1 counts
        seq_gaps (and seq_lost: the missing count; a smaller seq counts seq_back); a new run id
        counts runs and starts a new segment. Returns the number of valid records read.

        Details: at most DRAIN_LIMIT datagrams per call. Which valid records are kept for at():
        see the module docstring (a seq_back record, or one of an earlier run after a newer run
        started, is logged and counted but not kept). A receive error ends the call (counted as
        rx_errors, noted once); the next call tries again. An exception that ends the call early
        (a signal's KeyboardInterrupt) still has the records read so far logged first. After
        close(): 0. A failed write of state50.jsonl closes the log and raises
        wire.ExitError(wire.EXIT_ERROR)."""
        if self._closed:
            return 0
        lines = []
        valid = 0
        try:
            for _ in range(DRAIN_LIMIT):
                try:
                    data, addr = self._sock.recvfrom(wire.RGS1_RECV_BUF)
                except BlockingIOError:
                    break               # nothing more is queued
                except OSError as e:
                    self._rx_errors += 1
                    self._note_once("rx_error", "an RGS1 receive error, counted as rx_errors and "
                                                "not raised: %s" % e)
                    break
                stamp = self._stamp()
                try:
                    rec = wire.rgs1_decode(data)
                except wire.WireError as e:
                    self._invalid[e.kind] = self._invalid.get(e.kind, 0) + 1
                    if e.kind == "oversize":
                        self._oversize += 1
                    continue
                valid += 1
                lines.append(bytes(data))
                self._accept(rec, stamp, addr)
        finally:                        # also when a signal's KeyboardInterrupt ends the loop
            if lines:                   # early: what was read and counted is logged
                self._write(lines)
        return valid

    def _stamp(self) -> float:
        now = self._clock()
        if self._last_stamp is not None and now < self._last_stamp:
            now = self._last_stamp      # a monotonic clock never goes back; keep the order anyway
        self._last_stamp = now
        return now

    def _accept(self, rec: dict, stamp: float, addr=None) -> None:
        """Count one valid record and keep it for display when it is the current run's next.
        addr: the datagram's source address; the run's first one is kept as its "sender"."""
        run, seq = rec["run"], rec["seq"]
        self._records += 1
        self._last_valid = stamp
        c = self._runs.get(run)
        new_run = c is None
        if new_run:
            c = self._runs[run] = dict.fromkeys(_RUN_COUNTER_KEYS, 0)
            c["sender"] = sender_text(addr)
            self._high[run] = 0         # seq starts at 1: a later first seq counts those lost
        c["records"] += 1
        high = self._high[run]
        if seq <= high:
            c["seq_back"] += 1          # a duplicate or a late record: logged, not shown
            return
        if seq > high + 1:
            c["seq_gaps"] += 1
            c["seq_lost"] += seq - high - 1
        self._high[run] = seq
        if not new_run and run != self._current:
            return                      # an earlier run's record after a newer run started
        self._current = run
        self._arr.append(stamp)
        self._kept.append(rec)
        self._latest = rec
        cut = bisect.bisect_left(self._arr, stamp - self._keep_s)
        if cut:
            del self._arr[:cut]
            del self._kept[:cut]

    def _write(self, lines: list) -> None:
        if self._log is None:
            return
        try:
            self._log.write(b"".join(line + b"\n" for line in lines))
            self._log.flush()
        except OSError as e:
            log, self._log = self._log, None
            try:
                log.close()
            except OSError:
                pass                    # the write error below is the one to report
            raise wire.ExitError(wire.EXIT_ERROR, "statelink: cannot write %s: %s"
                                 % (self._log_path, e)) from None

    def _note_once(self, kind: str, msg: str) -> None:
        if kind not in self._noted:
            self._noted.add(kind)
            _note(msg)

    def at(self, t: float) -> dict | None:
        """The state to show at arrival time t (monotonic s): interpolate() between the last kept
        record a with arrival <= t and the first b with arrival > t, when both belong to the same
        run and at most wire.MIRROR_HOLD_S of sim time lies between them. Otherwise a is shown
        like the newest record: while it arrived within wire.MIRROR_HOLD_S of t, else None
        (nothing streaming: record nothing). That covers the newest record, a run change (an
        idle gap between two runs is not recorded into the earlier run's segment) and a hole in
        a run's stream (records lost: no state is made up across it). Before every kept record:
        None.

        The hole is measured in sim time (the records' t), not in arrival time: records that
        queued while the mirror itself stalled arrive late but are consecutive, and are still
        interpolated, so the mirror's overdue slots stay repeats (counted) instead of turning
        into unrecorded idle slots. The result is a new dict (a copy of a record, or
        interpolate()'s result)."""
        arr = self._arr
        i = bisect.bisect_right(arr, t) - 1
        if i < 0:
            return None
        a = self._kept[i]
        if i + 1 < len(arr):
            b = self._kept[i + 1]
            if b["run"] == a["run"] and b["t"] - a["t"] <= wire.MIRROR_HOLD_S:
                return interpolate(a, b, (t - arr[i]) / (arr[i + 1] - arr[i]))
        return _copy(a) if t - arr[i] <= wire.MIRROR_HOLD_S else None

    def latest(self) -> dict | None:
        """The newest valid record received, or None.

        Precisely: the newest record kept for display (a copy), so a late, duplicate or
        earlier-run record never replaces it (see the module docstring)."""
        return None if self._latest is None else _copy(self._latest)

    def idle_for(self, seconds: float) -> bool:
        """True when seconds > 0 and no valid record arrived during the last `seconds` (counted
        from the sink's creation when none ever arrived). seconds <= 0: always False.

        Any valid record counts, kept or not; invalid datagrams do not. NaN: False."""
        if not seconds > 0:
            return False
        last = self._t_created if self._last_valid is None else self._last_valid
        return self._clock() - last >= seconds

    def run_counters(self) -> dict:
        """{run id: {"records", "seq_gaps", "seq_lost", "seq_back", "sender"}} for every run
        seen, in first-appearance order: the mirror merges them into its meta.json segments
        (wire.MIRROR_SEGMENT_KEYS), which wire.judge_mirror judges.

        "records" counts every valid record of the run, kept or not; "sender" is the source
        address ("ip:port") of the run's first record (None when the socket gave none), so a
        loopback test (127.x) is told apart from records of the QNX VM's host. A copy."""
        return {run: dict(c) for run, c in self._runs.items()}

    def counters(self) -> dict:
        """{"records", "runs", "seq_gaps", "seq_lost", "seq_back", "oversize", "invalid_<kind>"...,
        "rx_errors"} (ints; one invalid_<kind> per wire.WIRE_ERROR_KINDS).

        records: valid records (kept or not); runs: run ids seen; seq_*: sums over the runs;
        oversize: datagrams longer than wire.RGS1_MAX_BYTES (each is also an invalid_oversize,
        the decoder's refusal); rx_errors: receive errors. Valid after close()."""
        out = {"records": self._records, "runs": len(self._runs)}
        for key in _RUN_COUNTER_KEYS[1:]:
            out[key] = sum(c[key] for c in self._runs.values())
        out["oversize"] = self._oversize
        for kind in wire.WIRE_ERROR_KINDS:
            out["invalid_" + kind] = self._invalid.get(kind, 0)
        for kind in sorted(set(self._invalid) - set(wire.WIRE_ERROR_KINDS)):
            out["invalid_" + kind] = self._invalid[kind]       # never expected; never dropped
        out["rx_errors"] = self._rx_errors
        return out

    def close(self) -> None:
        """Close the socket and state50.jsonl. Idempotent.

        The socket is closed first; an error flushing the log is raised after both are closed
        (the second call does nothing)."""
        if self._closed:
            return
        self._closed = True
        log, self._log = self._log, None
        try:
            self._sock.close()
        finally:
            if log is not None:
                log.close()
