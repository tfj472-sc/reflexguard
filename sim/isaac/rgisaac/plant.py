"""The L1 plant side: the absolute 10 ms grid (Pacer), the RGM1 receive buffer with kernel arrival
stamps (RxBuffer) and the unchanged rg_bridge.MotorStream evaluated at virtual deadlines
(VirtualTimePlant) (build group L1).

The loop catches up; the plant never reads "now": VirtualTimePlant.substep(due) feeds the
unchanged MotorStream.ingest, in arrival order, with every RGM1 datagram stamped at or before
`due`, then calls MotorStream.substep(now=due). Datagrams stamped after `due` wait for the next
substep. The result is what an ideal plant sampling every 20 ms on time would have applied at
that deadline, even when Python ran late. The plant rule itself is rg_bridge.MotorStream,
imported and never copied.

Runs: the Isaac container and the rg-isaac host (--world 2d). Mac-testable: yes
(tests/test_plant.py on a FakeClock; tests/test_kernel_ts_linux.py is skipped on macOS).
Imports: the standard library and `from . import wire`; the MotorStream instance is passed in.
Never numpy or an Isaac module.

Clocks: every time here is monotonic seconds (time.monotonic of this host), the clock MotorStream
uses. SO_TIMESTAMPNS stamps are CLOCK_REALTIME (struct timespec); RxBuffer converts them with ONE
offset per drain() call: off = monotonic() - clock_realtime() read together at the start of the
drain, rx = stamp + off.
  - The monotonic clock is read first, so a converted stamp is never later than the true arrival
    (older is the safe side for MotorStream's age tests). When the two reads lie more than
    OFFSET_SPAN_S apart (the thread was preempted between them), the pair is read again, at most
    OFFSET_TRIES times in all, and the tightest pair is used.
  - An NTP step forward between an arrival and its drain therefore shows up as a backward gap,
    and MotorStream leaves that datagram unconfirmed (plant zero; counted as stamp_back here).
  - A step back would date a datagram after the moment it was read from the socket, which is
    impossible: a stamp more than FUTURE_STAMP_S after its datagram's read time is replaced by
    that read time (the item counts as a drain stamp, and the first case is logged). Left as it
    is, such a stamp would hold the datagram, and every one behind it, in the pending queue
    until the deadlines reached it.
macOS has no SO_TIMESTAMPNS: there the stamp is the drain time (time.monotonic() read right after
each datagram is taken from the socket), and stamp_source says so. A drain stamp is never earlier
than the true arrival, so a datagram that waited in the socket looks younger than it is: kernel
stamps are what keeps a late PASS from looking fresh after the loop ran late. stamp_source is
therefore "kernel" only while every datagram so far got its kernel stamp; after the first one
that fell back to its drain time it stays "drain".

Threading: none. RxBuffer is a non-blocking socket drained by the runner's own thread every tick.
"""
from __future__ import annotations

import array
import collections
import math
import socket
import struct
import sys
import time
from typing import Callable

from . import wire

# One received datagram. data: bytes; src: source IPv4 (str); rx: arrival, monotonic s;
# stamp: "kernel" (SO_TIMESTAMPNS) or "drain" (time.monotonic() read in drain(): macOS, a
# datagram without the control message, or a kernel stamp dated after the datagram's read).
RxItem = collections.namedtuple("RxItem", "data src rx stamp")

STAMP_KERNEL = "kernel"
STAMP_DRAIN = "drain"
RECV_BYTES = 256            # receive size per datagram: above rg_bridge.MOTOR_SIZE (72 B), so an
                            # oversized datagram keeps a size MotorStream refuses (as MotorReceiver)
DRAIN_LIMIT = 4096          # RxBuffer.drain's default: at most this many datagrams per call
# A drain's offset reads (monotonic, CLOCK_REALTIME, monotonic) must lie within OFFSET_SPAN_S;
# else they are read again, OFFSET_TRIES times in all at most.
OFFSET_SPAN_S = 0.0005
OFFSET_TRIES = 3
# A kernel stamp later than its datagram's read time by more than this is impossible
# (CLOCK_REALTIME stepped back): the read time is used instead.
FUTURE_STAMP_S = 0.001
# struct timespec {time_t tv_sec; long tv_nsec;}: two native longs on 64-bit Linux.
# G1 check: the container's Python (x86_64, host network) delivers SCM_TIMESTAMPNS with 16 data
# bytes through recvmsg (tests/test_kernel_ts_linux.py on the rg-isaac host and in the container).
_TIMESPEC = struct.Struct("@ll")


def kernel_stamps_supported() -> bool:
    """True on Linux (sys.platform starts with "linux"): SO_TIMESTAMPNS is set with
    getattr(socket, "SO_TIMESTAMPNS", wire.SO_TIMESTAMPNS_LINUX) and read through recvmsg as an
    SCM_TIMESTAMPNS struct timespec. False elsewhere (macOS has no SO_TIMESTAMPNS; the option
    number 35 means something else there, so it is never set off Linux)."""
    return sys.platform.startswith("linux")


def _so_timestampns() -> int:
    """The SO_TIMESTAMPNS option number; on Linux it is also the SCM_TIMESTAMPNS message type."""
    return getattr(socket, "SO_TIMESTAMPNS", wire.SO_TIMESTAMPNS_LINUX)


def _timespec_s(ancdata) -> float | None:
    """The SCM_TIMESTAMPNS stamp of one recvmsg() result in CLOCK_REALTIME s, or None when the
    control message is missing or short."""
    want = _so_timestampns()
    for level, ctype, cdata in ancdata:
        if level == socket.SOL_SOCKET and ctype == want and len(cdata) >= _TIMESPEC.size:
            sec, nsec = _TIMESPEC.unpack_from(cdata)
            return sec + nsec * 1e-9
    return None


def _rcvbuf_granted(effective: int) -> int:
    """The receive buffer size the kernel granted, from the SO_RCVBUF value getsockopt reports.
    Linux grants min(request, net.core.rmem_max), doubles it for its bookkeeping and reports the
    doubled value (socket(7)), so it granted half of what it reports; other systems (macOS)
    report the granted size itself."""
    return effective // 2 if sys.platform.startswith("linux") else effective


def _stderr_log(msg: str) -> None:
    print(msg, file=sys.stderr, flush=True)


def _number(x, what: str) -> float:
    """x as a float; ValueError for a bool, a non-number or a non-finite value."""
    if isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x):
        raise ValueError("%s must be a finite number, got %r" % (what, x))
    return float(x)


def _positive(x, what: str) -> float:
    v = _number(x, what)
    if v <= 0.0:
        raise ValueError("%s must be > 0, got %r" % (what, x))
    return v


def _int_at_least(x, what: str, low: int) -> int:
    if isinstance(x, bool) or not isinstance(x, int) or x < low:
        raise ValueError("%s must be an int >= %d, got %r" % (what, low, x))
    return x


def _ms(seconds: float) -> float:
    return round(seconds * 1000.0, 3)


def _nearest_rank(sorted_values, pct: int) -> float:
    """The pct-th percentile (nearest rank) of a non-empty sorted sequence."""
    n = len(sorted_values)
    rank = -(-pct * n // 100)           # ceil(pct * n / 100) in integers
    return sorted_values[max(rank, 1) - 1]


class Pacer:
    """The absolute tick grid of one take: due(k) = t0 + k * dt, t0 = clock() at the first
    wait(0). Ticks are never skipped and never moved: a late tick runs at once and the loop
    catches up (unlike amr_sim's GateDrive, which moves its grid).

    dt and abort_lag_s: finite s > 0 (ValueError otherwise). clock and sleep: time.monotonic and
    time.sleep, or a support.FakeClock's (sleep must advance the clock it is paired with).
    One Pacer per take: wait() takes k = 0, 1, 2, ... once each."""

    def __init__(self, dt: float = wire.TICK_S, abort_lag_s: float = wire.ABORT_LAG_S_DEFAULT, *,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        self._dt = _positive(dt, "dt")
        self._abort_lag_s = _positive(abort_lag_s, "abort_lag_s")
        if not callable(clock) or not callable(sleep):
            raise TypeError("clock and sleep must be callables")
        self._clock = clock
        self._sleep = sleep
        self._t0 = None                     # clock() at wait(0)
        self._next_k = 0                    # the k the next wait() must get
        self._lags = array.array("d")       # s, one per tick (60,000 doubles for a 600 s take)
        self._late = 0
        self._hitches = 0

    def due(self, k: int) -> float:
        """The deadline of tick k (monotonic s). Valid once wait(0) has run."""
        k = _int_at_least(k, "tick index", 0)
        if self._t0 is None:
            raise RuntimeError("Pacer.due(%d) before wait(0): the grid starts at the first tick"
                               % k)
        return self._t0 + k * self._dt

    def wait(self, k: int) -> float:
        """Sleep until due(k) if early (a loop: an early wake never starts the tick early);
        return lag = clock() - due(k) >= 0 (s). Records lag statistics. Raises
        wire.Abort("abort-lag") when lag > abort_lag_s. k must be 0 or the previous k + 1."""
        k = _int_at_least(k, "tick index", 0)
        if k != self._next_k:
            raise ValueError("Pacer.wait(%d): the next tick is %d (ticks run 0, 1, 2, ... once "
                             "each, one Pacer per take)" % (k, self._next_k))
        if k == 0:
            now = self._t0 = self._clock()
            due = now
        else:
            due = self._t0 + k * self._dt
            now = self._clock()
            while now < due:                # an early wake sleeps again
                self._sleep(due - now)
                now = self._clock()
        lag = now - due
        if math.isnan(lag):
            raise RuntimeError("Pacer: the clock returned %r" % (now,))
        self._next_k = k + 1
        self._lags.append(lag)
        if lag > self._dt:
            self._late += 1
        if lag > wire.HITCH_S:
            self._hitches += 1
        if lag > self._abort_lag_s:
            raise wire.Abort("abort-lag", "tick %d started %.3f s after its deadline (limit %.3f s)"
                             % (k, lag, self._abort_lag_s))
        return lag

    def stats(self) -> dict:
        """Information only (never gated, never published; core writes the take's values to its
        bench file): {"ticks", "lag_p50_ms", "lag_p99_ms", "lag_max_ms", "ticks_late"
        (lag > dt), "hitches" (lag > wire.HITCH_S)}.

        ticks counts every wait() that returned or raised abort-lag; the lag values (nearest-rank
        percentiles, ms with 3 decimals) are None before the first tick."""
        n = len(self._lags)
        out = {"ticks": n, "lag_p50_ms": None, "lag_p99_ms": None, "lag_max_ms": None,
               "ticks_late": self._late, "hitches": self._hitches}
        if n:
            lags = sorted(self._lags)
            out["lag_p50_ms"] = _ms(_nearest_rank(lags, 50))
            out["lag_p99_ms"] = _ms(_nearest_rank(lags, 99))
            out["lag_max_ms"] = _ms(lags[-1])
        return out


class RxBuffer:
    """Non-blocking UDP receiver of the RGM1 stream on bind:port (default 0.0.0.0:47804).

    No SO_REUSEADDR (a second receiver fails: wire.ExitError(wire.EXIT_SETUP)). SO_RCVBUF:
    `rcvbuf` bytes requested; the effective value (getsockopt) is kept in rcvbuf_effective and
    logged once (the host's net.core.rmem_max caps it; vm/bootstrap.sh raises it to 4 MiB).
    Linux reports twice the size it granted (2 MiB for a granted 1 MiB request); the start line
    warns when the granted size is below the request. SO_TIMESTAMPNS on Linux. sock: an already
    bound socket to use instead (tests).
    clock_realtime: the CLOCK_REALTIME clock kernel stamps are compared with (time.time; tests
    inject FakeClock.time). log: callable(str), default stderr with the prefix "plant: ".

    Details:
      - port: 0..65535 (0: OS-assigned, see .port); bind: an IPv4 literal; rcvbuf: an int >= 1.
        Both are ignored when sock is given. Bad values: ValueError.
      - sock must be an AF_INET SOCK_DGRAM socket bound to a port (ValueError otherwise); the
        RxBuffer then owns it: it is configured like its own socket (SO_RCVBUF, SO_TIMESTAMPNS
        on Linux, non-blocking) and close() closes it.
      - Errors while setting the socket up (socket(), SO_RCVBUF, bind) raise
        wire.ExitError(wire.EXIT_SETUP). A refused SO_TIMESTAMPNS on Linux is not fatal: it is
        logged and the stamps are drain times (stamp_source "drain"), so the take's isaac block
        shows it. The same holds when single datagrams fall back to their drain time (see
        stamp_source).
      - Every log line starts with "plant: " (also when another `log` is passed): the start
        line (address, requested and effective SO_RCVBUF, stamp source, a warning when the
        buffer was capped below the request) and the first occurrence of each anomaly (a
        receive error per errno, a datagram without its stamp, an impossible stamp)."""

    def __init__(self, port: int = wire.PORT_MOTOR, bind: str = "0.0.0.0", *,
                 rcvbuf: int = wire.RCVBUF_REQUEST, sock=None,
                 clock: Callable[[], float] = time.monotonic,
                 clock_realtime: Callable[[], float] = time.time,
                 log: Callable[[str], None] | None = None) -> None:
        if not callable(clock) or not callable(clock_realtime):
            raise TypeError("clock and clock_realtime must be callables")
        if log is not None and not callable(log):
            raise TypeError("log must be a callable(str) or None")
        self._clock = clock
        self._clock_realtime = clock_realtime
        self._log = _stderr_log if log is None else log
        self._noted = set()
        self._closed = False
        self._kernel = False                # SO_TIMESTAMPNS active
        self._anc_bytes = 0
        self._n_rx = self._rx_errors = self._kernel_stamps = self._drain_stamps = 0
        if sock is None:
            port = _int_at_least(port, "port", 0)
            if port > 65535:
                raise ValueError("port must be in 0..65535, got %r" % (port,))
            bind = wire.parse_ipv4(bind)
            rcvbuf = _int_at_least(rcvbuf, "rcvbuf", 1)
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            except OSError as e:
                raise wire.ExitError(wire.EXIT_SETUP, "plant: cannot open the RGM1 socket: %s"
                                     % e) from e
            own = True
        else:
            rcvbuf = _int_at_least(rcvbuf, "rcvbuf", 1)
            if getattr(sock, "family", None) != socket.AF_INET \
                    or getattr(sock, "type", None) != socket.SOCK_DGRAM:
                raise ValueError("sock must be an AF_INET SOCK_DGRAM socket, got %r" % (sock,))
            own = False
        self._sock = sock
        try:
            self._configure(own, bind, port, rcvbuf)
        except BaseException:
            self._closed = True
            sock.close()
            raise

    def _configure(self, own: bool, bind: str, port: int, rcvbuf: int) -> None:
        sock = self._sock
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, rcvbuf)
        except OSError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "plant: SO_RCVBUF %d refused: %s"
                                 % (rcvbuf, e)) from e
        if kernel_stamps_supported():
            try:
                sock.setsockopt(socket.SOL_SOCKET, _so_timestampns(), 1)
            except OSError as e:
                self._log("plant: SO_TIMESTAMPNS refused (%s): arrival stamps are drain times" % e)
            else:
                self._kernel = True
                self._anc_bytes = socket.CMSG_SPACE(_TIMESPEC.size)
        if own:
            try:
                sock.bind((bind, port))
            except OSError as e:
                raise wire.ExitError(wire.EXIT_SETUP, "plant: cannot bind the RGM1 receiver to "
                                     "%s:%d: %s" % (bind, port, e)) from e
        host, bound_port = sock.getsockname()[:2]
        if not bound_port:
            raise ValueError("sock must be bound to a port (support.bound_udp_socket())")
        sock.setblocking(False)
        self._port = int(bound_port)
        self._rcvbuf_effective = int(sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF))
        # G1 check: the effective value on rg-isaac after vm/bootstrap.sh raised rmem_max to
        # 4 MiB, on the host and inside the container (host network): 2 MiB (twice the granted
        # 1 MiB request) and no rmem_max warning in this line.
        capped = ("; below the request: the host's net.core.rmem_max caps it (vm/bootstrap.sh "
                  "raises it)" if _rcvbuf_granted(self._rcvbuf_effective) < rcvbuf else "")
        self._log("plant: RGM1 receiver on %s:%d, SO_RCVBUF requested %d B, effective %d B, "
                  "arrival stamps %s%s" % (host, self._port, rcvbuf, self._rcvbuf_effective,
                                           self.stamp_source, capped))

    @property
    def port(self) -> int:
        return self._port

    @property
    def rcvbuf_effective(self) -> int:
        return self._rcvbuf_effective

    @property
    def stamp_source(self) -> str:
        """"kernel" while SO_TIMESTAMPNS is active and every datagram so far got its kernel
        stamp; else "drain": the option is not set (macOS) or was refused, or a datagram fell
        back to its drain time (it came without its SCM_TIMESTAMPNS message, or its stamp lay
        after its read time). Once "drain", it stays "drain" for this buffer, so a take's isaac
        block never claims kernel stamps for a stream that had a drain-stamped datagram;
        counters() and the log say how many and why."""
        return STAMP_KERNEL if self._kernel and not self._drain_stamps else STAMP_DRAIN

    def _note(self, key, msg: str) -> None:
        """Log msg the first time `key` comes up (the counters keep the totals)."""
        if key not in self._noted:
            self._noted.add(key)
            self._log(msg)

    def _offset(self) -> float:
        """monotonic - CLOCK_REALTIME for this drain: the tightest of at most OFFSET_TRIES reads
        of (monotonic, CLOCK_REALTIME, monotonic), from the first monotonic read."""
        best_span = best_off = None
        for _ in range(OFFSET_TRIES):
            m1 = self._clock()
            r = self._clock_realtime()
            span = self._clock() - m1
            if best_span is None or span < best_span:
                best_span, best_off = span, m1 - r
            if span <= OFFSET_SPAN_S:
                break
        return best_off

    def drain(self, limit: int = DRAIN_LIMIT) -> list[RxItem]:
        """Every datagram queued on the socket, in arrival order, without waiting (at most `limit`
        per call; the rest stay queued). Each gets its kernel stamp converted to monotonic with
        this call's single offset, or the drain time. Datagrams are returned as received; checks
        are MotorStream's. Socket errors are counted (rx_errors), never raised.

        limit: an int >= 1 (ValueError otherwise). A socket error ends this call (the next one
        tries again). After close(): []."""
        limit = _int_at_least(limit, "limit", 1)
        if self._closed:
            return []
        sock, clock, kernel = self._sock, self._clock, self._kernel
        off = self._offset() if kernel else 0.0
        out = []
        for _ in range(limit):
            try:
                if kernel:
                    data, anc, _flags, addr = sock.recvmsg(RECV_BYTES, self._anc_bytes)
                else:
                    data, addr = sock.recvfrom(RECV_BYTES)
            except BlockingIOError:
                break                       # the queue is empty
            except OSError as e:
                self._rx_errors += 1
                self._note(("rx_error", e.errno), "plant: RGM1 receive error, counted as rx_errors "
                           "and not raised: %s" % e)
                break
            t_read = clock()
            rx, stamp = t_read, STAMP_DRAIN
            if kernel:
                ts = _timespec_s(anc)
                if ts is None:
                    self._note("no_stamp", "plant: an RGM1 datagram came without its "
                               "SO_TIMESTAMPNS stamp: its drain time is used (drain_stamps); "
                               "stamp_source is drain from now on")
                elif ts + off > t_read + FUTURE_STAMP_S:
                    self._note("future_stamp", "plant: a kernel stamp %.3f s after its datagram "
                               "was read (CLOCK_REALTIME stepped back): the read time is used "
                               "(drain_stamps); stamp_source is drain from now on"
                               % (ts + off - t_read))
                else:
                    rx, stamp = ts + off, STAMP_KERNEL
            if stamp == STAMP_KERNEL:
                self._kernel_stamps += 1
            else:
                self._drain_stamps += 1
            out.append(RxItem(data, addr[0], rx, stamp))
        self._n_rx += len(out)
        return out

    def counters(self) -> dict:
        """{"rx", "rx_errors", "kernel_stamps", "drain_stamps", "rcvbuf_effective"}."""
        return {"rx": self._n_rx, "rx_errors": self._rx_errors,
                "kernel_stamps": self._kernel_stamps, "drain_stamps": self._drain_stamps,
                "rcvbuf_effective": self._rcvbuf_effective}

    def close(self) -> None:
        """Close the socket (idempotent)."""
        if not self._closed:
            self._closed = True
            self._sock.close()


class VirtualTimePlant:
    """rg_bridge.MotorStream evaluated at virtual deadlines: what an ideal plant sampling every
    20 ms on time would have applied, even when Python runs late.

    stream: a new rg_bridge.MotorStream(qnx_ip, rg_bridge.plant_timeout_ms(None, override)) per
    take; rx: the process's RxBuffer (or any object with drain() -> [RxItem]).

    Items pulled but not yet ingested wait in a queue (arrival order) that belongs to this take:
    a new take gets a new VirtualTimePlant. An item whose rx is not finite (only a fake source
    can give one) is ingested at the next substep, where MotorStream leaves it unconfirmed."""

    def __init__(self, stream, rx) -> None:
        if not callable(getattr(stream, "ingest", None)) \
                or not callable(getattr(stream, "substep", None)):
            raise TypeError("stream must have ingest() and substep() (rg_bridge.MotorStream)")
        if not callable(getattr(rx, "drain", None)):
            raise TypeError("rx must have drain() (plant.RxBuffer)")
        self._stream = stream
        self._rx = rx
        self._pending = collections.deque()
        self._last_rx = None                # rx of the newest ingested item with a finite stamp
        self._last_due = None
        self._pulled = self._ingested = self._stamp_back = 0
        self._max_wait = 0.0                # s

    def pull(self) -> int:
        """rx.drain() into the pending queue (arrival order); returns the number pulled. Called
        every tick (GateCore.pre), so no datagram waits in the socket buffer for a substep."""
        items = self._rx.drain()
        self._pending.extend(items)
        self._pulled += len(items)
        return len(items)

    def substep(self, due: float):
        """pull(), then feed stream.ingest(data, src, rx) with the pending items from the front
        of the queue while item.rx <= due (arrival order kept: an item stamped after `due` waits,
        and so does everything behind it), then return stream.substep(now=due), an
        rg_bridge.PlantCmd. An item whose rx is below the previous ingested item's rx counts as
        stamp_back (MotorStream leaves it unconfirmed by itself).

        due: monotonic s, finite and never below the previous substep's (ValueError otherwise;
        Pacer.due gives exactly that)."""
        due = _number(due, "due")
        if self._last_due is not None and due < self._last_due:
            raise ValueError("due %r is before the previous substep's %r" % (due, self._last_due))
        self._last_due = due
        self.pull()
        pending, ingest = self._pending, self._stream.ingest
        while pending:
            item = pending[0]
            rx = item.rx
            finite = math.isfinite(rx)
            if finite and rx > due:
                break                       # stamped after the deadline: it and all behind wait
            pending.popleft()
            if finite:
                if self._last_rx is not None and rx < self._last_rx:
                    self._stamp_back += 1
                self._last_rx = rx
                if due - rx > self._max_wait:
                    self._max_wait = due - rx
            ingest(item.data, item.src, rx)
            self._ingested += 1
        return self._stream.substep(now=due)

    @property
    def stream(self):
        """The take's MotorStream (its counters() feed the summary's plant block)."""
        return self._stream

    @property
    def rx(self):
        """The receive buffer this plant drains (its stamp_source and rcvbuf_effective feed the
        isaac block's counters)."""
        return self._rx

    def counters(self) -> dict:
        """{"pulled", "ingested", "pending", "stamp_back", "max_wait_ms"} (max_wait_ms: the longest
        a pulled item waited between its rx and the substep that ingested it)."""
        return {"pulled": self._pulled, "ingested": self._ingested, "pending": len(self._pending),
                "stamp_back": self._stamp_back, "max_wait_ms": _ms(self._max_wait)}
