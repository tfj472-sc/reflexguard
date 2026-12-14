"""The L1 UDP relay on qnx-dev: sockets A, B and C, legs 1 and 2 (3 and 4 optional), per-leg
counters, 't=... relay' lines and the controller role of GO / ACK / DONE (build group L4).

qnx_batch.sh --l1 starts the relay after the gate and the guard and waits for it; the relay binds
its sockets last, so its first GO also proves they are bound. It sends GO until ACK and exits on
DONE, on its backstop or on a signal. Leg 4 (RGM1 through the relay) is a contingency only: it
would put a user-space hop on the 100 Hz motor path, and the plant's arrival stamps would then
be the relay's forward times, hiding the guest-to-host part of the delay from the age check.
tests/test_relay.py covers the legs, the source filters and the control role.

Runs: the qnx-dev host (rg_udp_relay.py, started by qnx_batch.sh --l1) and the Mac / rg-isaac
host in tests. Mac-testable: yes, with injected sockets; tests/test_relay.py's two-address test
(127.0.0.2 and 127.0.0.3 standing for the VPC and bridge addresses) is Linux-only.
Imports: the standard library, `from . import wire, control`. Never numpy, rg_bridge decoding
(datagrams are forwarded byte-identical; the guard checks them) or an Isaac module.

Sockets (bound by the relay, never SO_REUSEADDR; a bind error is wire.ExitError(EXIT_SETUP)):
  A  vpc_ip:47800   leg 1 in: accepts only from isaac_ip (any source port: the runner's
                    ProposalSender is unbound); leg 2 out: sends to (isaac_ip, 47801)
  B  br_ip:47801    leg 1 out: sends to (qnx_ip, 47800), so the guest sees source
                    br_ip:47801 and rg_guardd answers to it (it replies to the proposal's source
                    address, port 47801); leg 2 in: accepts only from qnx_ip (any source port)
  C  vpc_ip:47821   control.Controller with peer (isaac_ip, 47821)
  D  vpc_ip:47802   leg 3 only (--leg3): accepts '<fff' datagrams from isaac_ip; sent from B to
                    (qnx_ip, 47802)
  E  br_ip:47804    leg 4 only (--leg4): accepts RGM1 from qnx_ip; sent from A to
                    (isaac_ip, 47804), so the runner sees source vpc_ip (its --qnx-ip)
Datagrams from any other source are dropped and counted per socket (drop_a, drop_b, ...).
Forwarding is byte-identical; a datagram longer than RECV_BUF is dropped (oversize).

Details of this implementation:
  - The source filters. A, B, D and E check the source IP (any port). C accepts exactly
    (isaac_ip, the runner's control port), the address the runner's ACK and DONE leave from
    (CONTRACT.md section 3); every other datagram on C is drop_c and never reaches the
    Controller. A datagram is first checked for its source (drop_x), then (legs 1 and 3) for
    this batch's ACK (drop_x), then for its size (oversize); nothing is decoded.
  - Legs 1 and 3, the ones that feed the guest's guard, forward only once the ACK of this
    relay's batch has arrived; before that their datagrams are dropped and counted (drop_a,
    drop_d) with a note of their own. The runner sends nothing of a batch before it ACKs it (it
    waits QUIET_S before each take, after the RGM1 check), so these datagrams can only come from
    an earlier batch the runner is still running, for example one whose relay ended on a signal
    or its backstop (nothing tells the runner). They never reach the fresh guard: the old batch
    then sees no decisions, and the runner ACKs this batch's GO (resent once a second) when it
    is idle again. Legs 2 and 4 (guest to runner) are not held back.
  - The addresses. isaac_ip and qnx_ip must differ from each other and from both local
    addresses, and none may be 0.0.0.0 (ValueError): otherwise the source filters could not tell
    the legs apart, or a leg could send into the relay itself. vpc_ip may equal br_ip (tests
    bind both on 127.0.0.1); cli.parse_relay requires all four to differ.
  - One step() reads at most DRAIN_LIMIT datagrams from each readable socket (in the order
    c, a, b, d, e: an ACK read in the same round as the first proposal opens legs 1 and 3
    before it); anything beyond stays queued for the next round, so a flood on one socket
    cannot stall the backstops or the status lines. A receive error other than "would block"
    ends that socket's round with a note (rate-limited), never an exception.
  - Send errors and short sends count as tx_errors (rate-limited notes); the datagram is lost,
    as on the wire.
  - run() waits at most STEP_MAX_S (wall clock) in each select(), so the GO resends, the
    backstops, the signal flag and the status lines are looked at about every 50 ms whatever the
    traffic. The checks run in this order each round: DONE (a DONE that has arrived wins), the
    signal flag, the ack timeout (more than ack_timeout_s after the first GO without an ACK),
    the backstop (more than max_seconds after the ACK without a DONE).
  - Status lines: 'ctl <state>' is idle (before run), go (GO sent, no ACK yet), acked, or
    done:<status>; 'drop <n>' is drop_a + ... + drop_e + oversize. The final line is the same
    line followed by 'exit <code> <name>' (wire.exit_name, e.g. 'exit 143 signal-15'). A status
    line that cannot be written (a closed or broken stdout) is noted once and not tried again;
    the relay goes on.
  - Injected sockets belong to the relay from the call on: close() closes them, and so does a
    constructor that raises.

Clocks: monotonic seconds (the injected clock). Threading: none: one select() loop.
"""
from __future__ import annotations

import collections
import math
import select
import socket
import sys
import time
from typing import Callable

from . import control, wire

RECV_BUF = 2048     # every relayed datagram is far smaller (64, 24, 48, 72 or 12 bytes)
SOCKET_NAMES = ("a", "b", "c", "d", "e")
DRAIN_ORDER = ("c", "a", "b", "d", "e")    # step(): control first (the ACK opens legs 1 and 3)
STEP_MAX_S = 0.05           # run(): the longest single select() wait (wall clock)
DRAIN_LIMIT = 1024          # step(): datagrams read from one socket in one round, at most
NOTE_EVERY = 100            # a repeated note is logged the first time, then every 100th time
# Bind ports of the sockets, and destination ports of the legs and the control peer (wire.PORTS).
BIND_PORTS = {"a": wire.PORT_PROPOSAL, "b": wire.PORT_DECISION, "c": wire.PORT_CONTROL,
              "d": wire.PORT_SENSOR, "e": wire.PORT_MOTOR}
DEST_PORTS = {"guest_proposal": wire.PORT_PROPOSAL, "guest_sensor": wire.PORT_SENSOR,
              "isaac_decision": wire.PORT_DECISION, "isaac_control": wire.PORT_CONTROL,
              "isaac_motor": wire.PORT_MOTOR}
RELAY_COUNTERS = ("leg1_rx", "leg1_tx", "leg2_rx", "leg2_tx", "leg3_rx", "leg3_tx", "leg4_rx",
                  "leg4_tx", "drop_a", "drop_b", "drop_c", "drop_d", "drop_e", "oversize",
                  "tx_errors")
WILDCARD_IP = "0.0.0.0"

# One forwarding leg: datagrams on socket `inp` from `src_ip` (any port) go out of socket `out`
# to `dest`; `name` prefixes its counters (leg1_rx, leg1_tx, ...); `after_ack`: only once the
# ACK of this relay's batch has arrived (legs 1 and 3, towards the guest's guard).
Leg = collections.namedtuple("Leg", "name inp src_ip out dest after_ack")


def _stderr_log(prefix):
    def log(msg):
        try:
            print(prefix + msg, file=sys.stderr, flush=True)
        except (OSError, ValueError):     # stderr closed or broken: nowhere left to report
            pass
    return log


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


def _addr_text(addr):
    return "%s:%s" % (addr[0], addr[1])


def _seconds(value, what):
    """A finite number of seconds > 0 (float). ValueError otherwise (bools refused)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value) or value <= 0:
        raise ValueError("%s must be a finite number of s > 0, got %r" % (what, value))
    return float(value)


def _exit_text(code):
    try:
        return "exit %d %s" % (code, wire.exit_name(code))
    except ValueError:
        return "exit %d" % code


class Relay:
    """vpc_ip, br_ip, isaac_ip, qnx_ip: IPv4 literals (cli.parse_relay; qnx_batch.sh passes all
    four); go: the GO message (wire.control_go) the controller role sends; leg3, leg4: enable
    sockets D and E.

    ports: overrides for tests, a dict with any of "a", "b", "c", "d", "e" (bind ports; 0 =
    OS-assigned) and "guest_proposal", "guest_sensor", "isaac_decision", "isaac_control",
    "isaac_motor" (destination ports); defaults are wire.PORTS values.
    socks: pre-bound sockets for tests, a dict with any of SOCKET_NAMES (then not bound here).
    log: callable(str) for notes (default stderr, prefix "relay: "); status lines go to `out`
    in run().

    Errors: ValueError for an address that is not an IPv4 literal, 0.0.0.0 or one that the
    source filters cannot tell apart (module docstring), an unknown or out-of-range port key or
    value, an unknown socket name or a socket D/E without its leg, and a GO that is invalid or
    not GO n = 1; wire.ExitError(EXIT_SETUP) when a socket cannot be created or bound (a port in
    use: no SO_REUSEADDR, so a collision fails loudly; an address that is not local). Nothing
    stays open after an error."""

    def __init__(self, *, vpc_ip: str, br_ip: str, isaac_ip: str, qnx_ip: str, go: dict,
                 leg3: bool = False, leg4: bool = False, ports: dict | None = None,
                 socks: dict | None = None, clock: Callable[[], float] = time.monotonic,
                 log: Callable[[str], None] | None = None) -> None:
        self._socks = {}
        self._closed = False
        self._started = False
        injected = dict(socks) if socks else {}
        try:
            self._setup(vpc_ip, br_ip, isaac_ip, qnx_ip, go, bool(leg3), bool(leg4), ports,
                        injected, clock, log)
        except BaseException:
            self._closed = True
            for s in list(self._socks.values()) + list(injected.values()):
                try:
                    s.close()
                except OSError:
                    pass
            self._socks = {}
            raise

    # ------------------------------------------------------------------------------ setup
    def _setup(self, vpc_ip, br_ip, isaac_ip, qnx_ip, go, leg3, leg4, ports, injected, clock,
               log):
        if not callable(clock):
            raise ValueError("clock must be callable")
        self._clock = clock
        self._log = log if log is not None else _stderr_log("relay: ")
        self._notes = _Notes(self._log)
        ips = {}
        for what, value in (("vpc_ip", vpc_ip), ("br_ip", br_ip), ("isaac_ip", isaac_ip),
                            ("qnx_ip", qnx_ip)):
            ips[what] = wire.parse_ipv4(value)          # ValueError for a non-literal
            if ips[what] == WILDCARD_IP:
                raise ValueError("%s may not be %s: the relay binds and filters exact addresses"
                                 % (what, WILDCARD_IP))
        for a, b in (("isaac_ip", "qnx_ip"), ("isaac_ip", "vpc_ip"), ("isaac_ip", "br_ip"),
                     ("qnx_ip", "vpc_ip"), ("qnx_ip", "br_ip")):
            if ips[a] == ips[b]:
                raise ValueError("%s and %s are both %s: the source filters could not tell the "
                                 "legs apart" % (a, b, ips[a]))
        p = self._ports(ports)
        active = ["a", "b", "c"] + (["d"] if leg3 else []) + (["e"] if leg4 else [])
        for name in injected:
            if name not in SOCKET_NAMES:
                raise ValueError("unknown socket name %r (known: %s)"
                                 % (name, ", ".join(SOCKET_NAMES)))
            if name not in active:
                raise ValueError("socket %s given, but its leg is off" % name)
        try:
            wire.control_validate(go)
        except wire.WireError as e:
            raise ValueError("invalid GO: %s" % (e,)) from None
        if go["type"] != "GO" or go["n"] != 1:
            raise ValueError("the relay starts from a GO with n = 1, got %s n %r"
                             % (go["type"], go.get("n")))
        self._batch = go["batch"]
        self._peer = (ips["isaac_ip"], p["isaac_control"])
        local = {"a": ips["vpc_ip"], "b": ips["br_ip"], "c": ips["vpc_ip"], "d": ips["vpc_ip"],
                 "e": ips["br_ip"]}
        for name in active:                 # A, B, C, then D and E: an error closes them all
            if name in injected:
                s = injected.pop(name)
                s.setblocking(False)
                self._socks[name] = s
            else:
                self._socks[name] = self._bind(name, (local[name], p[name]))
        self._legs = {"a": Leg("leg1", "a", ips["isaac_ip"], "b",
                               (ips["qnx_ip"], p["guest_proposal"]), True),
                      "b": Leg("leg2", "b", ips["qnx_ip"], "a",
                               (ips["isaac_ip"], p["isaac_decision"]), False)}
        if leg3:
            self._legs["d"] = Leg("leg3", "d", ips["isaac_ip"], "b",
                                  (ips["qnx_ip"], p["guest_sensor"]), True)
        if leg4:
            self._legs["e"] = Leg("leg4", "e", ips["qnx_ip"], "a",
                                  (ips["isaac_ip"], p["isaac_motor"]), False)
        self._c = dict.fromkeys(RELAY_COUNTERS, 0)
        self._out_ok = True
        self._ctl = control.Controller(self._socks["c"], self._peer, go, clock=clock,
                                       log=self._log)

    @staticmethod
    def _ports(ports):
        """The bind and destination ports: the defaults, overridden by `ports`."""
        p = dict(BIND_PORTS)
        p.update(DEST_PORTS)
        for key, value in (ports or {}).items():
            if key not in p:
                raise ValueError("unknown port key %r (known: %s)" % (key, ", ".join(sorted(p))))
            low = 0 if key in BIND_PORTS else 1
            if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= 65535:
                raise ValueError("port %s must be an int in %d..65535, got %r" % (key, low, value))
            p[key] = value
        return p

    def _bind(self, name, addr):
        """A non-blocking UDP socket bound to addr, without SO_REUSEADDR (the default)."""
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        except OSError as e:
            raise wire.ExitError(wire.EXIT_SETUP, "cannot create socket %s: %s"
                                 % (name.upper(), e)) from None
        try:
            s.setblocking(False)
            s.bind(addr)
        except OSError as e:
            s.close()
            raise wire.ExitError(wire.EXIT_SETUP, "cannot bind socket %s to %s: %s"
                                 % (name.upper(), _addr_text(addr), e)) from None
        return s

    # ------------------------------------------------------------------------------ API
    def addresses(self) -> dict:
        """{"a": (ip, port), "b": ..., ...}: the bound address of every open socket."""
        return {name: tuple(self._socks[name].getsockname()[:2])
                for name in SOCKET_NAMES if name in self._socks}

    def step(self, timeout: float) -> None:
        """One select() round of at most `timeout` s: read every readable socket until it would
        block, forward or count each datagram, hand socket C's datagrams to the Controller, then
        Controller.tick(). Never raises for traffic or send errors (counted: tx_errors).
        At most DRAIN_LIMIT datagrams per socket and round, socket C first; legs 1 and 3 forward
        only after this batch's ACK (module docstring). RuntimeError once the relay is closed;
        ValueError for a timeout that is not a finite number."""
        if self._closed:
            raise RuntimeError("the relay is closed")
        if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) \
                or not math.isfinite(timeout):
            raise ValueError("timeout must be a finite number of s, got %r" % (timeout,))
        names = [n for n in DRAIN_ORDER if n in self._socks]
        socks = [self._socks[n] for n in names]
        try:
            ready, _w, _x = select.select(socks, [], [], max(0.0, float(timeout)))
        except InterruptedError:            # PEP 475 retries; only a handler that raised gets here
            ready = []
        for name in names:
            if any(s is self._socks[name] for s in ready):
                self._drain(name)
        self._ctl.tick(self._clock())

    def run(self, *, max_seconds: float, ack_timeout_s: float = wire.ACK_TIMEOUT_S,
            status_every_s: float = wire.RELAY_STATUS_PERIOD_S, out=None,
            should_stop: Callable[[], int | None] | None = None) -> int:
        """Start the Controller (GO n = 1), then step() until:
          DONE arrives                                -> wire.done_exit_code(status);
          no ACK within ack_timeout_s of the first GO -> wire.EXIT_CONTROL_TIMEOUT;
          max_seconds elapsed since the ACK, no DONE  -> wire.EXIT_CONTROL_TIMEOUT
                                                         (cli default: wire.relay_max_seconds);
          should_stop() returns an int (a signal)     -> that int (128 + signal number).
        Every status_every_s writes one line to `out` (default sys.stdout), flushed:
          't=<s since start, 1 decimal> relay leg1 <rx>/<tx> leg2 <rx>/<tx> drop <n> ctl <state>'
        (it matches wire.RELAY_LINE_RE and never wire.STATUS_LINE_RE), plus a final line with
        the exit code. Returns the exit code; the caller closes the relay.
        ValueError for a duration that is not a finite number > 0, TypeError when should_stop
        returns something other than None or an int; RuntimeError when the relay is closed or
        run() was called before."""
        max_seconds = _seconds(max_seconds, "max_seconds")
        ack_timeout_s = _seconds(ack_timeout_s, "ack_timeout_s")
        status_every_s = _seconds(status_every_s, "status_every_s")
        if self._closed:
            raise RuntimeError("the relay is closed")
        if self._started:
            raise RuntimeError("Relay.run() called twice")
        out = sys.stdout if out is None else out
        self._started = True
        t0 = self._clock()
        self._ctl.start(t0)
        next_status = t0 + status_every_s
        while True:
            now = self._clock()
            code = self._verdict(now, t0, ack_timeout_s, max_seconds, should_stop)
            if code is not None:
                break
            if now >= next_status:
                self._write(out, self._status_line(now - t0))
                next_status += status_every_s
                if next_status <= now:           # after a stall: the next line, not a burst
                    next_status = now + status_every_s
            self.step(max(0.0, min(STEP_MAX_S, next_status - now)))
        self._write(out, "%s %s" % (self._status_line(self._clock() - t0), _exit_text(code)))
        return code

    def counters(self) -> dict:
        """{"leg1_rx", "leg1_tx", "leg2_rx", "leg2_tx", "leg3_rx", "leg3_tx", "leg4_rx",
        "leg4_tx", "drop_a", "drop_b", "drop_c", "drop_d", "drop_e", "oversize", "tx_errors"}
        plus the Controller's counters prefixed "ctl_"."""
        c = dict(self._c)
        for key, value in self._ctl.counters().items():
            c["ctl_" + key] = value
        return c

    def close(self) -> None:
        """Close every socket this relay bound (injected ones too). Idempotent."""
        self._closed = True
        socks, self._socks = self._socks, {}
        for name in SOCKET_NAMES:
            s = socks.get(name)
            if s is None:
                continue
            try:
                s.close()
            except OSError as e:
                self._log("closing socket %s: %s" % (name.upper(), e))

    # ------------------------------------------------------------------------------ internals
    def _drain(self, name):
        sock = self._socks[name]
        for _ in range(DRAIN_LIMIT):
            try:
                data, addr = sock.recvfrom(RECV_BUF + 1)
            except (BlockingIOError, InterruptedError):
                return
            except OSError as e:
                self._notes(("rx_error", name), "receive error on socket %s: %s"
                            % (name.upper(), e))
                return
            self._handle(name, data, addr)

    def _handle(self, name, data, addr):
        if name == "c":
            if (addr[0], addr[1]) != self._peer:
                self._c["drop_c"] += 1
                self._notes(("drop", "c"), "socket C: datagram from %s dropped (only %s is "
                            "accepted)" % (_addr_text(addr), _addr_text(self._peer)))
                return
            if len(data) > RECV_BUF:
                self._c["oversize"] += 1
                self._notes(("oversize", "c"), "socket C: datagram of more than %d bytes "
                            "dropped" % RECV_BUF)
                return
            self._ctl.handle(data, addr, self._clock())
            return
        leg = self._legs[name]
        if addr[0] != leg.src_ip:
            self._c["drop_" + name] += 1
            self._notes(("drop", name), "socket %s: datagram from %s dropped (only %s is "
                        "accepted)" % (name.upper(), _addr_text(addr), leg.src_ip))
            return
        if leg.after_ack and not self._ctl.acked:
            self._c["drop_" + name] += 1
            self._notes(("before_ack", name), "socket %s: datagram from %s dropped: no ACK of %s "
                        "yet (an earlier batch still running on the runner?)"
                        % (name.upper(), _addr_text(addr), self._batch))
            return
        if len(data) > RECV_BUF:
            self._c["oversize"] += 1
            self._notes(("oversize", name), "socket %s: datagram of more than %d bytes dropped"
                        % (name.upper(), RECV_BUF))
            return
        self._c[leg.name + "_rx"] += 1
        try:
            sent = self._socks[leg.out].sendto(data, leg.dest)
        except OSError as e:
            self._c["tx_errors"] += 1
            self._notes(("tx_error", leg.name), "%s: cannot send %d bytes to %s from socket %s: "
                        "%s" % (leg.name, len(data), _addr_text(leg.dest), leg.out.upper(), e))
            return
        if sent != len(data):
            self._c["tx_errors"] += 1
            self._notes(("tx_short", leg.name), "%s: short send to %s (%r of %d bytes)"
                        % (leg.name, _addr_text(leg.dest), sent, len(data)))
            return
        self._c[leg.name + "_tx"] += 1

    def _verdict(self, now, t0, ack_timeout_s, max_seconds, should_stop):
        """run()'s decision at `now`: the exit code when the batch is over, else None."""
        ctl = self._ctl
        if ctl.done_msg is not None:
            return ctl.exit_code()
        if should_stop is not None:
            code = should_stop()
            if code is not None:
                if isinstance(code, bool) or not isinstance(code, int):
                    raise TypeError("should_stop() must return None or an int, got %r" % (code,))
                self._log("stopping the relay of %s: %s" % (self._batch, _exit_text(code)))
                return code
        if not ctl.acked:
            if now - t0 > ack_timeout_s:
                self._log("no ACK of %s within %g s of the first GO: exit %d"
                          % (self._batch, ack_timeout_s, wire.EXIT_CONTROL_TIMEOUT))
                return wire.EXIT_CONTROL_TIMEOUT
        elif now - ctl.ack_time > max_seconds:
            self._log("no DONE of %s within %g s of the ACK: exit %d"
                      % (self._batch, max_seconds, wire.EXIT_CONTROL_TIMEOUT))
            return wire.EXIT_CONTROL_TIMEOUT
        return None

    def _ctl_state(self):
        msg = self._ctl.done_msg
        if msg is not None:
            return "done:" + msg["status"]
        if self._ctl.acked:
            return "acked"
        return "go" if self._started else "idle"

    def _status_line(self, t):
        c = self._c
        drops = sum(c["drop_" + n] for n in SOCKET_NAMES) + c["oversize"]
        return ("t=%.1f relay leg1 %d/%d leg2 %d/%d drop %d ctl %s"
                % (max(0.0, t), c["leg1_rx"], c["leg1_tx"], c["leg2_rx"], c["leg2_tx"], drops,
                   self._ctl_state()))

    def _write(self, out, line):
        if not self._out_ok:
            return
        try:
            out.write(line + "\n")
            out.flush()
        except (OSError, ValueError) as e:
            self._out_ok = False
            self._log("cannot write the status lines (%s); not trying again" % (e,))
