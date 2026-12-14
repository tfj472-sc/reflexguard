#!/usr/bin/env python3
"""rg_udp_relay.py -- the L1 relay on qnx-dev, started by sim/isaac/qnx_batch.sh --l1 after the
gate and the guard: relays RNG1/RGP1 from rg-isaac to the QNX guest (leg 1, sent from the bridge
address so the guard answers there; only once the runner has ACKed this batch, so an earlier
batch still running there never reaches the fresh guard) and the decisions back (leg 2), and
drives the batch through GO / ACK / DONE with the runner. (Build group L4.)

Runs: the qnx-dev host, plain python3 (standard library only, as amr_sim). Every flag:
rgisaac/cli.py RELAY_FLAGS (addresses default from RG_HOST_VPC_IP, RG_HOST_BR_IP, RG_ISAAC_IP,
RG_QNX_IP; qnx_batch.sh passes all four explicitly).

Reference main flow:

    _setup_path()
    from rgisaac import cli, control, paths, relay, wire
    a = cli.parse_relay(argv)                      # exit 2 on errors
    paths.assert_own(HERE, ROOT)                   # exit 9 (ExitError) when a module is foreign
    go = wire.control_go(a.go, a.scenarios, a.duration, a.seed, commit=a.commit, sfx=a.sfx,
                         bins=a.bins)
    r = relay.Relay(vpc_ip=a.vpc_ip, br_ip=a.br_ip, isaac_ip=a.isaac_ip, qnx_ip=a.qnx_ip, go=go,
                    leg3=a.leg3, leg4=a.leg4)      # bind errors: exit 9 (no SO_REUSEADDR)
    write a.pid_file (created; removed at exit) after the sockets are bound
    SIGTERM, SIGINT, SIGHUP -> a flag; should_stop() returns 128 + the signal number
    rc = r.run(max_seconds=a.max_seconds, ack_timeout_s=a.ack_timeout_s,
               status_every_s=a.status_every_s, out=sys.stdout, should_stop=...)
    r.close(); remove the pid file; return rc

stdout: the relay's 't=<s> relay ...' lines (qnx_batch.sh keeps them in relay.log); notes go to
stderr prefixed "relay: ". Exit codes: the DONE status's (0 ok, 1 error, 2 bad-go, 4 abort-lag,
5 no-decisions, 7 no-rgm1, 130 interrupted), 8 no ACK in time or no DONE within --max-seconds of
the ACK, 9 setup, 128 + N on signal N.

Details: the signal handlers go in right after the command line is parsed, so a signal during
the setup is not lost (the relay then exits 128 + N without sending a GO). The pid file is
created with O_EXCL (an existing file: exit 9) and holds the PID and a newline; it is removed
when the relay ends, after its sockets are closed. An unexpected error prints its traceback and
exits 1; the sockets are closed and the pid file removed on every path. The counters of the
relay go to stderr as one note at the end.
"""
import os
import signal
import sys
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))


def _setup_path():
    """Put sim/isaac, sim and bridge (in this order) in front of sys.path."""
    for p in reversed((HERE, os.path.join(ROOT, "sim"), os.path.join(ROOT, "bridge"))):
        if p not in sys.path:
            sys.path.insert(0, p)


_setup_path()

from rgisaac import cli, paths, relay, wire  # noqa: E402

STOP_SIGNALS = ("SIGINT", "SIGTERM", "SIGHUP")


def _note(msg):
    try:
        print("relay: " + msg, file=sys.stderr, flush=True)
    except (OSError, ValueError):
        pass


class _StopState:
    """The first of SIGINT, SIGTERM and SIGHUP received, recorded by the handler only."""

    def __init__(self):
        self.signum = None

    def handler(self, signum, _frame):
        if self.signum is None:
            self.signum = signum

    def code(self):
        """should_stop() of Relay.run: 128 + the signal number once one arrived, else None."""
        return None if self.signum is None else wire.signal_exit_code(self.signum)


def _install_signals(state):
    old = {}
    for name in STOP_SIGNALS:
        sig = getattr(signal, name, None)
        if sig is None:
            continue
        try:
            old[sig] = signal.signal(sig, state.handler)
        except (ValueError, OSError) as e:      # not the main thread, or not allowed here
            _note("cannot install a handler for %s: %s" % (name, e))
    return old


def _restore_signals(old):
    for sig, handler in old.items():
        try:
            signal.signal(sig, handler if handler is not None else signal.SIG_DFL)
        except (ValueError, OSError, TypeError):
            pass


def _exit_of_system_exit(e):
    """argparse ends with SystemExit: --help (0) or a usage error (2)."""
    if e.code is None:
        return wire.EXIT_OK
    if isinstance(e.code, int) and not isinstance(e.code, bool):
        return e.code
    return wire.EXIT_USAGE


def _write_pid(path):
    """Create `path` (O_EXCL) with this PID and a newline. OSError when that fails."""
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    try:
        os.write(fd, ("%d\n" % os.getpid()).encode("ascii"))
    except BaseException:
        os.close(fd)
        try:
            os.unlink(path)
        except OSError:
            pass
        raise
    os.close(fd)


def _remove_pid(path):
    try:
        os.unlink(path)
    except FileNotFoundError:
        _note("the pid file %s was already gone" % path)
    except OSError as e:
        _note("cannot remove the pid file %s: %s" % (path, e))


def _addr(addr):
    return "%s:%s" % (addr[0], addr[1])


def _counters_text(c):
    return " ".join("%s=%d" % (k, v) for k, v in c.items())


def _serve(a, go, stop):
    """The relay, the pid file and the run; returns the exit code. Closes the relay and removes
    the pid file on every path."""
    try:
        r = relay.Relay(vpc_ip=a.vpc_ip, br_ip=a.br_ip, isaac_ip=a.isaac_ip, qnx_ip=a.qnx_ip,
                        go=go, leg3=a.leg3, leg4=a.leg4)
    except wire.ExitError as e:
        _note("%s: exit %d" % (e, e.code))
        return e.code
    except ValueError as e:
        _note("%s: exit %d" % (e, wire.EXIT_USAGE))
        return wire.EXIT_USAGE
    pid_written = False
    try:
        if a.pid_file is not None:
            try:
                _write_pid(a.pid_file)
            except OSError as e:
                _note("cannot create the pid file %s: %s: exit %d"
                      % (a.pid_file, e, wire.EXIT_SETUP))
                return wire.EXIT_SETUP
            pid_written = True
        addrs = r.addresses()
        legs = ["A %s (leg 1 in from %s)" % (_addr(addrs["a"]), a.isaac_ip),
                "B %s (leg 2 in from %s)" % (_addr(addrs["b"]), a.qnx_ip),
                "C %s (control with %s)" % (_addr(addrs["c"]), a.isaac_ip)]
        if "d" in addrs:
            legs.append("D %s (leg 3 in from %s)" % (_addr(addrs["d"]), a.isaac_ip))
        if "e" in addrs:
            legs.append("E %s (leg 4 in from %s)" % (_addr(addrs["e"]), a.qnx_ip))
        _note("pid %d; sockets %s" % (os.getpid(), ", ".join(legs)))
        _note("GO %s: %d take(s) of %g s (%s), seed %d; ACK timeout %g s from the first GO, "
              "backstop %g s from the ACK" % (go["batch"], len(go["scenarios"]), go["duration"],
                                             ",".join(go["scenarios"]), go["seed"],
                                             a.ack_timeout_s, a.max_seconds))
        if stop.signum is not None:
            rc = stop.code()
            _note("signal %d during the setup: exit %d" % (stop.signum, rc))
            return rc
        rc = r.run(max_seconds=a.max_seconds, ack_timeout_s=a.ack_timeout_s,
                   status_every_s=a.status_every_s, out=sys.stdout, should_stop=stop.code)
        _note("counters %s" % _counters_text(r.counters()))
        return rc
    finally:
        r.close()
        if pid_written:
            _remove_pid(a.pid_file)


def main(argv=None):
    """The reference main flow above. Returns the exit code."""
    try:
        a = cli.parse_relay(argv)
    except SystemExit as e:
        return _exit_of_system_exit(e)
    stop = _StopState()
    old = _install_signals(stop)
    try:
        try:
            paths.assert_own(HERE, ROOT)
        except wire.ExitError as e:
            _note("%s: exit %d" % (e, e.code))
            return e.code
        try:
            go = wire.control_go(a.go, a.scenarios, a.duration, a.seed, commit=a.commit,
                                 sfx=a.sfx, bins=a.bins)
        except ValueError as e:              # wire.WireError is a ValueError
            _note("invalid GO: %s: exit %d" % (e, wire.EXIT_USAGE))
            return wire.EXIT_USAGE
        return _serve(a, go, stop)
    except Exception as e:                   # a bug: the traceback, then exit 1
        _note("unexpected error: %r: exit %d" % (e, wire.EXIT_ERROR))
        traceback.print_exc()
        return wire.EXIT_ERROR
    finally:
        _restore_signals(old)


if __name__ == "__main__":
    sys.exit(main())
