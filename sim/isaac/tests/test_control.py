"""tests of rgisaac.control: GO / ACK / DONE between a controller and the runner.

Run from the tree root:  python3 -m unittest discover -s sim/isaac/tests -p test_control.py -v

What is shown (CONTRACT.md section 6):
  - GO is resent once a second until ACK (never a burst after a stall); one batch per batch id,
    every GO of it answered with an ACK; DONE carries the status, takes and planned;
  - ACK and DONE leave from the runner's bound control port (real sockets);
  - a KeyboardInterrupt while waiting for a GO ends batches() with stopped_idle (also between
    serve-mode batches); from the ACK on it propagates and the batch sends DONE interrupted;
  - the controller's backstop counts from the ACK, and the timeouts give exit 8; DONE gives
    wire.done_exit_code(status);
  - the error paths of the contract: bind conflict (exit 9), invalid datagrams counted by kind,
    a bad GO answered with DONE bad-go, GOs of other or finished batches ignored, no RGM1 (DONE
    no-rgm1, then wire.Abort or the next GO in serve mode), send errors counted and never
    raised, Batch.__exit__'s table, a batch directory that cannot be made (DONE error, exit 9);
  - a signal (KeyboardInterrupt) anywhere in Batch.done or in the bad-go answer still lets one
    DONE of the batch's own status out; Control.history keeps the batches never yielded;
  - run_controller's reads never block on a spurious readiness of a blocking socket.
Most tests drive Control with an in-memory socket and support.FakeClock, so nothing depends on
timing; the tests with real loopback sockets use OS-assigned ports and assert no timing.
"""
import argparse
import collections
import json
import os
import threading
import time
import unittest
from unittest import mock

import support

import rg_bridge as rg  # noqa: E402
from rgisaac import control, wire  # noqa: E402

QNX_IP = "127.0.0.1"
CTL_ADDR = ("127.0.0.1", 41001)        # the controller of the in-memory tests (never bound)
OTHER_ADDR = ("127.0.0.1", 41002)
Item = collections.namedtuple("Item", "data src rx stamp")   # plant.RxItem's fields
RGM1 = rg.pack_motor(rg.MotorFrame())                         # a valid LATCHED START datagram


# ------------------------------------------------------------------------------- fakes
class FakeSocket:
    """An in-memory UDP socket: push() queues a datagram, sendto() records (data, addr).
    interrupts = N: the next N sendto calls raise KeyboardInterrupt before anything is sent
    (a signal that lands just before the datagram leaves)."""

    def __init__(self, port=41000):
        self.inbox = collections.deque()
        self.sent = []
        self.port = port
        self.closed = 0
        self.fail_send = False
        self.interrupts = 0

    def push(self, data, addr=CTL_ADDR):
        self.inbox.append((bytes(data), addr))

    def setblocking(self, flag):
        pass

    def getsockname(self):
        return ("127.0.0.1", self.port)

    def recvfrom(self, n):
        if not self.inbox:
            raise BlockingIOError(35, "would block")
        data, addr = self.inbox.popleft()
        return data[:n], addr

    def sendto(self, data, addr):
        if self.interrupts:
            self.interrupts -= 1
            raise KeyboardInterrupt()
        if self.fail_send:
            raise OSError(65, "No route to host")
        self.sent.append((bytes(data), addr))
        return len(data)

    def close(self):
        self.closed += 1

    def messages(self, typ=None):
        out = [(wire.control_decode(d), a) for d, a in self.sent]
        return [(m, a) for m, a in out if typ is None or m["type"] == typ]


class GuardedClock(support.FakeClock):
    """FakeClock whose sleep() fails a test that would wait for ever."""

    def __init__(self, limit_s=10000.0, **kw):
        super().__init__(**kw)
        self.limit = self.t + limit_s

    def sleep(self, dt):
        super().sleep(dt)
        if self.t > self.limit:
            raise AssertionError("waited past the test's limit: a loop that never ends")


class FakeRx:
    """drain() returns script(call number) (a list of Item)."""

    def __init__(self, script=None):
        self.calls = 0
        self.script = script or (lambda n: [])

    def drain(self):
        self.calls += 1
        return list(self.script(self.calls))


def rgm1_at_once(n):
    return [Item(b"x" * 72, "127.0.0.9", 0.0, "drain"), Item(RGM1, QNX_IP, 0.0, "drain")]


def go_bytes(batch="l1_test", n=1, scenarios=("none",), duration=0.3, seed=7):
    return wire.control_encode(wire.control_go(batch, list(scenarios), duration, seed, n=n))


def namespace(outdir, **over):
    a = argparse.Namespace(serve=False, start_on="go", qnx_ip=QNX_IP, scenarios=["slowdown"],
                           duration=45.0, seed=1, steps=450, ticks=4500, outdir=outdir,
                           world="2d", render_every=0)
    for k, v in over.items():
        setattr(a, k, v)
    return a


class Pump:
    """pump(): counts calls; raises `exc` at call number `raise_at`; runs hook(n) first."""

    def __init__(self, raise_at=None, exc=KeyboardInterrupt, hook=None):
        self.n = 0
        self.raise_at = raise_at
        self.exc = exc
        self.hook = hook

    def __call__(self):
        self.n += 1
        if self.hook is not None:
            self.hook(self.n)
        if self.raise_at is not None and self.n >= self.raise_at:
            raise self.exc()


class Base(unittest.TestCase):
    def setUp(self):
        self._tmp = support.temp_dir()
        self.outdir = self._tmp.__enter__()
        self.addCleanup(self._tmp.__exit__, None, None, None)
        self.fc = GuardedClock(start=500.0)
        self.sock = FakeSocket()
        self.notes = []
        self.ctl = control.Control(sock=self.sock, clock=self.fc, sleep=self.fc.sleep,
                                   log=self.notes.append)
        self.addCleanup(self.ctl.close)

    def tearDown(self):
        for line in self.notes:
            self.assertFalse(line.startswith("t="), line)


# ------------------------------------------------------------------------------- Control basics
class ControlSocketTests(Base):
    def test_bind_conflict_is_a_setup_error(self):
        s = support.bound_udp_socket()
        try:
            port = s.getsockname()[1]
            with self.assertRaises(wire.ExitError) as cm:
                control.Control(port, bind="127.0.0.1", log=self.notes.append)
            self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
            self.assertIn("cannot bind", str(cm.exception))
        finally:
            s.close()

    def test_bad_arguments(self):
        for kw in ({"port": -1}, {"port": 70000}, {"port": True}, {"bind": "localhost"}):
            with self.assertRaises(ValueError, msg=kw):
                control.Control(**kw)

    def test_injected_socket_port_and_idempotent_close(self):
        self.assertEqual(self.ctl.port, 41000)
        self.ctl.close()
        self.ctl.close()
        self.assertEqual(self.sock.closed, 1)
        s = support.bound_udp_socket()
        ctl = control.Control(sock=s, log=self.notes.append)
        self.assertEqual(ctl.port, s.getsockname()[1])
        support.assert_not_reserved(ctl.port)
        ctl.close()
        self.assertEqual(s.fileno(), -1)

    def test_poll_returns_valid_messages_and_counts_refusals_by_kind(self):
        ack = wire.control_encode(wire.control_ack("b1", 2))
        noncanon = go_bytes().replace(b'"n":1', b'"n": 1')
        for data in (b"not json", b"\xff\xfe", b"{" + b" " * 1100 + b"}", b'{"a":1}', ack,
                     noncanon, wire.control_encode(wire.control_done("b1", "ok", 0, 1)),
                     b'{"proto":"rg-isaac-ctl","v":1,"type":"ACK","batch":"b1\\n","n":1}'):
            self.sock.push(data, OTHER_ADDR)
        got = self.ctl.poll()
        self.assertEqual([(m["type"], src) for m, src in got], [("ACK", OTHER_ADDR),
                                                                ("DONE", OTHER_ADDR)])
        self.assertEqual(got[0][0]["n"], 2)
        self.assertEqual(self.ctl.counters()["invalid"], 6)
        self.assertEqual(dict(self.ctl._invalid_kinds),
                         {"json": 1, "encoding": 1, "oversize": 1, "keys": 1, "canonical": 1,
                          "range": 1})
        self.assertEqual(self.ctl.poll(), [])

    def test_send_counts_and_never_raises(self):
        self.assertTrue(self.ctl.send(wire.control_ack("b1", 1), CTL_ADDR))
        self.assertTrue(self.ctl.send(wire.control_done("b1", "ok", 1, 1), CTL_ADDR))
        self.sock.fail_send = True
        self.assertFalse(self.ctl.send(wire.control_ack("b1", 2), CTL_ADDR))
        c = self.ctl.counters()
        self.assertEqual((c["ack_tx"], c["done_tx"], c["send_errors"]), (1, 1, 1))
        with self.assertRaises(wire.WireError):     # an invalid message is the caller's bug
            self.ctl.send({"type": "ACK"}, CTL_ADDR)

    def test_counter_keys(self):
        self.assertEqual(set(self.ctl.counters()),
                         {"go_rx", "go_dup", "go_ignored", "ack_tx", "done_tx", "bad_go",
                          "invalid", "send_errors", "batches"})


# ------------------------------------------------------------------------------- batches()
class BatchesTests(Base):
    def batches(self, a, pump=None, rx=None, dec=None):
        self.pump = pump if pump is not None else Pump()
        self.rx = rx if rx is not None else FakeRx(rgm1_at_once)
        self.dec = dec if dec is not None else FakeRx()
        return self.ctl.batches(a, pump=self.pump, drain=(self.rx, self.dec))

    def test_go_ack_rgm1_take_done(self):
        a = namespace(self.outdir)
        self.sock.push(go_bytes(scenarios=("none", "geofence"), duration=0.3, seed=7))
        gen = self.batches(a)
        b = next(gen)
        acks = self.sock.messages("ACK")
        self.assertEqual([(m["batch"], m["n"], addr) for m, addr in acks],
                         [("l1_test", 1, CTL_ADDR)])
        self.assertEqual((b.n, b.batch_id, b.peer, b.planned, b.takes, b.status),
                         (1, "l1_test", CTL_ADDR, 2, 0, None))
        self.assertEqual(b.go["scenarios"], ["none", "geofence"])
        self.assertEqual((b.args.scenarios, b.args.duration, b.args.seed, b.args.steps,
                          b.args.ticks), (["none", "geofence"], 0.3, 7, 3, 30))
        self.assertEqual((b.args.world, b.args.render_every), ("2d", 0))
        self.assertEqual((a.scenarios, a.duration, a.seed), (["slowdown"], 45.0, 1))  # untouched
        self.assertEqual(b.dir, os.path.join(os.path.abspath(self.outdir), "batch01"))
        self.assertTrue(os.path.isdir(b.dir))
        with b:
            self.assertEqual(b.take_dir("none"), b.dir)
            b.take_done("none")
            self.assertEqual(b.take_dir("geofence"), b.dir)
            b.take_done("geofence")
        dones = self.sock.messages("DONE")
        self.assertEqual(len(dones), wire.DONE_REPEAT)
        for m, addr in dones:
            self.assertEqual((m["batch"], m["status"], m["takes"], m["planned"], addr),
                             ("l1_test", "ok", 2, 2, CTL_ADDR))
        with self.assertRaises(StopIteration):     # not serve: one batch
            next(gen)
        c = self.ctl.counters()
        self.assertEqual((c["go_rx"], c["ack_tx"], c["done_tx"], c["batches"], c["send_errors"]),
                         (1, 1, 3, 1, 0))
        self.assertFalse(self.ctl.stopped_idle)
        self.assertEqual(self.ctl.history, (b,))

    def test_a_resent_go_is_acked_again_and_starts_no_second_batch(self):
        a = namespace(self.outdir, scenarios=["none"])
        self.sock.push(go_bytes(n=1))
        self.sock.push(go_bytes(n=2))                 # the controller missed the first ACK
        gen = self.batches(a)
        b = next(gen)
        self.assertEqual([m["n"] for m, _a in self.sock.messages("ACK")], [1, 2])
        self.sock.push(go_bytes(n=3))                 # resent again, now during the quiet
        self.sock.push(go_bytes(batch="l1_other"))    # another batch while this one runs
        b.quiet(0.2, pump=Pump(), drain=(self.rx, self.dec))
        self.assertEqual([m["n"] for m, _a in self.sock.messages("ACK")], [1, 2, 3])
        c = self.ctl.counters()
        self.assertEqual((c["batches"], c["go_rx"], c["go_dup"], c["go_ignored"]), (1, 4, 2, 1))
        with b:
            b.take_done("none")
        self.assertEqual(sorted(os.listdir(self.outdir)), ["batch01"])

    def test_ack_and_done_leave_from_the_bound_control_port(self):
        """Real loopback sockets and the real clock: the source of ACK and of every DONE is
        exactly (127.0.0.1, the runner's control port)."""
        runner = support.bound_udp_socket()
        ctl = control.Control(sock=runner, log=self.notes.append)
        self.addCleanup(ctl.close)
        port = ctl.port
        c = support.bound_udp_socket(timeout=5.0)
        self.addCleanup(c.close)
        c.sendto(go_bytes(scenarios=("none",)), ("127.0.0.1", port))
        deadline = time.monotonic() + 10.0

        def pump():
            if time.monotonic() > deadline:
                raise AssertionError("the GO never arrived")
        gen = ctl.batches(namespace(self.outdir), pump=pump, drain=(FakeRx(rgm1_at_once),))
        b = next(gen)
        with b:
            b.take_done("none")
        got = []
        for _ in range(1 + wire.DONE_REPEAT):
            data, addr = c.recvfrom(2048)
            got.append((wire.control_decode(data)["type"], addr))
        self.assertEqual(got, [("ACK", ("127.0.0.1", port))]
                         + [("DONE", ("127.0.0.1", port))] * wire.DONE_REPEAT)
        self.assertEqual(b.peer, c.getsockname())

    def test_keyboard_interrupt_while_waiting_for_a_go_is_idle(self):
        gen = self.batches(namespace(self.outdir, serve=True), pump=Pump(raise_at=3))
        self.assertEqual(list(gen), [])
        self.assertTrue(self.ctl.stopped_idle)
        self.assertEqual(self.sock.sent, [])
        self.assertEqual(os.listdir(self.outdir), [])

    def test_keyboard_interrupt_between_serve_batches_is_idle(self):
        state = {"done": False}

        def hook(n):
            if state["done"]:
                raise KeyboardInterrupt()             # the signal arrives while idle again
        self.sock.push(go_bytes(scenarios=("none",)))
        gen = self.batches(namespace(self.outdir, serve=True), pump=Pump(hook=hook))
        b = next(gen)
        with b:
            b.take_done("none")
        state["done"] = True
        with self.assertRaises(StopIteration):
            next(gen)
        self.assertTrue(self.ctl.stopped_idle)
        self.assertEqual([m["status"] for m, _a in self.sock.messages("DONE")],
                         ["ok"] * wire.DONE_REPEAT)

    def test_keyboard_interrupt_after_the_ack_sends_done_interrupted(self):
        self.sock.push(go_bytes())
        gen = self.batches(namespace(self.outdir), pump=Pump(raise_at=2), rx=FakeRx())
        with self.assertRaises(KeyboardInterrupt):
            next(gen)
        self.assertFalse(self.ctl.stopped_idle)
        types = [(m["type"], m.get("status")) for m, _a in self.sock.messages()]
        self.assertEqual(types, [("ACK", None)] + [("DONE", "interrupted")] * wire.DONE_REPEAT)

    def test_no_rgm1_outside_serve_mode_aborts(self):
        def script(n):     # RGM1 from another source, and garbage from the right one
            return [Item(RGM1, "127.0.0.9", 0.0, "drain"), Item(b"\0" * 72, QNX_IP, 0.0, "drain")]
        self.sock.push(go_bytes())
        t0 = self.fc()
        gen = self.batches(namespace(self.outdir), rx=FakeRx(script))
        with self.assertRaises(wire.Abort) as cm:
            next(gen)
        self.assertEqual((cm.exception.status, cm.exception.code), ("no-rgm1", wire.EXIT_NO_RGM1))
        spent = self.fc() - t0                        # the wait, then DONE's repeats
        done_s = (wire.DONE_REPEAT - 1) * wire.DONE_REPEAT_GAP_S
        self.assertGreaterEqual(spent, wire.RGM1_WAIT_S + done_s - 1e-6)
        self.assertLess(spent, wire.RGM1_WAIT_S + done_s + 2 * control.LOOP_S)
        dones = self.sock.messages("DONE")
        self.assertEqual([m["status"] for m, _a in dones], ["no-rgm1"] * wire.DONE_REPEAT)
        self.assertEqual((dones[0][0]["takes"], dones[0][0]["planned"]), (0, 1))
        self.assertIn("no RGM1 from 127.0.0.1", dones[0][0]["detail"])

    def test_no_rgm1_in_serve_mode_waits_for_the_next_go(self):
        ctl, sock = self.ctl, self.sock

        def hook(n):     # the second GO comes once the first batch has ended
            if ctl.counters()["done_tx"] == wire.DONE_REPEAT and not sock.inbox \
                    and ctl.counters()["go_rx"] == 1:
                sock.push(go_bytes(batch="l1_second"))

        def script(n):   # RGM1 only once the second batch is ACKed
            return [Item(RGM1, QNX_IP, 0.0, "drain")] if ctl.counters()["ack_tx"] >= 2 else []
        sock.push(go_bytes(batch="l1_first"))
        gen = self.batches(namespace(self.outdir, serve=True), pump=Pump(hook=hook),
                           rx=FakeRx(script))
        b = next(gen)
        self.assertEqual((b.n, b.batch_id), (2, "l1_second"))
        first = [m for m, _a in sock.messages("DONE") if m["batch"] == "l1_first"]
        self.assertEqual([m["status"] for m in first], ["no-rgm1"] * wire.DONE_REPEAT)
        self.assertEqual(sorted(os.listdir(self.outdir)), ["batch01", "batch02"])
        # the first batch was never yielded; the history still has it, for meta.json
        hist = ctl.history
        self.assertIsInstance(hist, tuple)
        self.assertEqual([(h.n, h.batch_id, h.status, os.path.basename(h.dir)) for h in hist],
                         [(1, "l1_first", "no-rgm1", "batch01"), (2, "l1_second", None, "batch02")])
        self.assertIs(hist[1], b)
        b.done("ok")
        self.assertEqual([h.status for h in ctl.history], ["no-rgm1", "ok"])
        self.assertIn("l1_first", ctl._finished)

    def test_a_bad_go_gets_done_bad_go(self):
        bad = dict(wire.control_go("l1_bad", ["none"], 0.3, 1))
        bad["duration"] = 0.25                        # not a whole number of 0.1 s steps
        self.sock.push(json.dumps(bad, separators=(",", ":")).encode("ascii"))
        no_id = dict(bad, batch="bad id")             # without a valid batch id: ignored
        self.sock.push(json.dumps(no_id, separators=(",", ":")).encode("ascii"))
        gen = self.batches(namespace(self.outdir, serve=True), pump=Pump(raise_at=2))
        self.assertEqual(list(gen), [])
        self.assertTrue(self.ctl.stopped_idle)
        dones = self.sock.messages("DONE")
        self.assertEqual([(m["batch"], m["status"], m["takes"], m["planned"]) for m, _a in dones],
                         [("l1_bad", "bad-go", 0, 0)] * wire.DONE_REPEAT)
        self.assertIn("whole number", dones[0][0]["detail"])
        self.assertEqual(self.sock.messages("ACK"), [])
        c = self.ctl.counters()
        self.assertEqual((c["bad_go"], c["invalid"], c["batches"]), (1, 2, 0))
        self.assertEqual(self.ctl.history, ())

    def test_a_signal_while_answering_a_bad_go_still_sends_one_done(self):
        """The signal lands before the first DONE bad-go left: one is sent before the runner
        stops (idle), so the controller exits 2 instead of waiting for its ack timeout."""
        bad = dict(wire.control_go("l1_bad", ["none"], 0.3, 1))
        bad["duration"] = 0.25
        self.sock.push(json.dumps(bad, separators=(",", ":")).encode("ascii"))
        self.sock.interrupts = 1
        gen = self.batches(namespace(self.outdir, serve=True))
        self.assertEqual(list(gen), [])
        self.assertTrue(self.ctl.stopped_idle)
        self.assertEqual([(m["batch"], m["status"]) for m, _a in self.sock.messages("DONE")],
                         [("l1_bad", "bad-go")])

    def test_gos_of_a_finished_batch_and_stray_messages_are_ignored(self):
        ctl, sock = self.ctl, self.sock
        self.sock.push(go_bytes(scenarios=("none",)))
        gen = self.batches(namespace(self.outdir, serve=True), pump=Pump(raise_at=4))
        b = next(gen)
        with b:
            b.take_done("none")
        sock.push(go_bytes(n=5, scenarios=("none",)))   # a late resend of the finished batch
        sock.push(wire.control_encode(wire.control_ack("l1_test", 1)))   # a runner takes no ACK
        self.assertEqual(list(gen), [])
        c = ctl.counters()
        self.assertEqual((c["go_ignored"], c["ack_tx"], c["invalid"]), (1, 1, 1))
        self.assertEqual(ctl._invalid_kinds["unexpected"], 1)

    def test_start_on_now(self):
        a = namespace(self.outdir, start_on="now", scenarios=["none", "slowdown"])
        gen = self.batches(a)
        b = next(gen)
        self.assertTrue(b.batch_id.startswith("now_"), b.batch_id)
        self.assertEqual((b.go, b.peer, b.planned, b.args.scenarios), (None, None, 2,
                                                                        ["none", "slowdown"]))
        self.sock.push(go_bytes())                    # no control messages in this mode
        b.quiet(0.05, pump=Pump(), drain=(self.rx,))
        with b:
            b.take_done("none")
        self.assertEqual(b.status, "ok")
        with self.assertRaises(StopIteration):
            next(gen)
        self.assertEqual(self.sock.sent, [])
        self.assertEqual(self.ctl.counters()["go_ignored"], 1)

    def test_start_on_now_without_rgm1_aborts(self):
        gen = self.batches(namespace(self.outdir, start_on="now"), rx=FakeRx())
        with self.assertRaises(wire.Abort) as cm:
            next(gen)
        self.assertEqual(cm.exception.status, "no-rgm1")
        self.assertEqual(self.sock.sent, [])

    def test_resuming_after_a_fatal_status_raises_its_abort(self):
        self.sock.push(go_bytes(scenarios=("none",)))
        gen = self.batches(namespace(self.outdir, serve=True))
        b = next(gen)
        b.done("abort-lag", detail="lag 1.2 s")       # the consumer forgot to raise
        with self.assertRaises(wire.Abort) as cm:
            next(gen)
        self.assertEqual((cm.exception.status, cm.exception.code), ("abort-lag", 4))

    def test_serve_continues_after_a_swallowed_abort(self):
        ctl, sock = self.ctl, self.sock
        state = {"second": False}

        def hook(n):
            if ctl.counters()["batches"] == 1 and ctl.counters()["done_tx"] == 3 \
                    and not state["second"]:
                state["second"] = True
                sock.push(go_bytes(batch="l1_b2", scenarios=("none",)))
        sock.push(go_bytes(batch="l1_b1", scenarios=("none",)))
        gen = self.batches(namespace(self.outdir, serve=True), pump=Pump(hook=hook))
        b1 = next(gen)
        with b1:
            raise wire.Abort("no-decisions", "no decision by t = 2 s")
        self.assertEqual(b1.status, "no-decisions")
        b2 = next(gen)
        self.assertEqual((b2.n, b2.batch_id), (2, "l1_b2"))

    def test_closing_the_generator_sends_done_error(self):
        self.sock.push(go_bytes())
        gen = self.batches(namespace(self.outdir))
        b = next(gen)
        gen.close()
        self.assertEqual(b.status, "error")
        self.assertEqual([m["status"] for m, _a in self.sock.messages("DONE")],
                         ["error"] * wire.DONE_REPEAT)

    def test_a_batch_directory_that_cannot_be_made(self):
        self.sock.push(go_bytes())
        missing = os.path.join(self.outdir, "missing")
        gen = self.batches(namespace(missing))
        with self.assertRaises(wire.ExitError) as cm:
            next(gen)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertEqual(self.sock.messages("ACK"), [])
        self.assertEqual([m["status"] for m, _a in self.sock.messages("DONE")],
                         ["error"] * wire.DONE_REPEAT)
        self.assertEqual([(h.n, h.batch_id, h.status, h.dir) for h in self.ctl.history],
                         [(1, "l1_test", "error", None)])

    def test_an_existing_batch_directory_is_never_reused(self):
        os.mkdir(os.path.join(self.outdir, "batch01"))
        self.sock.push(go_bytes())
        with self.assertRaises(wire.ExitError) as cm:
            next(self.batches(namespace(self.outdir)))
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)

    def test_argument_errors(self):
        for a, drain in ((namespace(self.outdir), ()),
                         (namespace(self.outdir, start_on="later"), (FakeRx(),)),
                         (namespace(self.outdir, start_on="now", serve=True), (FakeRx(),)),
                         (namespace(self.outdir, qnx_ip="qnx"), (FakeRx(),))):
            with self.assertRaises(ValueError):
                next(self.ctl.batches(a, pump=Pump(), drain=drain))

    def test_drains_and_pumps_while_waiting_for_a_go(self):
        dec = FakeRx()
        gen = self.batches(namespace(self.outdir), pump=Pump(raise_at=5), dec=dec)
        t0 = self.fc()
        self.assertEqual(list(gen), [])
        waited = self.fc() - t0                       # 4 pump intervals of 0.5 s (+ one loop)
        self.assertGreaterEqual(waited, 4 * wire.KIT_PUMP_S - 1e-6)
        self.assertLessEqual(waited, 4 * (wire.KIT_PUMP_S + control.LOOP_S) + 1e-6)
        self.assertGreaterEqual(dec.calls, int(waited / control.LOOP_S) - 2)
        self.assertEqual(self.rx.calls, dec.calls)


# ------------------------------------------------------------------------------- Batch
class BatchTests(Base):
    def batch(self, serve=False, peer=CTL_ADDR, scenarios=("none", "slowdown"), ctl=None):
        a = namespace(self.outdir, scenarios=list(scenarios))
        return control.Batch(ctl or self.ctl, 1, "l1_unit", {"type": "GO"} if peer else None,
                             peer, a, self.outdir, serve)

    def done_statuses(self):
        return [m["status"] for m, _a in self.sock.messages("DONE")]

    def test_exit_table(self):
        cases = [  # (exception, serve, status, swallowed)
            (None, False, "ok", False),
            (wire.Abort("no-decisions"), True, "no-decisions", True),
            (wire.Abort("no-rgm1"), True, "no-rgm1", True),
            (wire.Abort("abort-lag"), True, "abort-lag", False),
            (wire.Abort("no-decisions"), False, "no-decisions", False),
            (RuntimeError("boom"), True, "error", False),
            (wire.ExitError(wire.EXIT_SETUP, "take file exists"), True, "error", False),
            (KeyboardInterrupt(), True, "interrupted", False),
            (SystemExit(3), False, "interrupted", False),
        ]
        for exc, serve, status, swallowed in cases:
            with self.subTest(exc=repr(exc), serve=serve):
                self.sock.sent.clear()
                b = self.batch(serve=serve)
                got = b.__exit__(None if exc is None else type(exc), exc, None)
                self.assertEqual((b.status, got), (status, swallowed))
                self.assertEqual(self.done_statuses(), [status] * wire.DONE_REPEAT)
        b = self.batch()
        b.__exit__(RuntimeError, RuntimeError("x" * 500), None)
        detail = self.sock.messages("DONE")[-1][0]["detail"]
        self.assertTrue(detail.startswith("RuntimeError("), detail)
        self.assertEqual(len(detail), wire.DETAIL_MAX)

    def test_done_is_idempotent_and_checks_the_status(self):
        b = self.batch()
        with self.assertRaises(ValueError):
            b.done("later")
        b.take_done("none")
        b.done("no-decisions", detail="none by 2 s")
        b.done("ok")
        self.assertEqual(b.__exit__(None, None, None), False)
        self.assertEqual(self.done_statuses(), ["no-decisions"] * wire.DONE_REPEAT)
        m = self.sock.messages("DONE")[0][0]
        self.assertEqual((m["takes"], m["planned"], m["detail"]), (1, 2, "none by 2 s"))
        self.assertEqual(b.status, "no-decisions")

    def test_done_paces_its_repeats(self):
        b = self.batch()
        t0 = self.fc()
        b.done("ok")
        self.assertAlmostEqual(self.fc() - t0, (wire.DONE_REPEAT - 1) * wire.DONE_REPEAT_GAP_S)

    def test_done_without_a_peer_sends_nothing(self):
        b = self.batch(peer=None)
        b.done("ok")
        self.assertEqual((b.status, self.sock.sent), ("ok", []))

    def test_send_errors_are_counted_never_raised(self):
        self.sock.fail_send = True
        b = self.batch()
        with b:
            pass
        self.assertEqual(b.status, "ok")
        self.assertEqual(self.ctl.counters()["send_errors"], wire.DONE_REPEAT)
        self.assertIn("(0 of %d sent)" % wire.DONE_REPEAT, self.notes[-1])

    # A signal is a KeyboardInterrupt (paths.install_signals) raised wherever the runner is. The
    # controller must still get one DONE of the batch, with the batch's own status; otherwise it
    # waits for its backstop and exits 8.
    def test_a_signal_while_the_end_is_logged_still_sends_every_done(self):
        """The signal lands in the note about the batch's end (a blocked stderr write): the
        DONEs went out before it."""
        def log(msg):
            self.notes.append(msg)
            if "ended: ok" in msg:
                raise KeyboardInterrupt()
        ctl = control.Control(sock=self.sock, clock=self.fc, sleep=self.fc.sleep, log=log)
        self.addCleanup(ctl.close)
        b = self.batch(ctl=ctl)
        with self.assertRaises(KeyboardInterrupt):
            with b:
                b.take_done("none")
        self.assertEqual(b.status, "ok")
        self.assertEqual(self.done_statuses(), ["ok"] * wire.DONE_REPEAT)
        self.assertIn("(3 of 3 sent)", self.notes[-1])

    def test_a_signal_before_the_first_done_left_still_sends_one(self):
        self.sock.interrupts = 1
        b = self.batch()
        with self.assertRaises(KeyboardInterrupt):
            with b:
                b.take_done("none")
        self.assertEqual(b.status, "ok")
        self.assertEqual(self.done_statuses(), ["ok"])
        m = self.sock.messages("DONE")[0][0]
        self.assertEqual((m["takes"], m["planned"]), (1, 2))

    def test_a_signal_between_the_status_and_the_first_send_still_sends_one(self):
        class Interrupting(set):
            def add(self, item):
                super().add(item)
                raise KeyboardInterrupt()
        self.ctl._finished = Interrupting()
        b = self.batch()
        with self.assertRaises(KeyboardInterrupt):
            b.done("no-decisions", detail="none by 2 s")
        self.assertEqual(self.done_statuses(), ["no-decisions"])
        # the signal's __exit__ sends nothing more: every DONE of a batch is the same datagram
        self.assertFalse(b.__exit__(KeyboardInterrupt, KeyboardInterrupt(), None))
        self.assertEqual((b.status, self.done_statuses()), ("no-decisions", ["no-decisions"]))

    def test_a_signal_between_the_repeats_sends_no_extra_done(self):
        def sleep(_dt):
            raise KeyboardInterrupt()
        ctl = control.Control(sock=self.sock, clock=self.fc, sleep=sleep, log=self.notes.append)
        self.addCleanup(ctl.close)
        b = self.batch(ctl=ctl)
        with self.assertRaises(KeyboardInterrupt):
            b.done("ok")
        self.assertEqual(self.done_statuses(), ["ok"])

    def test_without_a_peer_a_signal_sends_nothing(self):
        class Interrupting(set):
            def add(self, item):
                super().add(item)
                raise KeyboardInterrupt()
        self.ctl._finished = Interrupting()
        b = self.batch(peer=None)
        with self.assertRaises(KeyboardInterrupt):
            b.done("ok")
        self.assertEqual((b.status, self.sock.sent), ("ok", []))

    def test_take_dir_and_take_done_errors(self):
        b = self.batch()
        with self.assertRaises(ValueError):
            b.take_dir("geofence")
        self.assertEqual(b.take_dir("none"), self.outdir)
        b.take_done("none")
        with self.assertRaises(ValueError):
            b.take_dir("none")
        with self.assertRaises(ValueError):
            b.take_done("none")
        with self.assertRaises(ValueError):
            b.take_done("lying_cert")
        self.assertEqual(b.takes, 1)
        b.done("ok")
        with self.assertRaises(ValueError):
            b.take_done("slowdown")

    def test_quiet_drains_every_10_ms_pumps_every_half_second_and_ends_with_a_drain(self):
        order = []

        class Rec:
            def drain(self):
                order.append("drain")
                return [Item(RGM1, QNX_IP, 0.0, "drain")]

        def pump():
            order.append("pump")
        b = self.batch()
        t0 = self.fc()
        b.quiet(wire.QUIET_S, pump=pump, drain=(Rec(),))
        self.assertGreaterEqual(self.fc() - t0, wire.QUIET_S)
        self.assertLess(self.fc() - t0, wire.QUIET_S + control.LOOP_S + 1e-9)
        self.assertEqual(order[-1], "drain")
        self.assertEqual(order.count("pump"), int(wire.QUIET_S / wire.KIT_PUMP_S))
        self.assertGreaterEqual(order.count("drain"), int(wire.QUIET_S / control.LOOP_S))
        with self.assertRaises(ValueError):
            b.quiet(-1.0, pump=pump, drain=())
        b.quiet(0.0, pump=pump, drain=())


# ------------------------------------------------------------------------------- Controller
class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.sock = FakeSocket(port=41005)
        self.notes = []
        self.go = wire.control_go("fg_unit_1", ["none", "slowdown"], 45.0, 1)
        self.peer = ("127.0.0.1", 41006)

    def controller(self, go=None):
        return control.Controller(self.sock, self.peer, go or self.go, clock=lambda: 0.0,
                                  log=self.notes.append)

    def gos(self):
        return [(m["n"], addr) for m, addr in self.sock.messages("GO")]

    def reply(self, msg, addr=None):
        return wire.control_encode(msg), addr or self.peer

    def test_go_is_resent_once_a_second_until_ack(self):
        c = self.controller()
        c.start(now=10.0)
        for t in (10.5, 10.99, 11.0, 11.5, 12.0, 12.2):
            c.tick(now=t)
        self.assertEqual(self.gos(), [(1, self.peer), (2, self.peer), (3, self.peer)])
        for m, _a in self.sock.messages("GO"):        # identical but for n
            self.assertEqual(dict(m, n=1), self.go)
        c.handle(*self.reply(wire.control_ack("fg_unit_1", 3)), now=12.3)
        self.assertTrue(c.acked)
        self.assertEqual(c.ack_time, 12.3)
        for t in (13.0, 14.0, 20.0):
            c.tick(now=t)
        self.assertEqual(len(self.gos()), 3)
        self.assertEqual(c.counters()["go_tx"], 3)

    def test_no_burst_after_a_stall(self):
        c = self.controller()
        c.start(now=0.0)
        c.tick(now=5.7)                               # 4.7 s late: one GO, not five
        c.tick(now=5.8)
        c.tick(now=6.69)
        self.assertEqual([n for n, _a in self.gos()], [1, 2])
        c.tick(now=6.7)
        self.assertEqual([n for n, _a in self.gos()], [1, 2, 3])

    def test_only_the_peer_and_this_batch_are_handled(self):
        c = self.controller()
        c.start(now=0.0)
        c.handle(*self.reply(wire.control_ack("fg_unit_1", 1), ("127.0.0.1", 41007)), now=0.1)
        c.handle(*self.reply(wire.control_ack("fg_unit_1", 1), ("127.0.0.2", self.peer[1])),
                 now=0.1)
        c.handle(b"garbage", self.peer, now=0.1)
        c.handle(*self.reply(wire.control_done("fg_other", "ok", 1, 1)), now=0.1)
        c.handle(*self.reply(self.go), now=0.1)        # a GO is never an answer
        self.assertFalse(c.acked)
        self.assertIsNone(c.done_msg)
        self.assertIsNone(c.exit_code())
        c.handle(*self.reply(wire.control_ack("fg_unit_1", 1)), now=0.2)
        c.handle(*self.reply(wire.control_ack("fg_unit_1", 1)), now=0.3)
        self.assertEqual(c.ack_time, 0.2)
        done = wire.control_done("fg_unit_1", "no-rgm1", 0, 2, "no RGM1")
        c.handle(*self.reply(done), now=1.0)
        c.handle(*self.reply(wire.control_done("fg_unit_1", "ok", 2, 2)), now=1.1)
        self.assertEqual(c.done_msg, done)
        self.assertEqual(c.exit_code(), wire.EXIT_NO_RGM1)
        self.assertEqual(c.counters(), {"go_tx": 1, "ack_rx": 2, "done_rx": 1, "done_dup": 1,
                                        "drop_src": 2, "invalid": 3, "send_errors": 0})

    def test_a_done_before_the_ack_stops_the_resends(self):
        c = self.controller()
        c.start(now=0.0)
        c.handle(*self.reply(wire.control_done("fg_unit_1", "bad-go", 0, 0, "bad")), now=0.5)
        c.tick(now=1.5)
        self.assertEqual(len(self.gos()), 1)
        self.assertEqual(c.exit_code(), wire.EXIT_USAGE)
        self.assertFalse(c.acked)

    def test_send_errors_are_counted(self):
        self.sock.fail_send = True
        c = self.controller()
        c.start(now=0.0)
        c.tick(now=1.0)
        self.assertEqual(c.counters()["send_errors"], 2)
        self.assertEqual(c.counters()["go_tx"], 0)
        self.sock.fail_send = False
        c.tick(now=2.0)
        self.assertEqual(self.gos(), [(3, self.peer)])   # n counts every attempt

    def test_argument_errors(self):
        with self.assertRaises(ValueError):
            self.controller(go=dict(self.go, n=2))
        with self.assertRaises(ValueError):
            self.controller(go=dict(self.go, duration=0.25))
        with self.assertRaises(ValueError):
            self.controller(go=dict(self.go, batch="fg\n"))
        for peer in (("127.0.0.1", 0), ("host", 41006), "127.0.0.1:41006"):
            with self.assertRaises(ValueError, msg=peer):
                control.Controller(self.sock, peer, self.go, log=self.notes.append)
        c = self.controller()
        c.start(now=0.0)
        with self.assertRaises(RuntimeError):
            c.start(now=1.0)

    def test_verdict_backstop_counts_from_the_ack(self):
        c = self.controller()
        c.start(now=0.0)
        v = (lambda now: control._verdict(c, 0.0, now, 120.0, 390.0, self.notes.append))
        self.assertIsNone(v(119.0))
        self.assertEqual(v(120.5), wire.EXIT_CONTROL_TIMEOUT)          # no ACK in time
        c.handle(*self.reply(wire.control_ack("fg_unit_1", 100)), now=100.0)
        self.assertIsNone(v(120.5))                   # acked: the ack timeout is over
        self.assertIsNone(v(480.0))                   # 480 s after the GO, 380 s after the ACK
        self.assertEqual(v(490.5), wire.EXIT_CONTROL_TIMEOUT)
        c.handle(*self.reply(wire.control_done("fg_unit_1", "ok", 2, 2)), now=491.0)
        self.assertEqual(v(10000.0), wire.EXIT_OK)    # a DONE wins over a timeout


# ------------------------------------------------------------------------------- run_controller
class StepClock:
    """A clock that advances `step` s on every read (select() waits on the wall clock)."""

    def __init__(self, step=0.1, start=0.0):
        self.t = start
        self.step = step

    def __call__(self):
        self.t += self.step
        return self.t


class FakeRunner(threading.Thread):
    """A runner on a real socket: answers GO number `ack_n` with ACK, then sends `done` (a
    status) once if given. Records the GO numbers it saw."""

    def __init__(self, ack_n=1, done=None, ack=True):
        super().__init__(daemon=True)
        self.sock = support.bound_udp_socket(timeout=0.05)
        self.addr = self.sock.getsockname()
        self.ack_n, self.done, self.ack = ack_n, done, ack
        self.seen = []
        self.stop = threading.Event()

    def run(self):
        while not self.stop.is_set():
            try:
                data, addr = self.sock.recvfrom(2048)
            except OSError:
                continue
            m = wire.control_decode(data)
            self.seen.append(m["n"])
            if self.ack and m["n"] == self.ack_n:
                self.sock.sendto(wire.control_encode(wire.control_ack(m["batch"], m["n"])), addr)
                if self.done is not None:
                    planned = len(m["scenarios"])
                    takes = planned if self.done == "ok" else 0
                    msg = wire.control_done(m["batch"], self.done, takes, planned)
                    self.sock.sendto(wire.control_encode(msg), addr)

    def close(self):
        self.stop.set()
        self.join(5.0)
        self.sock.close()


class RunControllerTests(unittest.TestCase):
    def setUp(self):
        self.notes = []
        self.sock = support.bound_udp_socket()
        self.addCleanup(self.sock.close)
        self.go = wire.control_go("fg_run_1", ["none"], 0.3, 1)

    def runner(self, **kw):
        r = FakeRunner(**kw)
        r.start()
        self.addCleanup(r.close)
        return r

    def run_ctl(self, peer, **kw):
        kw.setdefault("max_seconds", 1000.0)
        kw.setdefault("clock", StepClock())
        return control.run_controller(self.sock, peer, self.go, log=self.notes.append, **kw)

    def test_done_gives_its_exit_code(self):
        for status, code in (("ok", 0), ("no-decisions", 5), ("abort-lag", 4),
                             ("interrupted", wire.EXIT_INTERRUPTED)):
            with self.subTest(status=status):
                r = self.runner(done=status)
                self.assertEqual(self.run_ctl(r.addr), code)
                self.assertEqual(r.seen[:1], [1])

    def test_the_backstop_counts_from_the_ack(self):
        """The runner ACKs only GO n = 3, about 2 s (of this clock) after the first GO, and
        never sends DONE. With max_seconds 0.5 a backstop counted from the first GO would end
        the controller before the third GO; counted from the ACK it ends after it, with 8."""
        r = self.runner(ack_n=3)
        self.assertEqual(self.run_ctl(r.addr, max_seconds=0.5), wire.EXIT_CONTROL_TIMEOUT)
        self.assertEqual(r.seen[:3], [1, 2, 3])
        self.assertTrue(any("no DONE" in n and "of the ACK" in n for n in self.notes),
                        self.notes)

    def test_no_ack_gives_8_after_the_ack_timeout(self):
        r = self.runner(ack=False)
        self.assertEqual(self.run_ctl(r.addr, ack_timeout_s=2.0), wire.EXIT_CONTROL_TIMEOUT)
        self.assertGreaterEqual(len(r.seen), 2)
        self.assertEqual(r.seen[:2], [1, 2])
        self.assertTrue(any("no ACK" in n for n in self.notes), self.notes)

    def test_should_stop(self):
        r = self.runner(ack=False)
        calls = []

        def should_stop():
            calls.append(1)
            return 143 if len(calls) >= 3 else None
        self.assertEqual(self.run_ctl(r.addr, should_stop=should_stop), 143)

    def test_argument_errors(self):
        for kw in ({"max_seconds": 0.0}, {"max_seconds": float("inf")},
                   {"ack_timeout_s": -1.0}, {"max_seconds": True}):
            with self.assertRaises(ValueError, msg=kw):
                self.run_ctl(("127.0.0.1", 41006), **kw)


class ReceiveTests(unittest.TestCase):
    def test_a_spurious_readiness_never_blocks_a_blocking_socket(self):
        """select() may report a socket ready whose datagram the kernel then drops (select(2),
        BUGS). On a blocking socket (a caller's choice; the tests' sockets are blocking) a plain
        recvfrom would then wait for the next datagram, and a signal handler that only records
        the signal would not end the wait (PEP 475): should_stop and the timeouts would go
        unseen. _receive reads with MSG_DONTWAIT and returns at once."""
        notes = []
        sock = support.bound_udp_socket()                 # blocking, nothing queued
        self.addCleanup(sock.close)
        self.assertTrue(sock.getblocking())
        go = wire.control_go("fg_rx_1", ["none"], 0.3, 1)
        c = control.Controller(sock, ("127.0.0.1", 41006), go, clock=lambda: 0.0,
                               log=notes.append)
        returned = threading.Event()

        def receive():
            control._receive(sock, c, lambda: 0.0, 0.0, notes.append)
            returned.set()
        spurious = [([sock], [], []), ([], [], [])]       # ready once, with nothing to read
        with mock.patch.object(control.select, "select", side_effect=spurious):
            t = threading.Thread(target=receive, daemon=True)
            t.start()
            ok = returned.wait(10.0)
            if not ok:                                    # a regression: wake the thread up
                poke = support.bound_udp_socket()
                poke.sendto(b"wake up", sock.getsockname())
                poke.close()
            t.join(10.0)
        self.assertTrue(ok, "_receive blocked after a spurious readiness")
        self.assertFalse(t.is_alive())
        self.assertEqual(c.counters()["invalid"] + c.counters()["drop_src"], 0)
        self.assertEqual(notes, [])


# ------------------------------------------------------------------------------- end to end
class EndToEndTests(unittest.TestCase):
    def test_runner_and_controller(self):
        """Control (the runner, this thread) and run_controller (a thread), both on real
        loopback sockets and the real clock: GO, one ACK, the RGM1 check, a quiet, one take,
        DONE ok, exit 0. No timing is asserted."""
        notes = []
        with support.temp_dir() as outdir:
            ctl = control.Control(sock=support.bound_udp_socket(), log=notes.append)
            self.addCleanup(ctl.close)
            csock = support.bound_udp_socket()
            self.addCleanup(csock.close)
            go = wire.control_go("fg_e2e_1", ["none"], 0.3, 3)
            result = {}

            def controller():
                result["rc"] = control.run_controller(
                    csock, ("127.0.0.1", ctl.port), go, ack_timeout_s=30.0, max_seconds=30.0,
                    log=notes.append)
            t = threading.Thread(target=controller, daemon=True)
            t.start()
            deadline = time.monotonic() + 30.0

            def pump():
                if time.monotonic() > deadline:
                    raise AssertionError("no GO within 30 s")
            a = namespace(outdir)
            for b in ctl.batches(a, pump=pump, drain=(FakeRx(rgm1_at_once), FakeRx())):
                with b:
                    self.assertEqual((b.batch_id, b.args.seed), ("fg_e2e_1", 3))
                    b.quiet(0.05, pump=pump, drain=(FakeRx(),))
                    b.take_done("none")
            t.join(30.0)
            self.assertFalse(t.is_alive())
            self.assertEqual(result.get("rc"), wire.EXIT_OK)
            c = ctl.counters()
            self.assertEqual((c["go_rx"], c["ack_tx"], c["done_tx"], c["batches"]),
                             (c["go_rx"], c["go_rx"], wire.DONE_REPEAT, 1))
            self.assertEqual(c["go_rx"] - c["go_dup"], 1)   # one batch however many GOs came
            for line in notes:
                self.assertFalse(line.startswith("t="), line)


if __name__ == "__main__":
    unittest.main()
