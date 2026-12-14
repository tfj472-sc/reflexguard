"""tests of rgisaac.relay and rg_udp_relay.py: the legs, the source filters and the control role.

Run from the tree root:  python3 -m unittest discover -s sim/isaac/tests -p test_relay.py -v

What is shown (CONTRACT.md sections 3 and 6):
  - leg 1 sends on B and leg 2 on A, byte-identical and in order, and the receivers see the
    relay's addresses as the source; foreign sources are dropped and counted per socket
    (drop_a .. drop_e); socket C accepts only the runner's exact control address; oversize
    datagrams are dropped; send and receive errors are counted or noted, never raised;
  - legs 3 and 4 exist only when enabled, and forward as the module docstring says;
  - legs 1 and 3 forward only after this batch's ACK (an earlier batch's proposals never reach
    the fresh guard); legs 2 and 4 are not held back; an ACK read in the same round as a
    proposal comes first;
  - the production wiring: with no port overrides the relay binds A, B, C, D, E on the ports
    and addresses of the module docstring and sends every leg and the GO to the production
    destination ports (FakeNet sockets stand for those addresses, so nothing binds them);
  - 1,000 proposals (RNG1 + RGP1) give 1,000 decisions, byte-identical, through a fake guest that
    replies to the source address as rg_guardd does: on every host through address-mapping
    sockets (FakeNet); on Linux also with real sockets that the relay binds itself on 127.0.0.2
    and 127.0.0.3, standing for the VPC and bridge addresses (@support.linux_only);
  - no SO_REUSEADDR: a bind conflict or an address that is not local is exit 9 and leaves
    nothing open;
  - the controller role through run(): GO once a second until ACK, DONE's exit code for every
    status, no ACK in time and the backstop counted from the ACK (exit 8), should_stop, a DONE
    that wins over a signal in the same round, status lines that match RELAY_LINE_RE and never
    STATUS_LINE_RE, a broken stdout noted once;
  - the entry script: SIGTERM, SIGINT, SIGHUP and DONE end it (real signals, in a subprocess),
    the pid file is created and removed, usage and setup errors give 2 and 9.

FakeNet: every NetSocket is a real UDP socket on 127.0.0.1 with an OS-assigned port that stands
for (a fake IPv4 address, a fake port: by default the same port, or a production port such as
47801); sends to a fake address reach the socket registered for it and receivers see the
sender's fake address. So the relay's IP source filters run on the Mac with real
select()/recvfrom() semantics. Closing a NetSocket forgets its mapping, since the OS may hand its
port to the next socket at once (without that, a reused port made register() fail with "two
sockets stand for", about 3 runs in 100 of test_argument_errors on the Mac).
Ports: OS-assigned only (support.bound_udp_socket); 47800-47821
are never bound. The control-role tests drive run() with a clock that advances on
every read and relay.STEP_MAX_S set to 0, so nothing depends on wall-clock timing; the fake
runner plays its part from run()'s should_stop hook, which run() calls once per round.
"""
import contextlib
import errno
import io
import os
import select
import signal
import socket
import subprocess
import time
import unittest
from unittest import mock

import support

import rg_bridge as rg  # noqa: E402
from rgisaac import relay, wire  # noqa: E402

rg_udp_relay = support.load_entry("rg_udp_relay")

VPC, BR, ISAAC, QNX = "10.146.0.2", "192.168.122.1", "10.146.0.10", "192.168.122.146"
FOREIGN = "203.0.113.7"             # TEST-NET-3: a source no filter accepts
WAIT_S = 5.0                        # longest wait for a datagram on loopback (never reached)


def go_msg(batch="l1_test_1", scenarios=("none", "slowdown"), duration=45.0):
    return wire.control_go(batch, list(scenarios), duration, 1)


# ------------------------------------------------------------------------------- FakeNet
class FakeNet:
    """Address-mapping UDP on loopback (see the module docstring)."""

    def __init__(self):
        self.fake_of_real = {}        # real port on 127.0.0.1 -> the fake (ip, port) it stands for
        self.real_of_fake = {}        # fake (ip, port) -> real port on 127.0.0.1
        self.socks = []

    def socket(self, ip, port=None):
        """A NetSocket standing for (ip, port); port None: its own real port."""
        s = NetSocket(self, ip, port)
        self.socks.append(s)
        return s

    def register(self, real_port, ip, port=None):
        fake = (ip, real_port if port is None else port)
        if fake in self.real_of_fake:
            raise AssertionError("two sockets stand for %s:%d" % fake)
        self.fake_of_real[real_port] = fake
        self.real_of_fake[fake] = real_port
        return fake

    def unregister(self, real_port, fake):
        """Forget a closed socket's mapping (only while it is still that socket's): the OS may
        hand the freed real port to a new socket, which then stands for its own address."""
        if self.real_of_fake.get(fake) == real_port:
            del self.real_of_fake[fake]
        if self.fake_of_real.get(real_port) == fake:
            del self.fake_of_real[real_port]

    def alias(self, real_port, ip, port=None):
        """A real 127.0.0.1 port of another process stands for (ip, port or the real port)."""
        self.register(real_port, ip, port)

    def close(self):
        for s in self.socks:
            s.close()


class NetSocket:
    """A real UDP socket on 127.0.0.1 that stands for (ip, port) in a FakeNet (port: its real
    port unless given). sendto() to an address outside the net loses the datagram (recorded in
    .lost). fail_send / fail_recv (an exception) and short_send inject errors."""

    def __init__(self, net, ip, port=None):
        self.net = net
        self.sock = support.bound_udp_socket()
        self.real_port = self.sock.getsockname()[1]
        self.ip, self.port = net.register(self.real_port, ip, port)
        self.lost = []
        self.fail_send = None
        self.fail_recv = None
        self.short_send = False
        self.closed = False

    @property
    def addr(self):
        return (self.ip, self.port)

    def fileno(self):
        return self.sock.fileno()

    def setblocking(self, flag):
        self.sock.setblocking(flag)

    def getsockname(self):
        return self.addr

    def recvfrom(self, n):
        if self.fail_recv is not None:
            e, self.fail_recv = self.fail_recv, None
            raise e
        data, (rip, rport) = self.sock.recvfrom(n)
        return data, self.net.fake_of_real.get(rport, (rip, rport))

    def sendto(self, data, addr):
        if self.fail_send is not None:
            raise self.fail_send
        real = self.net.real_of_fake.get((addr[0], addr[1]))
        if real is None:
            self.lost.append((bytes(data), tuple(addr)))
            return len(data)
        n = self.sock.sendto(data, ("127.0.0.1", real))
        return n - 1 if self.short_send else n

    def close(self):
        """Close the real socket and forget its mapping (its port may be reused at once)."""
        if not self.closed:
            self.closed = True
            self.sock.close()
            self.net.unregister(self.real_port, self.addr)

    def recv_n(self, n, pump=None, timeout=WAIT_S):
        """The next n datagrams [(data, fake source)], calling pump() while waiting."""
        got = []
        deadline = time.monotonic() + timeout
        self.sock.setblocking(False)
        while len(got) < n:
            try:
                got.append(self.recvfrom(4096))
                continue
            except BlockingIOError:
                pass
            if time.monotonic() > deadline:
                raise AssertionError("only %d of %d datagrams arrived at %s" % (len(got), n,
                                                                                self.addr))
            if pump is not None:
                pump()
            else:
                select.select([self.sock], [], [], 0.05)
        return got


class StepClock:
    """A monotonic clock that advances `dt` s on every read."""

    def __init__(self, dt=0.005, start=100.0):
        self.t = start
        self.dt = dt

    def __call__(self):
        self.t += self.dt
        return self.t


class Rig:
    """A relay on FakeNet sockets with the runner's and the guest's endpoints around it."""

    def __init__(self, test, leg3=False, leg4=False, go=None, clock=time.monotonic, **kw):
        self.net = net = FakeNet()
        test.addCleanup(net.close)
        self.runner_prop = net.socket(ISAAC)      # the runner's ProposalSender (unbound there)
        self.runner_dec = net.socket(ISAAC)       # its DecisionReceiver (:47801)
        self.runner_ctl = net.socket(ISAAC)       # its control socket (:47821)
        self.runner_motor = net.socket(ISAAC)     # its RGM1 socket (:47804), leg 4 only
        self.guest = net.socket(QNX)              # rg_guardd (:47800)
        self.guest_sensor = net.socket(QNX)       # rg_guardd's legacy pose input (:47802)
        self.guest_gate = net.socket(QNX)         # rg_gate's RGM1 sender, leg 4 only
        self.foreign = net.socket(FOREIGN)
        self.a, self.b, self.c = net.socket(VPC), net.socket(BR), net.socket(VPC)
        self.d, self.e = net.socket(VPC), net.socket(BR)
        socks = {"a": self.a, "b": self.b, "c": self.c}
        if leg3:
            socks["d"] = self.d
        if leg4:
            socks["e"] = self.e
        self.ports = {"guest_proposal": self.guest.port, "guest_sensor": self.guest_sensor.port,
                      "isaac_decision": self.runner_dec.port,
                      "isaac_control": self.runner_ctl.port,
                      "isaac_motor": self.runner_motor.port}
        self.notes = []
        self.go = go or go_msg()
        self.relay = relay.Relay(vpc_ip=VPC, br_ip=BR, isaac_ip=ISAAC, qnx_ip=QNX,
                                 go=self.go, leg3=leg3, leg4=leg4, ports=self.ports,
                                 socks=socks, clock=clock, log=self.notes.append, **kw)
        test.addCleanup(self.relay.close)

    def ack(self):
        """The runner's ACK of this batch, from its control address to socket C, read by the
        relay: legs 1 and 3 forward from now on."""
        before = self.count("ctl_ack_rx")
        self.runner_ctl.sendto(wire.control_encode(wire.control_ack(self.go["batch"], 1)),
                               self.c.addr)
        self.pump_until(lambda: self.count("ctl_ack_rx") > before)

    def pump(self):
        self.relay.step(0.01)

    def pump_until(self, cond, timeout=WAIT_S):
        deadline = time.monotonic() + timeout
        while not cond():
            if time.monotonic() > deadline:
                raise AssertionError("condition not reached; counters %s" % self.relay.counters())
            self.relay.step(0.01)

    def count(self, key):
        return self.relay.counters()[key]


class FakeNetTests(unittest.TestCase):
    """The test network itself. Closing a socket forgets its mapping, so the OS may hand its
    port to the next socket: before, register() then failed with "two sockets stand for"
    (test_argument_errors failed about 3 runs in 100 on the Mac)."""

    def test_closing_forgets_the_mapping_so_a_reused_port_registers_again(self):
        net = FakeNet()
        self.addCleanup(net.close)
        s, prod = net.socket(VPC), net.socket(ISAAC, 47801)
        port, prod_port = s.real_port, prod.real_port
        s.close()
        prod.close()
        s.close()                                                 # idempotent
        for real, fake in ((port, (VPC, port)), (prod_port, (ISAAC, 47801))):
            self.assertNotIn(real, net.fake_of_real)
            self.assertNotIn(fake, net.real_of_fake)
        # what a port handed out again does (no socket is made here, so the OS plays no part)
        self.assertEqual(net.register(port, VPC), (VPC, port))
        self.assertEqual(net.register(prod_port, ISAAC, 47801), (ISAAC, 47801))
        with self.assertRaisesRegex(AssertionError, "two sockets stand for"):
            net.register(prod_port + 1, ISAAC, 47801)             # still one per address

    def test_unregister_forgets_only_that_sockets_own_mapping(self):
        net = FakeNet()                                 # synthetic real ports: nothing is bound
        net.register(40001, VPC)
        net.register(40002, ISAAC, 47801)
        net.unregister(40003, (ISAAC, 47801))           # another port's address: kept
        net.unregister(40001, (BR, 40001))              # another address of the port: kept
        self.assertEqual(net.real_of_fake, {(VPC, 40001): 40001, (ISAAC, 47801): 40002})
        self.assertEqual(net.fake_of_real, {40001: (VPC, 40001), 40002: (ISAAC, 47801)})
        net.unregister(40002, (ISAAC, 47801))
        self.assertEqual(net.real_of_fake, {(VPC, 40001): 40001})
        self.assertEqual(net.fake_of_real, {40001: (VPC, 40001)})

    def test_a_datagram_to_a_closed_socket_is_lost(self):
        net = FakeNet()
        self.addCleanup(net.close)
        a, b = net.socket(VPC), net.socket(BR)
        b_addr = b.addr
        b.close()
        self.assertEqual(a.sendto(b"x" * 8, b_addr), 8)
        self.assertEqual(a.lost, [(b"x" * 8, b_addr)])


# ------------------------------------------------------------------------------- legs
@support.needs("rgisaac.control")
class LegTests(unittest.TestCase):
    def test_leg1_sends_on_b_and_leg2_on_a(self):
        rig = Rig(self)
        rig.ack()
        rng = rg.pack_range(7, 123456789, 2.5)
        prop = rg.pack_proposal(rg.Proposal(seq=7, t_sent_ns=123456790, vx=0.5))
        rig.runner_prop.sendto(rng, rig.a.addr)       # RNG1 just before RGP1, as amr_sim
        rig.runner_prop.sendto(prop, rig.a.addr)
        got = rig.guest.recv_n(2, rig.pump)
        self.assertEqual(got, [(rng, rig.b.addr), (prop, rig.b.addr)])   # from B, in order
        dec = rg.pack_decision(rg.Decision(seq=7, decision=rg.ACCEPT, applied_vx=0.5))
        rig.guest.sendto(dec, got[1][1])              # rg_guardd answers the source address
        self.assertEqual(rig.runner_dec.recv_n(1, rig.pump), [(dec, rig.a.addr)])   # from A
        c = rig.relay.counters()
        self.assertEqual((c["leg1_rx"], c["leg1_tx"], c["leg2_rx"], c["leg2_tx"]), (2, 2, 1, 1))
        self.assertEqual(sum(c[k] for k in ("drop_a", "drop_b", "drop_c", "oversize",
                                            "tx_errors")), 0)
        self.assertEqual(rig.relay.addresses(), {"a": rig.a.addr, "b": rig.b.addr,
                                                 "c": rig.c.addr})

    def test_foreign_sources_are_dropped_and_counted_per_socket(self):
        rig = Rig(self)
        rig.ack()                                       # the one ACK that counts
        ack = wire.control_encode(wire.control_ack("l1_test_1", 1))
        rig.foreign.sendto(b"x" * 64, rig.a.addr)       # A: only rg-isaac
        rig.guest.sendto(b"y" * 64, rig.a.addr)         # the guest may not use leg 1
        rig.runner_prop.sendto(b"z" * 48, rig.b.addr)   # B: only the guest
        rig.foreign.sendto(b"w" * 48, rig.b.addr)
        rig.foreign.sendto(ack, rig.c.addr)             # C: only (isaac_ip, control port)
        rig.runner_prop.sendto(ack, rig.c.addr)         # right IP, wrong port
        rig.pump_until(lambda: sum(rig.count(k) for k in ("drop_a", "drop_b", "drop_c")) == 6)
        c = rig.relay.counters()
        self.assertEqual((c["drop_a"], c["drop_b"], c["drop_c"]), (2, 2, 2))
        self.assertEqual((c["leg1_rx"], c["leg2_rx"], c["ctl_ack_rx"], c["ctl_drop_src"]),
                         (0, 0, 1, 0))
        # sentinels: if anything had been forwarded it would arrive before them
        rig.runner_prop.sendto(b"S1", rig.a.addr)
        self.assertEqual(rig.guest.recv_n(1, rig.pump), [(b"S1", rig.b.addr)])
        rig.guest.sendto(b"S2", rig.b.addr)
        self.assertEqual(rig.runner_dec.recv_n(1, rig.pump), [(b"S2", rig.a.addr)])
        self.assertTrue(any("socket A" in n and FOREIGN in n for n in rig.notes), rig.notes)

    def test_oversize_is_dropped_and_the_limit_itself_forwarded(self):
        rig = Rig(self)
        rig.ack()
        rig.runner_prop.sendto(b"o" * (relay.RECV_BUF + 1), rig.a.addr)
        rig.guest.sendto(b"p" * (relay.RECV_BUF + 100), rig.b.addr)
        rig.pump_until(lambda: rig.count("oversize") == 2)
        big = bytes(range(256)) * (relay.RECV_BUF // 256)
        self.assertEqual(len(big), relay.RECV_BUF)
        rig.runner_prop.sendto(big, rig.a.addr)
        self.assertEqual(rig.guest.recv_n(1, rig.pump), [(big, rig.b.addr)])
        self.assertEqual((rig.count("leg1_rx"), rig.count("leg2_rx")), (1, 0))

    def test_send_errors_are_counted_never_raised(self):
        rig = Rig(self)
        rig.ack()
        rig.b.fail_send = OSError(errno.ENETUNREACH, "Network is unreachable")
        for _ in range(3):
            rig.runner_prop.sendto(b"P" * 64, rig.a.addr)
        rig.pump_until(lambda: rig.count("leg1_rx") == 3)
        self.assertEqual((rig.count("leg1_tx"), rig.count("tx_errors")), (0, 3))
        self.assertEqual(len([n for n in rig.notes if "cannot send" in n]), 1)   # rate-limited
        rig.b.fail_send = None
        rig.b.short_send = True
        rig.runner_prop.sendto(b"Q" * 64, rig.a.addr)
        rig.pump_until(lambda: rig.count("tx_errors") == 4)
        self.assertTrue(any("short send" in n for n in rig.notes), rig.notes)
        rig.b.short_send = False
        rig.runner_prop.sendto(b"R" * 64, rig.a.addr)
        rig.pump_until(lambda: rig.count("leg1_tx") == 1)

    def test_a_receive_error_is_noted_never_raised(self):
        rig = Rig(self)
        rig.ack()
        rig.a.fail_recv = OSError(errno.ECONNREFUSED, "Connection refused")
        rig.runner_prop.sendto(b"P" * 64, rig.a.addr)
        rig.pump_until(lambda: any("receive error on socket A" in n for n in rig.notes))
        self.assertEqual(rig.guest.recv_n(1, rig.pump), [(b"P" * 64, rig.b.addr)])

    def test_one_round_reads_at_most_drain_limit_per_socket(self):
        rig = Rig(self)
        rig.ack()
        with mock.patch.object(relay, "DRAIN_LIMIT", 3):
            for i in range(5):
                rig.runner_prop.sendto(b"%d" % i, rig.a.addr)
            time.sleep(0.05)
            rig.relay.step(1.0)
            self.assertLessEqual(rig.count("leg1_rx"), 3)
            rig.pump_until(lambda: rig.count("leg1_rx") == 5)
        got = rig.guest.recv_n(5, rig.pump)
        self.assertEqual([d for d, _s in got], [b"0", b"1", b"2", b"3", b"4"])

    def test_legs_3_and_4_only_when_enabled(self):
        rig = Rig(self)
        self.assertEqual(sorted(rig.relay.addresses()), ["a", "b", "c"])
        rig = Rig(self, leg3=True, leg4=True)
        self.assertEqual(sorted(rig.relay.addresses()), ["a", "b", "c", "d", "e"])
        rig.ack()
        pose = b"\x00\x00\x20\x40" * 3                   # '<fff': 12 bytes
        rig.runner_prop.sendto(pose, rig.d.addr)
        self.assertEqual(rig.guest_sensor.recv_n(1, rig.pump), [(pose, rig.b.addr)])
        rgm1 = rg.pack_motor(rg.MotorFrame())
        rig.guest_gate.sendto(rgm1, rig.e.addr)
        self.assertEqual(rig.runner_motor.recv_n(1, rig.pump), [(rgm1, rig.a.addr)])
        rig.foreign.sendto(pose, rig.d.addr)
        rig.runner_prop.sendto(rgm1, rig.e.addr)         # E accepts only the guest
        rig.pump_until(lambda: rig.count("drop_d") == 1 and rig.count("drop_e") == 1)
        c = rig.relay.counters()
        self.assertEqual((c["leg3_rx"], c["leg3_tx"], c["leg4_rx"], c["leg4_tx"]), (1, 1, 1, 1))

    def test_1000_proposals_give_1000_decisions_byte_identical(self):
        rig = Rig(self)
        rig.ack()
        sent_up, got_up, sent_down, got_down = [], [], [], []
        for seq in range(1, 1001):
            rng = rg.pack_range(seq, 10 ** 9 + seq, 1.0 + seq / 1000.0)
            prop = rg.pack_proposal(rg.Proposal(seq=seq, t_sent_ns=10 ** 9 + seq, vx=0.25))
            for d in (rng, prop):
                rig.runner_prop.sendto(d, rig.a.addr)
                sent_up.append(d)
            for data, src in rig.guest.recv_n(2, rig.pump):
                self.assertEqual(src, rig.b.addr)
                got_up.append(data)
            dec = rg.pack_decision(rg.Decision(seq=seq, decision=rg.ACCEPT, applied_vx=0.25))
            rig.guest.sendto(dec, rig.b.addr)            # to the proposal's source address
            sent_down.append(dec)
            for data, src in rig.runner_dec.recv_n(1, rig.pump):
                self.assertEqual(src, rig.a.addr)
                got_down.append(data)
        self.assertEqual(got_up, sent_up)
        self.assertEqual(got_down, sent_down)
        c = rig.relay.counters()
        self.assertEqual((c["leg1_rx"], c["leg1_tx"], c["leg2_rx"], c["leg2_tx"]),
                         (2000, 2000, 1000, 1000))

    def test_legs_1_and_3_wait_for_this_batchs_ack(self):
        """An earlier batch that the runner still runs (its relay ended on a signal or its
        backstop) must not reach the fresh guard: before the ACK of this relay's batch, RNG1 and
        RGP1 on A and poses on D are dropped (drop_a, drop_d, a note of their own), and an ACK
        of another batch opens nothing. Legs 2 and 4 are not held back. This batch's ACK, read
        in the same round as the next proposal, comes first, and everything forwards."""
        rig = Rig(self, leg3=True, leg4=True)
        prop = rg.pack_proposal(rg.Proposal(seq=3, t_sent_ns=5, vx=0.5))
        pose = b"\x00\x00\x20\x40" * 3
        rig.runner_prop.sendto(prop, rig.a.addr)
        rig.runner_prop.sendto(pose, rig.d.addr)
        rig.runner_ctl.sendto(wire.control_encode(wire.control_ack("l1_other_9", 1)), rig.c.addr)
        rig.pump_until(lambda: rig.count("drop_a") == 1 and rig.count("drop_d") == 1
                       and rig.count("ctl_invalid") == 1)
        self.assertEqual((rig.count("leg1_rx"), rig.count("leg3_rx"), rig.count("ctl_ack_rx")),
                         (0, 0, 0))
        self.assertTrue(any("socket A" in n and "no ACK of l1_test_1 yet" in n
                            for n in rig.notes), rig.notes)
        self.assertTrue(any("socket D" in n and "no ACK of l1_test_1 yet" in n
                            for n in rig.notes), rig.notes)
        dec = rg.pack_decision(rg.Decision(seq=3, decision=rg.ACCEPT, applied_vx=0.5))
        rig.guest.sendto(dec, rig.b.addr)                # leg 2 before the ACK
        self.assertEqual(rig.runner_dec.recv_n(1, rig.pump), [(dec, rig.a.addr)])
        rgm1 = rg.pack_motor(rg.MotorFrame())
        rig.guest_gate.sendto(rgm1, rig.e.addr)          # leg 4 before the ACK
        self.assertEqual(rig.runner_motor.recv_n(1, rig.pump), [(rgm1, rig.a.addr)])
        # this batch's ACK and the next proposal, both readable before one round
        rig.runner_ctl.sendto(wire.control_encode(wire.control_ack("l1_test_1", 1)), rig.c.addr)
        rig.runner_prop.sendto(prop, rig.a.addr)
        deadline = time.monotonic() + WAIT_S
        while len(select.select([rig.a, rig.c], [], [], 0.05)[0]) < 2:
            self.assertLess(time.monotonic(), deadline, "the ACK and the proposal never queued")
        rig.relay.step(0.0)
        self.assertEqual((rig.count("ctl_ack_rx"), rig.count("leg1_tx"), rig.count("drop_a")),
                         (1, 1, 1))
        self.assertEqual(rig.guest.recv_n(1, rig.pump), [(prop, rig.b.addr)])
        rig.runner_prop.sendto(pose, rig.d.addr)
        self.assertEqual(rig.guest_sensor.recv_n(1, rig.pump), [(pose, rig.b.addr)])
        c = rig.relay.counters()
        self.assertEqual((c["leg1_rx"], c["leg1_tx"], c["leg3_rx"], c["leg3_tx"], c["drop_a"],
                          c["drop_d"]), (1, 1, 1, 1, 1, 1))


# ------------------------------------------------------------------------------- production wiring
@support.needs("rgisaac.control")
class ProductionWiringTests(unittest.TestCase):
    """The relay as qnx_batch.sh starts it, with no port overrides. Relay._bind is replaced by one
    that records the requested address and returns a FakeNet socket standing for it; the
    runner's and the guest's sockets stand for their production addresses (47800 proposals,
    47801 decisions, 47802 the legacy pose, 47804 RGM1, 47821 control). So every bind address
    and every destination of the legs and of the GO is checked, and nothing binds 47800-47821."""

    def test_binds_and_destinations_are_the_production_ones(self):
        net = FakeNet()
        self.addCleanup(net.close)
        binds, made, notes = {}, {}, []

        def bind(_relay, name, addr):
            binds[name] = addr
            made[name] = s = net.socket(addr[0], addr[1])
            s.setblocking(False)
            return s
        runner_prop = net.socket(ISAAC)                          # ProposalSender: unbound
        runner_dec = net.socket(ISAAC, wire.PORT_DECISION)       # DecisionReceiver
        runner_ctl = net.socket(ISAAC, wire.PORT_CONTROL)        # the runner's control socket
        runner_motor = net.socket(ISAAC, wire.PORT_MOTOR)        # the plant's RGM1 socket
        guest = net.socket(QNX, wire.PORT_PROPOSAL)              # rg_guardd
        guest_sensor = net.socket(QNX, wire.PORT_SENSOR)         # rg_guardd's '<fff' input
        guest_gate = net.socket(QNX)                             # rg_gate's RGM1 sender
        with mock.patch.object(relay.Relay, "_bind", bind):
            r = relay.Relay(vpc_ip=VPC, br_ip=BR, isaac_ip=ISAAC, qnx_ip=QNX, go=go_msg(),
                            leg3=True, leg4=True, log=notes.append)
        self.addCleanup(r.close)
        a_addr, b_addr = (VPC, wire.PORT_PROPOSAL), (BR, wire.PORT_DECISION)
        self.assertEqual(binds, {"a": a_addr, "b": b_addr, "c": (VPC, wire.PORT_CONTROL),
                                 "d": (VPC, wire.PORT_SENSOR), "e": (BR, wire.PORT_MOTOR)})
        self.assertEqual(r.addresses(), binds)

        def pump():
            r.step(0.01)
        # the GO goes to the runner's control port, from C; the runner's ACK from there opens
        # the legs (run() ends at once here: should_stop gives 143 in its first round)
        self.assertEqual(r.run(max_seconds=10.0, out=io.StringIO(), should_stop=lambda: 143),
                         143)
        go, src = runner_ctl.recv_n(1)[0]
        self.assertEqual((wire.control_decode(go)["type"], src), ("GO", binds["c"]))
        runner_ctl.sendto(wire.control_encode(wire.control_ack(go_msg()["batch"], 1)), src)
        deadline = time.monotonic() + WAIT_S
        while r.counters()["ctl_ack_rx"] < 1:
            self.assertLess(time.monotonic(), deadline, r.counters())
            pump()
        # leg 1: RNG1 and RGP1 to VPC:47800 reach rg_guardd :47800 from BR:47801
        rng = rg.pack_range(1, 10 ** 9, 2.0)
        prop = rg.pack_proposal(rg.Proposal(seq=1, t_sent_ns=10 ** 9 + 1, vx=0.5))
        runner_prop.sendto(rng, a_addr)
        runner_prop.sendto(prop, a_addr)
        self.assertEqual(guest.recv_n(2, pump), [(rng, b_addr), (prop, b_addr)])
        # leg 2: rg_guardd answers the source address; the decision reaches the runner's
        # DecisionReceiver :47801 from VPC:47800
        dec = rg.pack_decision(rg.Decision(seq=1, decision=rg.ACCEPT, applied_vx=0.5))
        guest.sendto(dec, b_addr)
        self.assertEqual(runner_dec.recv_n(1, pump), [(dec, a_addr)])
        # leg 3: VPC:47802 -> the guest's :47802, from B
        pose = b"\x00\x00\x20\x40" * 3
        runner_prop.sendto(pose, (VPC, wire.PORT_SENSOR))
        self.assertEqual(guest_sensor.recv_n(1, pump), [(pose, b_addr)])
        # leg 4: BR:47804 -> rg-isaac :47804, from A (the runner's --qnx-ip is the VPC address)
        rgm1 = rg.pack_motor(rg.MotorFrame())
        guest_gate.sendto(rgm1, (BR, wire.PORT_MOTOR))
        self.assertEqual(runner_motor.recv_n(1, pump), [(rgm1, a_addr)])
        self.assertEqual({n: s.lost for n, s in made.items()}, {n: [] for n in made})
        c = r.counters()
        self.assertEqual([c[k] for k in ("leg1_tx", "leg2_tx", "leg3_tx", "leg4_tx")],
                         [2, 1, 1, 1])
        self.assertEqual(sum(c[k] for k in ("drop_a", "drop_b", "drop_c", "drop_d", "drop_e",
                                            "oversize", "tx_errors")), 0)


# ------------------------------------------------------------------------------- Linux, 2 addresses
class FakeGuest:
    """rg_guardd's reply rule on a real socket: every datagram of 64 bytes gets a 48-byte
    decision sent to (the source IP, decision_port); RNG1 and other sizes are recorded only.
    sources: every (ip, port) a datagram came from. decision_port may be set after the start."""

    def __init__(self, ip, decision_port):
        self.sock = support.bound_udp_socket(ip)
        self.sock.setblocking(False)
        self.port = self.sock.getsockname()[1]
        self.decision_port = decision_port
        self.got, self.sent, self.sources = [], [], set()

    def serve(self):
        while True:
            try:
                data, src = self.sock.recvfrom(4096)
            except BlockingIOError:
                return
            self.got.append(data)
            self.sources.add(tuple(src[:2]))
            if len(data) == rg.PROPOSAL_SIZE:
                seq = rg.unpack_proposal(data).seq
                dec = rg.pack_decision(rg.Decision(seq=seq, decision=rg.ACCEPT, applied_vx=0.25))
                self.sock.sendto(dec, (src[0], self.decision_port))
                self.sent.append(dec)

    def close(self):
        self.sock.close()


@support.linux_only
@support.needs("rgisaac.control")
class TwoAddressLinuxTests(unittest.TestCase):
    """127.0.0.2 (VPC) and 127.0.0.3 (bridge) on loopback, the runner on 127.0.0.1 with the
    real rg_bridge.ProposalSender (unbound, as in the runner), the guest on 127.0.0.4, a foreign
    sender on 127.0.0.5. The relay binds its own five sockets there (OS-assigned ports, made
    again when one lands in 47800-47821), so its bind map (A, C, D on the VPC address; B, E on
    the bridge address) and the missing SO_REUSEADDR are shown with real sockets."""

    VPC_IP, BR_IP, RUNNER_IP, GUEST_IP, FOREIGN_IP = (
        "127.0.0.2", "127.0.0.3", "127.0.0.1", "127.0.0.4", "127.0.0.5")

    def make_relay(self, guest, dec_rx, ctl, notes):
        for _ in range(50):
            r = relay.Relay(vpc_ip=self.VPC_IP, br_ip=self.BR_IP, isaac_ip=self.RUNNER_IP,
                            qnx_ip=self.GUEST_IP, go=go_msg(), leg3=True, leg4=True,
                            ports={"a": 0, "b": 0, "c": 0, "d": 0, "e": 0,
                                   "guest_proposal": guest.port,
                                   "isaac_decision": dec_rx.getsockname()[1],
                                   "isaac_control": ctl.getsockname()[1]}, log=notes.append)
            if not any(port in support.RESERVED_PORTS for _ip, port in r.addresses().values()):
                return r
            r.close()
        self.fail("no OS-assigned ports outside 47800-47821 after 50 tries")

    def test_1000_proposals_give_1000_decisions_byte_identical(self):
        dec_rx = support.bound_udp_socket(self.RUNNER_IP)
        self.addCleanup(dec_rx.close)
        ctl = support.bound_udp_socket(self.RUNNER_IP)
        self.addCleanup(ctl.close)
        notes = []
        guest = FakeGuest(self.GUEST_IP, None)
        self.addCleanup(guest.close)
        r = self.make_relay(guest, dec_rx, ctl, notes)
        self.addCleanup(r.close)
        addrs = r.addresses()
        self.assertEqual({name: ip for name, (ip, _port) in addrs.items()},
                         {"a": self.VPC_IP, "b": self.BR_IP, "c": self.VPC_IP,
                          "d": self.VPC_IP, "e": self.BR_IP})
        for name, s in r._socks.items():
            self.assertEqual(s.getsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR), 0, name)
            support.assert_not_reserved(addrs[name][1])
        guest.decision_port = addrs["b"][1]      # as rg_guardd answers to port 47801
        ctl.sendto(wire.control_encode(wire.control_ack(go_msg()["batch"], 1)), addrs["c"])
        deadline = time.monotonic() + WAIT_S
        while r.counters()["ctl_ack_rx"] < 1:
            self.assertLess(time.monotonic(), deadline, r.counters())
            r.step(0.01)
        sender = rg.ProposalSender(host=self.VPC_IP, port=addrs["a"][1])
        self.addCleanup(sender.close)
        dec_rx.setblocking(False)
        sent_up, got_down, sources_down = [], [], set()
        for _ in range(1000):
            sender.send_range(2.0)
            p = sender.send(0.25)
            sent_up.append(p.seq)
            deadline = time.monotonic() + WAIT_S
            while len(got_down) < len(sent_up):
                r.step(0.01)
                guest.serve()
                try:
                    data, src = dec_rx.recvfrom(4096)
                except BlockingIOError:
                    self.assertLess(time.monotonic(), deadline, r.counters())
                    continue
                got_down.append(data)
                sources_down.add(src)
        self.assertEqual(got_down, guest.sent)                     # byte-identical, in order
        self.assertEqual([rg.unpack_decision(d).seq for d in got_down], sent_up)
        self.assertEqual(len(guest.got), 2000)                     # RNG1 + RGP1 each
        self.assertEqual(guest.sources, {addrs["b"]})              # leg 1 leaves from B
        self.assertEqual(sources_down, {addrs["a"]})               # leg 2 leaves from A
        # foreign sources
        foreign = support.bound_udp_socket(self.FOREIGN_IP)
        self.addCleanup(foreign.close)
        foreign.sendto(b"x" * 64, addrs["a"])
        foreign.sendto(b"y" * 48, addrs["b"])
        rogue = support.bound_udp_socket(self.RUNNER_IP)          # rg-isaac's IP on B
        self.addCleanup(rogue.close)
        rogue.sendto(b"z" * 48, addrs["b"])
        deadline = time.monotonic() + WAIT_S
        while r.counters()["drop_a"] + r.counters()["drop_b"] < 3:
            self.assertLess(time.monotonic(), deadline, r.counters())
            r.step(0.01)
        c = r.counters()
        self.assertEqual((c["drop_a"], c["drop_b"], c["leg1_rx"], c["leg2_rx"]),
                         (1, 2, 2000, 1000))


# ------------------------------------------------------------------------------- real sockets
@support.needs("rgisaac.control")
class SocketTests(unittest.TestCase):
    """The relay's own sockets on 127.0.0.1 (vpc_ip == br_ip is allowed outside the command
    line); isaac_ip and qnx_ip are TEST-NET addresses that nothing is sent to."""

    def make(self, **kw):
        """A relay that binds its own sockets; with port 0 (OS-assigned) it is made again when
        the OS picked a port of 47800-47821 (possible in Linux's ephemeral range)."""
        kw.setdefault("ports", {"a": 0, "b": 0, "c": 0})
        args = dict(vpc_ip="127.0.0.1", br_ip="127.0.0.1", isaac_ip="192.0.2.10",
                    qnx_ip="192.0.2.20", go=go_msg(), log=self.notes.append)
        args.update(kw)
        for _ in range(50):
            r = relay.Relay(**args)
            if not any(port in support.RESERVED_PORTS for _ip, port in r.addresses().values()):
                return r
            r.close()
        self.fail("no OS-assigned ports outside 47800-47821 after 50 tries")

    def setUp(self):
        self.notes = []

    def test_no_so_reuseaddr_and_os_assigned_ports(self):
        r = self.make(ports={"a": 0, "b": 0, "c": 0, "d": 0, "e": 0}, leg3=True, leg4=True)
        self.addCleanup(r.close)
        addrs = r.addresses()
        self.assertEqual(sorted(addrs), ["a", "b", "c", "d", "e"])
        for name, s in r._socks.items():
            self.assertEqual(s.getsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR), 0, name)
            if hasattr(socket, "SO_REUSEPORT"):
                self.assertEqual(s.getsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT), 0, name)
            self.assertEqual(s.gettimeout(), 0.0, name)              # non-blocking
            support.assert_not_reserved(addrs[name][1])
        r.close()
        r.close()                                                    # idempotent
        self.assertEqual(r.addresses(), {})
        for s in r._socks.values():
            self.fail("a socket is still open")

    def test_a_bind_conflict_is_exit_9_and_closes_what_was_bound(self):
        blocker = support.bound_udp_socket()
        self.addCleanup(blocker.close)
        port_a = support.free_udp_port()
        with self.assertRaises(wire.ExitError) as cm:
            self.make(ports={"a": port_a, "b": blocker.getsockname()[1], "c": 0})
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn("socket B", str(cm.exception))
        self.assertIn("127.0.0.1:%d" % blocker.getsockname()[1], str(cm.exception))
        again = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)    # A was closed again
        self.addCleanup(again.close)
        again.bind(("127.0.0.1", port_a))

    def test_an_address_that_is_not_local_is_exit_9(self):
        with self.assertRaises(wire.ExitError) as cm:
            self.make(vpc_ip="192.0.2.1")                            # TEST-NET-1, port 0
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn("socket A", str(cm.exception))

    def test_injected_sockets_are_closed_by_close_and_by_a_failing_constructor(self):
        net = FakeNet()
        self.addCleanup(net.close)
        a, b, c = net.socket(VPC), net.socket(BR), net.socket(VPC)
        r = relay.Relay(vpc_ip=VPC, br_ip=BR, isaac_ip=ISAAC, qnx_ip=QNX, go=go_msg(),
                        socks={"a": a, "b": b, "c": c}, log=self.notes.append)
        r.close()
        self.assertTrue(a.closed and b.closed and c.closed)
        a, b, c = net.socket(VPC), net.socket(BR), net.socket(VPC)
        with self.assertRaises(ValueError):
            relay.Relay(vpc_ip=VPC, br_ip=BR, isaac_ip=ISAAC, qnx_ip=QNX, go=go_msg(),
                        socks={"a": a, "b": b, "c": c}, ports={"bogus": 1},
                        log=self.notes.append)
        self.assertTrue(a.closed and b.closed and c.closed)

    def test_argument_errors(self):
        net = FakeNet()
        self.addCleanup(net.close)

        def make(**kw):
            args = dict(vpc_ip=VPC, br_ip=BR, isaac_ip=ISAAC, qnx_ip=QNX, go=go_msg(),
                        socks={"a": net.socket(VPC), "b": net.socket(BR),
                               "c": net.socket(VPC)}, log=self.notes.append)
            args.update(kw)
            return relay.Relay(**args)
        bad = [{"vpc_ip": "10.146.0"}, {"br_ip": "0.0.0.0"}, {"isaac_ip": QNX},
               {"isaac_ip": VPC}, {"qnx_ip": BR}, {"qnx_ip": "host"},
               {"ports": {"a": 70000}}, {"ports": {"guest_proposal": 0}},
               {"ports": {"isaac_control": True}}, {"ports": {"zz": 1}},
               {"socks": {"a": net.socket(VPC), "x": net.socket(VPC)}},
               {"socks": {"d": net.socket(VPC)}}, {"go": dict(go_msg(), n=2)},
               {"go": wire.control_ack("l1_test_1", 1)}, {"go": {"type": "GO"}},
               {"clock": 1.0}]
        for kw in bad:
            with self.assertRaises(ValueError, msg=kw):
                make(**kw)
        r = make()
        self.addCleanup(r.close)
        for timeout in (float("nan"), "1", None):
            with self.assertRaises(ValueError, msg=timeout):
                r.step(timeout)
        r.close()
        with self.assertRaises(RuntimeError):
            r.step(0.0)
        with self.assertRaises(RuntimeError):
            r.run(max_seconds=1.0)

    def test_vpc_and_br_may_be_equal_but_not_isaac_and_qnx(self):
        r = self.make()
        r.close()
        with self.assertRaises(ValueError):
            self.make(qnx_ip="192.0.2.10")


# ------------------------------------------------------------------------------- control role
class Runner:
    """The runner's side of GO / ACK / DONE on rig.runner_ctl, played from run()'s should_stop
    hook (one call per round of run()). ack_n: the GO number answered with ACK (None: never);
    done: (status, s after the ACK) or None; stop: (code, s after the ACK) for should_stop."""

    def __init__(self, rig, clock, ack_n=1, done=None, stop=None, done_without_ack=None,
                 signal_after_done=None):
        self.rig, self.clock = rig, clock
        self.ack_n, self.done, self.stop = ack_n, done, stop
        self.done_without_ack = done_without_ack
        self.signal_after_done = signal_after_done
        self.seen, self.go = [], None
        self.reply_to = None
        self.t_ack = None
        self.done_sent = False
        self.calls = 0
        rig.runner_ctl.setblocking(False)

    def _send(self, msg):
        self.rig.runner_ctl.sendto(wire.control_encode(msg), self.reply_to)
        # wait until the relay's socket C has it, so the next round sees it (macOS loopback
        # delivers asynchronously)
        select.select([self.rig.c], [], [], WAIT_S)

    def __call__(self):
        self.calls += 1
        if self.done_sent and self.signal_after_done is not None:
            return self.signal_after_done            # a signal in every round after the DONE
        while True:
            try:
                data, src = self.rig.runner_ctl.recvfrom(4096)
            except BlockingIOError:
                break
            m = wire.control_decode(data)
            self.seen.append(m["n"])
            self.go, self.reply_to = m, src
            if self.done_without_ack is not None and not self.done_sent:
                self.done_sent = True
                self._send(wire.control_done(m["batch"], self.done_without_ack, 0,
                                             len(m["scenarios"]), "refused"))
            elif self.ack_n is not None and m["n"] == self.ack_n and self.t_ack is None:
                self.t_ack = self.clock.t
                self._send(wire.control_ack(m["batch"], m["n"]))
        if self.t_ack is not None:
            since = self.clock.t - self.t_ack
            if self.done is not None and not self.done_sent and since >= self.done[1]:
                self.done_sent = True
                status = self.done[0]
                planned = len(self.go["scenarios"])
                self._send(wire.control_done(self.go["batch"], status,
                                             planned if status == "ok" else 0, planned))
            if self.stop is not None and since >= self.stop[1]:
                return self.stop[0]
        return None


@support.needs("rgisaac.control")
class ControlRoleTests(unittest.TestCase):
    def setUp(self):
        patcher = mock.patch.object(relay, "STEP_MAX_S", 0.0)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.clock = StepClock()

    def run_relay(self, runner_kw=None, **kw):
        self.rig = Rig(self, clock=self.clock)
        self.runner = Runner(self.rig, self.clock, **(runner_kw or {}))
        self.out = io.StringIO()
        kw.setdefault("max_seconds", 390.0)
        kw.setdefault("should_stop", self.runner)
        self.t0 = self.clock.t
        rc = self.rig.relay.run(out=self.out, **kw)
        return rc

    def lines(self):
        return self.out.getvalue().splitlines()

    def test_go_until_ack_then_done_ok_and_the_status_lines(self):
        rc = self.run_relay({"ack_n": 2, "done": ("ok", 3.0)})
        self.assertEqual(rc, wire.EXIT_OK)
        self.assertEqual(self.runner.seen, [1, 2])                   # GO resent until the ACK
        go = self.runner.go
        self.assertEqual(dict(go, n=1), go_msg())                    # identical but for n
        c = self.rig.relay.counters()
        self.assertEqual((c["ctl_go_tx"], c["ctl_ack_rx"], c["ctl_done_rx"]), (2, 1, 1))
        lines = self.lines()
        self.assertGreaterEqual(len(lines), 4)
        for line in lines:
            self.assertRegex(line, wire.RELAY_LINE_RE)
            self.assertIsNone(wire.STATUS_LINE_RE.match(line), line)
        self.assertRegex(lines[0], r"^t=1\.0 relay leg1 0/0 leg2 0/0 drop 0 ctl go$")
        self.assertTrue(any(line.endswith("ctl acked") for line in lines), lines)
        self.assertRegex(lines[-1], r" ctl done:ok exit 0 ok$")
        times = [float(wire.STATUS_T_RE.match(line).group(1)) for line in lines[:-1]]
        self.assertEqual(times, [float(i + 1) for i in range(len(times))])   # one per second

    def test_every_done_status_gives_its_exit_code(self):
        for status in wire.DONE_STATUSES:
            with self.subTest(status=status):
                if status == "bad-go":
                    rc = self.run_relay({"ack_n": None, "done_without_ack": status})
                else:
                    rc = self.run_relay({"done": (status, 0.5)})
                self.assertEqual(rc, wire.done_exit_code(status))
                self.assertRegex(self.lines()[-1], r" ctl done:%s exit %d " % (status, rc))

    def test_no_ack_gives_8_after_the_ack_timeout(self):
        rc = self.run_relay({"ack_n": None}, ack_timeout_s=5.0)
        self.assertEqual(rc, wire.EXIT_CONTROL_TIMEOUT)
        self.assertEqual(self.runner.seen[:5], [1, 2, 3, 4, 5])      # once a second
        self.assertLessEqual(len(self.runner.seen), 6)
        self.assertGreater(self.clock.t - self.t0, 5.0)
        self.assertLess(self.clock.t - self.t0, 5.2)
        self.assertRegex(self.lines()[-1], r" ctl go exit 8 control-timeout$")
        self.assertTrue(any("no ACK" in n for n in self.rig.notes), self.rig.notes)

    def test_the_backstop_counts_from_the_ack(self):
        """The runner ACKs only GO n = 3, about 2 s after the first GO, and never sends DONE.
        A backstop of 1 s counted from the first GO would end the relay before GO 3; counted
        from the ACK it ends a little more than 1 s after the ACK, with 8."""
        rc = self.run_relay({"ack_n": 3}, max_seconds=1.0)
        self.assertEqual(rc, wire.EXIT_CONTROL_TIMEOUT)
        self.assertEqual(self.runner.seen, [1, 2, 3])
        ack_time = self.rig.relay._ctl.ack_time
        self.assertGreater(ack_time - self.t0, 2.0)
        self.assertGreater(self.clock.t - ack_time, 1.0)
        self.assertLess(self.clock.t - ack_time, 1.2)
        self.assertRegex(self.lines()[-1], r" ctl acked exit 8 control-timeout$")
        self.assertTrue(any("no DONE" in n and "of the ACK" in n for n in self.rig.notes))

    def test_should_stop_gives_its_code(self):
        rc = self.run_relay({"stop": (143, 0.5)})
        self.assertEqual(rc, 143)
        self.assertRegex(self.lines()[-1], r" ctl acked exit 143 signal-15$")

    def test_a_done_wins_over_a_signal_in_the_same_round(self):
        """The round after the DONE was read, should_stop would return 130 as well: the DONE
        decides (and should_stop is not even asked)."""
        rc = self.run_relay({"done": ("no-rgm1", 0.5), "signal_after_done": 130})
        self.assertEqual(rc, wire.EXIT_NO_RGM1)
        self.assertRegex(self.lines()[-1], r" ctl done:no-rgm1 exit 7 no-rgm1$")

    def test_a_signal_before_the_done_is_read_wins(self):
        rc = self.run_relay({"done": ("ok", 0.5), "stop": (130, 0.5)})
        self.assertEqual(rc, 130)

    def test_traffic_is_relayed_while_the_controller_waits(self):
        def hook():
            code = runner()
            if runner.t_ack is not None and not sent:
                sent.append(1)
                self.rig.runner_prop.sendto(b"P" * 64, self.rig.a.addr)
                select.select([self.rig.a], [], [], WAIT_S)     # queued for the next round
            return code
        sent = []
        self.rig = Rig(self, clock=self.clock)
        runner = Runner(self.rig, self.clock, done=("ok", 1.0))
        rc = self.rig.relay.run(max_seconds=10.0, out=io.StringIO(), should_stop=hook)
        self.assertEqual(rc, 0)
        self.assertEqual(self.rig.guest.recv_n(1), [(b"P" * 64, self.rig.b.addr)])

    def test_a_broken_stdout_is_noted_once(self):
        class Broken:
            def write(self, _s):
                raise BrokenPipeError(errno.EPIPE, "Broken pipe")

            def flush(self):
                pass
        self.rig = Rig(self, clock=self.clock)
        runner = Runner(self.rig, self.clock, done=("ok", 3.0))
        rc = self.rig.relay.run(max_seconds=10.0, out=Broken(), should_stop=runner)
        self.assertEqual(rc, 0)
        self.assertEqual(len([n for n in self.rig.notes if "status lines" in n]), 1)

    def test_run_argument_errors(self):
        self.rig = Rig(self, clock=self.clock)
        r = self.rig.relay
        for kw in ({"max_seconds": 0.0}, {"max_seconds": float("inf")}, {"max_seconds": True},
                   {"max_seconds": "1"}, {"max_seconds": 1.0, "ack_timeout_s": -1.0},
                   {"max_seconds": 1.0, "status_every_s": 0}):
            with self.assertRaises(ValueError, msg=kw):
                r.run(out=io.StringIO(), **kw)
        with self.assertRaises(TypeError):
            r.run(max_seconds=1.0, out=io.StringIO(), should_stop=lambda: "stop")
        with self.assertRaises(RuntimeError):                       # run() only once
            r.run(max_seconds=1.0, out=io.StringIO())

    def test_counter_keys(self):
        self.rig = Rig(self)
        keys = list(self.rig.relay.counters())
        self.assertEqual(keys[:len(relay.RELAY_COUNTERS)], list(relay.RELAY_COUNTERS))
        self.assertEqual(keys[len(relay.RELAY_COUNTERS):],
                         ["ctl_go_tx", "ctl_ack_rx", "ctl_done_rx", "ctl_done_dup",
                          "ctl_drop_src", "ctl_invalid", "ctl_send_errors"])


# ------------------------------------------------------------------------------- the entry script
RELAY_ARGS = ["--vpc-ip", VPC, "--br-ip", BR, "--isaac-ip", ISAAC, "--qnx-ip", QNX,
              "--go", "l1_entry_1", "--scenarios", "none", "--duration", "0.5",
              "--status-every-s", "0.2", "--ack-timeout-s", "60", "--max-seconds", "60"]

# The relay in a subprocess, on FakeNet sockets: argv = tests dir, the parent's control port,
# then the relay's command line. relay.Relay is wrapped so the relay's sockets are FakeNet
# sockets and its control peer is the parent's socket (standing for ISAAC:<port>).
DRIVER = r'''
import sys
sys.path.insert(0, sys.argv[1])
import support  # noqa: F401
import test_relay as T
import rg_udp_relay
from rgisaac import relay

ctl_port = int(sys.argv[2])
net = T.FakeNet()
net.alias(ctl_port, T.ISAAC)
RealRelay = relay.Relay


def factory(**kw):
    socks = {"a": net.socket(kw["vpc_ip"]), "b": net.socket(kw["br_ip"]),
             "c": net.socket(kw["vpc_ip"])}
    return RealRelay(ports={"isaac_control": ctl_port}, socks=socks, **kw)


relay.Relay = factory
sys.exit(rg_udp_relay.main(sys.argv[3:]))
'''


def clean_env():
    env = {k: v for k, v in os.environ.items() if not k.startswith("RG_")}
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    return env


@support.needs("rgisaac.control")
class EntryProcessTests(unittest.TestCase):
    """rg_udp_relay.main in a subprocess with real signals; this process is the runner."""

    def start(self, tmp, extra=()):
        self.ctl = support.bound_udp_socket(timeout=30.0)
        self.addCleanup(self.ctl.close)
        self.pid_file = os.path.join(tmp, "relay.pid")
        args = RELAY_ARGS + ["--pid-file", self.pid_file] + list(extra)
        self.proc = proc = subprocess.Popen(
            [support.PYTHON, "-c", DRIVER, support.TESTS_DIR, str(self.ctl.getsockname()[1])]
            + args, cwd=support.ROOT, env=clean_env(), stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, universal_newlines=True)
        self.addCleanup(self.reap, proc)

    @staticmethod
    def reap(proc):
        """Never leave the child behind (a failed test), and close its pipes."""
        if proc.poll() is None:
            proc.kill()
            try:
                proc.communicate(timeout=30)
            except (subprocess.TimeoutExpired, ValueError, OSError):
                pass
        for f in (proc.stdout, proc.stderr):
            if f is not None and not f.closed:
                f.close()

    def first_go(self):
        data, src = self.ctl.recvfrom(4096)
        m = wire.control_decode(data)
        self.assertEqual((m["type"], m["batch"], m["n"]), ("GO", "l1_entry_1", 1))
        return m, src

    def finish(self):
        out, err = self.proc.communicate(timeout=30)
        return self.proc.returncode, out, err

    def test_signals_end_it_with_128_plus_n(self):
        for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
            with self.subTest(signal=sig.name), support.temp_dir() as tmp:
                self.start(tmp)
                _m, src = self.first_go()
                with open(self.pid_file) as f:
                    self.assertEqual(f.read(), "%d\n" % self.proc.pid)
                self.ctl.sendto(wire.control_encode(wire.control_ack("l1_entry_1", 1)), src)
                time.sleep(0.3)
                self.proc.send_signal(sig)
                rc, out, err = self.finish()
                self.assertEqual(rc, 128 + sig, err)
                last = out.splitlines()[-1]
                self.assertRegex(last, wire.RELAY_LINE_RE)
                # wire.exit_name: 130 is "interrupted", 129 and 143 "signal-1" and "signal-15"
                code = 128 + sig
                self.assertTrue(last.endswith("exit %d %s" % (code, wire.exit_name(code))), last)
                self.assertFalse(os.path.exists(self.pid_file))
                self.assertIn("relay: counters leg1_rx=0", err)
                for line in out.splitlines():
                    self.assertRegex(line, wire.RELAY_LINE_RE)

    def test_done_ends_it_with_the_status_code(self):
        for status in ("ok", "no-rgm1"):
            with self.subTest(status=status), support.temp_dir() as tmp:
                self.start(tmp)
                _m, src = self.first_go()
                self.ctl.sendto(wire.control_encode(wire.control_ack("l1_entry_1", 1)), src)
                done = wire.control_done("l1_entry_1", status, 1 if status == "ok" else 0, 1)
                for _ in range(wire.DONE_REPEAT):
                    self.ctl.sendto(wire.control_encode(done), src)
                rc, out, err = self.finish()
                self.assertEqual(rc, wire.done_exit_code(status), err)
                self.assertTrue(out.splitlines()[-1].endswith(
                    "ctl done:%s exit %d %s" % (status, rc, wire.exit_name(rc))), out)
                self.assertFalse(os.path.exists(self.pid_file))
                self.assertIn("relay: DONE %s of l1_entry_1" % status, err)

    def test_an_existing_pid_file_is_exit_9_and_no_go(self):
        with support.temp_dir() as tmp:
            with open(os.path.join(tmp, "relay.pid"), "w") as f:
                f.write("1\n")
            self.start(tmp)
            rc, _out, err = self.finish()
            self.assertEqual(rc, wire.EXIT_SETUP, err)
            self.assertIn("cannot create the pid file", err)
            self.ctl.settimeout(0.2)
            with self.assertRaises(socket.timeout):
                self.ctl.recvfrom(4096)
            with open(os.path.join(tmp, "relay.pid")) as f:
                self.assertEqual(f.read(), "1\n")                     # not ours: left alone


@support.needs("rgisaac.control")
class EntryInProcessTests(unittest.TestCase):
    """main() in this process for the paths that end before any GO."""

    def setUp(self):
        self.err = io.StringIO()
        self.out = io.StringIO()

    def main(self, argv):
        before = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        with contextlib.redirect_stderr(self.err), contextlib.redirect_stdout(self.out):
            rc = rg_udp_relay.main(argv)
        after = {s: signal.getsignal(s) for s in before}
        self.assertEqual(after, before)                              # handlers restored
        return rc

    def test_help_and_usage_errors(self):
        self.assertEqual(self.main(["--help"]), 0)
        self.assertIn("rg_udp_relay.py", self.out.getvalue())
        self.assertEqual(self.main(RELAY_ARGS + ["--go", "bad id"]), wire.EXIT_USAGE)
        self.assertEqual(self.main(RELAY_ARGS + ["--qnx-ip", VPC]), wire.EXIT_USAGE)
        self.assertEqual(self.main(RELAY_ARGS + ["--duration", "45.04"]), wire.EXIT_USAGE)

    def test_a_bind_conflict_is_exit_9(self):
        blocker = support.bound_udp_socket()
        self.addCleanup(blocker.close)
        real = relay.Relay

        def factory(**kw):
            kw.update(vpc_ip="127.0.0.1", br_ip="127.0.0.1", isaac_ip="192.0.2.10",
                      qnx_ip="192.0.2.20",
                      ports={"a": blocker.getsockname()[1], "b": 0, "c": 0})
            return real(**kw)
        with mock.patch.object(relay, "Relay", factory):
            self.assertEqual(self.main(RELAY_ARGS), wire.EXIT_SETUP)
        self.assertIn("cannot bind socket A", self.err.getvalue())

    def test_a_signal_during_the_setup_ends_it_before_the_go(self):
        net = FakeNet()
        self.addCleanup(net.close)
        real = relay.Relay
        ctl = net.socket(ISAAC)
        made = []

        def factory(**kw):
            socks = {"a": net.socket(kw["vpc_ip"]), "b": net.socket(kw["br_ip"]),
                     "c": net.socket(kw["vpc_ip"])}
            r = real(ports={"isaac_control": ctl.port}, socks=socks, **kw)
            made.append(r)
            handler = signal.getsignal(signal.SIGTERM)               # main()'s handler
            handler(signal.SIGTERM, None)                            # as if SIGTERM came now
            return r
        with mock.patch.object(relay, "Relay", factory):
            self.assertEqual(self.main(RELAY_ARGS), 128 + signal.SIGTERM)
        self.assertIn("signal 15 during the setup", self.err.getvalue())
        self.assertEqual(made[0].addresses(), {})                    # closed
        self.assertEqual(made[0].counters()["ctl_go_tx"], 0)         # no GO went out


if __name__ == "__main__":
    unittest.main()
