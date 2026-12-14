#!/usr/bin/env python3
"""Mock QNX safety domain: UDP server using the pure-Python reference monitor.

Receives proposals (and the sim's range feed) on UDP 47800, replies decisions to
<sender ip>:47801.  Lets the whole demo run on one box without QNX.
"""
import argparse
import collections
import os
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rg_bridge as rg  # noqa: E402


class MockQnx:
    def __init__(self, spec=None, bind="0.0.0.0", proposal_port=rg.PORT_PROPOSAL,
                 decision_port=rg.PORT_DECISION, sensor_timeout_s=0.5, link_key=None):
        """link_key: sign every decision with the link tag, as rg_guardd --decision-keyfile does."""
        self.spec = spec or rg.default_spec()
        self.signer = None
        if link_key:
            import rg_linkauth
            self.signer = rg_linkauth.LinkSigner(link_key)
        self.decision_port = decision_port
        self.sensor_timeout_s = sensor_timeout_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind, proposal_port))
        self.sock.settimeout(0.1)
        self.range_m = None
        self.range_wall = 0.0
        self.stats = collections.Counter()
        self._stop = threading.Event()
        self._thread = None

    def current_range(self):
        if self.range_m is None or time.monotonic() - self.range_wall > self.sensor_timeout_s:
            return None            # no/old sensor data -> SENSOR_INVALID -> STOP
        return self.range_m

    def handle(self, data, addr):
        if rg.is_range_packet(data):
            try:
                _, _, r = rg.unpack_range(data)
            except rg.BridgeError:
                return
            self.range_m, self.range_wall = r, time.monotonic()
            return
        # 'now' on the senders' clock (rg.mono_ns(): CLOCK_MONOTONIC, shared by every process)
        d = rg.reference_decide(data, self.current_range(), rg.mono_ns(), self.spec)
        self.stats[(d.name, d.reason_name)] += 1
        out = rg.pack_decision(d)
        if self.signer is not None:
            out = self.signer.sign(out)
        self.sock.sendto(out, (addr[0], self.decision_port))

    def serve_forever(self):
        while not self._stop.is_set():
            try:
                data, addr = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break
            self.handle(data, addr)

    def start(self):
        self._thread = threading.Thread(target=self.serve_forever, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        self.sock.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--proposal-port", type=int, default=rg.PORT_PROPOSAL)
    ap.add_argument("--decision-port", type=int, default=rg.PORT_DECISION)
    ap.add_argument("--spec", default=None)
    ap.add_argument("-v", "--verbose", action="store_true", help="log lying-certificate events")
    a = ap.parse_args()
    import logging
    logging.basicConfig(level=logging.WARNING if a.verbose else logging.ERROR)
    m = MockQnx(rg.load_spec(a.spec), a.bind, a.proposal_port, a.decision_port)
    print("mock QNX listening on %s:%d, replying to :%d" % (a.bind, a.proposal_port, a.decision_port))
    try:
        m.serve_forever()
    except KeyboardInterrupt:
        pass
    for (dec, reason), n in sorted(m.stats.items()):
        print("%-7s %-18s %d" % (dec, reason, n))


if __name__ == "__main__":
    main()
