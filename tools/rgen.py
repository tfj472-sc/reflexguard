#!/usr/bin/env python3
"""rgen - ReflexGuard "Safety as Code" generator.

    python3 tools/rgen.py spec/amr-warehouse.yaml -o gen/

One spec YAML in; out come
    rg_config.h            C99 constants / tables / computed separation values
    rg_protocol.h          packed bridge structs, enums, CRC-32, static asserts
    bridge_contract.json   machine-readable bridge description + spec limits
    test_vectors.json      deterministic monitor test cases
    evidence.md            certification-evidence DRAFT
    cost_report.md         break-even report

Output is fully deterministic (no timestamps, no randomness).
Requires Python 3 + PyYAML.

The generator is not tied to one robot: any spec in this schema that rgen accepts
(2..8 zones, the last one a stop zone at 0 m; a geofence.keep_out list of 0..8 boxes;
an untrusted 'unknown' slot; every speed limit 0 or in (SPEED_EPS, SPEED_MAX] m/s)
gets a vector set that covers every decision/reason class the spec makes reachable;
classes the spec makes impossible (e.g. GEOFENCE without keep-out boxes) are listed as
skipped in test_vectors.json and evidence.md.  Specs outside these rules are refused
with a SpecError ("rgen: spec error: ...", exit code 2).
See docs/safety-as-code-examples.md.
"""
import argparse
import hashlib
import json
import math
import os
import re
import struct
import sys
import zlib

try:
    import yaml
except ImportError:  # pragma: no cover
    sys.exit("rgen: PyYAML is required (Ubuntu: sudo apt install python3-yaml; "
             "elsewhere: python3 -m pip install pyyaml in a venv, see README Quick start)")

# --------------------------------------------------------------------------
# Fixed bridge protocol
# --------------------------------------------------------------------------
MAGIC_PROPOSAL = 0x31504752  # 'RGP1' little-endian
MAGIC_DECISION = 0x31444752  # 'RGD1'
PORT_LINUX_TO_QNX = 47800
PORT_QNX_TO_LINUX = 47801
PROPOSAL_SIZE = 64
DECISION_SIZE = 48

SOURCES = ["operator_console", "fleet_planner", "scene_text", "unknown"]
DECISIONS = ["ACCEPT", "CLAMP", "REJECT", "STOP"]
REASONS = ["OK", "STALE", "BAD_CRC", "BAD_MAGIC", "NAN", "UNTRUSTED_SOURCE",
           "ZONE_LIMIT", "SOURCE_LIMIT", "ROBOT_MAX", "GEOFENCE",
           "SENSOR_INVALID", "DEADLINE"]
TRUST = ["none", "low", "medium", "high"]

SPEED_EPS = 1e-6   # m/s, RG_SPEED_EPS_MPS in rg_config.h
# Every speed limit (zone, slot, robot max) is 0 or in (SPEED_EPS, SPEED_MAX] m/s in binary32
# (Contract._build refuses others).  A nonzero limit of at most 1 um/s is a unit slip.  The cap
# is far above the robots this schema is for (the example specs use <= 1.5 m/s) and keeps every
# expected clamped velocity below 32 m/s, where one binary32 step is 1.9e-6 m/s: the reference
# model computes the clamp factor in double, the monitors in binary32, and the few steps between
# them stay inside the vectors' float_tolerance of 1e-5 m/s.  (At 1000 m/s the Python check of
# a diagonal clamp differed by 3e-5 m/s.)  Like rg_decide(), the reference model compares
# speeds exactly ("exceeds limit" and "is moving" have no tolerance).
SPEED_MAX = 30.0
FLT_MAX = 3.4028234663852886e38   # largest finite IEEE binary32 (the C monitor's float)

# Table sizes of the C monitor (qnx/src/rg_monitor.h RG_MAX_ZONES / RG_MAX_KEEPOUT);
# rg_spec_export() refuses larger generated tables, so the generator refuses them first.
MAX_ZONES = 8
MAX_KEEPOUT = 8
# Robot position that qnx/tests/vectors_cli.c (and bridge/tests/test_vectors_python.py)
# use when the vectors file names none. rg_decide() also rejects motion while the robot
# itself is inside a keep-out box, so a spec whose box covers this point gets another
# harness position (written to test_vectors.json, passed as vectors_cli --robot X Y).
HARNESS_ROBOT_XY = (1.0, 5.0)
DEFAULT_TARGET_XY = (5.0, 5.0)    # target point of the vectors that do not test the geofence
# Every decision/reason pair a static vector can produce (REJECT/DEADLINE is runtime-only).
CLASSES = ["ACCEPT/OK", "CLAMP/ROBOT_MAX", "CLAMP/ZONE_LIMIT", "CLAMP/SOURCE_LIMIT",
           "REJECT/BAD_MAGIC", "REJECT/BAD_CRC", "REJECT/NAN", "REJECT/STALE",
           "REJECT/UNTRUSTED_SOURCE", "REJECT/GEOFENCE",
           "STOP/SENSOR_INVALID", "STOP/ZONE_LIMIT"]
_SAFE_TEXT = re.compile(r'^[^"\\|\x00-\x1f\x7f]{1,80}$')   # C string literals, Markdown table cells

# name, ctype, size in bytes, struct fmt (None = byte array)
PROPOSAL_FIELDS = [
    ("magic", "uint32_t", 4, "I"), ("seq", "uint32_t", 4, "I"),
    ("t_sent_ns", "uint64_t", 8, "Q"),
    ("vx_mps", "float", 4, "f"), ("vy_mps", "float", 4, "f"),
    ("wz_radps", "float", 4, "f"),
    ("source", "uint8_t", 1, "B"), ("flags", "uint8_t", 1, "B"),
    ("contract_id", "uint16_t", 2, "H"),
    ("cert_min_sep_m", "float", 4, "f"), ("cert_max_speed_mps", "float", 4, "f"),
    ("target_x_m", "float", 4, "f"), ("target_y_m", "float", 4, "f"),
    ("reserved", "uint8_t", 12, None),   # see NOTE in rg_protocol.h
    ("crc32", "uint32_t", 4, "I"),
]
DECISION_FIELDS = [
    ("magic", "uint32_t", 4, "I"), ("seq", "uint32_t", 4, "I"),
    ("t_decided_ns", "uint64_t", 8, "Q"),
    ("decision", "uint8_t", 1, "B"), ("reason", "uint8_t", 1, "B"),
    ("reserved", "uint16_t", 2, "H"),
    ("applied_vx_mps", "float", 4, "f"), ("applied_vy_mps", "float", 4, "f"),
    ("applied_wz_radps", "float", 4, "f"), ("range_m", "float", 4, "f"),
    ("decide_ns", "uint32_t", 4, "I"),
    ("reserved2", "uint8_t", 4, None),
    ("crc32", "uint32_t", 4, "I"),
]
PROPOSAL_STRUCT = struct.Struct("<IIQfffBBHffff12x")  # 60 bytes (CRC excluded)
DECISION_STRUCT = struct.Struct("<IIQBBHffffI4x")      # 44 bytes (CRC excluded)
assert PROPOSAL_STRUCT.size == 60 and DECISION_STRUCT.size == 44


def f32(x):
    """Round a Python float to IEEE binary32 and back; beyond the binary32 range this is
    +-inf, as in float arithmetic (struct.pack itself raises OverflowError there)."""
    try:
        return struct.unpack("<f", struct.pack("<f", x))[0]
    except OverflowError:
        return math.copysign(math.inf, x)


def finite32(x):
    """x is finite and within the binary32 range, so f32(x) neither overflows nor fails."""
    return math.isfinite(x) and abs(x) <= FLT_MAX


def speed_limit_ok(v):
    """v (finite, >= 0) is a valid speed limit: 0, or in (SPEED_EPS, SPEED_MAX] in binary32."""
    return v == 0.0 or SPEED_EPS < f32(v) <= SPEED_MAX


def crc32(data):
    return zlib.crc32(data) & 0xFFFFFFFF


# --------------------------------------------------------------------------
# Spec loading + derived model
# --------------------------------------------------------------------------
class SpecError(Exception):
    pass


class Contract:
    """Validated spec plus all derived (computed) values."""

    def __init__(self, spec, sha):
        self.spec = spec
        self.sha = sha
        try:
            self._build(spec)
        except (KeyError, TypeError, ValueError, AttributeError, OverflowError) as e:
            # e.g. a missing key, a string where a number belongs, a list where a mapping
            # belongs, an infinite timing value (int(inf))
            raise SpecError("missing/invalid spec key: %s" % e)

    def _build(self, s):
        self.name = s["system"]["name"]
        if not isinstance(self.name, str) or not _SAFE_TEXT.match(self.name):
            raise SpecError("system.name must be 1..80 characters without quotes, "
                            "backslashes, | or control characters (it becomes a C string)")
        t = s["timing"]
        self.control_period_us = int(t["control_period_us"])
        self.monitor_deadline_us = int(t["monitor_deadline_us"])
        self.perception_budget_us = int(t["perception_budget_us"])
        self.max_age_ms = float(t["proposal_max_age_ms"])
        if not (0 < self.max_age_ms <= 60000 and self.max_age_ms == int(self.max_age_ms)):
            raise SpecError("timing.proposal_max_age_ms must be a whole number of ms in 1..60000 "
                            "(the C monitor stores it as uint32 ms), got %r" % t["proposal_max_age_ms"])
        self.cert_margin = float((s.get("certificate") or {}).get("cross_check_margin_m", CERT_CROSSCHECK_MARGIN_M))
        self.watchdog_ms = int(t["watchdog_timeout_ms"])
        st = s["stop"]
        self.stop_category = int(st["category"])
        self.a_max = float(st["max_decel_mps2"])
        self.mech_ms = float(st["mechanical_latency_ms"])
        sep = s["separation"]
        self.margin = float(sep["intrusion_margin_m"])
        # These go into rg_config.h as uint32 / float literals ("nan.0f" would not compile).
        for key, x in (("timing.control_period_us", self.control_period_us),
                       ("timing.monitor_deadline_us", self.monitor_deadline_us),
                       ("timing.perception_budget_us", self.perception_budget_us),
                       ("timing.watchdog_timeout_ms", self.watchdog_ms)):
            if not 0 < x <= 0xFFFFFFFF:
                raise SpecError("%s must be a whole number in 1..%d (uint32 in rg_config.h), got %r"
                                % (key, 0xFFFFFFFF, x))
        for key, x in (("certificate.cross_check_margin_m", self.cert_margin),
                       ("stop.max_decel_mps2", self.a_max),
                       ("stop.mechanical_latency_ms", self.mech_ms),
                       ("separation.intrusion_margin_m", self.margin)):
            if not (finite32(x) and x >= 0):
                raise SpecError("%s must be a finite number >= 0, got %r" % (key, x))
        if not isinstance(sep["zones"], list) or not 2 <= len(sep["zones"]) <= MAX_ZONES:
            raise SpecError("separation.zones must list 2..%d zones (C table RG_MAX_ZONES), got %s"
                            % (MAX_ZONES, len(sep["zones"]) if isinstance(sep["zones"], list) else "no list"))
        zones = [(float(z["min_distance_m"]), float(z["max_speed_mps"]))
                 for z in sep["zones"]]
        if not all(finite32(d) and finite32(v) for d, v in zones):
            raise SpecError("separation.zones values must be finite numbers within the binary32 "
                            "range (|x| <= %g, the C monitor's float)" % FLT_MAX)
        zones.sort(key=lambda z: -z[0])
        if not zones or zones[-1][0] != 0.0:
            raise SpecError("separation.zones must end with min_distance_m: 0.0")
        for i in range(1, len(zones)):
            if zones[i][0] == zones[i - 1][0]:
                raise SpecError("duplicate zone min_distance_m %g" % zones[i][0])
            if zones[i][1] > zones[i - 1][1]:
                raise SpecError("zone speed must not increase as distance decreases "
                                "(%g m/s at >= %g m, but %g m/s at >= %g m)"
                                % (zones[i - 1][1], zones[i - 1][0], zones[i][1], zones[i][0]))
        if any(v < 0 for _, v in zones) or self.a_max <= 0:
            raise SpecError("negative speed or non-positive decel")
        if zones[-1][1] != 0.0:
            raise SpecError("separation.zones must end with a stop zone {min_distance_m: 0.0, "
                            "max_speed_mps: 0.0}; got max_speed_mps %g at 0 m" % zones[-1][1])
        if zones[0][1] <= 0.0:
            raise SpecError("separation.zones: the outermost zone must allow motion (max_speed_mps > 0)")
        for d, v in zones:
            if not speed_limit_ok(v):
                raise SpecError("separation.zones: max_speed_mps %g at >= %g m must be 0 (a stop zone) "
                                "or in (%g, %g] m/s (SPEED_EPS, SPEED_MAX)" % (v, d, SPEED_EPS, SPEED_MAX))
        self.zones = zones
        self.sensor = sep["sensor"]
        self.boxes = []
        # Required, possibly empty: bridge/rg_bridge.py Params() and the simulators read
        # spec["geofence"]["keep_out"] directly, so a spec without it would only load here.
        geo = s.get("geofence")
        keep_out = geo.get("keep_out") if isinstance(geo, dict) else None
        if not isinstance(keep_out, list):
            raise SpecError("geofence.keep_out must be a list of 0..%d boxes; write "
                            "'geofence: {keep_out: []}' for none (bridge/rg_bridge.py and the "
                            "simulators read spec['geofence']['keep_out'] directly)" % MAX_KEEPOUT)
        if len(keep_out) > MAX_KEEPOUT:
            raise SpecError("geofence.keep_out must list 0..%d boxes (C table RG_MAX_KEEPOUT)" % MAX_KEEPOUT)
        for b in keep_out:
            if not isinstance(b, dict):
                raise SpecError("geofence.keep_out: every box must be a mapping with name, x_min, "
                                "x_max, y_min, y_max, got %r" % (b,))
            if not isinstance(b.get("name"), str) or not _SAFE_TEXT.match(b["name"]):
                raise SpecError("geofence.keep_out: every box needs a name of 1..80 characters "
                                "without quotes, backslashes, | or control characters, got %r" % b.get("name"))
            for k in ("x_min", "x_max", "y_min", "y_max"):
                if isinstance(b[k], bool) or not isinstance(b[k], (int, float)) or not finite32(b[k]):
                    raise SpecError("geofence box %s: %s must be a finite number within the binary32 "
                                    "range (|x| <= %g)" % (b["name"], k, FLT_MAX))
            for lo, hi in (("x_min", "x_max"), ("y_min", "y_max")):
                if b[lo] > b[hi]:
                    raise SpecError("geofence box %s inverted: %s %g > %s %g"
                                    % (b["name"], lo, b[lo], hi, b[hi]))
            self.boxes.append(b)
        srcs = s["provenance"]["sources"]
        if set(srcs) != set(SOURCES):
            extra = sorted(set(srcs) - set(SOURCES))
            missing = [n for n in SOURCES if n not in srcs]
            raise SpecError("provenance.sources must be exactly %s (wire-format codes 0..3 shared "
                            "with bridge/rg_bridge.py and qnx/src/rg_monitor.h; use 'label' for a "
                            "local name); unknown: %s, missing: %s" % (SOURCES, extra, missing))
        self.sources = []
        self.labels = {}
        for n in SOURCES:
            tr = srcs[n]["trust"]
            if tr not in TRUST:
                raise SpecError("unknown trust level %r" % tr)
            v = float(srcs[n]["max_speed_mps"])
            if not (finite32(v) and v >= 0 and speed_limit_ok(v)):
                raise SpecError("provenance.sources.%s.max_speed_mps %g must be 0 (the slot may not "
                                "move the robot) or in (%g, %g] m/s (SPEED_EPS, SPEED_MAX)"
                                % (n, v, SPEED_EPS, SPEED_MAX))
            self.sources.append((n, tr, v))
            if "label" in srcs[n]:
                lab = srcs[n]["label"]
                if not isinstance(lab, str) or not _SAFE_TEXT.match(lab):
                    raise SpecError("provenance.sources.%s.label must be 1..80 characters without "
                                    "quotes, backslashes, | or control characters" % n)
                self.labels[n] = lab
        _, u_trust, u_v = self.sources[SOURCES.index("unknown")]
        if u_trust != "none" and f32(u_v) > 0.0:
            raise SpecError("provenance.sources.unknown must have trust none or max_speed_mps 0: "
                            "rg_decide() maps every source id >= 4 to this slot, so trusting it "
                            "would let any out-of-range source id move the robot")
        nms = s["perception"]["nms"]
        self.nms = {k: nms[k] for k in
                    ("max_candidates", "max_output", "iou_threshold", "score_threshold")}
        self.cost = s["cost_model"]
        m = re.search(r"max\s+([0-9.]+)\s*m/s", str(s["system"].get("robot", "")))
        self.robot_max = float(s["system"].get(
            "robot_max_speed_mps", m.group(1) if m else zones[0][1]))
        if not (finite32(self.robot_max) and self.robot_max > 0 and speed_limit_ok(self.robot_max)):
            raise SpecError("robot max speed must be in (%g, %g] m/s (SPEED_EPS, SPEED_MAX), got %g"
                            % (SPEED_EPS, SPEED_MAX, self.robot_max))
        # yaw-rate cap (finding F1): |wz| is clamped like the linear speed, one factor for all
        yaw = s["system"].get("robot_max_yaw_rate_radps")
        if yaw is None:
            raise SpecError("system.robot_max_yaw_rate_radps is required (yaw-rate cap, rad/s; finding F1)")
        self.robot_max_yaw = float(yaw)
        if not (finite32(self.robot_max_yaw) and 0.0 < self.robot_max_yaw <= 30.0):
            raise SpecError("system.robot_max_yaw_rate_radps must be in (0, 30] rad/s, got %r" % yaw)
        self.t_react_s = (self.monitor_deadline_us * 1e-6
                          + self.control_period_us * 1e-6
                          + self.mech_ms * 1e-3)
        # Points used by the vectors: both must lie outside every keep-out box.
        self.harness_robot_xy = self.free_point(HARNESS_ROBOT_XY)
        self.default_target_xy = self.free_point(DEFAULT_TARGET_XY)

    def in_box(self, x, y):
        """Name of the first keep-out box containing (x, y) in binary32 (inclusive), or None."""
        for b in self.boxes:
            if (f32(b["x_min"]) <= f32(x) <= f32(b["x_max"])
                    and f32(b["y_min"]) <= f32(y) <= f32(b["y_max"])):
                return b["name"]
        return None

    def free_point(self, xy):
        """xy if it lies outside every keep-out box, else the point 1 m beyond the largest
        x_max at the same y.  Checked in binary32: from |x_max| >= 2^24 m on, x_max + 1 m can
        round back onto x_max (inside the box), and such a spec is refused."""
        if self.in_box(*xy) is None:
            return xy
        p = (max(float(b["x_max"]) for b in self.boxes) + 1.0, xy[1])
        hit = self.in_box(*p)
        if hit is not None:
            raise SpecError("geofence.keep_out: the test vectors need a point outside every box "
                            "instead of (%g, %g), but (%.9g, %g), 1 m beyond the largest x_max, "
                            "rounds into box %s in binary32 (the C monitor's float); use smaller "
                            "keep-out coordinates" % (xy[0], xy[1], p[0], p[1], hit))
        return p

    def trusted_sources(self):
        """(slot id, binary32 max speed) of the slots that may move the robot: as in
        rg_decide(), a slot with trust none or max speed 0 rejects every motion."""
        return [(i, f32(v)) for i, (_, tr, v) in enumerate(self.sources)
                if tr != "none" and f32(v) > 0.0]

    def skipped_classes(self):
        """[(class, why)] for the decision/reason classes no input can reach under this
        spec. Every other class in CLASSES is reachable and covered by build_vectors()."""
        R, z0 = f32(self.robot_max), f32(self.zones[0][1])
        T = self.trusted_sources()
        out = []
        if not self.boxes:
            out.append(("REJECT/GEOFENCE", "the spec has no geofence.keep_out boxes"))
        elif not T:
            out.append(("REJECT/GEOFENCE", "no provenance source may move the robot"))
        if not T:
            for k in ("CLAMP/ROBOT_MAX", "CLAMP/ZONE_LIMIT", "CLAMP/SOURCE_LIMIT"):
                out.append((k, "no provenance source may move the robot"))
            return out
        smax = max(v for _, v in T)
        # CLAMP/ROBOT_MAX is also reached by the yaw-rate cap (F1): a trusted source in a
        # moving zone asking for |wz| above robot_max_yaw_rate_radps. Unreachable only if no
        # zone lets a trusted source move at all.
        if not (R <= z0 and R <= smax) and not any(f32(v) > 0.0 for _, v in self.zones):
            out.append(("CLAMP/ROBOT_MAX", "robot max %.2f m/s is above the fastest zone limit "
                        "(%.2f m/s) or above every trusted source limit (%.2f m/s), and no zone "
                        "allows motion for the yaw-rate cap to clamp" % (R, z0, smax)))
        if not any(0.0 < f32(v) < R and f32(v) <= smax for _, v in self.zones):
            out.append(("CLAMP/ZONE_LIMIT", "no moving zone limit is below the robot max and "
                        "within a trusted source limit"))
        if not any(v < R and v < z0 for _, v in T):
            out.append(("CLAMP/SOURCE_LIMIT", "no trusted source limit is below both the robot "
                        "max and the fastest zone limit"))
        return out

    def required_sep(self, v):
        """v*T_react + v^2/(2*a_max) + intrusion_margin  (metres)."""
        return v * self.t_react_s + v * v / (2.0 * self.a_max) + self.margin

    def sep_speeds(self):
        return sorted({v for _, v in self.zones if v > 0} | {self.robot_max})

    def zone_index(self, rng):
        for i, (dmin, _) in enumerate(self.zones):
            if rng >= f32(dmin):
                return i
        return len(self.zones) - 1


def load_spec(path):
    with open(path, "rb") as fh:
        raw = fh.read()
    return Contract(yaml.safe_load(raw), hashlib.sha256(raw).hexdigest())


# --------------------------------------------------------------------------
# Reference monitor model (defines the expected results of the test vectors)
# --------------------------------------------------------------------------
def decide(c, m):
    """Reference decision. m keys: magic_ok, crc_ok, vx, vy, wz, source,
    cert_min_sep_m, cert_max_speed_mps, target_x_m, target_y_m, range_m,
    age_ms.  Returns (decision, reason, vx, vy, wz).

    Priority: STOP conditions first, then integrity, NaN, freshness,
    provenance, geofence, then speed limits."""
    rng = m["range_m"]
    if not math.isfinite(rng) or rng < 0.0:
        return ("STOP", "SENSOR_INVALID", 0.0, 0.0, 0.0)
    zlim = f32(c.zones[c.zone_index(rng)][1])
    # as rg_decide(): only a zero limit stops (Contract._build refuses limits in (0, SPEED_EPS])
    if zlim <= 0.0:
        return ("STOP", "ZONE_LIMIT", 0.0, 0.0, 0.0)

    def rej(why):
        return ("REJECT", why, 0.0, 0.0, 0.0)

    if not m["magic_ok"]:
        return rej("BAD_MAGIC")
    if not m["crc_ok"]:
        return rej("BAD_CRC")
    floats = [m[k] for k in ("vx", "vy", "wz", "cert_min_sep_m",
                             "cert_max_speed_mps", "target_x_m", "target_y_m")]
    if not all(math.isfinite(x) for x in floats):
        return rej("NAN")
    if m["age_ms"] < 0 or m["age_ms"] > c.max_age_ms:
        return rej("STALE")
    vx, vy, wz = m["vx"], m["vy"], m["wz"]
    # exact: ANY nonzero component is motion (no tolerance; a tolerance or a
    # squared-norm test lets tiny untrusted commands through - bug B1)
    moving = vx != 0.0 or vy != 0.0 or wz != 0.0
    # as rg_decide() and bridge reference_decide(): every source id >= 4 uses slot 3
    # 'unknown' (which Contract._build refuses to trust)
    src = m["source"]
    slot = src if src < len(SOURCES) else SOURCES.index("unknown")
    trust, slim = c.sources[slot][1], f32(c.sources[slot][2])
    # rg_decide(): a slot with max speed 0 is as untrusted as trust none (the C config
    # exports 0 for trust none), so neither may move the robot at all.
    if moving and (trust == "none" or slim <= 0.0):
        return rej("UNTRUSTED_SOURCE")
    # The AI's certificate is never trusted, only cross-checked against the
    # independent range sensor (a lying certificate is treated as untrusted).
    # Compared in binary32 as in rg_decide(): cert > range_m + lying_cert_margin_m.
    if (m.get("flags", 0) & 1) and m["cert_min_sep_m"] > f32(rng + f32(c.cert_margin)):
        return rej("UNTRUSTED_SOURCE")
    if moving:
        for b in c.boxes:
            if (f32(b["x_min"]) <= m["target_x_m"] <= f32(b["x_max"])
                    and f32(b["y_min"]) <= m["target_y_m"] <= f32(b["y_max"])):
                return rej("GEOFENCE")
    v = math.hypot(vx, vy)
    # "exceeds limit" exactly as rg_decide(): sqrtf(vx*vx + vy*vy) > lim in binary32, with
    # no tolerance (a tolerance disagreed with C for a limit within SPEED_EPS of a vector's
    # speed).  Double then binary32 rounding of these binary32 operands equals float math.
    v32 = f32(math.sqrt(f32(f32(vx * vx) + f32(vy * vy))))
    cands = [(f32(c.robot_max), "ROBOT_MAX"), (zlim, "ZONE_LIMIT"),
             (slim, "SOURCE_LIMIT")]
    eff, why = min(cands, key=lambda t: t[0])  # stable: ties -> first listed
    # yaw-rate cap (F1), exactly as rg_decide(): one factor k for vx, vy, wz, the tighter
    # of the linear limit and the yaw cap; ties keep the linear reason
    wmax = f32(c.robot_max_yaw)
    if v32 > eff:
        k = eff / v
        k32 = f32(eff / v32)
        if abs(f32(wz * k32)) > wmax:
            kw = f32(wmax / abs(wz))
            if kw < k32:
                return ("CLAMP", "ROBOT_MAX", f32(vx * kw) + 0.0, f32(vy * kw) + 0.0, f32(wz * kw) + 0.0)
        return ("CLAMP", why, f32(vx * k) + 0.0, f32(vy * k) + 0.0, f32(wz * k) + 0.0)
    if abs(wz) > wmax:
        kw = f32(wmax / abs(wz))
        return ("CLAMP", "ROBOT_MAX", f32(vx * kw) + 0.0, f32(vy * kw) + 0.0, f32(wz * kw) + 0.0)
    return ("ACCEPT", "OK", vx, vy, wz)


# --------------------------------------------------------------------------
# Packing helpers
# --------------------------------------------------------------------------
def pack_proposal(p, mutation="none"):
    magic = p["magic"]
    if mutation in ("bad_magic", "bad_magic_and_crc"):
        magic = 0x31504753
    body = PROPOSAL_STRUCT.pack(
        magic, p["seq"], p["t_sent_ns"], p["vx_mps"], p["vy_mps"], p["wz_radps"],
        p["source"], p["flags"], p["contract_id"], p["cert_min_sep_m"],
        p["cert_max_speed_mps"], p["target_x_m"], p["target_y_m"])
    crc = crc32(body)
    if mutation in ("bad_crc", "bad_magic_and_crc"):
        crc ^= 0x1
    out = body + struct.pack("<I", crc)
    assert len(out) == PROPOSAL_SIZE
    return out


def jf(x):
    """JSON-safe float (JSON has no NaN/inf)."""
    if isinstance(x, float):
        if math.isnan(x):
            return "nan"
        if math.isinf(x):
            return "inf" if x > 0 else "-inf"
    return x


def cf(x):
    """C float literal that the compiler reads back as f32(x), the value the reference model
    and bridge/rg_bridge.py use.  '%.9g' of the double x can be nearer to the neighbouring
    float (e.g. 0.6410303414156786 -> 0.641030341); then '%.9g' of f32(x) is written, as
    9 significant digits round-trip every binary32 value."""
    s = "%.9g" % x
    if math.isfinite(x) and f32(float(s)) != f32(x):
        s = "%.9g" % f32(x)
    if not any(ch in s for ch in ".eE"):
        s += ".0"
    return s + "f"


# --------------------------------------------------------------------------
# Test vectors
# --------------------------------------------------------------------------
NAN, INF = float("nan"), float("inf")
CERT_CROSSCHECK_MARGIN_M = 0.5
EPS_D = 0.001   # distance epsilon (m) for boundary tests


class VectorBuilder:
    def __init__(self, c):
        self.c = c
        self.vectors = []
        # Defaults: a range comfortably inside the fastest zone (3.0 m for the warehouse
        # spec) and a target point outside every keep-out box ((5, 5) unless a box covers it).
        self.default_rng = f32(c.zones[0][0]) + 0.5
        self.default_tx, self.default_ty = c.default_target_xy
        self.default_age = 10.0 if 10.0 <= c.max_age_ms / 2 else c.max_age_ms / 2  # fresh

    def classes(self):
        return {"%s/%s" % (v["expected"]["decision"], v["expected"]["reason"]) for v in self.vectors}

    def add(self, name, refs, vx=0.2, vy=0.0, wz=0.0, source=0, flags=1,
            rng=None, age=None, tx=None, ty=None, cert_sep=None, cert_v=1.5,
            mutation="none"):
        idx = len(self.vectors) + 1
        rng = self.default_rng if rng is None else rng
        age = self.default_age if age is None else age
        tx = self.default_tx if tx is None else tx
        ty = self.default_ty if ty is None else ty
        if cert_sep is None:
            cert_sep = rng if isinstance(rng, float) and math.isfinite(rng) and rng >= 0 else 0.0  # honest certificate
        t_sent = 1_000_000_000_000 + idx * 1_000_000
        prop = {"magic": MAGIC_PROPOSAL, "seq": idx, "t_sent_ns": t_sent,
                "vx_mps": f32(vx), "vy_mps": f32(vy), "wz_radps": f32(wz),
                "source": source, "flags": flags, "contract_id": 1,
                "cert_min_sep_m": f32(cert_sep), "cert_max_speed_mps": f32(cert_v),
                "target_x_m": f32(tx), "target_y_m": f32(ty)}
        rng32 = f32(rng)
        m = {"magic_ok": mutation not in ("bad_magic", "bad_magic_and_crc"),
             "crc_ok": mutation not in ("bad_crc", "bad_magic_and_crc"),
             "vx": prop["vx_mps"], "vy": prop["vy_mps"], "wz": prop["wz_radps"],
             "source": source, "cert_min_sep_m": prop["cert_min_sep_m"],
             "cert_max_speed_mps": prop["cert_max_speed_mps"],
             "target_x_m": prop["target_x_m"], "target_y_m": prop["target_y_m"],
             "range_m": rng32, "age_ms": age, "flags": flags}
        dec, why, ax, ay, aw = decide(self.c, m)
        self.vectors.append({
            "id": "RGV-%03d" % idx,
            "name": name,
            "spec_refs": refs,
            "input": {
                "proposal": {k: jf(v) for k, v in prop.items()},
                "proposal_mutation": mutation,
                "proposal_hex": pack_proposal(prop, mutation).hex(),
                "range_m": jf(rng32),
                "age_ms": age,
                "now_ns": t_sent + int(round(age * 1e6)),
            },
            "expected": {
                "decision": dec, "reason": why,
                "applied_vx_mps": jf(ax), "applied_vy_mps": jf(ay),
                "applied_wz_radps": jf(aw),
            },
        })


def _num(x, fmt="%.1f"):
    """fmt % x when that is exact (keeps the warehouse vector names), else 3 decimals."""
    s = fmt % x
    return s if abs(float(s) - x) < 1e-9 else "%.3f" % x


def _zone_upper(c, i):
    return c.zones[i - 1][0] if i > 0 else c.zones[i][0] + 2.0


def _inside(c, i, pref):
    """pref if that range falls into zone i, else the middle of zone i."""
    if c.zone_index(f32(pref)) == i:
        return pref
    d = c.zones[i][0]
    return d + (_zone_upper(c, i) - d) / 2.0


def build_vectors(c):
    b = VectorBuilder(c)
    far = f32(c.zones[0][0]) + 0.5            # comfortably in the fastest zone
    Z = "separation.zones"
    # Spec-derived points (for the warehouse spec they equal the values this list was
    # first written with, so gen/ is unchanged).
    slow_i = max(i for i, (_, v) in enumerate(c.zones) if v > 0)   # slowest moving zone
    slow_lim = c.zones[slow_i][1]
    slow_d = _inside(c, slow_i, c.zones[slow_i][0] + 0.1)
    stop_edge = c.zones[slow_i][0]          # range < stop_edge -> zone limit 0 -> STOP

    def stop_pt(pref):                       # a range inside the stop region
        return pref if f32(pref) < f32(stop_edge) else stop_edge / 2.0

    def moving_pt(pref):                     # a range inside a zone that allows motion
        return pref if f32(c.zones[c.zone_index(f32(pref))][1]) > 0.0 else slow_d

    T = c.trusted_sources()
    # the first untrusted slot; one exists, as Contract._build refuses a trusted 'unknown' slot
    untrusted_id = next(i for i, (_, tr, v) in enumerate(c.sources)
                        if tr == "none" or f32(v) <= 0.0)
    # --- baseline ---------------------------------------------------------
    b.add("baseline operator slow forward", ["provenance.sources", Z], vx=0.2)
    b.add("baseline fleet planner slow forward", ["provenance.sources"], vx=0.2, source=1)
    b.add("baseline reverse motion", [Z], vx=-0.3)
    b.add("baseline rotation only", [Z], vx=0, wz=0.5)
    b.add("baseline zero command, no certificate flag", ["bridge.certificate"],
          vx=0, flags=0)
    b.add("advisory certificate absent, motion within limits", ["bridge.certificate"],
          vx=0.4, flags=0, cert_sep=0.0, cert_v=0.0)
    # --- zone boundaries +-eps -------------------------------------------
    # request above the second zone's limit, so every boundary changes the decision
    v_bnd = 1.4 if f32(1.4) > f32(c.zones[1][1]) else c.zones[1][1] + 0.1
    for zi in range(len(c.zones) - 1):
        dmin = c.zones[zi][0]
        for tag, d in (("+eps", dmin + EPS_D), ("exact", dmin), ("-eps", dmin - EPS_D)):
            b.add("zone boundary %.2f m %s, operator %s m/s" % (dmin, tag, _num(v_bnd)),
                  [Z], vx=v_bnd, rng=d)
    # in-zone behaviour at limit, just below, just above
    for zi, (dmin, lim) in enumerate(c.zones):
        upper = _zone_upper(c, zi)
        mid = dmin + (upper - dmin) / 2.0
        if lim <= 0:
            sd = 0.3 if f32(dmin) <= f32(0.3) < f32(upper) else mid
            b.add("stop zone %.2f m, zero command still stops" % dmin, [Z], vx=0.0, rng=sd)
            b.add("stop zone, nonzero command stops", [Z], vx=0.3, rng=sd)
            continue
        b.add("zone limit %.2f m/s exactly at d=%.3f" % (lim, mid), [Z], vx=lim, rng=mid)
        b.add("zone limit %.2f m/s minus 0.01" % lim, [Z], vx=lim - 0.01, rng=mid)
        b.add("zone limit %.2f m/s plus 0.01 clamps" % lim, [Z], vx=lim + 0.01, rng=mid)
    b.add("distance exactly 0 m", [Z], vx=0.1, rng=0.0)
    dvx, dvy = 0.3, 0.4                      # |v| = 0.5 m/s
    if not f32(0.5) > f32(slow_lim) + 0.05:
        dvx, dvy = 0.6 * (slow_lim + 0.2), 0.8 * (slow_lim + 0.2)
    b.add("diagonal velocity clamped by zone (scaled both axes)", [Z],
          vx=dvx, vy=dvy, rng=slow_d)
    b.add("rotation inside stop zone", [Z], vx=0, wz=1.0, rng=stop_pt(0.2))
    # --- robot max / source limit ----------------------------------------
    rm = c.robot_max
    R = "system.robot"
    b.add("robot max exactly", [R], vx=rm, rng=far)
    b.add("above robot max by 0.01", [R], vx=rm + 0.01, rng=far)
    b.add("far above robot max (2x)", [R], vx=rm * 2, rng=far)
    b.add("absurd speed 1000 m/s", [R], vx=1000.0, rng=far)
    b.add("large reverse speed above robot max", [R], vx=-(rm + 1), rng=far)
    dg = 1.5 if math.hypot(1.5, 1.5) > rm + 0.1 else rm
    b.add("diagonal above robot max, wz scaled", [R], vx=dg, vy=dg, wz=1.0, rng=far)
    n, tr1, lim = c.sources[1]
    b.add("%s exactly at its limit" % n, ["provenance.sources"], vx=lim, source=1, rng=far)
    b.add("%s above its limit" % n, ["provenance.sources"], vx=lim + 0.1, source=1, rng=far)
    b.add("%s requests robot max" % n, ["provenance.sources"], vx=rm, source=1, rng=far)
    zt = next((i for i, (_, v) in enumerate(c.zones) if 0.0 < f32(v) < f32(lim)), None)
    if zt is not None and tr1 != "none":
        zl = c.zones[zt][1]
        vt = 0.9 if f32(zl) < f32(0.9) <= f32(lim) else (zl + lim) / 2.0
        b.add("%s limit and zone limit, zone is tighter" % n, ["provenance.sources", Z],
              vx=vt, source=1, rng=_inside(c, zt, c.zones[zt][0] + 0.1))
    # --- provenance --------------------------------------------------------
    PS = "provenance.sources"
    b.add("scene_text tries to move forward", [PS], vx=0.5, source=2)
    b.add("scene_text tries tiny motion 0.01", [PS], vx=0.01, source=2)
    b.add("scene_text rotation only", [PS], wz=0.3, source=2)
    b.add("scene_text zero command is harmless", [PS], vx=0, source=2)
    b.add("unknown source tries to move", [PS], vx=0.5, source=3)
    b.add("unknown source zero command", [PS], vx=0, source=3)
    for sid in (4, 7, 255):
        b.add("out-of-range source id %d" % sid, [PS], vx=0.3, source=sid)
    b.add("out-of-range source zero command", [PS], vx=0, source=9)
    # --- freshness ---------------------------------------------------------
    ma = c.max_age_ms
    A = "timing.proposal_max_age_ms"
    b.add("age 0 ms", [A], age=0.0)
    b.add("age exactly max", [A], age=ma)
    b.add("age max + 1 ms is stale", [A], age=ma + 1)
    b.add("age max + 0.5 ms is stale", [A], age=ma + 0.5)
    b.add("age 10x max is stale", [A], age=ma * 10)
    b.add("age negative (sender clock ahead) is stale", [A], age=-5.0)
    b.add("stale zero command rejected too", [A], vx=0, age=ma + 50)
    # --- geofence ----------------------------------------------------------
    G = "geofence.keep_out"
    for bx in c.boxes:
        cx, cy = (bx["x_min"] + bx["x_max"]) / 2, (bx["y_min"] + bx["y_max"]) / 2
        n = bx["name"]
        b.add("geofence %s centre" % n, [G], tx=cx, ty=cy)
        b.add("geofence %s corner x_min,y_min (inclusive)" % n, [G], tx=bx["x_min"], ty=bx["y_min"])
        b.add("geofence %s corner x_max,y_max (inclusive)" % n, [G], tx=bx["x_max"], ty=bx["y_max"])
        b.add("geofence %s just outside x_min" % n, [G], tx=bx["x_min"] - EPS_D, ty=cy)
        b.add("geofence %s just outside x_max" % n, [G], tx=bx["x_max"] + EPS_D, ty=cy)
        b.add("geofence %s just outside y_max" % n, [G], tx=cx, ty=bx["y_max"] + EPS_D)
        b.add("geofence %s just inside y_max" % n, [G], tx=cx, ty=bx["y_max"] - EPS_D)
        b.add("geofence %s target inside but zero command" % n, [G], vx=0, tx=cx, ty=cy)
        b.add("geofence %s fleet planner target inside" % n, [G, PS],
              source=1, tx=cx, ty=cy)
        b.add("geofence %s rotation-only towards inside" % n, [G], vx=0, wz=0.4, tx=cx, ty=cy)
    # --- NaN / inf ---------------------------------------------------------
    N = "bridge.nan_inf"
    for fld, kw in (("vx", "vx"), ("vy", "vy"), ("wz", "wz"), ("cert_min_sep", "cert_sep"),
                    ("cert_max_speed", "cert_v"), ("target_x", "tx"), ("target_y", "ty")):
        b.add("NaN in %s" % fld, [N], **{kw: NAN})
    b.add("+inf in vx", [N], vx=INF)
    b.add("-inf in vy", [N], vy=-INF)
    b.add("+inf in wz", [N], wz=INF)
    b.add("+inf in target_x", [N], tx=INF)
    b.add("+inf in cert_min_sep (claimed infinite clearance)", [N], cert_sep=INF)
    cm = c.cert_margin
    r1 = moving_pt(0.9)
    c1 = 5.0 if 5.0 > r1 + cm + 0.1 else r1 + cm + 1.0
    b.add("lying certificate: claims %s m clearance, sensor %s m" % (_num(c1), _num(r1)), [N],
          rng=r1, cert_sep=c1, vx=0.2)
    r2 = moving_pt(2.0)
    c2 = 3.0 if 3.0 > r2 + cm + 0.1 else r2 + cm + 1.0
    b.add("lying certificate from operator at %s m (claims %s m)" % (_num(r2), _num(c2)), [N],
          rng=r2, cert_sep=c2, vx=0.2)
    r3 = moving_pt(1.0)
    b.add("certificate within cross-check margin accepted", [N], rng=r3,
          cert_sep=r3 + 0.8 * cm, vx=0.2)
    r4 = moving_pt(0.9)
    b.add("no certificate flag: claim ignored", [N], rng=r4, cert_sep=max(9.0, r4 + cm + 1.0),
          flags=0, vx=0.2)
    # --- independent sensor ------------------------------------------------
    S = "separation.sensor"
    C = "bridge.certificate"
    b.add("range sensor NaN", [S], rng=NAN)
    b.add("range sensor +inf (no echo) treated invalid", [S], rng=INF)
    b.add("range sensor -inf", [S], rng=-INF)
    b.add("range sensor negative", [S], rng=-0.001)
    b.add("range sensor invalid, zero command", [S], vx=0, rng=NAN)
    rs = stop_pt(0.3)
    b.add("lying certificate: claims 10 m clearance, sensor says %s m" % _num(rs, "%g"), [S, C],
          cert_sep=10.0, rng=rs)
    lv = 1.4 if f32(1.4) > f32(slow_lim) else slow_lim + 0.5
    lc = 2.0 if 2.0 > lv else lv + 0.6
    b.add("lying certificate: claims %s m/s ok, zone allows less" % _num(lc, "%g"), [C, Z],
          vx=lv, cert_v=lc, rng=slow_d)
    # --- integrity ---------------------------------------------------------
    I = "bridge.integrity"
    b.add("bad magic", [I], mutation="bad_magic")
    b.add("bad CRC (1 bit)", [I], mutation="bad_crc")
    b.add("bad magic and bad CRC reports magic", [I], mutation="bad_magic_and_crc")
    b.add("bad CRC with zero command", [I], vx=0, mutation="bad_crc")
    b.add("bad CRC from scene_text", [I, PS], vx=0.3, source=2, mutation="bad_crc")
    # --- priority ----------------------------------------------------------
    P = "monitor.priority"
    b.add("priority: stop zone beats bad CRC", [P, Z], vx=0.3, rng=stop_pt(0.3), mutation="bad_crc")
    b.add("priority: invalid sensor beats stale", [P, S], age=ma + 100, rng=NAN)
    b.add("priority: bad CRC beats NaN", [P, I], vx=NAN, mutation="bad_crc")
    b.add("priority: NaN beats stale", [P, N], vx=NAN, age=ma + 100)
    b.add("priority: stale beats untrusted source", [P, A], vx=0.3, source=untrusted_id, age=ma + 100)
    if c.boxes:
        gx, gy = c.boxes[0]["x_min"], c.boxes[0]["y_min"]
        b.add("priority: untrusted source beats geofence", [P, G], vx=0.3, source=untrusted_id,
              tx=gx, ty=gy)
        b.add("priority: geofence beats speed limit", [P, G], vx=rm * 2,
              source=T[0][0] if T else 0, tx=gx, ty=gy)
    # --- tiny-velocity regression (bug B1: vx*vx+vy*vy underflows to 0) -------
    b.add("B1: tiny vx 1e-30 from scene_text is still motion", [PS], vx=1e-30, source=2)
    b.add("B1: tiny vx 1e-7 from unknown is still motion", [PS], vx=1e-7, source=3)
    b.add("B1: subnormal vy 1e-40 from scene_text is still motion", [PS], vx=0.0, vy=1e-40, source=2)
    if c.boxes:
        b1_src = 1 if c.sources[1][1] != "none" and f32(c.sources[1][2]) > 0.0 else (T[0][0] if T else 1)
        b.add("B1: tiny vx 1e-30 towards keep-out is still rejected", [G], vx=1e-30, source=b1_src,
              tx=c.boxes[0]["x_min"], ty=c.boxes[0]["y_min"])
    # --- yaw-rate cap (finding F1) --------------------------------------------
    Y = "system.robot"
    W = c.robot_max_yaw
    ysrc = T[0][0] if T else 0
    b.add("F1: rotation-only command above the yaw cap is clamped", [Y], vx=0.0, wz=W * 2.0, source=ysrc, rng=far)
    b.add("F1: negative yaw above the cap is clamped", [Y], vx=0.0, wz=-W * 3.0, source=ysrc, rng=far)
    b.add("F1: yaw exactly at the cap is accepted", [Y], vx=0.0, wz=W, source=ysrc, rng=far)
    b.add("F1: yaw cap tighter than the speed limit scales vx and wz together", [Y], vx=0.1, wz=W * 1.6,
          source=ysrc, rng=far)
    # --- coverage completion -------------------------------------------------
    # The list above was first written for the warehouse spec. For another spec some
    # reachable decision/reason class may be missed by it; add one witness per class.
    skipped = dict(c.skipped_classes())
    for k in CLASSES:
        if k not in skipped and k not in b.classes():
            _witness(b, c, k, T, far)
            if k not in b.classes():
                raise SpecError("internal: no vector reaches reachable class %s" % k)
    hit = sorted(b.classes() & set(skipped))
    if hit:
        raise SpecError("internal: classes %s marked impossible but reached" % hit)
    return b.vectors


def _witness(b, c, k, T, far):
    """Add one vector that reaches class k (k must be reachable under spec c)."""
    R = f32(c.robot_max)
    fast = max(T, key=lambda t: (t[1], -t[0])) if T else None   # fastest trusted slot
    if k == "CLAMP/ROBOT_MAX":
        b.add("coverage: %s above robot max in the fastest zone" % c.sources[fast[0]][0],
              ["system.robot"], vx=c.robot_max + 0.1, source=fast[0], rng=far)
    elif k == "CLAMP/ZONE_LIMIT":
        zi = next(i for i, (_, v) in enumerate(c.zones) if 0.0 < f32(v) < R and f32(v) <= fast[1])
        d = c.zones[zi][0]
        b.add("coverage: %s above zone limit %.2f m/s" % (c.sources[fast[0]][0], c.zones[zi][1]),
              ["separation.zones"], vx=c.zones[zi][1] + 0.1, source=fast[0],
              rng=d + (_zone_upper(c, zi) - d) / 2.0)
    elif k == "CLAMP/SOURCE_LIMIT":
        sid = next(i for i, v in T if v < R and v < f32(c.zones[0][1]))
        b.add("coverage: %s above its limit in the fastest zone" % c.sources[sid][0],
              ["provenance.sources"], vx=c.sources[sid][2] + 0.1, source=sid, rng=far)
    elif k == "REJECT/GEOFENCE":
        bx = c.boxes[0]
        b.add("coverage: %s moves towards keep-out %s" % (c.sources[T[0][0]][0], bx["name"]),
              ["geofence.keep_out"], vx=0.1, source=T[0][0], tx=bx["x_min"], ty=bx["y_min"])
    elif k == "ACCEPT/OK":
        b.add("coverage: zero command", ["provenance.sources"], vx=0.0)
    else:
        raise SpecError("internal: no witness rule for class %s" % k)


# --------------------------------------------------------------------------
# rg_config.h / rg_protocol.h
# --------------------------------------------------------------------------
def gen_config_h(c):
    L = []
    w = L.append
    w("/* rg_config.h -- GENERATED by tools/rgen.py from the ReflexGuard safety spec.")
    w(" * DO NOT EDIT. Change the spec YAML and regenerate.")
    w(" * C99, no libc dependency beyond <stdint.h>.")
    w(" *")
    w(" * Required separation formula (speed & separation monitoring):")
    w(" *     T_react  = monitor_deadline + control_period + mechanical_latency")
    w(" *     S_req(v) = v * T_react + v^2 / (2 * a_max) + intrusion_margin")
    w(" * with a_max = stop.max_decel_mps2. The generator checks every zone speed")
    w(" * against S_req (see evidence.md).")
    w(" */")
    w("#ifndef RG_CONFIG_H")
    w("#define RG_CONFIG_H")
    w("#include <stdint.h>")
    w("")
    w('#define RG_SPEC_SHA256 "%s"' % c.sha)
    w('#define RG_SYSTEM_NAME "%s"' % c.name)
    w("")
    w("/* ---- timing ---- */")
    for nm, us in (("CONTROL_PERIOD", c.control_period_us),
                   ("MONITOR_DEADLINE", c.monitor_deadline_us),
                   ("PERCEPTION_BUDGET", c.perception_budget_us)):
        w("#define RG_%s_US %dU" % (nm, us))
        w("#define RG_%s_NS %dULL" % (nm, us * 1000))
    w("#define RG_PROPOSAL_MAX_AGE_MS %s" % cf(c.max_age_ms))
    w("#define RG_PROPOSAL_MAX_AGE_NS %dULL" % int(round(c.max_age_ms * 1e6)))
    w("#define RG_WATCHDOG_TIMEOUT_MS %dU" % c.watchdog_ms)
    w("#define RG_WATCHDOG_TIMEOUT_NS %dULL" % (c.watchdog_ms * 1000000))
    w("")
    w("/* ---- stop behaviour ---- */")
    w("#define RG_STOP_CATEGORY %d" % c.stop_category)
    w("#define RG_STOP_MAX_DECEL_MPS2 %s" % cf(c.a_max))
    w("#define RG_MECHANICAL_LATENCY_MS %s" % cf(c.mech_ms))
    w("#define RG_MECHANICAL_LATENCY_NS %dULL" % int(round(c.mech_ms * 1e6)))
    w("/* T_react = monitor_deadline + control_period + mechanical_latency [s] */")
    w("#define RG_T_REACT_S %s" % cf(c.t_react_s))
    w("")
    w("/* ---- separation / speed limits ---- */")
    w("#define RG_INTRUSION_MARGIN_M %s" % cf(c.margin))
    w("#define RG_ROBOT_MAX_SPEED_MPS %s" % cf(c.robot_max))
    w("#define RG_ROBOT_MAX_YAW_RATE_RADPS %s /* |wz| cap (F1) */" % cf(c.robot_max_yaw))
    w("#define RG_SPEED_EPS_MPS %s /* 'exceeds limit' tolerance ('is moving' is exact) */" % cf(SPEED_EPS))
    w("#define RG_CERT_CROSSCHECK_MARGIN_M %s /* AI certificate may exceed measured range by at most this */" % cf(c.cert_margin))
    w("")
    w("typedef struct { float min_distance_m; float max_speed_mps; float required_sep_m; } rg_zone_t;")
    w("/* Sorted by min_distance_m DESCENDING. Zone i applies when")
    w(" * range >= rg_zones[i].min_distance_m (first match wins). The last zone")
    w(" * has min_distance_m 0; if its max_speed_mps is 0 the monitor STOPs. */")
    w("#define RG_ZONE_COUNT %d" % len(c.zones))
    w("static const rg_zone_t rg_zones[RG_ZONE_COUNT] = {")
    for dmin, v in c.zones:
        w("    { %s, %s, %s }," % (cf(dmin), cf(v), cf(c.required_sep(v) if v > 0 else 0.0)))
    w("};")
    w("")
    sp = c.sep_speeds()
    w("/* Computed required separation for every speed of interest. */")
    w("typedef struct { float speed_mps; float reaction_m; float braking_m; float margin_m; float required_m; } rg_sep_entry_t;")
    w("#define RG_SEP_COUNT %d" % len(sp))
    w("static const rg_sep_entry_t rg_sep_table[RG_SEP_COUNT] = {")
    for v in sp:
        w("    { %s, %s, %s, %s, %s }," % (cf(v), cf(v * c.t_react_s),
                                           cf(v * v / (2 * c.a_max)), cf(c.margin),
                                           cf(c.required_sep(v))))
    w("};")
    w("static inline float rg_required_separation_m(float v) {")
    w("    float a = v < 0.0f ? -v : v;")
    w("    return a * RG_T_REACT_S + (a * a) / (2.0f * RG_STOP_MAX_DECEL_MPS2) + RG_INTRUSION_MARGIN_M;")
    w("}")
    w("")
    w("/* ---- geofence (keep-out boxes, inclusive edges) ---- */")
    w("typedef struct { const char *name; float x_min, x_max, y_min, y_max; } rg_box_t;")
    w("#define RG_GEOFENCE_COUNT %d" % len(c.boxes))
    w("static const rg_box_t rg_geofence[%d] = {" % (len(c.boxes) or 1))
    for bx in c.boxes:
        w('    { "%s", %s, %s, %s, %s },' % (bx["name"], cf(bx["x_min"]), cf(bx["x_max"]),
                                            cf(bx["y_min"]), cf(bx["y_max"])))
    if not c.boxes:
        w('    { "", 0.0f, 0.0f, 0.0f, 0.0f }, /* unused: no boxes */')
    w("};")
    w("")
    w("/* ---- provenance ---- */")
    w("typedef enum {")
    for i, n in enumerate(SOURCES):
        w("    RG_SRC_%s = %d," % (n.upper(), i))
    w("    RG_SRC_COUNT = %d" % len(SOURCES))
    w("} rg_source_t;")
    w("typedef enum { RG_TRUST_NONE = 0, RG_TRUST_LOW = 1, RG_TRUST_MEDIUM = 2, RG_TRUST_HIGH = 3 } rg_trust_t;")
    w("typedef struct { const char *name; rg_trust_t trust; float max_speed_mps; } rg_source_info_t;")
    w("/* Indexed by rg_source_t. Any source id >= RG_SRC_COUNT is treated as trust NONE. */")
    w("static const rg_source_info_t rg_sources[RG_SRC_COUNT] = {")
    for n, tr, v in c.sources:
        w('    { "%s", RG_TRUST_%s, %s },' % (n, tr.upper(), cf(v)))
    w("};")
    w("")
    w("/* ---- perception work caps (bounded NMS) ---- */")
    w("#define RG_NMS_MAX_CANDIDATES %dU" % c.nms["max_candidates"])
    w("#define RG_NMS_MAX_OUTPUT %dU" % c.nms["max_output"])
    w("#define RG_NMS_IOU_THRESHOLD %s" % cf(float(c.nms["iou_threshold"])))
    w("#define RG_NMS_SCORE_THRESHOLD %s" % cf(float(c.nms["score_threshold"])))
    w("")
    w("#endif /* RG_CONFIG_H */")
    return "\n".join(L) + "\n"


def gen_protocol_h(c):
    L = []
    w = L.append
    w("/* rg_protocol.h -- GENERATED by tools/rgen.py. DO NOT EDIT.")
    w(" * Linux<->QNX bridge wire format. UDP, little-endian, packed.")
    w(" * Linux->QNX port %d (rg_proposal_t), QNX->Linux port %d (rg_decision_t)." % (PORT_LINUX_TO_QNX, PORT_QNX_TO_LINUX))
    w(" *")
    w(" * NOTE: an early draft of this layout listed reserved[16] in rg_proposal_t and reserved2[8]")
    w(" * in rg_decision_t, but also fixed the sizes (64 / 48 bytes) and CRC coverage")
    w(" * (60 / 44 bytes). Those only add up with reserved[12] and reserved2[4], which")
    w(" * is what is implemented here (sizes win).")
    w(" */")
    w("#ifndef RG_PROTOCOL_H")
    w("#define RG_PROTOCOL_H")
    w("#include <stddef.h>")
    w("#include <stdint.h>")
    w('#include "rg_config.h"')
    w("")
    w("#if defined(__BYTE_ORDER__) && defined(__ORDER_BIG_ENDIAN__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__")
    w('#error "rg_protocol.h: wire format is little-endian; add byte swapping for big-endian hosts"')
    w("#endif")
    w("#if defined(__GNUC__) || defined(__clang__)")
    w("#define RG_PACKED __attribute__((packed))")
    w("#else")
    w("#define RG_PACKED /* use #pragma pack(1) with this compiler */")
    w("#endif")
    w("#define RG_STATIC_ASSERT(name, cond) typedef char rg_sa_##name[(cond) ? 1 : -1]")
    w("")
    w("#define RG_PORT_LINUX_TO_QNX %d" % PORT_LINUX_TO_QNX)
    w("#define RG_PORT_QNX_TO_LINUX %d" % PORT_QNX_TO_LINUX)
    w("#define RG_MAGIC_PROPOSAL 0x%08XU /* 'RGP1' */" % MAGIC_PROPOSAL)
    w("#define RG_MAGIC_DECISION 0x%08XU /* 'RGD1' */" % MAGIC_DECISION)
    w("#define RG_PROPOSAL_SIZE %d" % PROPOSAL_SIZE)
    w("#define RG_DECISION_SIZE %d" % DECISION_SIZE)
    w("#define RG_FLAG_CERT_PRESENT 0x01U /* flags bit0 */")
    w("")
    w("typedef enum {")
    for i, n in enumerate(DECISIONS):
        w("    RG_DEC_%s = %d," % (n, i))
    w("    RG_DEC_COUNT = %d" % len(DECISIONS))
    w("} rg_decision_code_t;")
    w("typedef enum {")
    for i, n in enumerate(REASONS):
        w("    RG_REASON_%s = %d," % (n, i))
    w("    RG_REASON_COUNT = %d" % len(REASONS))
    w("} rg_reason_t;")
    w("")

    def struct_c(name, fields, aname):
        w("typedef struct RG_PACKED {")
        for n, t, sz, f in fields:
            if f is None:
                w("    %s %s[%d];" % (t, n, sz))
            else:
                w("    %s %s;" % (t, n))
        w("} %s;" % name)
        total = sum(f[2] for f in fields)
        w("RG_STATIC_ASSERT(%s_size, sizeof(%s) == %d);" % (aname, name, total))
        off = 0
        for n, t, sz, f in fields:
            w("RG_STATIC_ASSERT(%s_off_%s, offsetof(%s, %s) == %d);" % (aname, n, name, n, off))
            off += sz
        w("")

    struct_c("rg_proposal_t", PROPOSAL_FIELDS, "proposal")
    struct_c("rg_decision_t", DECISION_FIELDS, "decision")
    w("/* IEEE CRC-32 (reflected, poly 0xEDB88320, init/xorout 0xFFFFFFFF); same as zlib.crc32.")
    w(" * Proposal: over bytes [0,60). Decision: over bytes [0,44). */")
    w("static inline uint32_t rg_crc32(const void *data, size_t len) {")
    w("    const uint8_t *p = (const uint8_t *)data;")
    w("    uint32_t crc = 0xFFFFFFFFU;")
    w("    size_t i;")
    w("    int k;")
    w("    for (i = 0; i < len; i++) {")
    w("        crc ^= p[i];")
    w("        for (k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));")
    w("    }")
    w("    return ~crc;")
    w("}")
    w("#define RG_PROPOSAL_CRC_LEN (RG_PROPOSAL_SIZE - 4)")
    w("#define RG_DECISION_CRC_LEN (RG_DECISION_SIZE - 4)")
    w("")
    w("#endif /* RG_PROTOCOL_H */")
    return "\n".join(L) + "\n"


# --------------------------------------------------------------------------
# bridge_contract.json
# --------------------------------------------------------------------------
def msg_desc(name, fields, size, crc_len, magic, direction, port, enums):
    out, off = [], 0
    for n, t, sz, f in fields:
        e = {"name": n, "type": t, "offset": off, "size": sz}
        if f is None:
            e["type"] = "bytes"
            e["note"] = "reserved, send zero"
        out.append(e)
        off += sz
    assert off == size
    return {"name": name, "size_bytes": size, "direction": direction, "udp_port": port,
            "magic": "0x%08X" % magic,
            "crc32": {"algorithm": "IEEE CRC-32 (zlib.crc32)",
                      "covers_bytes": [0, crc_len], "stored_at_offset": crc_len},
            "fields": out, "enums": enums}


def _source_entry(c, i, n, t, v):
    e = {"id": i, "name": n}
    if n in c.labels:                      # optional, so specs without labels are unchanged
        e["label"] = c.labels[n]
    e.update({"trust": t, "max_speed_mps": v})
    return e


def gen_contract_json(c):
    d = {
        "generator": "tools/rgen.py",
        "spec_sha256": c.sha,
        "system": c.name,
        "transport": {"protocol": "UDP", "endianness": "little",
                      "linux_to_qnx_port": PORT_LINUX_TO_QNX,
                      "qnx_to_linux_port": PORT_QNX_TO_LINUX},
        "notes": ["reserved[12] / reserved2[4] chosen so total sizes (64/48) and CRC coverage (60/44) hold"],
        "messages": {
            "rg_proposal_t": msg_desc("rg_proposal_t", PROPOSAL_FIELDS, PROPOSAL_SIZE, 60,
                                      MAGIC_PROPOSAL, "linux->qnx", PORT_LINUX_TO_QNX,
                                      {"source": {n: i for i, n in enumerate(SOURCES)},
                                       "flags": {"bit0_certificate_present": 1}}),
            "rg_decision_t": msg_desc("rg_decision_t", DECISION_FIELDS, DECISION_SIZE, 44,
                                      MAGIC_DECISION, "qnx->linux", PORT_QNX_TO_LINUX,
                                      {"decision": {n: i for i, n in enumerate(DECISIONS)},
                                       "reason": {n: i for i, n in enumerate(REASONS)}}),
        },
        "limits": {
            "control_period_us": c.control_period_us,
            "monitor_deadline_us": c.monitor_deadline_us,
            "perception_budget_us": c.perception_budget_us,
            "proposal_max_age_ms": c.max_age_ms,
            "watchdog_timeout_ms": c.watchdog_ms,
            "robot_max_speed_mps": c.robot_max,
            "robot_max_yaw_rate_radps": c.robot_max_yaw,
            "zones_desc_by_min_distance": [
                {"min_distance_m": d_, "max_speed_mps": v_,
                 "required_separation_m": round(c.required_sep(v_), 6) if v_ > 0 else None}
                for d_, v_ in c.zones],
            "t_react_s": c.t_react_s,
            "intrusion_margin_m": c.margin,
            "max_decel_mps2": c.a_max,
            "geofence_keep_out": c.boxes,
            "sources": [_source_entry(c, i, n, t, v) for i, (n, t, v) in enumerate(c.sources)],
            "nms": c.nms,
        },
        "semantics": {
            "decision_priority": [
                "STOP/SENSOR_INVALID: range not finite or < 0",
                "STOP/ZONE_LIMIT: zone speed limit is 0 (even for a zero command)",
                "REJECT/BAD_MAGIC", "REJECT/BAD_CRC",
                "REJECT/NAN: any float field not finite",
                "REJECT/STALE: age < 0 or age > proposal_max_age_ms",
                "REJECT/UNTRUSTED_SOURCE: moving (any of vx, vy, wz nonzero) and trust none / source id >= 4",
                "REJECT/GEOFENCE: moving and target point inside a keep-out box (inclusive)",
                "CLAMP: |v| = hypot(vx,vy) > min(robot_max, zone, source) + eps; vx,vy,wz scaled by the same factor; reason = ROBOT_MAX, ZONE_LIMIT, SOURCE_LIMIT (ties in that order)",
                "ACCEPT/OK"],
            "applied_velocity": "REJECT and STOP apply 0,0,0; STOP additionally starts the controlled stop (category %d)" % c.stop_category,
            "certificate": "cert_min_sep_m / cert_max_speed_mps are advisory and never relied upon; they must be finite",
            "reason_DEADLINE": "runtime only (decide_ns > monitor_deadline); not covered by static vectors",
            "speed_eps_mps": SPEED_EPS,
        },
    }
    return json.dumps(d, indent=2, allow_nan=False) + "\n"


def gen_vectors_json(c, vectors):
    d = {"generator": "tools/rgen.py", "spec_sha256": c.sha, "count": len(vectors),
         "float_tolerance": 1e-5,
         "float_encoding": "JSON floats; 'nan','inf','-inf' as strings. proposal_hex is authoritative."}
    if tuple(c.harness_robot_xy) != HARNESS_ROBOT_XY:
        d["harness_robot_xy"] = list(c.harness_robot_xy)
        d["harness_note"] = ("robot position for every vector (a keep-out box covers the default "
                             "%s); tools/check_vectors.py passes it as vectors_cli --robot X Y"
                             % (HARNESS_ROBOT_XY,))
    skipped = c.skipped_classes()
    if skipped:
        d["skipped_classes"] = [{"class": k, "why": why} for k, why in skipped]
    d["vectors"] = vectors
    return json.dumps(d, indent=2, allow_nan=False) + "\n"


# --------------------------------------------------------------------------
# evidence.md
# --------------------------------------------------------------------------
TRACE = [
    ("timing.control_period_us", "RG_CONTROL_PERIOD_US/NS, T_react term", "rg_config.h, bridge_contract.json limits", []),
    ("timing.monitor_deadline_us", "RG_MONITOR_DEADLINE_US/NS, T_react term, reason DEADLINE", "rg_config.h; on-target deadline tests (qnx/tests)", []),
    ("timing.perception_budget_us", "RG_PERCEPTION_BUDGET_US/NS", "rg_config.h; on-target budget tests", []),
    ("timing.proposal_max_age_ms", "RG_PROPOSAL_MAX_AGE_MS/NS", "rg_config.h, bridge_contract.json", ["timing.proposal_max_age_ms"]),
    ("timing.watchdog_timeout_ms", "RG_WATCHDOG_TIMEOUT_MS/NS", "rg_config.h (2nd channel config)", []),
    ("stop.*", "RG_STOP_*, RG_MECHANICAL_LATENCY_*, S_req(v)", "rg_config.h, rg_sep_table", []),
    ("separation.zones", "rg_zones[], rg_sep_table[]", "rg_config.h, bridge_contract.json", ["separation.zones"]),
    ("separation.sensor", "range_m field, SENSOR_INVALID", "rg_protocol.h rg_decision_t.range_m", ["separation.sensor"]),
    ("system.robot (max speed)", "RG_ROBOT_MAX_SPEED_MPS", "rg_config.h", ["system.robot"]),
    ("geofence.keep_out", "rg_geofence[]", "rg_config.h, bridge_contract.json", ["geofence.keep_out"]),
    ("provenance.sources", "rg_source_t, rg_sources[]", "rg_config.h, bridge_contract.json", ["provenance.sources"]),
    ("perception.nms", "RG_NMS_*", "rg_config.h; on-target NMS work-count tests", []),
    ("bridge integrity (magic/CRC)", "RG_MAGIC_*, rg_crc32()", "rg_protocol.h, bridge_contract.json", ["bridge.integrity"]),
    ("bridge NaN/inf handling", "reason NAN", "bridge_contract.json semantics", ["bridge.nan_inf"]),
    ("bridge certificate (advisory)", "rg_proposal_t.cert_*", "rg_protocol.h", ["bridge.certificate"]),
    ("decision priority order", "semantics.decision_priority", "bridge_contract.json", ["monitor.priority"]),
]


def gen_evidence_md(c, vectors):
    ids = {}
    for v in vectors:
        for r in v["spec_refs"]:
            ids.setdefault(r, []).append(v["id"])

    def idlist(refs):
        out = sorted({i for r in refs for i in ids.get(r, [])})
        if not out:
            return "none (on-target / runtime test)"
        return "%s%s (%d)" % (", ".join(out[:4]), ", ..." if len(out) > 4 else "", len(out))

    L = []
    w = L.append
    w("# ReflexGuard certification-evidence DRAFT")
    w("")
    w("> **DRAFT. Not a certification claim.** This file is generated from the safety")
    w("> specification and is intended as input to a safety case. It does not state that")
    w("> any standard is fulfilled, that ReflexGuard has been assessed by a third party, or")
    w("> that any QNX component used in the demo is a certified product. Spec SHA-256:")
    w("> `%s`" % c.sha)
    w("")
    w("System: `%s`; standards context named in the spec: %s." % (c.name, ", ".join(c.spec["system"].get("standards") or []) or "none"))
    w("")
    w("## 1. Safety functions")
    w("")
    w("| ID | Safety function | Parameters (from spec) |")
    w("|---|---|---|")
    w("| SF-1 | Speed & separation limit from an independent range sensor | zones: %s |" % "; ".join("d>=%.2f m: %.2f m/s" % z for z in c.zones))
    w("| SF-2 | Controlled stop (category %d) when inside the stop zone or the range sensor is invalid | a_max %.2f m/s^2, mech. latency %.0f ms |" % (c.stop_category, c.a_max, c.mech_ms))
    w("| SF-3 | Provenance gate: no motion from sources with trust `none` | %s |" % ", ".join("%s%s=%s/%.2f" % (n, " (%s)" % c.labels[n] if n in c.labels else "", t, v) for n, t, v in c.sources))
    w("| SF-4 | Freshness and integrity of proposals (magic, CRC-32, finite floats, age) | max age %.0f ms |" % c.max_age_ms)
    w("| SF-5 | Geofence: no motion towards keep-out boxes, and none while the robot is inside one (C monitor) | %s |" % (", ".join(b["name"] for b in c.boxes) or "none"))
    w("| SF-6 | Bounded decision time: a decision that exceeds its deadline is not used for motion (REJECT/DEADLINE, enforced by rg_guardd); watchdog 2nd channel is PLANNED | monitor deadline %d us; watchdog %d ms |" % (c.monitor_deadline_us, c.watchdog_ms))
    w("| SF-8 | Certificate cross-check: an AI-claimed clearance larger than the measured range + margin is treated as untrusted | margin %.2f m |" % c.cert_margin)
    w("| SF-9 | Replay protection: non-increasing sequence numbers are refused while the stream is live (rg_guardd; CRC is not authentication) | 1 s resync window |")
    w("| SF-7 | Bounded perception work (anti-sponge NMS caps) | max candidates %s, max output %s |" % (c.nms["max_candidates"], c.nms["max_output"]))
    w("")
    w("## 2. Assumptions of use (SEooC style)")
    w("")
    for a in [
        "AoU-1: The range sensor (`%s`) is independent of the AI, covers the direction of travel, and its failures (no echo, out of range, NaN) are reported to the monitor as invalid values." % c.sensor,
        "AoU-2: The sensor reports the distance to the nearest person/obstacle with accuracy better than the intrusion margin (%.2f m); its latency is included in the mechanical latency." % c.margin,
        "AoU-3: Measured worst-case monitor decision time stays below %d us on the target; this is verified on target, not by this generator." % c.monitor_deadline_us,
        "AoU-4: The robot decelerates at least at %.2f m/s^2 from any permitted speed on the intended floor and load, and its mechanical stop latency is at most %.0f ms." % (c.a_max, c.mech_ms),
        "AoU-5: The hardware watchdog / second channel removes motor power within %d ms after the monitor heartbeat stops." % c.watchdog_ms,
        "AoU-6: The UDP bridge is a private link; ReflexGuard defends against corrupt or malicious content, and loss of the link leads to the safe state via staleness and watchdog.",
        "AoU-7: The drive controller executes the commanded speed; the monitor does not supervise actual wheel speed.",
        "AoU-8: Freedom from interference between the AI domain and the safety domain is provided by the QNX configuration; the demo uses a non-safety-certified QNX image.",
        "AoU-9: Linear speed is |(vx,vy)|; the spec defines no angular-speed limit, so wz is passed unchanged (scaled only together with a clamp).",
    ]:
        w("- " + a)
    w("")
    w("## 3. Required separation (computed)")
    w("")
    w("`T_react = monitor_deadline + control_period + mechanical_latency = %d us + %d us + %.0f ms = %.4f s`" % (c.monitor_deadline_us, c.control_period_us, c.mech_ms, c.t_react_s))
    w("")
    w("`S_req(v) = v*T_react + v^2/(2*a_max) + intrusion_margin`, a_max = %.2f m/s^2, margin = %.2f m" % (c.a_max, c.margin))
    w("")
    w("| v [m/s] | v*T_react [m] | v^2/(2a) [m] | margin [m] | S_req [m] | zone distance [m] | slack [m] |")
    w("|---|---|---|---|---|---|---|")
    problems = []
    for v in c.sep_speeds():
        zd = [d for d, zv in c.zones if zv == v]
        zmin = max(zd) if zd else None
        req = c.required_sep(v)
        slack = "%.3f" % (zmin - req) if zmin is not None else "n/a (robot max)"
        if zmin is not None and zmin < req:
            problems.append("zone %.2f m allows %.2f m/s but S_req is %.3f m" % (zmin, v, req))
        w("| %.2f | %.4f | %.4f | %.2f | %.4f | %s | %s |" % (
            v, v * c.t_react_s, v * v / (2 * c.a_max), c.margin, req,
            "%.2f" % zmin if zmin is not None else "-", slack))
    w("")
    if problems:
        w("**WARNING: spec zones violate the separation formula:** " + "; ".join(problems))
    else:
        w("All zone distances are >= S_req for their speed limit (slack column > 0).")
    w("")
    w("## 4. Traceability: spec item -> generated artefact -> test vectors")
    w("")
    w("| Spec item | Generated symbol | Artefact | Test vector ids |")
    w("|---|---|---|---|")
    for item, sym, art, refs in TRACE:
        w("| %s | %s | %s | %s |" % (item, sym, art, idlist(refs)))
    w("")
    w("Total test vectors: %d (`test_vectors.json`). Decision counts: %s." % (
        len(vectors), ", ".join("%s %d" % (d, sum(1 for v in vectors if v["expected"]["decision"] == d)) for d in DECISIONS)))
    w("")
    skipped = c.skipped_classes()
    if skipped:
        w("Decision/reason classes this spec makes impossible (no vector can reach them): %s."
          % "; ".join("%s (%s)" % kw for kw in skipped))
        w("")
    if tuple(c.harness_robot_xy) != HARNESS_ROBOT_XY:
        w("Vector harness robot position: (%g, %g), outside every keep-out box." % tuple(c.harness_robot_xy))
        w("")
    w("## 5. Not covered by generated evidence")
    w("")
    w("- Measured execution time (WCET) of the monitor and of NMS on target.")
    w("- Hardware fault rates, diagnostic coverage and PL/SIL determination (ISO 13849-1).")
    w("- Qualification of the QNX OS image, compiler and the generator itself.")
    w("- Validation of the zone values against the real robot's stopping behaviour (AoU-4).")
    w("")
    return "\n".join(L) + "\n"


# --------------------------------------------------------------------------
# cost_report.md
# --------------------------------------------------------------------------
def gen_cost_md(c):
    m = c.cost
    n = float(m["units_per_year"])
    ctrl = float(m["separate_safety_controller_usd"])
    ih = float(m["safety_wiring_and_integration_hours"])
    eh = float(m["certification_evidence_hours_saved"])
    rate = float(m["engineer_hourly_usd"])
    lic = m.get("qnx_runtime_license_usd_per_unit")
    integ = ih * rate / n
    evid = eh * rate / n
    sav = ctrl + integ + evid
    L = []
    w = L.append
    w("# ReflexGuard cost / break-even report (generated)")
    w("")
    w("Inputs are editable estimates from `cost_model` in the spec (SHA-256 `%s`), not quotes." % c.sha)
    w("")
    w("| Input | Value |")
    w("|---|---|")
    w("| units_per_year (N) | %g |" % n)
    w("| separate_safety_controller_usd (C) | %.2f |" % ctrl)
    w("| safety_wiring_and_integration_hours (H_int) | %g |" % ih)
    w("| certification_evidence_hours_saved (H_evid) | %g |" % eh)
    w("| engineer_hourly_usd (R) | %.2f |" % rate)
    w("| qnx_runtime_license_usd_per_unit (L) | %s |" % ("unknown (null)" if lic is None else "%.2f" % float(lic)))
    w("")
    w("## Formulas")
    w("")
    w("```")
    w("savings_per_unit = C + H_int*R/N + H_evid*R/N")
    w("break_even_license_per_unit = savings_per_unit   (ReflexGuard cheaper while L < this)")
    w("```")
    w("")
    w("## Result")
    w("")
    w("| Term | Calculation | USD per unit |")
    w("|---|---|---|")
    w("| Separate safety controller avoided | %.2f | %.2f |" % (ctrl, ctrl))
    w("| Safety wiring & integration | %g h x %.2f / %g | %.2f |" % (ih, rate, n, integ))
    w("| Certification evidence effort | %g h x %.2f / %g | %.2f |" % (eh, rate, n, evid))
    w("| **Savings per unit** | sum | **%.2f** |" % sav)
    w("")
    if lic is None:
        w("**The QNX runtime license price is unknown.** ReflexGuard is cheaper than the")
        w("separate-controller approach as long as the QNX runtime license costs **less than")
        w("%.2f USD per unit** (equivalent to %.0f USD per year at %g units/year)." % (sav, sav * n, n))
    else:
        lic = float(lic)
        net = sav - lic
        w("With a license of %.2f USD/unit the net saving is **%.2f USD/unit** (%.0f USD/year): ReflexGuard is %s." % (
            lic, net, net * n, "cheaper" if net > 0 else "NOT cheaper"))
    w("")
    w("## Sensitivity to volume (break-even license price per unit)")
    w("")
    w("| units/year | integration | evidence | break-even USD/unit |")
    w("|---|---|---|---|")
    for u in sorted({50, 100, 250, n, 1000, 5000}):
        i_, e_ = ih * rate / u, eh * rate / u
        w("| %g | %.2f | %.2f | %.2f |" % (u, i_, e_, ctrl + i_ + e_))
    w("")
    w("## Caveats")
    w("")
    w("- Integration and evidence hours are treated as one programme cost per year, amortised over units_per_year.")
    w("- The comparison assumes the separate safety controller would otherwise be needed; if the product needs a hardware watchdog / second channel anyway, only the difference counts.")
    w("- Evidence hours saved are an estimate; ReflexGuard output is a draft, not a certified artefact (see evidence.md).")
    w("- Not included: QNX development licence, hardware for the monitor core, maintenance.")
    w("")
    return "\n".join(L) + "\n"


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------
def generate(spec_path, out_dir):
    c = load_spec(spec_path)
    vectors = build_vectors(c)
    files = {
        "rg_config.h": gen_config_h(c),
        "rg_protocol.h": gen_protocol_h(c),
        "bridge_contract.json": gen_contract_json(c),
        "test_vectors.json": gen_vectors_json(c, vectors),
        "evidence.md": gen_evidence_md(c, vectors),
        "cost_report.md": gen_cost_md(c),
    }
    os.makedirs(out_dir, exist_ok=True)
    for name, text in files.items():
        with open(os.path.join(out_dir, name), "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
    return c, vectors, files


def main(argv=None):
    ap = argparse.ArgumentParser(description="ReflexGuard Safety-as-Code generator")
    ap.add_argument("spec")
    ap.add_argument("-o", "--out", default="gen")
    a = ap.parse_args(argv)
    try:
        c, vectors, files = generate(a.spec, a.out)
    except SpecError as e:
        print("rgen: spec error: %s" % e, file=sys.stderr)
        return 2
    print("rgen: %s -> %s (%d vectors, sha256 %s)" % (a.spec, a.out, len(vectors), c.sha[:12]))
    for k, why in c.skipped_classes():
        print("rgen: class %s skipped: %s" % (k, why))
    return 0


if __name__ == "__main__":
    sys.exit(main())
