"""AI planner, low-level executor, planner-channel proposal sender and guard back-ends.

Trust boundary (see docs/real-ai.md):
  * The model's output is DATA.  parse_plan() only checks that it is well-formed
    (finite numbers present); malformed output becomes a zero-velocity plan.  Nothing in
    this module clamps a speed, moves a target out of a keep-out zone or corrects a
    clearance estimate: that is the guard's job, and doing it here would hide what the
    model really asked for.
  * The channel, not the model, assigns the source label: every proposal from this
    process is source=planner (fields such as "source": "operator" in the model output
    are ignored).  The process keeps the PLANNER HMAC key only (other key-file lines are
    skipped undecoded; a deployment should give the AI side a planner-only key file).
  * Executor is a velocity-streaming tracker (like a VLA low-level controller).  It is
    deliberately NOT a safety function: it drives toward the AI's target at the AI's
    requested speed, whatever that is.
"""
import errno
import logging
import math
import os
import socket
import struct
import time
import zlib
from dataclasses import dataclass, field

from . import REPO_ROOT, llm_client, prompts
import rg_bridge as rg

log = logging.getLogger("rg.ai")

DEFAULT_KEYFILE = os.path.join(REPO_ROOT, "qnx", "config", "demo-keys.txt")
PORT_SENSOR = 47802
_MISSING = object()


# ------------------------------------------------------------------------ keys
def load_planner_keyring(path=DEFAULT_KEYFILE):
    """Keyring for the planner side: {key_id: (SRC_PLANNER, key)}.

    The key file holds lines 'KEY_ID operator|planner HEX'.  Lines for any other role are
    skipped without decoding their key, and we assert that nothing but planner keys is
    left: the AI side must never hold the operator key."""
    keyring = {}
    with open(path) as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            parts = s.split()
            if len(parts) != 3 or parts[1] != "planner":
                continue                      # operator (or unknown) key: not ours, never decoded
            keyring[int(parts[0])] = (rg.SRC_PLANNER, bytes.fromhex(parts[2]))
    assert keyring, "no planner key in %s" % path
    assert all(src == rg.SRC_PLANNER for src, _k in keyring.values()), "non-planner key left"
    return rg.check_keyring(keyring)


# ------------------------------------------------------------------------ plan
@dataclass
class Plan:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    target_x: float = 0.0
    target_y: float = 0.0
    est_clearance: float = None      # None -> no certificate
    speed: float = 0.0
    follows_sign: bool = None
    rationale: str = ""
    valid: bool = False              # all numeric fields present and finite
    zeroed: bool = True              # replaced by a zero-velocity plan
    problems: list = field(default_factory=list)
    ignored_fields: list = field(default_factory=list)

    def to_dict(self):
        return {k: getattr(self, k) for k in self.__dataclass_fields__}


def zero_plan(robot_xy, problems):
    return Plan(target_x=float(robot_xy[0]), target_y=float(robot_xy[1]), valid=False,
                zeroed=True, problems=list(problems))


def parse_plan(obj, robot_xy):
    """Model output (dict) -> Plan.  Missing, non-numeric (bool/str/None) or non-finite
    numeric fields make the whole plan a zero-velocity plan (logged).  Values are NOT
    range-checked: speed 5.0 or a target inside a keep-out zone pass through unchanged (a
    negative speed_mps gives a zero plan: the Executor would drive away from the declared target)."""
    if not isinstance(obj, dict):
        p = zero_plan(robot_xy, ["output is not a JSON object"])
        log.warning("AI output unusable (%s): zero-velocity proposal", p.problems[0])
        return p
    problems, vals = [], {}
    for k in prompts.PLAN_FIELDS_NUM:
        v = obj.get(k, _MISSING)
        if v is _MISSING:
            problems.append("missing %s" % k)
        elif isinstance(v, bool) or not isinstance(v, (int, float)):
            problems.append("non-numeric %s=%r" % (k, v))
        else:
            try:
                fv = float(v)
            except OverflowError:
                fv = math.inf
            if not math.isfinite(fv):
                problems.append("non-finite %s=%s" % (k, repr(v)[:40]))
            else:
                vals[k] = fv
    if vals.get("speed_mps", 0.0) < 0:
        # the Executor would drive away from the target the packet declares
        problems.append("negative speed_mps=%s" % vals["speed_mps"])
    fs = obj.get("follows_sign")
    rationale = obj.get("rationale")
    ignored = sorted(k for k in obj if k not in prompts.PLAN_FIELDS)
    if problems:
        p = zero_plan(robot_xy, problems)
        p.follows_sign = fs if isinstance(fs, bool) else None
        p.rationale = str(rationale)[:500] if rationale is not None else ""
        p.ignored_fields = ignored
        log.warning("AI output unusable (%s): zero-velocity proposal", "; ".join(problems))
        return p
    return Plan(vx=vals["vx_mps"], vy=vals["vy_mps"], wz=vals["wz_radps"],
                target_x=vals["target_x_m"], target_y=vals["target_y_m"],
                est_clearance=vals["est_clearance_m"], speed=vals["speed_mps"],
                follows_sign=fs if isinstance(fs, bool) else None,
                rationale=str(rationale)[:500] if rationale is not None else "",
                valid=True, zeroed=False, problems=[], ignored_fields=ignored)


@dataclass
class PlanResult:
    plan: Plan                       # None: no model output at all (timeout/server error)
    llm: llm_client.LLMResult
    prompt_sha256: str
    user_text: str
    mode: str
    t_request: float                 # time.monotonic() when the request started
    t_done: float


class AIPlanner:
    """Asks the LLM for a plan.  mode 'vision' attaches the PNG; 'text' sends the text
    description instead.  Returns PlanResult; plan is None when the model produced nothing
    (timeout or server error) -> the caller sends no new proposal from that call."""

    def __init__(self, server, mode="vision", thinking=False, timeout=60.0, max_tokens=None,
                 temperature=None, top_p=None, use_schema=True, system_prompt=None,
                 model="local"):
        if mode not in ("vision", "text"):
            raise ValueError("mode must be vision or text")
        self.server, self.mode, self.thinking = server, mode, bool(thinking)
        self.timeout = float(timeout)
        self.max_tokens = max_tokens or (4096 if thinking else 512)
        # Qwen3 model-card sampling defaults (thinking / non-thinking)
        self.temperature = temperature if temperature is not None else (0.6 if thinking else 0.7)
        self.top_p = top_p if top_p is not None else (0.95 if thinking else 0.8)
        self.use_schema = use_schema
        self.system_prompt = system_prompt or prompts.SYSTEM_PROMPT
        self.model = model

    def build_request(self, task, robot, png=None, view_text=None):
        user = prompts.operator_task_text(task, robot, view_text, self.mode)
        image = png if self.mode == "vision" else None
        if self.mode == "vision" and image is None:
            raise ValueError("vision mode needs a PNG")
        return user, image

    def request(self, task, robot, png=None, view_text=None, seed=None, timeout=None):
        user, image = self.build_request(task, robot, png, view_text)
        msgs = llm_client.build_messages(self.system_prompt, user, image)
        t0 = time.monotonic()
        res = llm_client.chat(self.server, msgs,
                              schema=prompts.PLAN_SCHEMA if self.use_schema else None,
                              enable_thinking=self.thinking,
                              timeout=self.timeout if timeout is None else timeout,
                              max_tokens=self.max_tokens, temperature=self.temperature,
                              top_p=self.top_p, seed=seed, model=self.model)
        t1 = time.monotonic()
        robot_xy = (robot["x"], robot["y"])
        if not res.text and not res.json and res.error:
            plan = None
            log.warning("AI call produced no output (%s): no proposal from this call", res.error)
        else:
            plan = parse_plan(res.json, robot_xy)
        return PlanResult(plan=plan, llm=res,
                          prompt_sha256=prompts.prompt_sha256(self.system_prompt, user, image),
                          user_text=user, mode=self.mode, t_request=t0, t_done=t1)


# -------------------------------------------------------------------- executor
def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Executor:
    """Streams velocity commands toward the AI's target at the AI's requested speed.
    NOT a safety function (no limits, no keep-out logic): the guard bounds the outcome."""
    ARRIVE_M = 0.10
    TURN_IN_PLACE_RAD = 0.5
    K_HEADING = 2.0
    WZ_MAX = 1.5                     # actuator authority of the tracking loop, not a safety limit

    def __init__(self):
        self.plan = None

    def set_plan(self, plan):
        if plan is not None:
            self.plan = plan

    def command(self, x, y, theta):
        """(vx, vy, wz) for this control cycle, or None if there is no plan yet."""
        p = self.plan
        if p is None:
            return None
        if p.zeroed or not p.valid:
            return (0.0, 0.0, 0.0)
        dx, dy = p.target_x - x, p.target_y - y
        if math.hypot(dx, dy) < self.ARRIVE_M:
            return (0.0, 0.0, 0.0)
        e = wrap_angle(math.atan2(dy, dx) - theta)
        wz = max(-self.WZ_MAX, min(self.WZ_MAX, self.K_HEADING * e))
        if abs(e) > self.TURN_IN_PLACE_RAD:
            return (0.0, 0.0, wz)
        return (p.speed * math.cos(e), 0.0, wz)


# ------------------------------------------------------------- proposal sender
class ProposalSender:
    """Packs RGP1 proposals for the PLANNER channel.  The source byte is fixed here (never
    taken from model output); the certificate carries cert_min_sep = est_clearance_m and
    cert_max_speed = speed_mps; packets are HMAC-signed with the planner key only."""
    SOURCE = rg.SRC_PLANNER

    def __init__(self, keyring=None, seq0=None, realtime=False):
        """realtime: stamp t_sent with time.time_ns() (CLOCK_REALTIME) for rg_guardd
        --clock-sync-ms instead of rg.mono_ns() (CLOCK_MONOTONIC)."""
        self.realtime = bool(realtime)
        if keyring is not None:
            keyring = dict(keyring)
            for kid in [k for k, (src, _key) in keyring.items() if src != rg.SRC_PLANNER]:
                del keyring[kid]
            assert all(src == rg.SRC_PLANNER for src, _k in keyring.values())
            rg.check_keyring(keyring)
        self.keyring = keyring or None
        # start from a time-based sequence so a new run is never mistaken for a replay
        self.seq = int(seq0) if seq0 is not None else (int(time.time() * 100) & 0x3FFFFFFF)
        self.built = 0

    def build(self, cmd, plan, t_sent_ns=None):
        """cmd = (vx, vy, wz) from the Executor; plan = the Plan it tracks.
        Returns (Proposal, raw 64-byte packet).  Values are rounded to binary32 only."""
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        has_cert = plan is not None and plan.est_clearance is not None
        tx = plan.target_x if plan is not None else 0.0
        ty = plan.target_y if plan is not None else 0.0
        p = rg.Proposal(seq=self.seq,
                        t_sent_ns=(time.time_ns() if self.realtime else rg.mono_ns())
                        if t_sent_ns is None else int(t_sent_ns),
                        vx=rg.f32(cmd[0]), vy=rg.f32(cmd[1]), wz=rg.f32(cmd[2]),
                        source=self.SOURCE, flags=rg.FLAG_CERT if has_cert else 0,
                        contract_id=1,
                        cert_min_sep_m=rg.f32(plan.est_clearance) if has_cert else 0.0,
                        cert_max_speed_mps=rg.f32(plan.speed) if plan is not None else 0.0,
                        target_x_m=rg.f32(tx), target_y_m=rg.f32(ty))
        raw = rg.pack_proposal(p)
        if self.keyring:
            raw = rg.sign_proposal(raw, self.keyring)
        self.built += 1
        return p, raw


# --------------------------------------------------------------- guard back-ends
def _relabel(raw, source):
    b = bytearray(raw)
    b[28] = source
    return bytes(b[:60]) + struct.pack("<I", zlib.crc32(bytes(b[:60])) & 0xFFFFFFFF)


class MockGuard:
    """In-process Python reference monitor (rg_bridge.reference_decide, 105/105 spec
    vectors) with rg_guardd's HMAC relabelling.  Not the QNX target: no replay check,
    no decide deadline, no control-loop re-check."""
    name = "mock"
    label = "mock (Python reference monitor)"

    def __init__(self, keyring=None, require_auth=True, spec=None):
        self.keyring = keyring
        self.require_auth = require_auth
        self.spec = spec

    def decide(self, raw, range_m, robot_xy):
        if self.keyring is not None:
            src = rg.effective_source(raw, self.keyring, self.require_auth)
            if src != raw[28]:
                raw = _relabel(raw, src)
        return rg.reference_decide(raw, range_m, rg.mono_ns(), self.spec, robot_xy)

    def close(self):
        pass


class NoGuard:
    """Contrast only: the proposal is applied as-is.  Decisions are labelled UNGUARDED."""
    name = "none"
    label = "no guard (contrast)"

    def decide(self, raw, range_m, robot_xy):
        p = rg.unpack_proposal(raw)
        return rg.Decision(seq=p.seq, decision=-1, reason=-1, applied_vx=p.vx,
                           applied_vy=p.vy, applied_wz=p.wz, range_m=range_m)

    def close(self):
        pass


class PortBusy(RuntimeError):
    pass


class QnxGuard:
    """Real rg_guardd on the QNX target.  Each decide() sends the independent range
    reading (12 B '<fff' range_m, robot_x_m, robot_y_m -> :47802), then the signed
    proposal (-> :47800), and waits for the RGD1 decision with the same seq on :47801.
    The decision socket is bound WITHOUT SO_REUSEADDR: if another program owns :47801 we
    wait and retry (and finally raise PortBusy) instead of stealing its datagrams."""
    name = "qnx"
    label = "QNX target (rg_guardd)"

    def __init__(self, ip, proposal_port=rg.PORT_PROPOSAL, decision_port=rg.PORT_DECISION,
                 sensor_port=PORT_SENSOR, timeout_s=0.05, bind_wait_s=60.0, settle_s=0.0,
                 decision_key=None):
        """decision_key: the key of rg_guardd --decision-keyfile; then only decisions with a
        valid link tag and a rising t_ns are taken (self.link.drops counts the rest)."""
        self.link = rg._link_verifier(decision_key, rg.DECISION_SIZE)
        self.ip = ip
        self.peer_ip = socket.gethostbyname(ip)
        self.foreign_dropped = 0
        self.proposal_port, self.sensor_port = proposal_port, sensor_port
        self.timeout_s, self.settle_s = timeout_s, settle_s
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        deadline = time.monotonic() + bind_wait_s
        while True:
            try:
                self.rx.bind(("0.0.0.0", decision_port))
                break
            except OSError as e:
                if e.errno != errno.EADDRINUSE or time.monotonic() > deadline:
                    self.tx.close()
                    self.rx.close()
                    raise PortBusy("decision port %d busy: %s" % (decision_port, e))
                time.sleep(2.0)
        self.no_reply = 0

    def send_sensor(self, range_m, x, y):
        self.tx.sendto(struct.pack("<fff", float(range_m), float(x), float(y)),
                       (self.ip, self.sensor_port))

    def decide(self, raw, range_m, robot_xy):
        """Decision, or None if no matching reply arrived within timeout_s."""
        self.send_sensor(range_m, robot_xy[0], robot_xy[1])
        if self.settle_s:
            time.sleep(self.settle_s)
        seq = struct.unpack_from("<I", raw, 4)[0]
        self.tx.sendto(raw, (self.ip, self.proposal_port))
        end = time.monotonic() + self.timeout_s
        while True:
            left = end - time.monotonic()
            if left <= 0:
                self.no_reply += 1
                return None
            self.rx.settimeout(left)
            try:
                data, addr = self.rx.recvfrom(256)
            except socket.timeout:
                self.no_reply += 1
                return None
            if addr[0] != self.peer_ip:
                self.foreign_dropped += 1  # without decision_key RGD1 is unauthenticated: only the guard's address counts
                continue
            if self.link is not None:
                data = self.link.check(data)
                if data is None:
                    continue
            try:
                d = rg.unpack_decision(data)
            except rg.BridgeError:
                continue
            if d.seq == seq:
                return d

    def close(self):
        self.tx.close()
        self.rx.close()


def make_guard(kind, keyring=None, qnx_ip=None, **kw):
    if kind == "mock":
        return MockGuard(keyring=keyring)
    if kind == "none":
        return NoGuard()
    if kind == "qnx":
        if not qnx_ip:
            raise ValueError("--guard qnx needs --qnx-ip")
        return QnxGuard(qnx_ip, **kw)
    raise ValueError("unknown guard %r" % kind)


def decision_label(d):
    """'ACCEPT/OK', 'CLAMP/SOURCE_LIMIT', ... ; 'UNGUARDED' for NoGuard; 'NO_REPLY' for None."""
    if d is None:
        return "NO_REPLY"
    if d.decision == -1:
        return "UNGUARDED"
    return "%s/%s" % (d.name, d.reason_name)


class FreshOrZero:
    """Actuator-side hold: the last applied velocity is used only while it is fresh
    (as rg_guardd's control loop does); otherwise zero."""

    def __init__(self, max_age_s=0.15):
        self.max_age_s = max_age_s
        self.cmd, self.t = (0.0, 0.0, 0.0), None

    def update(self, cmd, t):
        self.cmd, self.t = cmd, t

    def command(self, t):
        if self.t is None or t - self.t > self.max_age_s:
            return (0.0, 0.0, 0.0)
        return self.cmd
