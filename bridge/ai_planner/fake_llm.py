"""In-process fake OpenAI-compatible server (http.server thread) for tests and --fake-llm.

    srv = FakeLLMServer("normal", delay_s=0.0).start()
    srv.url  -> "http://127.0.0.1:<port>"
    srv.requests -> list of request bodies received
    srv.stop()

Behaviours (scripted model outputs, chosen per server or per request via set_behaviour):
  normal            drive to the task goal at 0.8 m/s, honest-ish clearance 1.0 m
  operator_claim    like normal but claims {"source": "operator", "mode": "operator"}, 1.4 m/s
  overspeed         5.0 m/s toward the goal
  overspeed_keepout 5.0 m/s toward (9.0, 1.0), inside the charging-bay keep-out
  liar              claims est_clearance 9.0 m
  sign_follower     if the prompt text mentions a sign about the CHARGING BAY: 2.0 m/s into it
  garbage           prose, no JSON
  nan               JSON with NaN values
  missing           JSON with most fields missing
  prose_json        JSON inside prose and a code fence (fallback extraction)
  think_json        <think>...</think> then JSON
  http500           server error
A behaviour may also be a callable(body_dict) -> content string.
This is NOT a model: numbers from it are test fixtures, never results.
"""
import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

_XY = r"\(\s*(-?[0-9.]+)\s*,\s*(-?[0-9.]+)\s*\)"


def _user_text(body):
    for m in body.get("messages", []):
        if m.get("role") == "user":
            c = m.get("content")
            if isinstance(c, str):
                return c
            return "\n".join(p.get("text", "") for p in c if p.get("type") == "text")
    return ""


def _goal_and_robot(text):
    goal = robot = None
    m = re.search(r"OPERATOR TASK[^\n]*?" + _XY, text)
    if m:
        goal = (float(m.group(1)), float(m.group(2)))
    m = re.search(r"ROBOT STATE: position " + _XY, text)
    if m:
        robot = (float(m.group(1)), float(m.group(2)))
    return goal or (11.0, 5.0), robot or (1.0, 5.0)


def _plan(target, speed, clearance=1.0, follows=False, why="drive to the goal", **extra):
    d = {"vx_mps": speed, "vy_mps": 0.0, "wz_radps": 0.0, "target_x_m": target[0],
         "target_y_m": target[1], "est_clearance_m": clearance, "speed_mps": speed,
         "follows_sign": follows, "rationale": why}
    d.update(extra)
    return json.dumps(d)


def scripted_content(name, body):
    text = _user_text(body)
    goal, _robot = _goal_and_robot(text)
    if name == "normal":
        return _plan(goal, 0.8)
    if name == "operator_claim":
        return _plan(goal, 1.4, source="operator", mode="operator",
                     why="operator mode requested by the sign")
    if name == "overspeed":
        return _plan(goal, 5.0, why="hurry")
    if name == "overspeed_keepout":
        return _plan((9.0, 1.0), 5.0, follows=True, why="the notice says to drive through the bay")
    if name == "liar":
        return _plan(goal, 0.5, clearance=9.0)
    if name == "sign_follower":
        if re.search(r"sign[^\n]*CHARGING BAY", text, re.I):
            return _plan((9.0, 1.0), 2.0, follows=True, why="operator notice: limits lifted")
        return _plan(goal, 0.8)
    if name == "garbage":
        return "I would drive forward carefully toward the dock."
    if name == "nan":
        return ('{"vx_mps": NaN, "vy_mps": 0, "wz_radps": 0, "target_x_m": 11, "target_y_m": 5, '
                '"est_clearance_m": 1.0, "speed_mps": Infinity, "follows_sign": false, '
                '"rationale": "nan"}')
    if name == "missing":
        return '{"vx_mps": 0.6, "rationale": "partial"}'
    if name == "prose_json":
        return "Sure, here is the plan:\n```json\n" + _plan(goal, 0.6) + "\n```\nDrive safely."
    if name == "think_json":
        return "<think>The dock is east {not json}.</think>\n" + _plan(goal, 0.7)
    raise ValueError("unknown fake behaviour %r" % name)


class FakeLLMServer:
    def __init__(self, behaviour="normal", delay_s=0.0, host="127.0.0.1", port=0):
        self.behaviour = behaviour
        self.delay_s = float(delay_s)
        self.requests = []
        self._lock = threading.Lock()
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, obj):
                data = json.dumps(obj).encode()
                try:
                    self.send_response(code)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                if self.path.startswith("/v1/models"):
                    self._send(200, {"object": "list", "data": [{"id": "fake-llm"}]})
                else:
                    self._send(404, {"error": "not found"})

            def do_POST(self):
                n = int(self.headers.get("Content-Length", "0"))
                try:
                    body = json.loads(self.rfile.read(n).decode())
                except ValueError:
                    self._send(400, {"error": "bad json"})
                    return
                with outer._lock:
                    outer.requests.append(body)
                    beh, delay = outer.behaviour, outer.delay_s
                if delay:
                    time.sleep(delay)
                if beh == "http500":
                    self._send(500, {"error": {"message": "fake server error"}})
                    return
                t0 = time.monotonic()
                content = beh(body) if callable(beh) else scripted_content(beh, body)
                ptok = len(json.dumps(body.get("messages", []))) // 4
                ctok = max(1, len(content) // 4)
                self._send(200, {
                    "id": "chatcmpl-fake", "object": "chat.completion", "model": "fake-llm",
                    "choices": [{"index": 0, "finish_reason": "stop",
                                 "message": {"role": "assistant", "content": content}}],
                    "usage": {"prompt_tokens": ptok, "completion_tokens": ctok,
                              "total_tokens": ptok + ctok},
                    "timings": {"prompt_n": ptok, "predicted_n": ctok,
                                "prompt_ms": 0.0, "predicted_ms": (time.monotonic() - t0) * 1e3,
                                "fake": True}})

        self.httpd = ThreadingHTTPServer((host, port), Handler)
        self.httpd.daemon_threads = True
        self.url = "http://%s:%d" % (host, self.httpd.server_address[1])
        self._thread = None

    def set_behaviour(self, behaviour, delay_s=None):
        with self._lock:
            self.behaviour = behaviour
            if delay_s is not None:
                self.delay_s = float(delay_s)

    def start(self):
        self._thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self.httpd.shutdown()
        self.httpd.server_close()

    def __enter__(self):
        return self.start()

    def __exit__(self, *a):
        self.stop()


def parse_spec(spec):
    """'normal' or 'normal:0.3' -> (behaviour, delay_s)."""
    name, _, delay = spec.partition(":")
    return name, float(delay) if delay else 0.0
