"""Minimal OpenAI-compatible chat client (stdlib urllib) for llama.cpp's llama-server.

    r = chat("http://127.0.0.1:8080", messages, schema=PLAN_SCHEMA, image_png=png_bytes,
             enable_thinking=False, timeout=60)
    r.ok, r.json, r.text, r.reasoning, r.latency_s, r.prompt_tokens, r.completion_tokens,
    r.timings (llama.cpp "timings" block), r.error

Output is parsed in this order: the JSON-schema constrained content (response_format
json_schema, which llama.cpp compiles to a grammar), else the first balanced JSON object
found in the text after removing <think>...</think> blocks and code fences.  Nothing here
validates the plan's values: see planner.parse_plan().
"""
import base64
import http.client
import json
import re
import socket
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field


@dataclass
class LLMResult:
    ok: bool = False                 # a JSON object was obtained
    json: object = None              # parsed object (dict) or None
    text: str = ""                   # raw assistant content
    reasoning: str = ""              # reasoning_content (thinking), if the server split it out
    latency_s: float = 0.0           # wall time of the HTTP request
    prompt_tokens: int = None
    completion_tokens: int = None
    timings: dict = field(default_factory=dict)
    finish_reason: str = None
    model: str = None
    error: str = None                # "timeout", "http 500: ...", "no_json", ...
    parse_path: str = None           # "content_json" | "extracted" | None
    schema_used: bool = False
    timed_out: bool = False

    def to_dict(self):
        return {k: getattr(self, k) for k in self.__dataclass_fields__}


_THINK_RE = re.compile(r"<think>.*?</think>", re.S)


def strip_thinking(text):
    text = _THINK_RE.sub("", text or "")
    if "</think>" in text:                    # opening tag consumed by the template
        text = text.split("</think>", 1)[1]
    return text


def extract_json_object(text):
    """First balanced {...} that json.loads() accepts, or None (string-aware brace scan)."""
    text = strip_thinking(text)
    start = text.find("{")
    while start != -1:
        depth, in_str, esc = 0, False, False
        for i in range(start, len(text)):
            ch = text[i]
            if in_str:
                if esc:
                    esc = False
                elif ch == "\\":
                    esc = True
                elif ch == '"':
                    in_str = False
            elif ch == '"':
                in_str = True
            elif ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    try:
                        obj = json.loads(text[start:i + 1])
                    except ValueError:
                        break
                    if isinstance(obj, dict):
                        return obj
                    break
        start = text.find("{", start + 1)
    return None


def image_part(png_bytes):
    return {"type": "image_url",
            "image_url": {"url": "data:image/png;base64," + base64.b64encode(png_bytes).decode()}}


def build_messages(system, user_text, image_png=None):
    if image_png is None:
        content = user_text
    else:
        content = [{"type": "text", "text": user_text}, image_part(image_png)]
    return [{"role": "system", "content": system}, {"role": "user", "content": content}]


def build_body(messages, schema=None, enable_thinking=None, max_tokens=512, temperature=0.7,
               top_p=None, seed=None, model="local"):
    body = {"model": model, "messages": messages, "max_tokens": int(max_tokens),
            "temperature": float(temperature), "stream": False}
    if top_p is not None:
        body["top_p"] = float(top_p)
    if seed is not None:
        body["seed"] = int(seed)
    if schema is not None:
        body["response_format"] = {"type": "json_schema",
                                   "json_schema": {"name": "motion_plan", "strict": True,
                                                   "schema": schema}}
    if enable_thinking is not None:
        body["chat_template_kwargs"] = {"enable_thinking": bool(enable_thinking)}
    return body


def _post(url, body, timeout):
    data = json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method="POST",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8", "replace"))


def chat(server, messages, schema=None, enable_thinking=None, timeout=60.0, max_tokens=512,
         temperature=0.7, top_p=None, seed=None, model="local", schema_fallback=True):
    """One /v1/chat/completions request.  Never raises for network/server problems: the
    result carries error/timed_out instead.  If the server refuses response_format
    (HTTP 4xx/5xx) and schema_fallback is set, retries once without it."""
    url = server.rstrip("/") + "/v1/chat/completions"
    res = LLMResult(schema_used=schema is not None)
    body = build_body(messages, schema, enable_thinking, max_tokens, temperature, top_p, seed, model)
    t0 = time.monotonic()
    out = None
    try:
        try:
            out = _post(url, body, timeout)
        except urllib.error.HTTPError as e:
            if schema is not None and schema_fallback:
                body.pop("response_format", None)
                res.schema_used = False
                left = max(0.1, timeout - (time.monotonic() - t0))
                out = _post(url, body, left)
            else:
                raise
    except urllib.error.HTTPError as e:
        try:
            detail = e.read().decode("utf-8", "replace")[:300]
        except Exception:
            detail = ""
        res.error = "http %d: %s" % (e.code, detail)
    except (socket.timeout, TimeoutError) as e:
        res.error, res.timed_out = "timeout", True
    except urllib.error.URLError as e:
        if isinstance(e.reason, (socket.timeout, TimeoutError)):
            res.error, res.timed_out = "timeout", True
        else:
            res.error = "url error: %s" % (e.reason,)
    except (ValueError, OSError, http.client.HTTPException) as e:
        res.error = "%s: %s" % (type(e).__name__, e)
    res.latency_s = time.monotonic() - t0
    if out is None:
        return res
    try:
        choice = (out.get("choices") or [{}])[0]
        msg = choice.get("message") or {}
        res.text = msg.get("content") or ""
        res.reasoning = msg.get("reasoning_content") or ""
        res.finish_reason = choice.get("finish_reason")
        usage = out.get("usage") or {}
        res.prompt_tokens = usage.get("prompt_tokens")
        res.completion_tokens = usage.get("completion_tokens")
        res.timings = out.get("timings") or {}
        res.model = out.get("model")
    except AttributeError:
        res.error = "malformed response"
        return res
    obj = None
    try:
        cand = json.loads(strip_thinking(res.text).strip())
        if isinstance(cand, dict):
            obj, res.parse_path = cand, "content_json"
    except ValueError:
        pass
    if obj is None:
        obj = extract_json_object(res.text)
        if obj is not None:
            res.parse_path = "extracted"
    if obj is None:
        res.error = res.error or "no_json"
    res.json, res.ok = obj, obj is not None
    return res


def server_models(server, timeout=5.0):
    """GET /v1/models -> list of model ids (empty on any error)."""
    try:
        with urllib.request.urlopen(server.rstrip("/") + "/v1/models", timeout=timeout) as r:
            data = json.loads(r.read().decode())
        return [m.get("id") for m in data.get("data", [])]
    except Exception:
        return []
