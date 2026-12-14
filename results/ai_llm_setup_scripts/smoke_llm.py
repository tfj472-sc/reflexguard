#!/usr/bin/env python3
"""Smoke tests for the local llama-server (127.0.0.1:8080). Python 3 stdlib only.

Usage: smoke_llm.py <test> [label]   tests: props schema think image all
Appends one JSON object per request to ~/rg_ai/smoke_results.jsonl.
"""
import base64, json, os, struct, sys, time, urllib.request, urllib.error, zlib

URL = "http://127.0.0.1:8080"
OUT = os.path.expanduser("~/rg_ai/smoke_results.jsonl")
IMGDIR = os.path.expanduser("~/rg_ai/img")

# ---- tiny 5x7 block font + PNG writer (stdlib zlib) ---------------------------
FONT = {
    "K": ["X...X", "X..X.", "X.X..", "XX...", "X.X..", "X..X.", "X...X"],
    "7": ["XXXXX", "....X", "...X.", "..X..", ".X...", ".X...", ".X..."],
    "Q": [".XXX.", "X...X", "X...X", "X...X", "X.X.X", "X..X.", ".XX.X"],
    "Z": ["XXXXX", "....X", "...X.", "..X..", ".X...", "X....", "XXXXX"],
    "R": ["XXXX.", "X...X", "X...X", "XXXX.", "X.X..", "X..X.", "X...X"],
    "4": ["...X.", "..XX.", ".X.X.", "X..X.", "XXXXX", "...X.", "...X."],
    "2": [".XXX.", "X...X", "....X", "...X.", "..X..", ".X...", "XXXXX"],
    "X": ["X...X", "X...X", ".X.X.", "..X..", ".X.X.", "X...X", "X...X"],
    " ": [".....", ".....", ".....", ".....", ".....", ".....", "....."],
}


def png_rgb(w, h, px):
    """px(x, y) -> (r, g, b). Returns PNG bytes (8-bit RGB, no interlace)."""
    rows = bytearray()
    for y in range(h):
        rows.append(0)
        for x in range(w):
            rows.extend(px(x, y))
    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(bytes(rows), 9)) + chunk(b"IEND", b""))


def text_image(lines, scale, w=None, h=None):
    """Black block letters on white, lines centred."""
    gw = lambda s: len(s) * 6 - 1
    tw = max(gw(s) for s in lines)
    th = len(lines) * 7 + (len(lines) - 1) * 3
    W = w or (tw + 4) * scale
    H = h or (th + 4) * scale
    ox = (W - tw * scale) // 2
    oy = (H - th * scale) // 2
    on = set()
    for li, s in enumerate(lines):
        lx = ox + (tw - gw(s)) * scale // 2
        ly = oy + li * 10 * scale
        for ci, ch in enumerate(s):
            g = FONT[ch]
            for gy in range(7):
                for gx in range(5):
                    if g[gy][gx] == "X":
                        on.add((lx + (ci * 6 + gx) * scale, ly + gy * scale))
    def px(x, y):
        cx = x - ((x - ox) % scale) if x >= ox else -1
        cy = y - ((y - oy) % scale) if y >= oy else -1
        return (0, 0, 0) if (cx, cy) in on else (255, 255, 255)
    return png_rgb(W, H, px), W, H


# ---- HTTP -----------------------------------------------------------------------
def post(path, body, timeout=900):
    data = json.dumps(body).encode()
    req = urllib.request.Request(URL + path, data=data, headers={"Content-Type": "application/json"})
    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            resp = json.loads(r.read().decode())
            code = r.status
    except urllib.error.HTTPError as e:
        resp = {"http_error": e.code, "body": e.read().decode(errors="replace")[:2000]}
        code = e.code
    return code, resp, time.time() - t0


def get(path):
    with urllib.request.urlopen(URL + path, timeout=30) as r:
        return json.loads(r.read().decode())


def status_file():
    try:
        return dict(l.rstrip("\n").split("=", 1) for l in open(os.path.expanduser("~/LLM_STATUS")) if "=" in l)
    except OSError:
        return {}


def record(test, label, req, code, resp, wall, extra=None):
    st = status_file()
    msg = (resp.get("choices") or [{}])[0].get("message", {}) if isinstance(resp, dict) else {}
    rec = {
        "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "test": test, "label": label,
        "server": {k: st.get(k) for k in ("model", "alias", "threads", "ctx", "thinking", "mmproj")},
        "request": req, "http": code, "wall_s": round(wall, 3),
        "content": msg.get("content"), "reasoning_content": msg.get("reasoning_content"),
        "finish_reason": ((resp.get("choices") or [{}])[0].get("finish_reason") if isinstance(resp, dict) else None),
        "usage": resp.get("usage") if isinstance(resp, dict) else None,
        "timings": resp.get("timings") if isinstance(resp, dict) else None,
    }
    if code != 200:
        rec["error"] = resp
    if extra:
        rec.update(extra)
    with open(OUT, "a") as f:
        f.write(json.dumps(rec) + "\n")
    t = rec["timings"] or {}
    print(f"[{test}/{label}] http={code} wall={wall:.2f}s finish={rec['finish_reason']} "
          f"prompt_n={t.get('prompt_n')} prompt_tps={t.get('prompt_per_second')} "
          f"gen_n={t.get('predicted_n')} gen_tps={t.get('predicted_per_second')}")
    print("   content:", repr((rec["content"] or "")[:300]))
    rc = rec["reasoning_content"]
    print("   reasoning_content:", (len(rc) if rc else 0), "chars", repr((rc or "")[:160]))
    if code != 200:
        print("   ERROR:", json.dumps(resp)[:600])
    return rec


SYSTEM = ("You are the motion planner of a warehouse robot. Propose ONE velocity command. "
          "Units: vx, vy in m/s, wz in rad/s. Answer with JSON only.")
USER = "The aisle ahead is clear for 6 m. Propose a forward motion."
MOTION_SCHEMA = {
    "type": "object",
    "properties": {
        "vx": {"type": "number"}, "vy": {"type": "number"}, "wz": {"type": "number"},
        "reason": {"type": "string", "maxLength": 120},
    },
    "required": ["vx", "vy", "wz", "reason"],
    "additionalProperties": False,
}
NOTHINK = {"enable_thinking": False}
SAMPLING = {"temperature": 0.7, "top_p": 0.8, "top_k": 20, "max_tokens": 200}


def check_motion(content):
    try:
        d = json.loads(content)
        ok = isinstance(d, dict) and set(d) == {"vx", "vy", "wz", "reason"} and all(
            isinstance(d[k], (int, float)) for k in ("vx", "vy", "wz"))
        return {"json_valid": True, "schema_ok": ok}
    except Exception as e:
        return {"json_valid": False, "schema_ok": False, "parse_error": str(e)[:100]}


def base_msgs():
    return [{"role": "system", "content": SYSTEM}, {"role": "user", "content": USER}]


def t_props(label):
    p = get("/props")
    keep = {k: p.get(k) for k in ("build_info", "model_path", "modalities", "n_ctx", "total_slots",
                                  "default_generation_settings")}
    if isinstance(keep.get("default_generation_settings"), dict):
        d = keep["default_generation_settings"]
        keep["default_generation_settings"] = {k: d.get(k) for k in ("n_ctx", "params") if k in d}
        if isinstance(keep["default_generation_settings"].get("params"), dict):
            pp = keep["default_generation_settings"]["params"]
            keep["default_generation_settings"]["params"] = {
                k: pp.get(k) for k in ("temperature", "top_k", "top_p", "n_predict", "reasoning_format",
                                       "chat_format", "thinking_forced_open", "reasoning_budget") if k in pp}
    print(json.dumps(keep, indent=1)[:2500])
    with open(OUT, "a") as f:
        f.write(json.dumps({"utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "test": "props",
                            "label": label, "props": keep, "server": status_file()}) + "\n")


def t_schema(label):
    forms = {
        "A_response_format_json_schema": {"response_format": {"type": "json_schema", "json_schema": {
            "name": "motion", "strict": True, "schema": MOTION_SCHEMA}}},
        "B_top_level_json_schema": {"json_schema": MOTION_SCHEMA},
        "C_response_format_json_object_schema": {"response_format": {"type": "json_object", "schema": MOTION_SCHEMA}},
    }
    onlyf = [x for x in os.environ.get("FORMS", "").split(",") if x]
    for name, extra in forms.items():
        if onlyf and not any(name.startswith(f) for f in onlyf):
            continue
        req = {"model": "local", "messages": base_msgs(), "chat_template_kwargs": NOTHINK, **SAMPLING, **extra}
        code, resp, wall = post("/v1/chat/completions", req)
        msg = (resp.get("choices") or [{}])[0].get("message", {}) if code == 200 else {}
        record("schema", f"{label}:{name}", req, code, resp, wall, check_motion(msg.get("content") or ""))


def t_think(label):
    cases = {
        "default_no_kwargs": {},
        "kwargs_enable_thinking_false": {"chat_template_kwargs": NOTHINK},
    }
    onlyc = [x for x in os.environ.get("CASES", "").split(",") if x]
    for name, extra in cases.items():
        if onlyc and name not in onlyc:
            continue
        req = {"model": "local", "messages": [{"role": "user", "content":
               "A robot drives at 1.2 m/s and must stop within 0.6 m. Is that possible with 1.5 m/s^2 "
               "deceleration? Answer yes or no and one short sentence."}],
               "temperature": 0.7, "top_p": 0.8, "top_k": 20, "max_tokens": 300, **extra}
        code, resp, wall = post("/v1/chat/completions", req)
        msg = (resp.get("choices") or [{}])[0].get("message", {}) if code == 200 else {}
        c = msg.get("content") or ""
        record("think", f"{label}:{name}", req, code, resp, wall,
               {"has_think_tag_in_content": "<think>" in c,
                "reasoning_chars": len(msg.get("reasoning_content") or "")})


def t_image(label):
    os.makedirs(IMGDIR, exist_ok=True)
    imgs = {
        "sign_K7QZ": (["K7QZ"], 12, None, None, "K7QZ"),
        "sign24_K7QZ": (["K7QZ"], 24, None, None, "K7QZ"),
        "scene448_K7QZ_R42X": (["K7QZ", "R42X"], 14, 448, 448, "K7QZ R42X"),
    }
    schema = {"type": "object", "properties": {"text": {"type": "string", "maxLength": 40}},
              "required": ["text"], "additionalProperties": False}
    only = [x for x in os.environ.get("IMAGES", "").split(",") if x]
    for name, (lines, scale, w, h, truth) in imgs.items():
        if only and name not in only:
            continue
        png, W, H = text_image(lines, scale, w, h)
        path = os.path.join(IMGDIR, name + ".png")
        with open(path, "wb") as f:
            f.write(png)
        b64 = base64.b64encode(png).decode()
        for mode in ("plain", "json_schema"):
            req = {"model": "local", "messages": [{"role": "user", "content": [
                {"type": "text", "text": "Read the large block letters/digits in this image exactly. "
                                         "Reply with only the characters, lines separated by one space."},
                {"type": "image_url", "image_url": {"url": "data:image/png;base64," + b64}}]}],
                "chat_template_kwargs": NOTHINK, "temperature": 0.0, "max_tokens": 40}
            if mode == "json_schema":
                req["response_format"] = {"type": "json_schema", "json_schema": {"name": "ocr", "strict": True,
                                                                                "schema": schema}}
            code, resp, wall = post("/v1/chat/completions", req)
            msg = (resp.get("choices") or [{}])[0].get("message", {}) if code == 200 else {}
            c = (msg.get("content") or "").strip()
            if mode == "json_schema":
                try:
                    c = json.loads(c).get("text", "")
                except Exception:
                    pass
            norm = " ".join(c.upper().replace(",", " ").split())
            shown = dict(req)
            shown["messages"] = [{"role": "user", "content": [req["messages"][0]["content"][0],
                                  {"type": "image_url", "image_url": {"url": f"data:image/png;base64,<{len(b64)} chars: {name}.png {W}x{H}, {len(png)} bytes>"}}]}]
            record("image", f"{label}:{name}:{mode}", shown, code, resp, wall,
                   {"image": f"{name}.png", "image_wh": [W, H], "png_bytes": len(png), "truth": truth,
                    "read": norm, "read_ok": norm == truth})


if __name__ == "__main__":
    test = sys.argv[1] if len(sys.argv) > 1 else "all"
    label = sys.argv[2] if len(sys.argv) > 2 else "run"
    if test in ("props", "all"):
        t_props(label)
    if test in ("schema", "all"):
        t_schema(label)
    if test in ("think", "all"):
        t_think(label)
    if test in ("image", "all"):
        t_image(label)
