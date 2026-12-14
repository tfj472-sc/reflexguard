#!/usr/bin/env python3
"""Check that the proof inputs in this tree are the files the cited CBMC runs proved.

Stdlib only, well under a second; part of `make host-test`.

  python3 tools/check_proof_pins.py

tools/proof_pins.sha256 (the format of `shasum -a 256`) pins the sha256 of every source, harness
and runner of the CBMC runs the docs cite. A '# results: <file>' line names the results file of
the pins below it. Every hash that results file records right after a pinned path ('<path> sha256
<hex>', '<path> <hex>' or '<path> (<hex>', 16 to 64 hex digits) must agree with the pin, and it
must record at least one, so the pins cannot drift from what the results files record.

Prints 'PROOF_PINS n/n match (<results files>)' and exits 0. Otherwise prints a 'PROOF_PINS FAIL'
line for each file that is not the proved one (and for each disagreement with a results file),
then the count line, and exits 1.
"""
import hashlib
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PINS = "tools/proof_pins.sha256"
REDO = "re-run the proofs and record new results, then update " + PINS


def read(rel):
    with open(os.path.join(ROOT, rel), "rb") as f:
        return f.read()


def load_pins():
    """[(results file, sha256, path)] in the order of the pin list."""
    pins, results = [], None
    for n, line in enumerate(read(PINS).decode("utf-8").splitlines(), 1):
        if line.startswith("# results: "):
            results = line[len("# results: "):].strip()
        elif line and not line.startswith("#"):
            m = re.fullmatch(r"([0-9a-f]{64})  (\S+)", line)
            if not m or not results:
                sys.exit("PROOF_PINS ERROR %s:%d: expected '<sha256>  <path>' below a "
                         "'# results:' line" % (PINS, n))
            pins.append((results, m.group(1), m.group(2)))
    if not pins:
        sys.exit("PROOF_PINS ERROR %s pins no file" % PINS)
    return pins


def main():
    pins = load_pins()
    texts, recorded, fails, ok = {}, {}, [], 0
    for results, pin, rel in pins:
        if results not in texts:
            try:
                texts[results] = read(results).decode("utf-8")
            except OSError:
                texts[results] = ""
                fails.append("%s (named in %s) is missing" % (results, PINS))
            recorded[results] = 0
        for rec in re.findall(re.escape(rel) + r" (?:sha256 )?\(?([0-9a-f]{16,64})(?![0-9a-f])",
                              texts[results]):
            recorded[results] += 1
            if not pin.startswith(rec):
                fails.append("%s pins %s as %s..., but %s records %s" % (PINS, rel, pin[:16], results, rec))
        try:
            now = hashlib.sha256(read(rel)).hexdigest()
        except OSError:
            now = None
        if now == pin:
            ok += 1
        else:
            fails.append("%s is not the file the run of %s proved (%s; proved %s...): %s"
                         % (rel, results, "missing" if now is None else "now " + now[:16] + "...",
                            pin[:16], REDO))
    for results, n in recorded.items():
        if texts[results] and n == 0:
            fails.append("%s records no hash of the files pinned to it" % results)
    for line in fails:
        print("PROOF_PINS FAIL " + line)
    print("PROOF_PINS %s%d/%d match (%s)" % ("FAIL " if fails else "", ok, len(pins), ", ".join(texts)))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
