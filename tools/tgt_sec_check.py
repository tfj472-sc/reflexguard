#!/usr/bin/env python3
"""Target check of the link-tag flags: rg_guardd --require-auth --drop-unauth --decision-keyfile
--percept-keyfile with root-only key files and --run-as 1000:1000, and rg_gate --plant-keyfile.

Run on the build VM from a release tree built with `make qnx`, holding ~/qnx_target.lock:
    python3 tools/tgt_sec_check.py
The tags of the guard's decisions and of the gate's RGM1 frames are verified here, on the VM.
Prints one line per check, then TGT_SEC n/n PASS|FAIL. The link key is a fixed test key.
Not covered: rg_perceptd --keyfile and rg_guardd --clock-sync-ms.
Output of 2026-12-12: results/link_auth_3cdf619_qnx_target_2026-12-12.txt."""
import os, socket, subprocess, sys, time
sys.path.insert(0, os.path.join(os.getcwd(), "bridge"))
import rg_bridge as rg      # noqa: E402
import rg_linkauth as la    # noqa: E402

QNX, VM_IP = "192.168.122.146", "192.168.122.1"
O = ["-o", "StrictHostKeyChecking=no", "-o", "UserKnownHostsFile=/dev/null", "-o", "LogLevel=ERROR", "-o", "ConnectTimeout=10"]
T = "qnxuser@" + QNX
KEY = bytes(range(32))   # link key, test only
# Target files of this check. A run that stops early leaves the key files root 0400, and the next
# run's copies would then fail, so they are removed before the run as well as after it.
CLEAN = "rm -f /tmp/rg_guardd_sec /tmp/rg_gate_sec /tmp/k_sec.txt /tmp/l_sec.txt /tmp/g_sec.log /tmp/gt_sec.log"
res = []

def sh(cmd, timeout=60):
    r = subprocess.run(["sshpass", "-p", "qnxuser", "ssh"] + O + [T, cmd], capture_output=True, text=True,
                       timeout=timeout, stdin=subprocess.DEVNULL)
    return r.stdout + r.stderr

def sudo(cmd, timeout=60):
    return sh("echo qnxuser | sudo -S -p '' sh -c '%s'" % cmd, timeout)

def put(src, dst):
    subprocess.run(["sshpass", "-p", "qnxuser", "scp"] + O + [src, T + ":" + dst], check=True, timeout=120,
                   stdin=subprocess.DEVNULL)

def check(name, ok, detail=""):
    res.append(bool(ok))
    print("  %s %s%s" % ("PASS" if ok else "FAIL", name, (": " + detail) if detail else ""), flush=True)

sudo(CLEAN)
with open("/tmp/l_sec.txt", "w") as f:
    f.write(KEY.hex() + "\n")
put("build/rg_guardd", "/tmp/rg_guardd_sec"); put("build/rg_gate", "/tmp/rg_gate_sec")
put("qnx/config/demo-keys.txt", "/tmp/k_sec.txt"); put("/tmp/l_sec.txt", "/tmp/l_sec.txt")
print(sudo("chown root:root /tmp/k_sec.txt /tmp/l_sec.txt && chmod 0400 /tmp/k_sec.txt /tmp/l_sec.txt && ls -l /tmp/k_sec.txt /tmp/l_sec.txt").strip())
kid = pk = None
for ln in open("qnx/config/demo-keys.txt"):
    w = ln.split()
    if len(w) == 3 and not ln.startswith("#") and w[1] == "planner":
        kid, pk = int(w[0]), bytes.fromhex(w[2])

print("guard: --require-auth --drop-unauth --decision-keyfile --percept-keyfile; keys root 0400; --run-as 1000:1000")
t0 = time.time()
sudo("nohup /tmp/rg_guardd_sec --seconds 10 --run-as 1000:1000 --keyfile /tmp/k_sec.txt --require-auth --drop-unauth"
     " --decision-keyfile /tmp/l_sec.txt --percept-keyfile /tmp/l_sec.txt > /tmp/g_sec.log 2>&1 &")
time.sleep(1.5)
rx = rg.DecisionReceiver(rg.PORT_DECISION, bind="0.0.0.0", link_key=KEY)
signed = rg.ProposalSender(QNX, keyring={kid: (rg.SRC_PLANNER, pk)})
plain = rg.ProposalSender(QNX)
try:
    signed.send_range(5.0); time.sleep(0.1)
    got = [rx.recv(timeout=1.0, seq=signed.send(0.3).seq) for _ in range(5)]
    check("signed proposals get tagged decisions that verify here", all(d is not None for d in got),
          "%d/5" % sum(d is not None for d in got))
    nun = sum(rx.recv(timeout=0.5, seq=plain.send(0.3).seq) is not None for _ in range(5))
    check("unsigned proposals get no decision (--drop-unauth)", nun == 0, "%d/5 answered" % nun)
    check("no decision refused by the link check", sum(rx.link.drops.values()) == 0, str(rx.link.drops))
finally:
    signed.close(); plain.close(); rx.close()
time.sleep(max(0.0, t0 + 11.5 - time.time()))
log = sudo("cat /tmp/g_sec.log")
for ln in log.splitlines():
    if "link tag" in ln or "refus" in ln.lower():
        print("   log:", ln[:200])
stats = [ln for ln in log.splitlines() if ln.startswith("STATS")]
last = stats[-1] if stats else ""
check("guard read the root-only key files, then ran as uid 1000",
      "decisions carry a link tag" in log and "perception status must carry" in log and bool(stats))
check("unauth_dropped=5 in STATS", " unauth_dropped=5" in last, str([s for s in last.split(" | ") if "auth" in s][:1]))

print("gate: --plant-keyfile; RGM1 to this VM, tags checked here")
ver = la.LinkVerifier(KEY, 72)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("0.0.0.0", 47804)); s.settimeout(0.5)
sudo("nohup /tmp/rg_gate_sec --plant %s:47804 --plant-keyfile /tmp/l_sec.txt --run-as 1004:1004 --seconds 3"
     " --dev /dev/rg_motor_sec > /tmp/gt_sec.log 2>&1 &" % VM_IP)
ok = 0; t_end = time.time() + 6
while time.time() < t_end:
    try:
        data, _ = s.recvfrom(256)
    except socket.timeout:
        continue
    ok += ver.check(data) is not None
s.close()
glog = sudo("cat /tmp/gt_sec.log")
for ln in glog.splitlines():
    if "link tag" in ln or "error" in ln.lower() or "fail" in ln.lower():
        print("   gate log:", ln[:200])
check("RGM1 frames from the target verify here", ok > 0 and sum(ver.drops.values()) == 0, "ok=%d drops=%s" % (ok, ver.drops))
sudo(CLEAN)
os.remove("/tmp/l_sec.txt")
print("TGT_SEC %d/%d %s" % (sum(res), len(res), "PASS" if all(res) else "FAIL"))
