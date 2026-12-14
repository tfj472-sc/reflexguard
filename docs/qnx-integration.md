# QNX integration: SLM, security policies and abilities

How ReflexGuard is set up to run as a hardened QNX 8.0 service. **SLM** starts and
restarts it (restart recorded with the guard-only `qnx/config/slm-test-guardd.xml`).
A **security policy** (secpol; compiled with `secpolcompile`, not yet booted in a
`--secpol=secure` image) is written to give each SLM-launched process a type with
only the rights it needs. Started as root with `--run-as`, the daemon keeps its two
**procnto abilities** and drops root. It then denies and locks every remaining root
ability and the abilities it could use to regain privileges or to start processes.
Inside the daemon, the control loop's period timer sends its pulse at priority 60 on a
channel created with `_NTO_CHF_FIXED_PRIORITY`; our per-cycle self-check recorded FIFO 60
on the target (`ctl_prio_bad=0`, `ctl_prio_min=60`). The 2026-11-30 fixes and target re-runs are
listed in [docs/evidence-2026-11-30.md](evidence-2026-11-30.md).

Statements about QNX behaviour were checked against the official QNX 8.0
documentation (links below). Statements about ReflexGuard describe the code and
configuration in this repository, and target results are cited from `results/`.
Anything not confirmed is marked **UNVERIFIED**, as in
`qnx/config/secpol/reflexguard.policy`.

The threads of `rg_guardd`, `rg_gate` and `rg_perceptd` are listed in
[qnx-threads.md](qnx-threads.md), each with its priority, its CPU and the recorded values, together
with what each SLM file sets.

## Files

| File | Purpose |
|---|---|
| `qnx/config/slm-reflexguard.xml` | **A pre-gate sketch, never run and not runnable as is.** SLM components `rg_range_sensor` → `rg_guardd` → `rg_telemetry`, plus restart policy. It has no `rg_gate` component and starts the guard without `--gate`; the sensor and telemetry programs are not written yet; the guard's `waitfor` names `/dev/reflexguard/status`, which `rg_guardd` does not create. The SLM files that ran on the target are the two below |
| `qnx/config/slm-test-guardd.xml` | Guard-only SLM file used for the recorded restart run (`--run-as 1000:1000`, logs in `/tmp`; results/slm_restart_qnx_target_2026-11-30.txt) |
| `qnx/config/slm-gate.xml` | Test SLM template for `rg_gate` + `rg_guardd --run-as 1001:1001 --gate`, filled in per run by `tools/gate_test.sh` (T9 and kill9 in results/gate_3cdf619_qnx_target_2026-12-11.txt; earlier in results/gate_88898c8_qnx_target_2026-12-03.txt) |
| `qnx/config/secpol/reflexguard.policy` | Policy types `rg_guardd_t`, `rg_status_t`, `rg_range_sensor_t`, `rg_telemetry_t`, `ai_bridge_peer_t` |
| `qnx/src/rg_privileges.{h,c}` | Take the needed abilities, switch to an unprivileged uid/gid, then deny and lock the privilege and process-creation abilities and every remaining root ability |

**Not covered yet:** `rg_perceptd` (`qnx/src/rg_perceptd.c`, built by `make qnx`;
results in docs/perception-budget.md and docs/perception-link.md) has no SLM component
and no policy type, and the run commands in docs/perception-budget.md start it with
sudo. It sends UDP status datagrams to 127.0.0.1:47803 and by default runs at FIFO 40
(main) and 30 (perception thread). Under an installed policy it would need its own
type with at least `socket_t:channel connect`, not `ai_bridge_peer_t`. Which
abilities it needs as non-root is **UNVERIFIED**.

## QNX feature → why → file

| QNX 8.0 feature | Why ReflexGuard uses it | File |
|---|---|---|
| SLM `SLM:component` / `SLM:depend` | Start order sensor → guard → telemetry. Telemetry depends with `state="session"` (stops with the guard). The guard depends on the sensor `stateless`, so a sensor crash doesn't kill the guard; it answers STOP/SENSOR_INVALID instead. In the tested `slm-gate.xml`, `rg_gate` depends on nothing and `rg_guardd` depends on `rg_gate` `stateless`: a gate restart does not restart the guard, and a guard restart does not touch the gate's latch | `slm-reflexguard.xml` (pre-gate sketch); `slm-gate.xml` (tested) |
| SLM `SLM:repair` + `slm -R` / `-b` | Restart a dead guard with back-off, then give up when the restart rate is exceeded | `slm-reflexguard.xml` (pre-gate sketch); `slm-test-guardd.xml` and `slm-gate.xml` (tested) |
| SLM `SLM:waitfor wait="pathname"` | Dependents start only after the guard's path exists. **The current build does not create it:** `rg_guardd` attaches no path, because `qnx/src/rg_resmgr.c` is compiled but not linked in (docs/resmgr-intake.md). Until it is linked, use `<SLM:waitfor wait="none"></SLM:waitfor>`, as the XML comment says. Once it is linked with the default prefix, wait for `/dev/reflexguard/status` (attached after `/dev/reflexguard/proposal`) and pass that path to `rg_telemetry`. The tested `slm-gate.xml` waits for the gate's own device | `slm-reflexguard.xml` (pre-gate sketch); `slm-gate.xml` (tested) |
| SLM `SLM:priority`, `SLM:runmask`, `SLM:user`, `SLM:type` | Initial priority, unprivileged uid and the security type. Our configuration uses `SLM:runmask` only as a single-CPU mask (`1`: `rg_telemetry` on CPU 0). The earlier `254` (CPUs 1–7; never run on the target, which has 6 CPUs) was dropped (code review CR5, `650e64e`). `rg_guardd` pins its own threads. The tested `slm-gate.xml` sets `50f` for both components and no runmask; `rg_gate` and `rg_guardd` pin their threads themselves ([qnx-threads.md](qnx-threads.md)) | `slm-reflexguard.xml` (pre-gate sketch); `slm-gate.xml` (tested) |
| `launch="critical"` (POSIX_SPAWN_CRITICAL) | Option for a deployment where a guard death must crash the system (ReflexGuard is not certified). Off by default because it defeats restart | `slm-reflexguard.xml` (pre-gate sketch, commented) |
| secpol `type`, `allow T self:ability { nonroot ... }` | `rg_guardd_t` gets only `priority:1-70`, `high_resolution_timer` and `pathspace` | `reflexguard.policy` |
| secpol `allow_attach T path chantype` | The guard may attach only `/dev/reflexguard`, and the channel gets type `rg_status_t` (written for one `/dev/reflexguard` node; see Open items) | `reflexguard.policy` |
| secpol `allow A B:channel connect` | Only `rg_telemetry_t` may open the status channel. The guard and sensor may use io-sock (`socket_t`) and slogger2. slogger2 connect is granted, but the current code logs only to stdout/stderr | `reflexguard.policy` |
| secpol `mount_point` | Owner/mode of `/dev/reflexguard` (applies with `secpol_resmgr_attach()`) (written for one `/dev/reflexguard` node; see Open items) | `reflexguard.policy` |
| Type with no rules | `ai_bridge_peer_t`: the policy gives it no abilities and no channel-connect rules, so it reaches only channels of type `default`. Meant for untrusted AI-facing code on the QNX side; `rg_perceptd` sends UDP through io-sock and would need its own type | `reflexguard.policy` |
| `procmgr_ability()` ALLOW / SUBRANGE / LOCK, `PROCMGR_ADN_NONROOT` | Without a policy: keep `PRIORITY` (1..70) and `HIGH_RESOLUTION_TIMER` for the non-root domain, then lock. No `PATHSPACE`: the daemon attaches no path (code review CR9) | `rg_privileges.c` |
| `setgroups` / `setgid` / `setuid` + DENY\|LOCK | Leave root permanently; deny+lock `SETUID`, `SETGID`, `SPAWN_SETUID`, `SPAWN_SETGID`, `ABLE_PRIV`, `SPAWN`, `FORK` for non-root; deny+lock every remaining ROOT ability via `PROCMGR_AID_EOL` | `rg_privileges.c` |
| `ThreadCtl(_NTO_TCTL_RUNMASK)` | Pins the control thread to the last CPU. On a target with at least 4 CPUs it also pins the perception thread to CPU ncpu-2 (`--percept-cpu` overrides; never CPU 0 or the control CPU). On our 6-CPU target that is CPU 5 and CPU 4 (results/perception_link_qnx_target_2026-11-30.txt, run D). Needs no ability for the caller's own threads (see [ThreadCtl()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/threadctl.html)) | `rg_guardd.c` (not part of this layer) |
| `ChannelCreate(_NTO_CHF_PRIVATE \| _NTO_CHF_FIXED_PRIORITY)` + `SIGEV_PULSE_INIT(..., 60, ...)` + `timer_create(CLOCK_MONOTONIC)` | The control loop's period timer sends a pulse that carries priority 60 (`SIGEV_PULSE_INIT`) on a channel created with `_NTO_CHF_PRIVATE \| _NTO_CHF_FIXED_PRIORITY` ([ChannelCreate()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html), [timer_create()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/timer_create.html)). With our old pulse (`SIGEV_PULSE_PRIO_INHERIT`), pidin showed the control thread at `10f` (guard started from a shell). A per-cycle self-check counts `ctl_prio_bad`: 0 on the target, with `ctl_prio_min=60` (`465dfbb`; [results/guardd_hardening_qnx_target_2026-11-30.txt](../results/guardd_hardening_qnx_target_2026-11-30.txt), [docs/control-loop-hardening.md](control-loop-hardening.md)). The timer's tolerance is set with `TIMER_TOLERANCE` (section 3: `high_resolution_timer`) | `rg_guardd.c` (not part of this layer) |
| `pthread_getcpuclockid()` + `timer_create()` + `SIGEV_SIGNAL_THREAD_INIT` | Per-frame CPU-time budget of the perception thread: the timer runs on the thread's own CPU-time clock ([pthread_getcpuclockid()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_getcpuclockid.html); [docs/perception-budget.md](perception-budget.md)) | `rg_perceptd.c` (not part of this layer) |

## 1. SLM: launch, order, restart, fail-safe

Reference: [slm (8.0)](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/slm.html),
[slmctl (8.0)](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/slmctl.html).

The start command below runs `slm-reflexguard.xml`, a pre-gate sketch that has never run (see
[Files](#files)). The SLM files that ran on the target are `slm-test-guardd.xml` (guard only,
the restart run) and `slm-gate.xml` (gate and guard, started by `tools/gate_test.sh` with
`-b 1 -R 3/min -r restart` and its own control path).

Start command:

```sh
slm -n /dev/slm-rg -b 1 -R 3/min -r restart -x all -v /data/reflexguard/slm-reflexguard.xml
```

* `-n /dev/slm-rg` gives this SLM instance its own control path, so it can run next
  to any SLM the image already starts. `slmctl -n /dev/slm-rg ...` talks to it.
* `-R 3/min` bounds the recovery rate (default `2/min`). `-b 1` sets the back-off
  (1 s, 2 s, 4 s, …, reset after a successful start).
* `slogger2` must be running before `slm` starts. Only uid 0 may run `slmctl`.

**Restart limits come from the slm options.** The 8.0 slm page describes no
per-component retry count or fail action. Restarts are bounded by `-R` (rate) and
`-b` / `backoff=` (back-off), and when the rate is exceeded SLM stops restarting the
process. ReflexGuard is designed so that this leaves the robot stopped: motion needs
fresh decisions from `rg_guardd`. In decision mode (the sim's default) a dead guard means no
decisions, and the Linux-side simulator turns every missing reply into STOP/DEADLINE
(`sim/amr_sim.py --qnx-ip`,
'no timely answer from the safety domain -> fail-safe stop'). In gate mode
(`rg_guardd --gate`; test SLM layout `qnx/config/slm-gate.xml`) the guard writes one RGC1
frame per control cycle to `rg_gate`'s `/dev/rg_motor`. `rg_gate` passes commands to the
(simulated) drive only while its 25 ms lease holds. It latches to zero when the guard is
killed (CLOSE_ABRUPT) or stalls (LEASE), and re-arms only after 2 fresh decisions
(T3, T4 and T9 in
[results/gate_3cdf619_qnx_target_2026-12-11.txt](../results/gate_3cdf619_qnx_target_2026-12-11.txt)
and the earlier
[results/gate_88898c8_qnx_target_2026-12-03.txt](../results/gate_88898c8_qnx_target_2026-12-03.txt);
[docs/rg-gate.md](rg-gate.md) section 10). **Planned, not implemented:** a driver for a
real drive, and the hardware watchdog MCU that cuts motor power (second channel,
`watchdog_timeout_ms: 50` in spec/amr-warehouse.yaml); `rg_guardd` sends no heartbeat to
such a watchdog. Where a guard death must crash the system, switch to
`launch="critical"`.

## 2. Security policy

References:
[Security policy language](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/secpol_language.html),
[Implementing security policies](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/using_security_policies.html),
[Using security policy types](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/using_security_policy_types.html),
[secpolcompile](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/secpolcompile.html),
[mkqnximage secpol options](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/mkqnximage_secpol.html),
[on](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/o/on.html).

Doc-confirmed facts behind the policy:

* `allow T self:ability {...}` grants apply only to euid 0 unless the block contains
  `nonroot`. You cannot grant to non-root processes only.
* Ability entries take ranges (`priority:1-70`). `settypeid` and `channel_connect` take type names.
* By default a process can connect only to channels of type `default`. Every other
  channel needs `allow A B:channel connect;`, or the `channel_connect` ability.
* Once a policy is installed, no path can be attached unless an `allow_attach` rule permits it.
* Types are assigned with `on -T type cmd`, with SLM `<SLM:type>`, or with
  `secpol_posix_spawnattr_settypeid()`. Children inherit the parent's type.
* Compile with `secpolcompile -o secpol.bin file...`. The files are concatenated, so
  `reflexguard.policy` is appended to a base policy. `-m` makes the policy mutable,
  which is fine for iteration but not for a secure build. The default location is
  `/proc/boot/secpol.bin`, pushed by `secpolpush` from the IFS startup script.
* Building a policy: boot an `mkqnximage --secpol=open` image, collect
  `/dev/secpolgenerate/policy` (errors are in `/dev/secpolgenerate/errors`), merge it
  with this fragment, and rebuild with `--secpol=secure --policy=<file>`.

**The policy predates the gate.** `reflexguard.policy` has no type for `rg_gate` and no
`allow_attach` rule for `/dev/rg_motor`, so under an installed policy `rg_gate` would first
need such a rule to attach its path (see the `allow_attach` fact above). None of our target
runs booted a policy: who may open `/dev/rg_motor` rests on its mode bits (0240) and the uids
of the gate and the guard ([rg-gate.md](rg-gate.md), section 2).

**UDP ports are confined outside the policy.** The policy language has no port-number
rules. The only port-related ability is io-sock's `network/privport` (bind to low
ports), and it is not granted. Ports 47800–47803 are above 1023 and need no ability.
rg_guardd binds 47800 for proposals, 47802 for the range sensor and 47803 for
rg_perceptd status; 47801 is only the destination port of its decisions. Port
confinement therefore comes from:

1. `rg_guardd` binding only its own ports, all on INADDR_ANY: UDP 47800 (proposals),
   47802 (range sensor) and 47803 (rg_perceptd status). It does **not** check the
   sender address of proposals or perception status, and it sends each decision to the
   proposal's sender address, port 47801. Options limit what senders can do instead:
   `--keyfile` + `--require-auth` (only HMAC-verified proposals keep a source label
   that may move the robot), `--no-sim-range` (ignore the CRC-only `RNG1` range feed
   on 47800), `--sensor-keyfile` (47802 takes only HMAC-tagged `RNS1` datagrams,
   refusing replays while the stream is live (after a gap of more than 1 s only with
   `--clock-sync-ms`), and `RNG1` is switched off; with it the range-spoof test on the
   target printed `RANGE_SPOOF BLOCKED`, and genuine readings still moved the robot,
   `AVAILABILITY OK` 20/20:
   [results/attack_range_spoof_secure_qnx_target_2026-11-30.txt](../results/attack_range_spoof_secure_qnx_target_2026-11-30.txt))
   and `--sensor-from A.B.C.D` (one sender address for 47802; not yet run on the
   target). Without the sensor options (the demo default), 47802 takes any datagram of
   12 bytes or more from any host, and rg_guardd prints a WARNING at start. In the demo
   the range reading is simulated on the Linux (AI) host, so that host can set the range
   the guard checks against: 30/30 spoofed proposals moved the robot at 1.0 m/s with a
   person 0.5 m away
   ([results/attack_range_spoof_qnx_target_2026-11-30.txt](../results/attack_range_spoof_qnx_target_2026-11-30.txt),
   recorded before the fix; with the demo flags the latest regression still shows it).
   Secure sensing is opt-in: `--sensor-keyfile`, with a key the AI host must not hold.
2. io-sock packet filtering (pf). Its exact rules are not written yet; **UNVERIFIED**.
   Access to `/dev/pf` is controlled by filesystem ACLs, per the io-sock
   [Privilege Control](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.io_sock/topic/overview_Abilities.html) page.

## 3. Abilities and dropping root (`rg_privileges.c`)

References:
[procmgr_ability()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/procmgr_ability.html),
[Abilities Reference](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/abilities_reference.html),
[Abilities](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/abilities.html).

| Policy name | C constant | Why |
|---|---|---|
| `priority` (subrange 1–70) | `PROCMGR_AID_PRIORITY` | FIFO 70/60/55/52/50 (main, control, sensor, perception, intake). The unprivileged maximum is set with `procnto -P` ([procnto](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/p/procnto.html)); its default of 63, which our policy assumes, is **UNVERIFIED** |
| `high_resolution_timer` | `PROCMGR_AID_HIGH_RESOLUTION_TIMER` | Timer tolerance below the clock period for the control-loop timer |
| `pathspace` | `PROCMGR_AID_PATHSPACE` | Policy only (mode B): `resmgr_attach()` for the planned `/dev/reflexguard/proposal` and `/dev/reflexguard/status` intake (`qnx/src/rg_resmgr.c`, not linked into `rg_guardd` yet). The mode A drop does not keep it (`need_pathspace = 0`, code review CR9): the current daemon attaches no path |

**Mode A: no policy (QSTI default).** SLM starts the guard as root, then:

1. As root, ALLOW+LOCK `PRIORITY` and `HIGH_RESOLUTION_TIMER` in `PROCMGR_ADN_NONROOT`
   (`PATHSPACE` only for a caller that sets `need_pathspace`; neither `rg_guardd` nor
   `rg_gate` does). PRIORITY uses separate ALLOW and SUBRANGE entries, as in the
   documented examples.
2. `setgroups(1,&gid)`, `setgid`, `setuid`. The credentials are checked afterwards.
3. Now non-root, one `procmgr_ability()` call DENY+LOCKs `SETUID`, `SETGID`,
   `SPAWN_SETUID`, `SPAWN_SETGID` and `ABLE_PRIV` in the NONROOT domain. It ends with
   `PROCMGR_ADN_ROOT|PROCMGR_AOP_DENY|PROCMGR_AOP_LOCK|PROCMGR_AID_EOL`, which denies
   and locks every remaining unlocked root ability (the documented "drop all root"
   example). A second call DENY+LOCKs `SPAWN`/`FORK` for NONROOT; it is skipped when
   built with `-DRG_PRIV_NO_SPAWN_DENY`.
4. Sanity check: `setuid(0)` must fail.

DENY is **not** ORed into EOL for the NONROOT domain: an EOL entry applies its operation
to every remaining ability (as in the documented example above), and the daemon needs
some unprivileged defaults (io-sock connections, its own channel).

**Mode B: secure policy.** SLM starts the guard as `1001:1001` (`SLM:user`) with type
`rg_guardd_t`, and the abilities come from the policy. The `--run-as 1001:1001` in
`SLM:args` must stay equal to `SLM:user`. `rg_priv_drop()` then runs only step 3,
best effort: policy-assigned abilities are normally locked already, so EPERM there is
only a warning. A different uid:gid makes `rg_priv_drop()` fail and rg_guardd exit
with 1. Without `--run-as`, step 3 is skipped. The daemon never runs as root in this
mode, so the files named by `--keyfile` and `--sensor-keyfile` must be readable by
uid 1001. The root-owned 0400 key files of docs/auth-integration.md work only in
mode A; rg_guardd exits with 1 if it cannot open one.

Wired in `rg_guardd.c` `main()`, after the key files are read and the config is
checked, before any thread is created:

```c
if (run_as) {
    rg_priv_cfg_t pc; rg_priv_defaults(&pc);      /* prio 70, hires, deny spawn/fork */
    pc.need_pathspace = 0;                        /* no PATHSPACE in any mode (code review CR9) */
    if (rg_priv_parse_user(run_as, &pc) != 0 || rg_priv_drop(&pc) != 0) { fprintf(stderr, "rg_guardd: privilege drop failed\n"); return 1; }
    rg_priv_report();
}   /* without --run-as, a start as root is refused (exit 1) unless --allow-root is given; with it
       the daemon stays root and only ALLOWs HIGH_RESOLUTION_TIMER for ROOT */
```

Verified on the target with `--run-as 1000:1000`
(results/guardd_hardening_qnx_target_2026-11-30.txt, run 2). That build still kept
`PATHSPACE`. The drop without it has run on the target in both modes:

* with `--gate`: `rg_guardd --run-as 1001:1001 --gate ...` on `88898c8`
  (results/gate_88898c8_qnx_target_2026-12-03.txt) and on `3cdf619`
  (results/gate_3cdf619_qnx_target_2026-12-11.txt). The guard prints its `gate on` line only
  after a successful drop.
* without `--gate`, with the CR9 change (`1c4c0f1`): `--run-as 1000:1000` in the smoke step of
  the `3cdf619` regression, SMOKE 18/18 (results/regression_3cdf619_qnx_target_2026-12-10.txt).
  A failed drop makes the guard exit with 1, so the smoke step could not pass without it.

Both `procmgr_ability()` and `setuid()` act process-wide. Calling `rg_priv_drop()`
before any thread exists keeps the logic simple.

## 4. How to test on the QSTI (QEMU)

Target: QNX SDP 8.0 Quick Start Target Image for QEMU, started with `mkqnximage --run`
from the image's `qemu` folder (our recorded target runs had 6 CPUs;
`tools/run-qnx-gui.sh` starts QEMU with `-smp 6`. The 8-vCPU default of
`mkqnximage --run` is **UNVERIFIED**). The image user is `qnxuser`, with `sudo`.

**One command for the target checks.** From the build host (the Linux VM that runs QEMU
with the target; [README §2](../README.md#2-build-for-qnx)), `tools/regress_target.sh`
builds with `qcc`, starts a fresh `rg_guardd` for each step and writes one results file
with the commit and binary hashes. Latest full run, commit `3cdf619` (2026-12-10): 7/7 PASS,
including
spec vectors 109/109, 200 000 differential-fuzz inputs bit-exact against the Python twin,
the smoke test 18/18 with the guard as uid 1000 (`--run-as 1000:1000`), forged operator
labels rejected under `--require-auth`, and the range-spoof test with `--sensor-keyfile`
BLOCKED
([results/regression_3cdf619_qnx_target_2026-12-10.txt](../results/regression_3cdf619_qnx_target_2026-12-10.txt);
earlier full runs also 7/7: `88898c8`
([results/regression_88898c8_qnx_target_2026-12-03.txt](../results/regression_88898c8_qnx_target_2026-12-03.txt)),
`9109c79`, `e77dc65`, `d5870eb`). The same commit passed `tools/gate_test.sh --all` 13/13
([results/gate_3cdf619_qnx_target_2026-12-11.txt](../results/gate_3cdf619_qnx_target_2026-12-11.txt);
`88898c8` also 13/13:
[results/gate_88898c8_qnx_target_2026-12-03.txt](../results/gate_88898c8_qnx_target_2026-12-03.txt)).
The steps below are the manual SLM, privilege and policy checks.

```sh
# host: build (x86_64 target)
source ~/qnx800/qnxsdp-env.sh
make qnx      # from the repo root; regenerates gen/ (Python 3 + PyYAML), then builds build/rg_guardd with
              # qcc -Vgcc_ntox86_64 -O2 -Wall -ffp-contract=off -DRG_USE_SPEC -Igen qnx/src/rg_guardd.c qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/src/rg_privileges.c qnx/src/rg_auth.c qnx/src/rg_gate_core.c -o build/rg_guardd -lsocket -lm
              # (also vectors_cli_qnx, budget_spike, rg_perceptd, resmgr_selftest, rg_gate and gate_probe; -ffp-contract=off: no fused multiply-add, finding F3)
cc -std=c99 -Wall -fsyntax-only qnx/src/rg_privileges.c   # host stub check (macOS/Linux)

# host: boot, find the IP, copy
cd <qsti>/qemu && mkqnximage --run          # serial console in this terminal
mkqnximage --getip                          # from another terminal in the same folder
scp build/rg_guardd qnx/config/slm-reflexguard.xml qnx/config/demo-keys.txt qnx/config/demo-sensor-key.txt qnxuser@<ip>:/data/home/qnxuser/   # from the repo root, after make qnx; the demo keys are for the XML's --keyfile / --sensor-keyfile
ssh qnxuser@<ip>
```

On the target. These steps use `slm-reflexguard.xml`, the pre-gate sketch, which has not run as a
whole; the comments say how to cut it down to a guard-only test. For the gate and the guard under
SLM, use `tools/gate_test.sh` (phase T9) with `qnx/config/slm-gate.xml`.

```sh
sudo mkdir -p /data/reflexguard/bin /data/reflexguard/log
sudo cp ~/rg_guardd /data/reflexguard/bin/ && sudo cp ~/slm-reflexguard.xml /data/reflexguard/
#   rg_range_sensor and rg_telemetry do not exist yet (no sources in this repo). For a guard-only test,
#   delete their components, rg_guardd's SLM:depend on rg_range_sensor and their SLM:member lines
#   (and skip the 'needs -v rg_telemetry' check), or use qnx/config/slm-test-guardd.xml instead (guard only:
#   runs /tmp/rg_guardd_slm with --run-as 1000:1000, logs in /tmp; the file used for the recorded restart run).
#   rg_guardd's args in slm-reflexguard.xml also open /data/reflexguard/etc/keys.txt and
#   /data/reflexguard/etc/sensor.key, and rg_guardd exits 1 if either is missing. With the demo keys (copied by the scp line):
sudo mkdir -p /data/reflexguard/etc && sudo cp ~/demo-keys.txt /data/reflexguard/etc/keys.txt && sudo cp ~/demo-sensor-key.txt /data/reflexguard/etc/sensor.key

# 1. launch under SLM
sudo slm -n /dev/slm-rg -b 1 -R 3/min -r restart -x all -v /data/reflexguard/slm-reflexguard.xml &
sudo slmctl -n /dev/slm-rg "listall -v"
sudo slmctl -n /dev/slm-rg "needs -v rg_telemetry"

# 2. restart on failure: kill the guard, check that it comes back with a new pid
pidin -p rg_guardd
sudo slay -s SIGKILL rg_guardd
sudo slmctl -n /dev/slm-rg "active -v"
#    recorded 2026-11-30 with the guard-only qnx/config/slm-test-guardd.xml (slm -n /dev/slm-rg -b 1 -R 3/min -r restart; slay rg_guardd_slm):
#    pid 5312549 -> 5365794, 2 starts in the SLM log, our smoke test 18/18 against the restarted guard
#    (results/slm_restart_qnx_target_2026-11-30.txt). A check of our configuration and daemon; no timing is reported.
#    Not run yet: this three-component file, slay -s SIGKILL, and step 3.

# 3. give-up behaviour: kill it more than 3 times within a minute
sudo slmctl -n /dev/slm-rg "dead -v"        # rg_guardd should be listed as DEAD
#    the Linux side now gets no decisions: sim/amr_sim.py --qnx-ip <ip> turns every missing reply into STOP/DEADLINE (its 'no timely answer from the safety domain -> fail-safe stop' branch)

# 4. privilege drop (slm-reflexguard.xml passes --run-as 1001:1001; this file has not run yet). Recorded on the target:
#    --run-as 1000:1000 from a shell and under SLM (results/guardd_hardening_qnx_target_2026-11-30.txt section 5,
#    results/slm_restart_qnx_target_2026-11-30.txt; on 3cdf619: results/regression_3cdf619_qnx_target_2026-12-10.txt, smoke),
#    and --run-as 1001:1001 --gate on 88898c8 and 3cdf619 from a shell and under SLM with qnx/config/slm-gate.xml
#    (results/gate_88898c8_qnx_target_2026-12-03.txt, results/gate_3cdf619_qnx_target_2026-12-11.txt: the guard's 'gate on' lines)
pidin -p rg_guardd -f a_n                   # documented: shows the security type (mode B)
ps -A -o pid,uid,gid,args | grep rg_guardd  # expect uid 1001 (POSIX ps -o; UNVERIFIED on QSTI)
grep rg_privileges /data/reflexguard/log/rg_guardd.err   # rg_privileges.c writes to stderr, not slogger2; expect uid=1001 euid=1001 gid=1001 egid=1001

# 5. logs (rg_guardd.log needs <SLM:stdout iomode="a">/data/reflexguard/log/rg_guardd.log</SLM:stdout>
#    in the rg_guardd component of slm-reflexguard.xml)
cat /data/reflexguard/log/rg_guardd.err /data/reflexguard/log/rg_guardd.log   # stderr: rg_privileges lines and errors; stdout: startup lines and STATS
sudo slmctl -n /dev/slm-rg "stop reflexguard"
```

Secure-policy run (mode B), using the documented mkqnximage options:

```sh
mkqnximage --secpol=open --run              # policy-generation mode, unconstrained
#   run the SLM config, exercise the demo, then on target:
cat /dev/secpolgenerate/policy > /data/home/qnxuser/base.policy
cat /dev/secpolgenerate/errors
#   host: merge base.policy + qnx/config/secpol/reflexguard.policy, enable the
#   SLM:user/SLM:type lines in the XML, then
secpolcompile -m -o secpol.bin base.policy reflexguard.policy   # syntax check
#   recorded: secpolcompile -o /tmp/rg_secpol.bin qnx/config/secpol/reflexguard.policy (fragment alone, no -m):
#   no diagnostics, 960 bytes (results/secpol_compile_2026-11-30.txt). The merge with base.policy and the
#   --secpol=secure boot are not done yet, so the duplicate-type question under Open items is still open.
mkqnximage --secpol=secure --policy=merged.policy --run
```

## Open items / UNVERIFIED

* Whether this QSTI build can be rebuilt with `mkqnximage --secpol=...` from its `qemu` folder.
* Whether `secpolcompile` accepts duplicate `type` declarations. If not, remove section 0
  of `reflexguard.policy` when merging with a base policy.
* Whether SLM itself needs a type with `settypeid` / `spawn_setuid` rules to launch typed,
  non-root components (section 6 of the policy, commented out).
* Whether a `<?xml ...?>` declaration or an `xmlns:SLM` attribute is accepted. The doc
  example has neither, so the file has neither. `xmllint` warns only about the
  undeclared prefix.
* `PROCMGR_AID_SPAWN` / `PROCMGR_AID_FORK`: resolved. `make qnx` compiles them (no
  `-DRG_PRIV_NO_SPAWN_DENY`, 0 warnings), and `rg_priv_drop()`, including the
  spawn/fork deny+lock, completed on the target with `--run-as 1000:1000`
  (results/guardd_hardening_qnx_target_2026-11-30.txt, sections 2 and 5).
* Non-root DENY+LOCK of the ROOT domain (step 3): resolved for our sequence.
  `rg_priv_drop()` completed as uid 1000 on the target, including that entry, and its
  final check that `setuid(0)` fails passed (results/guardd_hardening_qnx_target_2026-11-30.txt, run 2).
* `/etc/passwd` entries for uids 1001–1003 on the QSTI. Numeric `SLM:user` values are
  used, and `slm` documents a name lookup only for names.
* The run-as user is passed with `rg_guardd --run-as uid:gid|name`. Verified on the target
  in the numeric form `--run-as 1000:1000` (`rg_privileges: uid=1000 euid=1000 gid=1000 egid=1000`,
  smoke 18/18, also under SLM): results/guardd_hardening_qnx_target_2026-11-30.txt,
  results/slm_restart_qnx_target_2026-11-30.txt. Also `--run-as 1001:1001 --gate` on `88898c8`
  and `3cdf619`, from a shell and under SLM (`qnx/config/slm-gate.xml`):
  results/gate_88898c8_qnx_target_2026-12-03.txt and results/gate_3cdf619_qnx_target_2026-12-11.txt
  record the guard's `gate on` lines, which it prints only after a successful drop (neither
  file has an `rg_privileges:` line). Not tested yet: the name form and uids 1002–1003.
* Keeping CPU 0 free for the system at spawn time. `SLM:runmask` 254 was dropped from the
  XML (code review CR5; it never ran on the target). A spawn-time mask that spans several
  CPUs is not part of our configuration; for runmasks and clusters see the QNX 8.0
  Programmer's Guide page on [processor affinity, clusters and runmasks](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/multicore_processor_affinity.html).
  Instead, `rg_guardd` and `rg_perceptd` pin their own threads
  (`rg_perceptd` to one CPU, docs/perception-budget.md, Limits), `rg_telemetry` has the
  single-CPU mask `1` (not run: the program does not exist yet), and the recorded SLM run
  (`qnx/config/slm-test-guardd.xml`) sets no runmask.
* The planned intake (`qnx/src/rg_resmgr.c`: compiled, and `make qnx` builds its
  selftest, which passed 19/19 on the target
  (results/resmgr_selftest_qnx_target_2026-11-30.txt); not linked into `rg_guardd` yet) attaches
  `/dev/reflexguard/proposal` and `/dev/reflexguard/status`. Whether
  `allow_attach rg_guardd_t /dev/reflexguard rg_status_t` covers names below
  `/dev/reflexguard` is not verified. The module uses plain `resmgr_attach()` and sets
  0660/0440 itself, so the `mount_point` rule does not apply to it. Both names share one
  channel, so the `rg_telemetry_t` connect rule also reaches the proposal node, and only
  that node's mode bits keep telemetry out (docs/resmgr-intake.md, Permissions).
