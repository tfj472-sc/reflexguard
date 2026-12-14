# Authenticated proposals and range readings: HMAC tags (integration guide)

Status: implemented in `qnx/src/rg_guardd.c`: per-source tags on proposals (`--keyfile`,
`--require-auth`, `--no-sim-range`, sections 1-6) and an authenticated range-sensor channel
(`--sensor-keyfile`, section 7). `make qnx` links `qnx/src/rg_auth.c` and `make host-test` runs
`auth_test`. Verified on the QNX 8.0 QEMU target: with `--run-as 1000:1000`, AUTH SMOKE PASS and
forged operator labels 0/20 moved (`results/auth_qnx_target_2026-11-30.txt`). `tools/regress_target.sh`
repeats the auth smoke, the red-team `spoof_src_auth` row and the range-spoof rows; the latest full
run, on commit 3cdf619, is 7/7 PASS
([`results/regression_3cdf619_qnx_target_2026-12-10.txt`](../results/regression_3cdf619_qnx_target_2026-12-10.txt)); the earlier runs on
88898c8, e77dc65, d5870eb and 9109c79 also passed 7/7. The link tags of section 8 and
`--drop-unauth` ran on the target on 2026-12-12 (`TGT_SEC 6/6 PASS`,
[`results/link_auth_3cdf619_qnx_target_2026-12-12.txt`](../results/link_auth_3cdf619_qnx_target_2026-12-12.txt));
`--clock-sync-ms` and `rg_perceptd --keyfile` have not run there.
All of these protections are opt-in. Without `--sensor-keyfile`, `rg_guardd` runs in demo mode and prints a
WARNING, and the demo's range is simulated on the Linux host. What is and is not defended, in one
table: section 4, "At a glance". What changed on 2026-11-30, with evidence:
[`docs/evidence-2026-11-30.md`](evidence-2026-11-30.md).

| File | What it is |
|---|---|
| `qnx/src/rg_auth.{h,c}` | SHA-256, HMAC-SHA256, keyring, `rg_auth_sign()` / `rg_auth_verify()`. C99, no malloc, no I/O, no global state |
| `qnx/tests/auth_test.c` | FIPS 180-2 SHA-256 vectors, RFC 4231 HMAC-SHA256 TC1-TC7, packet/keyring/tamper tests, and a fixed known-answer packet shared with Python |
| `qnx/tests/auth_cli.c` | Reads hex packets on stdin and prints the verify result. The Python cross-language test uses it |
| `bridge/rg_bridge.py` | Optional signing: `pack_proposal(p, keyring)`, `sign_proposal`, `verify_proposal`, `effective_source`, `ProposalSender(keyring=...)` |
| `bridge/tests/test_auth.py` | Python tests, plus C-vs-Python agreement on 202 packets (it builds `auth_cli` with the host compiler and is skipped if there is none) |
| `tools/redteam.py` | New `spoof_src_auth` check; with `RG_KEYFILE`, a signed planner warm-up runs first. Every probe is matched to its own decision by seq, and `--selftest-broken` shows that the replay, bit-flip, flood and `spoof_src_auth` rows can fail (spoof_src and oversize send one in-limit request each) |
| `tools/auth_smoke.py` | Target smoke test against `rg_guardd --keyfile K --require-auth`: signed planner and operator proposals move, forged operator labels (untagged, or planner-signed then relabelled) do not |
| `qnx/config/demo-keys.txt` | Demo keys only (1 = operator, 2 = planner), used for the target runs. Never use in production |
| `bridge/rg_sensor.py` | Range-sensor side of `--sensor-keyfile`: `load_sensor_key`, `pack_sensor_auth` (signed 40-byte `RNS1` datagram), `verify_sensor_auth` (the guard's check, for tests) |
| `qnx/config/demo-sensor-key.txt` | Demo sensor key only. Never use in production, and never put a real sensor key on the AI host |
| `tools/attack_range_spoof.py` | Range-spoof attack: the honest sensor sees a person at 0.5 m while the Linux host sends a 6.0 m range |
| `results/auth_qnx_target_2026-11-30.txt` | QNX target run against `--keyfile --require-auth`: `tools/auth_smoke.py`, and `tools/redteam.py` without a signed warm-up |
| `results/redteam_seqmatched_qnx_target_2026-11-30.txt` | QNX target, seq-matched `tools/redteam.py`: run A without auth, run B with `--require-auth` after a signed planner warm-up, and the `--selftest-broken` result |
| [`results/attack_range_spoof_qnx_target_2026-11-30.txt`](../results/attack_range_spoof_qnx_target_2026-11-30.txt) | QNX target, before the sensor fix: the spoofed range moved the robot 30/30 times (section 7) |
| [`results/regression_88898c8_qnx_target_2026-12-03.txt`](../results/regression_88898c8_qnx_target_2026-12-03.txt) | QNX target regression (`tools/regress_target.sh`, commit 88898c8, 7/7 PASS): auth smoke, red-team runs with and without `--require-auth`, and the range-spoof rows with demo flags and with `--sensor-keyfile`. The same auth smoke and `range_secure` results are in the earlier 7/7 runs, made before the CR3 fix (section 5): [`results/regression_e77dc65_qnx_target_2026-11-30.txt`](../results/regression_e77dc65_qnx_target_2026-11-30.txt), `results/regression_d5870eb_qnx_target_2026-11-30.txt` and `results/regression_9109c79_qnx_target_2026-11-30.txt` |
| [`results/regression_3cdf619_qnx_target_2026-12-10.txt`](../results/regression_3cdf619_qnx_target_2026-12-10.txt) | The latest QNX target regression (commit 3cdf619, 7/7 PASS), with the same auth smoke, red-team and range-spoof rows |
| [`results/link_auth_3cdf619_qnx_target_2026-12-12.txt`](../results/link_auth_3cdf619_qnx_target_2026-12-12.txt) | QNX target, `tools/tgt_sec_check.py` (`TGT_SEC 6/6 PASS`): decision and `RGM1` link tags checked on the build VM, `--drop-unauth`, root-only key files read before the privilege drop |
| `tools/sec_host_smoke.py` | Run by `make host-smoke` against the host build of `rg_guardd`: decision tag, `--clock-sync-ms`, `--drop-unauth`, perception status tag |

```sh
cc -std=c99 -Wall -Wextra -O2 qnx/src/rg_auth.c qnx/tests/auth_test.c -o /tmp/auth_test && /tmp/auth_test
python3 -m unittest discover -s bridge/tests
```

## 1. Why

CRC-32 only detects accidental corruption. Anyone who can send UDP to :47800 can compute a valid
CRC. The red-team `spoof_src` attack does this: it sends a proposal labelled `source=operator`
(1.5 m/s limit) from a host that is not the operator console, and the guard accepts it.
The provenance rule ("a proposal labelled scene text never moves the robot; the planner is capped at
1.0 m/s") can only be trusted if whatever assigns the label is authenticated. This change ties the
label to a key.

## 2. Wire format (size and CRC span unchanged)

The 12 bytes at offsets 48..59 of the 64-byte proposal carry the authentication fields. The generated
contract (`gen/rg_protocol.h`, `gen/bridge_contract.json`) still lists them as `reserved[12]`
("reserved, send zero"), which is the unsigned form. `qnx/src/rg_auth.h` is authoritative for these
bytes until `tools/rgen.py` emits the fields:

| Offset | Type | Field | Notes |
|---|---|---|---|
| 48 | u8 | `key_id` | index into the receiver keyring (0..7) |
| 49 | u8 | `auth_flags` | bit0 = tag present; other bits must be 0 when sent |
| 50 | u16 | reserved | must be 0 (it is inside the MAC span, and the verifier rejects a nonzero value) |
| 52 | u8[8] | `tag` | `HMAC-SHA256(key[key_id], bytes 0..51)[0..7]` |
| 60 | u32 | `crc32` | still over bytes 0..59, so it includes the tag. Order: sign first, then recompute the CRC |

The MAC covers everything the monitor reads: magic, seq, `t_sent_ns`, velocities, **source**,
flags, contract, certificate and target, plus `key_id` and `auth_flags`. An unsigned packet has
all 12 bytes set to zero, byte for byte the same as today. Old senders, `gen/test_vectors.json`
and `rg_decode_proposal()` are unaffected.

## 3. Per-source keys

Each keyring slot binds **one key to one source label**:

```
keyring[key_id] = { source, key }      source in {operator(0), planner(1)} only
```

`rg_auth_verify()` succeeds only if the tag is valid under `key[key_id]` **and**
`pkt[28] == keyring[key_id].source`. On success it returns `RG_AUTH_OK` and writes the key's bound
source to `*source_out`. On any failure it returns a negative `rg_auth_status_t` and writes
`RG_AUTH_SRC_UNKNOWN` (3). The Python twin `verify_proposal()` returns `(status, source)`.

| Process | Holds | Can produce |
|---|---|---|
| Operator console | operator key (slot 0) | `source=operator` |
| Fleet planner / AI stack | planner key (slot 1) only | `source=planner` |
| Scene-text / VLM-derived commands | **no key** (`rg_keyring_set` refuses sources 2 and 3) | unsigned, so treated as unknown |

Proposals labelled `scene_text` or unknown get zero speed (section 5). That does not mean a sign has
zero influence: when a VLM planner reads a sign and acts on it, the sign's influence travels on the
planner channel, signed with the planner key, so it is bounded by the planner limits, not zero.

Slot numbers are examples. The demo keyfile `qnx/config/demo-keys.txt` (demo keys only) uses 1 = operator
and 2 = planner, so with it the planner sender is `keyring={2: (rg.SRC_PLANNER, planner_key)}`.
`tools/redteam.py` builds its tagged forgeries with fixed key_ids (0 for the random tag, 1 for the
planner-key tag), so against the demo keyfile they fail as KEY_ID and BAD_TAG, not as
SOURCE_MISMATCH. `tools/auth_smoke.py` relabels after signing, which also gives BAD_TAG.
SOURCE_MISMATCH is covered by `bridge/tests/test_auth.py` and `qnx/tests/auth_test.c`.

With `--require-auth`, a compromised AI process, which holds only the planner key, cannot mint an
operator-labelled proposal. (Without it, an untagged operator label is still believed: this is
legacy mode, see the table in section 5.) In either mode a tagged forgery fails:
* If it sets `source=0`, tags with the planner key and keeps `key_id=1`, the result is `AUTH_SOURCE_MISMATCH`.
* If it does the same but sets `key_id=0`, the result is `AUTH_BAD_TAG`.

With its own key, the best it can do is a planner-labelled proposal, which the monitor caps at the
planner limit (but see "Freshness is relative" in section 4).
That is the intended trust level.

Status codes are the same in C (`rg_auth_status_t`) and Python (`rg.AUTH_*`):
`AUTH_OK 0, AUTH_ERR_ARG -1, AUTH_ERR_NO_TAG -2, AUTH_ERR_KEY_ID -3, AUTH_ERR_BAD_TAG -4, AUTH_ERR_SOURCE_MISMATCH -5, AUTH_ERR_RESERVED -6`
(C adds the `RG_` prefix). `rg_auth_status_name()` and `rg.AUTH_STATUS_NAMES` print names such as
`AUTH_BAD_TAG`, `AUTH_BAD_KEY_ID` and `AUTH_RESERVED_NONZERO`.

## 4. Threat model and limits

**At a glance.** Who is defended against, how, and the evidence. "Target" is QNX 8.0 under QEMU on
a cloud VM; "host" means our host tests only. Every protection is opt-in: in the demo setup, which
runs without keys, none of the network rows is defended.

| Attacker | Defended? | How, and what remains | Evidence |
|---|---|---|---|
| Injects or modifies proposals on the Linux to QNX link | Yes, with `--keyfile --require-auth` | An untagged or failed packet never gets a moving decision; the label is the key's. Without `--drop-unauth` such a packet still replaces the held decision (a stop) | target: auth smoke, `spoof_src_auth` (regression 3cdf619) |
| Fakes the independent range | Only with `--sensor-keyfile` | Signed `RNS1`; the key must not be on the AI host (section 7) | target: `range_secure` (regression 3cdf619) |
| Fakes decisions, `RGM1` or perception status | Only with the link tags (section 8) | Receivers drop untagged, forged and old datagrams | target: the tags of `rg_guardd` and `rg_gate` verify (TGT_SEC); refusals and the perception tag: host only |
| Replays recorded genuine traffic | Partly | Seq per key, age, rising `t_ns`; open right after a restart of the guard (unless `--clock-sync-ms`) or of a Python receiver, and any replay can stop the robot ("Denial of service" below) | target: red-team replay row; the rest host |
| Floods the link or drops packets | No (fail-safe) | Without a fresh decision the command is zero: the robot stops | target: 20 000 garbage datagrams, 0 unsafe, 4 of 20 probes answered (regression 3cdf619) |
| A compromised AI process (planner key only) | Bounded | No operator label with `--require-auth`; any planner proposal within the planner caps; in the default freshness mode it can stall every sender (a stop) | target: `spoof_src_auth`; the rest host |
| A compromised Linux host | No, in our demo setup | In our demo and target tests it also runs the simulated robot, the range source and the operator console, with their keys | none; the design puts the drive and the sensor on the QNX side and gives the AI host only the planner key |
| A compromised drive or plant | No | It is the actuator; a real drive needs the planned hardware second channel | none |
| A compromised guard, the gate's writer uid, or root on QNX | No | Needs the hardware second channel and a security policy (below) | none |
| Shifts the clocks under `--clock-sync-ms` | No | The guard assumes clocks synced to within S and does not check it ("Absolute freshness" below) | host only |
| Reads the key files | Only by file permissions | The daemons do not check owner or mode; keep keys root 0400 on QNX | target: keys root 0400, read before the drop to uid 1000 (TGT_SEC) |

**In scope:** an attacker who can inject, modify or replay UDP datagrams on the Linux to QNX link,
including a fully compromised AI/planner process on the Linux side. The goals are:
1. With `--require-auth`, no packet gets a higher source trust than the keys of its sender allow.
2. Forged or modified proposal packets cause zero motion when the daemon runs with `--require-auth`.
   Forged range packets are kept out only with `--sensor-keyfile`.

**Limits (by design or out of scope):**
* **8-byte (64-bit) tag.** Truncated HMAC-SHA256 is a standard construction. Forging a tag blindly
  succeeds with probability 2^-64 per attempt. At 5000 forged packets per second that is about
  1.2 × 10^8 years per expected success, and even at 10^6/s it is about 6 × 10^5 years (no maximum
  intake rate has been measured). Each attempt is one UDP packet, and
  there is no offline oracle because the attacker never sees verification results except as
  decisions. The tag is 8 bytes because only 12 bytes were free. For a 16-byte tag, either grow the
  packet or drop the CRC (the HMAC already covers integrity).
* **Replay is not handled by the tag.** A captured, genuine operator packet still verifies if it is
  replayed. Replay is the daemon's job, through seq plus age (`proposal_max_age_ms`, 150 ms). Both
  fields are inside the MAC, so an attacker cannot refresh `t_sent_ns` or raise `seq` on a captured
  packet. Each `key_id` has its own seq stream, and unauthenticated packets share stream 8
  (`intake_thread()` in `qnx/src/rg_guardd.c`). With `--require-auth`, the clock offset and the seq
  streams learn only from authenticated packets. In the default mode, every CRC-valid packet with the
  proposal magic still updates the shared clock offset, and an unauthenticated one (untagged, or with
  a failed tag) still updates stream 8.
* **Sender-restart window.** The existing rule "more than 1 s of silence allows a seq reset" still
  applies. A packet replayed after that is normally still rejected by age, because the timestamp is
  under the MAC. The next point lists the exceptions.
* **Freshness is relative.** Age is measured against a learned clock-offset baseline, not against
  real time (`qnx/src/rg_freshness.h`): the smallest `arrival - t_sent` of a trusted packet since
  the daemon started. The arithmetic is overflow-checked, and a `t_sent_ns` of 2^63 or more is STALE
  (code review CR3). A packet stamped more than `proposal_max_age_ms` ahead of the learned clock
  relation (a negative age) is STALE (PL9); a smaller lead counts as age 0. A trusted packet still
  lowers the baseline to its own offset, as any faster trusted delivery does; an untrusted one never
  moves it. So these rules never pass a packet as fresh that the plain minimum rule (age = offset
  minus the smallest trusted offset, as before the fix) would reject. Right after a daemon
  (re)start, and until the first genuine packet arrives, a replayed genuine packet is accepted as
  fresh (the seq streams are empty too). The first genuine packet lowers the baseline (it is STALE
  itself when it is more than `proposal_max_age_ms` below), and replays older than
  `proposal_max_age_ms` are STALE from then on. The baseline is one value shared by all key holders
  and never moves up. So a signed recording from a host whose clock is ahead of the host that set
  the baseline (for example an operator console that has been up longer than the AI host) passes
  as fresh with its key's authority, also within one daemon lifetime: its first packet is STALE and
  lowers the baseline, the following ones are fresh, and the other senders can turn STALE (code
  review CR4). A key holder (for example a compromised planner) can also lower it with one packet
  stamped far ahead, which makes every genuine packet STALE until the daemon restarts (a denial of
  service: the robot stops). Zone, geofence and source limits still apply. Do not rely on age for
  replay protection across daemon restarts or between senders whose clocks differ (code review CR4,
  CR7), unless `--clock-sync-ms` is given (next point).
* **Absolute freshness, opt-in (`rg_guardd --clock-sync-ms S`).** Proposal `t_sent_ns` and `RNS1`
  `t_ns` are then read as CLOCK_REALTIME, and age = now - t on the guard's CLOCK_REALTIME. A packet
  is STALE unless -S <= age <= limit + S, where the limit is `proposal_max_age_ms` (150 ms) for
  proposals and the 200 ms range validity for `RNS1`; inside that window the age used is
  max(0, age - S), so the hold window can be up to S longer. No baseline is learned, so a recorded
  proposal or reading replayed after a daemon start is STALE, and one far-future stamp is STALE
  itself and stalls no other sender. `RNS1` `t_ns` must rise for the daemon's lifetime (section 7).
  Senders stamp with CLOCK_REALTIME: `ProposalSender(realtime=True)`, the AI planner's
  `ProposalSender(realtime=True)` and `--stamp-realtime` of `sim/amr_sim.py`, `sim/arm_sim.py` and
  `sim/run_ai_demo.py` (with a real guard only: the embedded mock judges on CLOCK_MONOTONIC).
  **Assumption: the clocks of the guard and every sender are synced (PTP/NTP) to within S.** The
  guard does not check it. A sender whose clock is behind by more than S gets ages that are too
  large, so its packets turn STALE (fail-safe). One whose clock is ahead by d > S has its live
  packets refused (STALE), while a packet delayed or replayed by about d passes as fresh, its age
  understated by about d. What remains: a recording
  replayed within limit + S of its capture is caught only by the seq streams, which still allow a
  reset after 1 s of silence; a clock step on either side has the same effects as an offset; the
  12-byte legacy range and the `RNG1` feed carry no stamp that is checked. Host-tested only, not
  yet run on the QNX target.
* **Key provisioning, rotation and storage are out of scope.** The daemon reads a keyfile at
  startup, before it drops privileges. The keyfile format is `KEY_ID SOURCE HEXKEY` per line, with
  `#` for comments, and keys must be 16 to 64 bytes. The file must live on the QNX side
  (root-owned, 0400). The Linux side must hold only the keys of the processes that run there.
  The operator key belongs on the operator console, **not** on the AI host. Rotating a key means
  writing a new slot and restarting the daemon. In the demo, both keys are in
  `qnx/config/demo-keys.txt` (demo keys only), and the Linux host plays the operator console as well as
  the AI host (`tools/auth_smoke.py` signs operator packets there). `rg_guardd` does not check the
  keyfile's owner or mode, so the deployment must enforce them.
* **Key bytes in memory (bug B3, fixed in d3f977e).** On a malformed key line, clang -O2 removed the
  `memset` of the decoded key as a dead store, so key bytes stayed on the stack. The key buffer is
  now wiped through a `volatile` pointer on every path. Sign and verify also re-check the slot, so a
  hand-filled or corrupted slot with a key length outside 16..64 bytes or a source other than
  operator or planner is refused.
* **Constant-time compare.** `rg_auth_ct_equal()` accumulates XORs through a `volatile` and maps
  the result to 0 or 1 without branching on data. Python uses `hmac.compare_digest`. Checks that
  happen before the MAC (flag bit, key_id range, empty slot, reserved bytes) depend only on public
  header bytes. The source-match check runs after the tag check.
* **Proofs.** CBMC proves 14 properties of `rg_auth.c` ([`docs/evidence-2026-11-30.md`](evidence-2026-11-30.md),
  [`docs/assurance.md`](assurance.md),
  [`results/proofs_auth_2026-11-30.txt`](../results/proofs_auth_2026-11-30.txt)), for example: for a
  concrete key, exactly the true HMAC tag is accepted among all 2^64 tag values, and the constant-time
  compare equals `memcmp` and has no early exit. The proofs are about the C source, not the compiled
  binary. B3 shows the gap: the source zeroed the key on that path, the -O2 binary did not.
* **No confidentiality.** Proposals are sent in clear. That is acceptable: velocities are not secret.
* **Not authenticated by default: decisions (QNX to Linux; unless `--decision-keyfile` is given),
  the sim-only `RNG1` range feed on
  :47800, the range-sensor port :47802 (unless `--sensor-keyfile` is given), the perception
  status port :47803 (unless `--percept-keyfile` is given) and `rg_gate`'s `RGM1` stream to the simulated drive (:47804; unless
  `--plant-keyfile` is given).**
  * Decisions are not advisory in decision mode (the sims' default). `sim/amr_sim.py` moves the
    simulated robot by the applied velocity of the decision it receives on UDP 47801
    (`DecisionReceiver` checks only magic, length, CRC-32 and seq), so a forged decision with the
    expected seq would move it. `sim/arm_sim.py` and `sim/run_ai_demo.py` have no gate mode, so
    this always holds for them. In gate mode (`rg_guardd --gate`, `sim/amr_sim.py --actuation gate`)
    the sim only logs decisions and moves only on `rg_gate`'s `RGM1` stream (UDP 47804), so a forged
    decision does not move it. `RGM1` is not authenticated either: it carries a CRC-32, and the
    simulated drive accepts it by its source IPv4 address alone, so a sender that can use the
    target's address could forge it (not tested;
    [`docs/rg-gate.md`](rg-gate.md#13-limits-and-what-is-not-claimed), Limits). On real hardware,
    motion must come only from `rg_gate`, over a link that others on the network cannot write to.
  * Fixed, opt-in: `rg_guardd --decision-keyfile PATH` appends the link tag (section 8) to every
    decision. The receivers given the same key drop untagged, forged, modified and replayed
    decisions: `DecisionReceiver(link_key=...)`, `QnxGuard(decision_key=...)` and the
    `--decision-keyfile PATH` flag of `sim/amr_sim.py`, `sim/arm_sim.py` (their embedded mock signs
    too) and `sim/run_ai_demo.py --guard qnx`. Without the flag every decision byte is as before.
    What remains: the decision key is on the Linux host, so any process there that can read it can
    forge decisions (give it only to the sim or drive process, never to the AI); the receivers do
    no clock check, so after a receiver restart a recorded decision is accepted until a newer
    genuine one has arrived; and a tag binds a decision to neither the proposal nor the receiver
    (the sims match decisions by seq), so a sender on the link can pass the guard's tagged answer
    to its own proposal on to a sim, which with `--require-auth` can stop the sim, not move it.
    On the QNX target at `3cdf619` (2026-12-12), `rg_guardd --decision-keyfile` tagged its
    decisions, and all 5 decisions for 5 signed proposals verified on the build VM
    ([`results/link_auth_3cdf619_qnx_target_2026-12-12.txt`](../results/link_auth_3cdf619_qnx_target_2026-12-12.txt));
    the sims' receivers, and the refusal of untagged, forged and replayed decisions, are
    host-tested only (`bridge/tests/test_linkauth.py`).
  * `RGM1`, fixed, opt-in: `rg_gate --plant-keyfile PATH` appends the link tag (section 8) to every
    `RGM1` datagram, and `MotorStream`/`MotorReceiver(link_key=...)` (`sim/amr_sim.py --actuation
    gate --plant-keyfile PATH`) then drops untagged, forged and replayed datagrams
    (`motor_drop_link`) after the source-address check. What remains: the key is on the plant
    host; a recorded datagram is refused only by `t_ns` (no clock check on this link) and by the
    plant's own epoch, `pub_seq` and age rules; the tag adds one HMAC (a few microseconds) between
    the gate's last PASS check and `send()`. On the QNX target at `3cdf619` (2026-12-12), with its
    key in a root-only (0400) file and `--run-as 1004:1004`, `rg_gate` tagged every `RGM1` datagram:
    all 304 of a 3 s run verified on the build VM, none dropped (same results file); the sim's
    receiver, and the refusal of untagged, forged and replayed datagrams, are host-tested only.
  * Range inputs. `RNG1` lets the demo simulator inject the "independent" range on the proposal
    port. Without `--sensor-keyfile`, the sensor port :47802 is also a plain UDP socket on all
    interfaces, and it takes any datagram of 12 bytes or more as the range. A network attacker can
    fake a large range through either path and unlock the 1.5 m/s zone. `--no-sim-range` closes only
    the RNG1 path. On the QNX target, with `--keyfile --require-auth --no-sim-range`, a spoofed 6.0 m
    reading on :47802 let a signed 1.0 m/s planner proposal through with a person at 0.5 m, 30 times
    out of 30 (`results/attack_range_spoof_qnx_target_2026-11-30.txt`). Start the guard with
    `--sensor-keyfile PATH` on any deployment, and keep the sensor key off the AI host (section 7).
  * Perception status (:47803). A forged status can at most hold the guard at its baseline. Under
    `--perception-required` it can keep motion enabled while the real `rg_perceptd` is dead
    (`docs/perception-link.md`, Security note). Fixed, opt-in: `rg_perceptd --keyfile PATH`
    appends the link tag (section 8), and `rg_guardd --percept-keyfile PATH` uses a status
    datagram only if its tag verifies and its `t_ns` rises (with `--clock-sync-ms S` also
    |now - `t_ns`| <= S + `--percept-stale-ms`); it ignores and counts every other one (`ignored`,
    and `| percept_link refused=..`, a tail printed only with the flag). What remains: the key is
    on the QNX side in both processes; a dead `rg_perceptd` still cannot be told from a lost link
    (both are STALE). `rg_perceptd.c` with this change compiles (`make qnx` at 3cdf619, T0 of
    `results/gate_3cdf619_qnx_target_2026-12-11.txt`) but has not run with `--keyfile` on the QNX
    target; there, `rg_guardd --percept-keyfile` ran (2026-12-12) but was sent no perception
    status, so the guard's check of the tag is host-tested only (`tools/sec_host_smoke.py`).
* **Denial of service is not prevented.** An attacker on the link can still flood, or drop packets
  in transit. The response is fail-safe: without a fresh ACCEPT/CLAMP decision (newer than
  `proposal_max_age_ms`, 150 ms), `control_step()` commands zero. Under `--require-auth` an
  unauthenticated proposal never gets a moving decision. Every datagram that decodes as a proposal
  replaces the last decision, so anyone on the link can stop the robot. On the target, a flood of
  20 000 garbage datagrams caused no unsafe decision, but only 2 of 20 legitimate probes were answered
  within 2 s (`results/redteam_seqmatched_qnx_target_2026-11-30.txt`; 4 of 20 in
  `results/regression_3cdf619_qnx_target_2026-12-10.txt`): a flood costs availability, not safety.
  Opt-in fix for the replacement: with `--require-auth --drop-unauth`, an unauthenticated
  proposal (untagged or with a failed tag) is dropped and counted
  (`unauth_dropped` in the auth STATS tail, printed only with the flag): no decision, no clock or
  seq learning, so it no longer replaces the held decision. `--drop-unauth` without
  `--require-auth` is refused (exit 2). What remains is inherent to any link and fail-safe: a
  flood, or packets dropped in transit, still keep genuine proposals from arriving, the held
  decision ages out and the command goes to zero, so the robot stops. Nor does `--drop-unauth`
  stop a replayer: a replayed or stale authenticated proposal still gets a REJECT/STALE decision
  that replaces the held one, and one recorded with a higher seq than the live sender's makes that
  sender's next proposals replays for up to 1 s each time it is sent (`intake_thread()`). So
  anyone who has captured signed traffic can stop the robot, not move it. On the QNX target at
  `3cdf619` (2026-12-12), with `--require-auth --drop-unauth`, 5 unsigned proposals got no
  decision and were counted (`unauth_dropped=5`), while 5 signed ones were answered
  ([`results/link_auth_3cdf619_qnx_target_2026-12-12.txt`](../results/link_auth_3cdf619_qnx_target_2026-12-12.txt));
  no flood was run with the flag.
* **A compromised guard or writer uid on QNX is still not defended against.** The tags (sections
  1-8) protect the network links only. A process that runs as `rg_guardd`'s uid holds its keys and
  can send any decision; one that runs as `rg_gate`'s writer uid can write any gate frame, which
  `rg_gate` passes on as RGM1 within the caps it checks. Defending against it needs the planned hardware second
  channel (an independent stop path that this software cannot override) and a QNX security policy
  that confines each process; neither is built or tested yet.
* **The tag does not make a planner proposal safe.** It only makes the label honest. Speed, zones,
  geofence and the certificate cross-check still run in `rg_decide()`, unchanged.

## 5. Daemon policy (as implemented in `rg_guardd.c`)

The check runs **before** anything trusts the packet: clock-offset learning, replay state and
`rg_decide()`.

| Packet | default (no `--require-auth`) | `--require-auth` |
|---|---|---|
| tag verifies | source = key's bound source | same |
| no tag (`auth_flags` bit0 = 0) | claimed label kept (legacy, CRC-only as today) | **source = UNKNOWN** |
| tag present but fails (bad tag, wrong key_id, label mismatch, reserved ≠ 0) | **source = UNKNOWN** | **source = UNKNOWN** |

`source = UNKNOWN` has `source_max_speed = 0`, so `rg_decide()` never returns a non-zero velocity
for it. A moving proposal from it gets `REJECT/UNTRUSTED_SOURCE` unless an earlier rule has already
stopped or rejected it (SENSOR_INVALID, zero-speed ZONE_LIMIT, BAD_MAGIC, BAD_CRC, NAN, STALE).
`qnx/proofs/p3_untrusted_source.c` proves the zero velocity (source >= 2), not the reason. No change
to `rg_monitor.*` is needed. `bridge.rg_bridge.effective_source()` is the Python twin of this table,
and `test_auth.py` tests it.

Also in `rg_guardd.c`:
* With `--require-auth`, clock-offset learning and `last_seq` advance only on authenticated packets,
  so an unauthenticated forger cannot make genuine traffic look stale or replayed (a replayed
  recording of signed traffic can: section 4, "Denial of service"). Without
  `--require-auth`, every CRC-valid packet with the proposal magic counts as trusted: a forged
  far-future `t_sent` still stalls every sender, and a forged high `seq` still stalls the unsigned
  senders (stream 8). In both modes the offset is one value for all streams, so a key holder (for
  example a compromised planner) can push it with a far-future `t_sent` and stall every sender until
  the daemon restarts (see "Freshness is relative" in section 4). With `--clock-sync-ms` there is
  no offset and no learning (section 4, "Absolute freshness").
* `--drop-unauth` (only with `--require-auth`): a proposal that is not authenticated is counted
  (`unauth_dropped`) and dropped before clock learning, the replay streams and `rg_decide()`, so it
  gets no decision and the held decision stays (section 4, "Denial of service").
* One replay stream per `key_id`. The operator console and the planner number their packets
  independently, so a single shared `last_seq` would make one refuse the other.
  Unauthenticated packets share stream 8.
* The `--keyfile PATH`, `--require-auth` and `--no-sim-range` flags. The STATS line carries
  `| auth require=.. ok=.. fail=.. untagged=.. sim_range_dropped=..` after the control fields.
  Further tails follow it (for example `| sensor ...`, `| percept ...` and `| ctl_prio_bad=...`), so
  parse by key, not by position.

Makefile: `make qnx` links `qnx/src/rg_auth.c` into `rg_guardd`, and `make host-test` builds and runs
`auth_test` (565/565 checks).

Deployment example:

```sh
# QNX target, keys root:root 0400
rg_guardd --keyfile /etc/reflexguard/keys --require-auth --no-sim-range --sensor-keyfile <path to the sensor key> --run-as rgguard
```

```
# /etc/reflexguard/keys  (root:root 0400; only whole-line # comments, no text after the key)
0 operator <64 hex digits>
1 planner <64 hex digits>
```

Copy the operator line only to the operator console, and the planner line only to the fleet planner /
AI host.

Python sender (AI process: planner key only):

```python
ai = rg.ProposalSender(qnx_ip, keyring={1: (rg.SRC_PLANNER, planner_key)})
ai.send(0.8)                              # signed, source=planner
ai.send(0.0, source=rg.SRC_SCENE_TEXT)    # no key for this source, sent unsigned (unknown)
rg.pack_proposal(p, keyring)              # raises AuthError if p.source has no key
```

### Verification on the QNX 8.0 QEMU target (our own software only)

Guard: `rg_guardd --keyfile <demo keys> --require-auth`, with keys from `qnx/config/demo-keys.txt`
(demo keys only).

* `tools/auth_smoke.py`, guard also run with `--run-as 1000:1000`
  (`results/auth_qnx_target_2026-11-30.txt`): signed planner 0.8 m/s moved 10/10 (ACCEPT); forged
  operator labels moved 0/20 (10 untagged, 10 planner-signed then relabelled operator); signed
  operator 1.4 m/s ACCEPT, applied 1.40; AUTH SMOKE PASS; STATS
  `auth require=1 ok=11 fail=20 untagged=0`. `tools/regress_target.sh` repeats this, and its STATS
  show the 20 forgeries as `UNTRUSTED_SOURCE=20`
  (`results/regression_88898c8_qnx_target_2026-12-03.txt`; the same on e77dc65).
* `tools/redteam.py` without a signed warm-up (`results/auth_qnx_target_2026-11-30.txt`, a build before
  the CR3 fix): every check unsafe=0. The 60 `spoof_src_auth` forgeries moved nothing, but they were
  refused as STALE, so the verdict string printed FAIL: no authenticated packet had set the clock
  offset yet, and that build computed such a packet's age with a signed subtraction from an
  `INT64_MAX` sentinel that overflowed because the senders' clock was ahead of the target's (code
  review CR3). Since the fix (`qnx/src/rg_freshness.h`) such a packet gets age 0, so these forgeries
  are refused as UNTRUSTED_SOURCE (this row has not been re-run on the target without the warm-up;
  the note at the end of this section shows the same age-0 path in the 88898c8 run).
* `tools/redteam.py` with `RG_KEYFILE`, which first sends a signed planner warm-up (10/10 moved):
  `spoof_src_auth decisions=60 unsafe=0`, all REJECT/UNTRUSTED_SOURCE, PASS; tags tried: none,
  random, planner (`results/redteam_seqmatched_qnx_target_2026-11-30.txt` run B; repeated with the
  same verdict in `results/regression_88898c8_qnx_target_2026-12-03.txt` and the earlier regression
  runs; the note below gives their STATS).
* Host unit tests (`make host-test`): `auth_test` 565/565 checks; `bridge/tests/test_auth.py`,
  including the C-vs-Python check on 202 packets, passes.
* Without `--require-auth`, `spoof_src_auth` is expected to FAIL. The 20 untagged forgeries keep the
  operator label and are accepted (unsafe=20), which shows that the check can detect the attack,
  while tagged forgeries are still demoted. The no-auth target run's STATS show UNTRUSTED_SOURCE=20,
  which matches the 20 random-tag forgeries
  (`results/regression_88898c8_qnx_target_2026-12-03.txt`; the same on e77dc65).
  Its verdict line is not recorded, because `tools/regress_target.sh` filters that row out of the
  no-auth run. Against an always-accept fake guard, the self-test (`redteam.py --selftest-broken`)
  shows that the row can fail: 40 unsafe (`results/redteam_seqmatched_qnx_target_2026-11-30.txt`).

Not exercised on the target yet: separate seq streams per `key_id` (`tools/auth_smoke.py` uses one
counter for all sources).

Note: with `--require-auth`, the older red-team checks send **unsigned** planner traffic. They
report unsafe=0 for a different reason: every unsigned packet is demoted to source=unknown, so none
can move the robot. The reason reported is whichever rule fires first, not always UNTRUSTED_SOURCE.
On e77dc65, before the CR3 fix, the guard's STATS in the `--require-auth` run on the QNX target
showed `STALE=125` and `UNTRUSTED_SOURCE=60`, which was exactly the 60 `spoof_src_auth` forgeries:
the older checks' unsigned packets, sent before the `spoof_src_auth` signed warm-up, reached the guard before
any authenticated packet had set the clock offset, and in that build such a packet got an
overflowed, huge age (`results/regression_e77dc65_qnx_target_2026-11-30.txt`, redteam_auth). Since
the fix such a packet gets age 0. On 88898c8, which has the fix, the STATS show no STALE and
`UNTRUSTED_SOURCE=183`: the older checks' unsigned packets are now refused for their source instead
of as STALE. Their other packets were refused by earlier rules: BAD_CRC, BAD_MAGIC, ZONE_LIMIT,
SENSOR_INVALID (`results/regression_88898c8_qnx_target_2026-12-03.txt`, redteam_auth).
Run them without `--require-auth` to exercise their original intent.

## 6. Where the check is in `qnx/src/rg_guardd.c`

* `#include "rg_auth.h"`
* the globals `require_auth`, `sim_range` and `keyring`
* `last_seq[RG_AUTH_MAX_KEYS + 1]`
* the counters `auth_ok/auth_fail/auth_untagged/sim_range_dropped`
* the `RNG1` gate and the verify/relabel/`trusted`/`stream` code in `intake_thread()`
* the auth tail in `print_stats()`
* the flags and the keyfile load before `rg_priv_drop()` in `main()`
* for the sensor channel (section 7): the globals `sensor_key`, `sensor_auth`, `sensor_from`,
  `sensor_last_seq` and `sensor_last_ok_ns`; the `RNS1` check and the replay rule in
  `sensor_thread()`; the `| sensor ...` tail in `print_stats()`; the sensor key load and the
  demo-mode WARNING in `main()`

The original diff is in commit 43dffbc, which added this code; see that commit for its history. The
sensor channel was added in commit d5870eb.

## 7. Authenticated range readings (`--sensor-keyfile`)

**Why.** The guard picks the speed zone for every proposal from the independent range reading, so
that reading must not come from the host whose proposals it judges. In demo mode it does. Before
this fix, on the QNX target, the Linux host sent a 6.0 m range while the honest sensor saw a person
at 0.5 m, and signed 1.0 m/s planner proposals were accepted 30 times out of 30, through the `RNG1`
feed on the proposal port or through the plain sensor port :47802. `--no-sim-range` closed only the RNG1 path (commit aec90ee,
[`results/attack_range_spoof_qnx_target_2026-11-30.txt`](../results/attack_range_spoof_qnx_target_2026-11-30.txt)).
Proposal tags (sections 1-6) do not help here: the attack changes the reading, not the label.

**Wire format.** One 40-byte `RNS1` datagram per reading on :47802 (`bridge/rg_sensor.py`):

| Offset | Type | Field | Notes |
|---|---|---|---|
| 0 | char[4] | magic | `RNS1` |
| 4 | u32 | `seq` | must increase |
| 8 | u64 | `t_ns` | sender time; signed; checked only with `--clock-sync-ms` (CLOCK_REALTIME) |
| 16 | f32 | `range_m` | the independent range reading |
| 20 | f32 | `robot_x_m` | |
| 24 | f32 | `robot_y_m` | |
| 28 | u32 | reserved | 0 |
| 32 | u8[8] | `tag` | `HMAC-SHA256(sensor_key, bytes 0..31)[0..7]` |

**What `rg_guardd --sensor-keyfile PATH` does** (`sensor_thread()`):
* The key file is one line of 64 hex characters (a 32-byte key). It is read before privileges are
  dropped. The flag also turns the RNG1 feed off.
* Only a 40-byte `RNS1` datagram whose tag verifies (constant-time compare) sets the range. Legacy
  12-byte datagrams and other formats are dropped (counted as `legacy`), and so are bad tags
  (`bad_auth`).
* Replay protection: while the stream is live, `seq` must increase, so a replayed reading is
  dropped (`replay`). After 1 s without a valid reading, and at daemon start, the next datagram with
  a valid tag is accepted whatever its seq, and `t_ns` is not checked. So a recorded genuine reading
  can be replayed after a gap of more than 1 s, unless `--clock-sync-ms S` is given: then `t_ns`
  (CLOCK_REALTIME) must rise for the daemon's whole lifetime, with no reset after gaps (`replay`),
  a reading outside -S <= now - `t_ns` <= 200 ms + S is dropped (`sensor_stale` in the
  `| clock_sync ms=.. sensor_stale=..` STATS tail, printed only with the flag), and the range age
  counts from the reading's own time. Host-tested only (`tools/sec_host_smoke.py`), not yet run on
  the QNX target.
* `--sensor-from A.B.C.D` also drops datagrams from any other sender address.
* The STATS tail is `| sensor auth=.. ok=.. legacy=.. bad_auth=.. replay=.. wrong_src=..`.

**Verified on the QNX target** (`tools/regress_target.sh`, row `range_secure`, commit 88898c8,
[`results/regression_88898c8_qnx_target_2026-12-03.txt`](../results/regression_88898c8_qnx_target_2026-12-03.txt)):
`RANGE_SPOOF BLOCKED`. The RNG1, plain sensor-port, forged-tag `RNS1` and replayed `RNS1` spoofs moved
the robot 0 times (STATS `sim_range_dropped=20`, `legacy=20 bad_auth=20 replay=20`). `AVAILABILITY OK`:
with genuine signed 6.0 m readings, 20/20 proposals moved. The same row passed on 3cdf619
([`results/regression_3cdf619_qnx_target_2026-12-10.txt`](../results/regression_3cdf619_qnx_target_2026-12-10.txt)),
e77dc65, d5870eb and 9109c79.

**Why the AI host must not hold the sensor key.** The tag proves only that the sender holds the key.
If the host that runs the AI holds it, a compromised AI can sign any range it likes, and the channel
is no better than demo mode. The key belongs on the QNX side and on the sensor only (on real
hardware the sensor is wired to the QNX side). Store it like the proposal keyfile (root-owned, 0400);
`rg_guardd` does not check its owner or mode. `qnx/config/demo-sensor-key.txt` is a demo key. The
claim "the AI cannot change the independent range" holds only with `--sensor-keyfile`, only while
the AI host does not have this key, and within the replay limit above.

**The default is still demo mode.** Without `--sensor-keyfile`, `rg_guardd` prints a WARNING and
takes any datagram of 12 bytes or more on :47802 as the range, and the RNG1 feed stays on unless
`--no-sim-range` is given. The demo simulators send unauthenticated range datagrams, so in the demo
the range is simulated on the Linux host, next to the AI. Secure sensing is opt-in.

Sensor-side sender (not on the AI host):

```python
import rg_sensor                                   # bridge/rg_sensor.py
key = rg_sensor.load_sensor_key(path)              # one line, 64 hex characters
sock.sendto(rg_sensor.pack_sensor_auth(seq, t_ns, range_m, x_m, y_m, key), (qnx_ip, 47802))
```

## 8. Link tags (`--decision-keyfile`, `--plant-keyfile`, `--percept-keyfile`)

An opt-in HMAC trailer for the links that proposal tags do not cover. Code:
`qnx/src/rg_linkauth.{h,c}` (C99, no malloc, HMAC from `rg_auth.c`) and `bridge/rg_linkauth.py`; one
known-answer vector is checked in both (`qnx/tests/linkauth_test.c`, `bridge/tests/test_linkauth.py`).

* **Wire.** The sender appends 16 bytes to the unchanged datagram: a u64 LE `t_ns` (its
  CLOCK_REALTIME; raised to the last stamp + 1 when the clock has not advanced, so the stamps of a
  link always rise), then `tag[8]` = the first 8 bytes of HMAC-SHA256(key, datagram || the 8 `t_ns`
  bytes). Without the flag nothing is appended.
* **Key file.** One line of exactly 64 hex characters (a 32-byte key), read before privileges are
  dropped, like `--sensor-keyfile`; its owner and mode are not checked. One key per link; the
  sender and the receivers of that link hold it, and rotating it means a new key file and a
  restart of all of them. The MAC names no link, so keep the keys apart:
  decisions and perception status are both 48 bytes, and with one key a datagram of either link
  passes the other's tag and `t_ns` checks before its magic check refuses it (at most a status or
  decision is lost).
* **Receiver.** With a key it accepts a datagram only if its length is the base length + 16, the tag
  verifies (constant-time compare), `t_ns` is strictly greater than the last `t_ns` it accepted on
  that link and, where a time window is configured, |now - `t_ns`| is within it. Only
  `rg_guardd`'s perception check has a window, and only with `--clock-sync-ms`; the receivers of
  decisions and `RGM1` keep the last `t_ns` only while they run. It drops and counts everything
  else. Without a key it behaves as before.
* **Links.** Decisions :47801: `rg_guardd --decision-keyfile PATH`. `RGM1` :47804: `rg_gate
  --plant-keyfile PATH`. Perception status :47803: `rg_perceptd --keyfile PATH` and `rg_guardd
  --percept-keyfile PATH` (section 4).

Host tests: `make host-test` (`qnx/tests/linkauth_test.c`, `bridge/tests/test_linkauth.py`) and
`make host-smoke` (`tools/sec_host_smoke.py`, a localhost run of the host build of `rg_guardd`).
On the QNX target at `3cdf619` (2026-12-12, `tools/tgt_sec_check.py`, `TGT_SEC 6/6 PASS`,
[`results/link_auth_3cdf619_qnx_target_2026-12-12.txt`](../results/link_auth_3cdf619_qnx_target_2026-12-12.txt)),
the decision tags of `rg_guardd` (5 of 5) and the `RGM1` tags of `rg_gate` (304 of 304) verified on
the build VM, and `--drop-unauth` gave 5 unsigned proposals no decision, with the key files
root-only (0400) and read before the privilege drop; one fixed test key served all three links in
that run. Not run on the target: `rg_perceptd --keyfile`, `--clock-sync-ms`, and the receivers'
refusal of forged or replayed tags.
