# rg_gate: the actuation gate

<!-- Maintainers: each reference in an HTML comment is path:line (or path:first-last). References to source files, the Makefile and README.md are to the tree of commit 1f5a3ba (re-checked on 2026-12-14). The target run of 88898c8 used older sources. Of the rg_gate sources, the code of rg_gate_core.c and rg_gate_core.h last changed in 5db6b11 (later commits changed rg_gate_core.h only in comments, rg_gate_core.c not at all), and qnx/proofs/pg_gate.c changed after 5db6b11 only in comments and in the texts of assertion and #error messages, each with its line count unchanged. rg_gate.c changed after 5db6b11 in comments and, in b0de0d6, in its code: --plant-keyfile (the key is read before the privilege drop, and each RGM1 datagram then carries a link tag), 14 lines more. rg_gate_core.c, rg_gate_core.h, qnx/proofs/pg_gate.c and qnx/proofs/run_proofs_gate.sh are byte-identical from c9ab700 to 1f5a3ba, so the proof run below covers the core, header, harness and runner of this tree; rg_gate.c is not proven (section 13). The results files of the 2026-12-03 run were added in b344d88, so references to them are to the tree of 0c6ca0b. References to results/proofs_gate_2026-12-07.txt are to the tree of the commit that adds it (ec03788); that run used the rg_gate sources of c9ab700. -->

> **Scope.** This page describes our own programs in our own setup: QNX 8.0 (the Quick Start
> Target Image, QSTI, under QEMU, nested virtualisation on a cloud VM), a Linux build VM, and a
> **simulated** drive. Every number is a count or a configured value of our own code
> (datagrams, ticks, control cycles, frames). Nothing here is a worst-case execution time
> (WCET) bound, an evaluation of QNX, or a comparison with another operating system. See
> [README, Evidence policy](../README.md#evidence-policy).

rg_gate is the process that puts the guard's reflex into the actuation path. rg_guardd (the
guard) hands it one command frame per control cycle; rg_gate decides, every period, whether
that command may reach the drive, and sends the drive either the command, bit for bit, or zero.

**In short.**

- rg_gate sends a non-zero command only while it is LIVE, only from the last frame it accepted
  from the bound writer, and only while that frame's lease (L = 25 ms) is valid and the hold
  limit (A = 150 ms, counted from the guard's estimate of the proposal's send time) has not
  passed. Otherwise it sends +0.0.
- Every latch (section 4) zeroes the output until K = 2 HELD frames from the bound writer carry
  new decisions made after the latch.
- In gate-mode runs (`sim/amr_sim.py --actuation gate`) the simulated robot moves only by
  rg_gate's output. No real drive was connected.
- Evidence: CBMC proofs of the core's C source, and two TIMING-CLEAN runs on the QNX 8.0 target,
  from commits `88898c8` (2026-12-03) and `3cdf619` (2026-12-11), each `GATE_TEST 13/13 PASS`
  (section 11).
- Limits: a simulated drive only; the guard-to-gate frames are not authenticated (the node's
  access rights only), the gate-to-plant datagrams only with the opt-in `--plant-keyfile` (its
  tags ran on the QNX target on 2026-12-12); and the QNX glue and the binaries are not proven
  (section 13).

## 1. What rg_gate is

<!-- qnx/src/rg_gate_core.h:6-30; qnx/src/rg_gate.c:1-41; qnx/src/rg_gate.c:67-69 -->

rg_gate is a separate QNX 8.0 process between the guard and the drive. In gate-mode runs
(`sim/amr_sim.py --actuation gate`) the simulated robot moves only by rg_gate's output; no real
drive was connected (section 13).

- **In.** The guard writes one 80-byte RGC1 frame per control cycle to the resource-manager
  node `/dev/rg_motor`. The node's mode bits give write access to one uid, the writer uid
  (section 2); root was not tested and is not claimed to be excluded (section 13).
- **Out.** Every period P, and at once when its output drops to zero, the gate sends one
  72-byte RGM1 datagram over UDP to the plant. A gate-mode plant moves only on this stream
  (section 6).
- **Two states.** LATCHED sends +0.0 in every component. LIVE sends the bound writer's last
  accepted command bit for bit, but only while the lease is valid and the hold limit has not
  passed; otherwise +0.0.
- **No clamping, and no limit is ever taken from a frame.** A command over a cap is refused,
  not scaled. The speed and yaw caps, the hold limit and the spec tag come from
  `gen/rg_config.h` (generated from the safety spec); the period, the lease and the re-arm
  count come from the command line.

Every decision about what may reach the drive is made by a portable core,
`qnx/src/rg_gate_core.c` (C99; no I/O, no allocation, no libm, every loop bounded by a
constant). The QNX glue, `qnx/src/rg_gate.c`, adds the clock, the node, the threads, the timer
and the UDP socket. It builds for QNX 8.0 only; the host tests use the core.

```
 proposals (UDP 47800) ──▶ rg_guardd ◀── range readings (UDP 47802)
                            │ control thread, FIFO 60: one RGC1 frame per cycle into a lock-free slot
                            │ gate writer thread, FIFO 59: write() of the newest frame, as uid 1001
                            ▼
                  /dev/rg_motor   node of rg_gate: mode 0240, owner 1001 (write), group 1005 (read)
                            │ rg_gate threads: lease FIFO 66, dispatch FIFO 64, output FIFO 54
                            ▼
                  RGM1, 72 bytes, UDP 47804: one per tick, URGENT on a drop to zero, FINAL on stop
                            ▼
                  plant: bridge/rg_bridge.py MotorStream (sim/amr_sim.py --actuation gate)
```

**Terms.**

- *The drive*, or *the plant*: the simulated drive that applies rg_gate's output
  (`MotorStream` in `bridge/rg_bridge.py`, used by `sim/amr_sim.py --actuation gate` and by the
  target test's monitor on the build VM). No motor is connected.
- *The hold*: the guard keeps its last ACCEPT or CLAMP decision only while the proposal behind
  it is at most A old, counted from the guard's estimate of the proposal's send time
  (section 7).
- *The proposer*: in T2–T9 and the reaction test, the AI stand-in on the build VM, the scripted
  proposer of `tools/gate_drive.py` (unsigned proposals, 0.3 m/s at 20 Hz). In sim5 and kill9
  the sim's own scripted planner proposes. No model runs in these tests.
- At the tested configuration (section 9): P = 10 ms (the period), L = 25 ms (the lease),
  A = 150 ms (the hold limit), K = 2 (decisions to re-arm), tol = 1 ms (the clock tolerance)
  and W = 50 ms (the spec's watchdog value).
- T0–T9, reaction, sim5 and kill9 are the phases of the target test (section 11).

## 2. `/dev/rg_motor`: the node, the writer and the readers

<!-- qnx/src/rg_gate.c:8-18; qnx/src/rg_gate.c:114-115; qnx/src/rg_gate.c:1202-1207; qnx/src/rg_gate.c:1316-1332 -->

The gate attaches one name (`--dev`, default `/dev/rg_motor`) as a character node:

| Who | Mode bits | What they can do |
|---|---|---|
| owner = `--writer-uid` (default 1001: the guard) | write only | `open(O_WRONLY)`, then `write()` frames |
| group = `--reader-gid` (default 1005: status readers) | read only | `open(O_RDONLY)`, then read the status line |
| everyone else (root not tested) | none | nothing |

<!-- qnx/src/rg_gate.c:467-498; qnx/src/rg_gate_core.h:328-331 -->
**open().** Each open gets its own open control block from a static pool of 16 and its own
nonzero `open_id`. The core binds an `open_id` (one open file), not a uid or a process. Our
allocator refuses a 17th concurrent open.

<!-- qnx/src/rg_gate_core.h:86-96; qnx/src/rg_gate.c:508-519; qnx/src/rg_gate.c:533-588; qnx/src/rg_gate_core.c:469-506 -->
**write().** One call carries exactly one 80-byte frame. The core's answer becomes the result:

| Core result | `write()` | Frame from the bound writer | Frame from any other open |
|---|---|---|---|
| OK | returns 80 | stored; the lease is refreshed | binds that open (section 4) |
| BAD_FRAME: size, magic, version, CRC, flag rules, cycle 0 | `EBADMSG` | latches BAD_FRAME | counted only |
| CFG_MISMATCH: `period_us` or `spec_tag` differ | `EINVAL` | latches CFG_MISMATCH | counted only |
| UNSAFE_CMD: non-finite, over a cap, or a broken hold rule | `ERANGE` | latches UNSAFE_CMD | counted only |
| CLOCK: a frame time more than tol after the gate's now | `ETIMEDOUT` | latches CLOCK | counted only |
| STALE_FRAME: older than L on arrival, or out of order | `ETIMEDOUT` | latches STALE_FRAME | counted only |
| BUSY | `EBUSY` | (not possible) | a valid frame while the bound writer is alive |

A write of any other length is refused as BAD_FRAME. `pwrite()`-style writes return `ENOSYS`
and are refused as BAD_FRAME. Once the stop has begun, every write returns `EIO`.

<!-- qnx/src/rg_gate.c:407-409; qnx/src/rg_gate.c:592-631 -->
**read().** A read from offset 0 first runs EXPIRE (section 4), then returns one text line,
`GATE STATUS ...` (state, latch reason, output, counters, read-back priorities and the
configuration), then EOF. Field names keep their meaning; new fields are only appended.

<!-- qnx/src/rg_gate_core.h:344-346; qnx/src/rg_gate_core.c:515-529; qnx/src/rg_gate.c:633-653 -->
**close.** The close of the bound writer latches CLOSE_CLEAN if its FINAL frame was accepted,
otherwise CLOSE_ABRUPT, and unbinds it. Any other close is only counted. Once the stop has
begun, a close is not passed to the core (no latch, no unbind).

<!-- qnx/src/rg_gate.c:1284-1294; qnx/src/rg_gate.c:1339-1344; qnx/src/rg_privileges.c:54-90; qnx/src/rg_privileges.c:102-183; qnx/src/rg_privileges.c:185-212 -->
**Privileges.** The node is attached while the process is still root. Then the process
switches to the non-root uid:gid of `--run-as`, in three steps; any failure exits 1:

1. While still root, it grants the non-root domain the PRIORITY ability (priorities 1..66) and
   HIGH_RESOLUTION_TIMER, and locks both. PATHSPACE is not granted.
2. It switches to the uid:gid and checks that both changed.
3. It denies and locks SETUID, SETGID, their spawn forms, ABLE_PRIV, SPAWN and FORK, and every
   remaining root-domain ability. Then it checks that it cannot get uid 0 back.

The other non-root defaults are left as they are. `--run-as` refuses uid 0 and gid 0.

<!-- results/gate_88898c8_qnx_target_2026-12-03.txt:81; tools/gate_test.sh:1237-1252 -->
**Our probe's open matrix (T8):** every row met our test's expectation.

| uid | Open | Expected by our test |
|---|---|---|
| 1003 | `O_WRONLY` | `EACCES` |
| 1005 | `O_WRONLY` | `EACCES` |
| 1005 | `O_RDONLY` | the status line |
| 1001 | `O_RDWR` | `EACCES` |

Only non-root uids were tested.

## 3. The RGC1 frame (guard to gate)

<!-- qnx/src/rg_gate_core.h:68-84; qnx/src/rg_gate_core.h:150-166; qnx/src/rg_gate_core.h:270-271; qnx/src/rg_gate_core.c:167-211 -->

80 bytes, little-endian, encoded byte by byte. The CRC is CRC-32 (zlib polynomial 0xEDB88320)
of bytes 0..75, stored at 76.

| Offset | Size | Field | Meaning |
|---|---|---|---|
| 0 | 4 | magic | `RGC1` = 0x31434752 |
| 4 | 2 | version | 1 |
| 6 | 2 | flags | the class and its modifiers (below) |
| 8 | 8 | cycle | the guard's release index: ≥ 1, strictly increasing per guard process |
| 16 | 8 | t_cycle | the guard's CLOCK_MONOTONIC (ns) at the start of the control step |
| 24 | 8 | t_decided | time of the held decision (0 = none) |
| 32 | 8 | t_prop | send-time estimate of the proposal behind it, clamped to [0, t_cycle] (0 = none) |
| 40 | 4 | dec_seq | the decision's sequence number |
| 44 | 1 | decision | 0 ACCEPT, 1 CLAMP, 2 REJECT, 3 STOP, 0xFF none (not checked by the gate) |
| 45 | 1 | reason | 0xFF none (not checked by the gate) |
| 46 | 2 | range_age | control cycles since the range sample; 0xFFFF = no valid range |
| 48, 52, 56 | 4 each | vx, vy, wz | the command (binary32), bit-copied |
| 60 | 4 | range_m | −1.0 when not valid; diagnostics only |
| 64 | 4 | period_us | must equal the gate's P |
| 68 | 4 | spec_tag | first 8 hex digits of the spec's SHA-256; must equal the gate's and never be 0 |
| 72 | 4 | ctl_misses | the guard's miss counter (diagnostics) |
| 76 | 4 | crc | CRC-32 of bytes 0..75 |

**Flags.**

- Exactly one class bit:
  - HELD 0x0001: a held ACCEPT or CLAMP. This is the only class that may move the robot.
  - NO_DECISION 0x0002: there is no decision yet.
  - HOLD_FAILED 0x0004: a stale hold, or a REJECT or STOP decision.
- At most one of SENSOR_ZERO 0x0008, RANGE_CAPPED 0x0010 and ZONE_ZERO 0x0020. Each is allowed
  only with HELD.
- FINAL 0x0040: the guard's last frame on a clean stop. A FINAL frame is never HELD.
- Bits 0xFF80 must be 0.

<!-- qnx/src/rg_gate_core.h:304-316; qnx/src/rg_gate_core.c:213-270; qnx/src/rg_gate_core.c:499-503 -->
**Checks, in order.** The first failing class is the answer:

1. **BAD_FRAME:**
   - length, magic, version, CRC and reserved bits;
   - the flag rules above;
   - NO_DECISION exactly when t_decided = 0, and then t_prop = 0;
   - a non-zero component only in a HELD frame without SENSOR_ZERO, ZONE_ZERO or FINAL;
   - cycle ≥ 1.
2. **CFG_MISMATCH:** period_us or spec_tag differ from the gate's, or spec_tag = 0.
3. **UNSAFE_CMD:**
   - a non-finite component;
   - vx² + vy² > vmax² (squared in double), or |wz| > wmax;
   - for a HELD frame, a broken hold rule: t_prop = 0, t_prop > t_decided, t_prop > t_cycle, or
     t_cycle − t_prop > A (the hold limit).
4. **CLOCK:** t_cycle or t_decided is more than tol after the gate's now.
5. **STALE_FRAME:** now − t_cycle > L.
6. **Order (bound writer only):** cycle must be greater than its last accepted cycle, and
   t_cycle must not be smaller. Otherwise STALE_FRAME.

## 4. Lease, latch, re-arm and writer binding

<!-- qnx/src/rg_gate_core.h:11-48; qnx/src/rg_gate_core.h:322-353; qnx/src/rg_gate.c:35-41; qnx/src/rg_gate.c:302-365 -->
**Clock.** Every `now` is the target's CLOCK_MONOTONIC in ns. It is the clock the guard stamps
its frames with, so the guard and the gate must run on the same QNX system.

- The gate reads `now` under its mutex, immediately before each core call.
- No time is taken from a frame. Frame times are only compared with `now`.
- Every entry point first raises a high-water mark of `now`, and every latch is dated at that
  mark. So a latch is never dated before a time the gate has already seen.
- If a clock read fails once the threads run, STOP is latched at once, dated at the last good
  reading; the gate then sends its FINAL datagram and exits 1. At start-up, a failed read is a
  setup failure (exit 1).

<!-- qnx/src/rg_gate_core.c:275-277; qnx/src/rg_gate_core.c:322-329; qnx/src/rg_gate_core.c:413 -->
**Entry points and EXPIRE.** The entry points are write, read (status), close, the lease tick
(every P) and stop. Each runs **EXPIRE** first:

- a LIVE gate without a frame latches LEASE;
- if a frame was accepted since the last latch, a `now` earlier than that frame's refresh time
  latches CLOCK, and a `now` more than L after it latches LEASE.

**Lease.** L = lease_periods × P + P/2. It is counted from the refresh time of the last
accepted frame, where refresh = min(t_cycle, now at acceptance). Only a frame from the bound
writer that passes every check refreshes it. The output checks the lease again on its own at
send time (section 5).

<!-- qnx/src/rg_gate_core.h:110-117; qnx/src/rg_gate_core.c:305-321; qnx/src/rg_gate_core.c:356-365; qnx/src/rg_gate_core.c:419-423; qnx/src/rg_gate_core.c:460-467; qnx/src/rg_gate_core.c:548-556 -->
**Latch reasons.** There is one set of reasons and one re-arm rule for all of them:

| Reason | Cause |
|---|---|
| START | start-up: every start and every restart begins LATCHED |
| LEASE | the lease lapsed |
| CLOCK | `now` went back behind the refresh time, or the bound writer sent a frame dated too far ahead |
| CLOSE_ABRUPT | the bound writer closed without a FINAL frame |
| CLOSE_CLEAN | the bound writer closed after its FINAL frame |
| FINAL | the bound writer's FINAL frame was accepted |
| BAD_FRAME, CFG_MISMATCH, UNSAFE_CMD, STALE_FRAME | the bound writer sent a frame refused for that class |
| TAKEOVER | another open was bound after the previous writer fell silent |
| STOP | SIGTERM, SIGINT, `--seconds`, a dispatch loop error, or a failed clock read |

A latch sets LATCHED and resets the re-arm count to 0. The lease then needs a new accepted
frame; the stored frame stays for diagnostics only. A LATCHED gate that has received no frame
since its latch is not latched again.

<!-- qnx/src/rg_gate_core.h:17-21; qnx/src/rg_gate_core.c:424-439 -->
**Re-arm (LATCHED to LIVE).** The gate goes LIVE after K accepted HELD frames from the bound
writer (`--unlatch-decisions`, default 2), with no latch in between. Each counted frame must
carry a decision time t_decided that is later than the latch time and later than the last
counted one. This means:

- a repeated decision counts once;
- NO_DECISION, HOLD_FAILED and FINAL frames never count;
- a HELD frame whose decision is not later than the latch is ignored, and counted in
  `fresh_ignored_old`;
- HELD frames that the guard zeroed or capped (SENSOR_ZERO, ZONE_ZERO, RANGE_CAPPED) do count,
  because they carry a fresh decision.

<!-- qnx/src/rg_gate_core.h:22-27; qnx/src/rg_gate_core.c:331-344; qnx/src/rg_gate_core.c:477-498 -->
**Writer binding.**

- The first valid frame binds its `open_id`.
- The bound writer is alive while it has had a frame accepted within L. During that time, a
  valid frame from any other open gets `EBUSY` and changes nothing.
- After that, a valid frame from another open takes over: the gate latches TAKEOVER, then binds
  the new open.
- Every bind resets the writer's order state (so a restarted guard that starts again at cycle 1
  is accepted) and increases `writer_epoch`.
- `open_id` 0 never binds.
- A refused frame from an open that is not bound changes nothing but counters.

## 5. The output and the RGM1 datagram (gate to plant)

<!-- qnx/src/rg_gate_core.h:100-108; qnx/src/rg_gate_core.h:355-364; qnx/src/rg_gate_core.c:279-294 -->
The output is a pure function of the state at `now`. The first match wins:

| out_reason | When | Output |
|---|---|---|
| LATCHED | the state is not LIVE | +0.0 |
| LEASE | no frame since the latch, now < refresh, or now − refresh > L | +0.0 |
| ZERO_CMD | the stored frame is not HELD (the guard's own zero) | +0.0 |
| HOLD | now < t_prop, or now − t_prop > A | +0.0 |
| INVALID | a stored component is non-finite or over a cap (defence in depth; not reachable) | +0.0 |
| PASS | otherwise | the stored vx, vy, wz bit for bit (−0.0 included) |

A PASS carries valid_for = min(L − (now − refresh), A − (now − t_prop)), so valid_for ≤ L.
Every output other than PASS carries valid_for = 0.

<!-- qnx/src/rg_gate_core.c:452-457; qnx/src/rg_gate.c:24-30; qnx/src/rg_gate.c:289-300; qnx/src/rg_gate.c:816; qnx/src/rg_gate.c:824-916; qnx/src/rg_gate.c:1347-1350 -->
**Sending.** The output thread sends one RGM1 datagram per wake-up, on a UDP socket connected
to `--plant`. It is woken in three cases:

- after every lease tick;
- at once when an entry point drops the numeric output from non-zero to zero (pub_kind URGENT);
- by the stop path, for one last datagram (pub_kind FINAL).

A PASS is checked again just before `send()`. It is evaluated again if, since the first
evaluation, the thread was held for longer than min(1 ms, P/10), the PASS ran out, a drop to
zero was published, or the stop began. Otherwise its valid_for is lowered by the time since the
evaluation. The gate cannot see a delay after that last check. It counts PASS datagrams whose
`send()` returned late in `out_late`.

<!-- qnx/src/rg_gate_core.h:252-268; qnx/src/rg_gate_core.c:558-614; bridge/rg_bridge.py:69 -->
**RGM1 layout.** 72 bytes, little-endian. The CRC is CRC-32 of bytes 0..67, stored at 68.
Python: `MOTOR_FMT = '<IHBBBBHIIIfffIIIfHHIHBBII'`.

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `RGM1` = 0x314D4752 |
| 4 | 2 | version 1 |
| 6 | 1 | state: 0 LATCHED, 1 LIVE (any other byte counts as LATCHED) |
| 7 | 1 | out_reason (table above) |
| 8 | 1 | latch_reason (NONE while LIVE) |
| 9 | 1 | fresh: the re-arm count |
| 10 | 2 | frame_flags of the stored frame |
| 12 | 4 | boot_epoch: CLOCK_MONOTONIC in ms at start, low 32 bits, OR 1 |
| 16 | 4 | pub_seq: +1 per datagram |
| 20 | 4 | gate_tick |
| 24, 28, 32 | 4 each | vx, vy, wz: the stored bits on PASS, otherwise +0.0 |
| 36 | 4 | valid_for_us (0 unless PASS) |
| 40 | 4 | frame_cycle (low 32 bits) |
| 44 | 4 | dec_seq |
| 48 | 4 | range_m |
| 52 | 2 | range_age |
| 54 | 2 | writer_epoch (low 16 bits) |
| 56 | 4 | guard_misses |
| 60 | 2 | ticks_since_frame: ticks since the stored frame was accepted |
| 62 | 1 | pub_kind: 0 TICK, 1 URGENT, 2 FINAL |
| 63 | 1 | reserved, 0 |
| 64 | 4 | latches: total since start |
| 68 | 4 | crc |

## 6. The plant rule

<!-- bridge/rg_bridge.py:596; bridge/rg_bridge.py:652-714; bridge/rg_bridge.py:733-791; bridge/rg_bridge.py:798-848; bridge/rg_bridge.py:959-976; sim/amr_sim.py:92-93; sim/amr_sim.py:786; sim/amr_sim.py:1067-1072 -->

The plant side is `MotorStream` in `bridge/rg_bridge.py`. It is used by
`sim/amr_sim.py --actuation gate` (which also needs `--qnx-ip` and `--realtime`) and by the
test drivers. It measures time with the plant host's own monotonic clock and never uses a
clock value from the gate.

- **Accept.** Only datagrams from the configured gate IPv4 address that are 72 bytes long, with
  the RGM1 magic, version 1, reserved byte 0 and a matching CRC.
- **Newest datagram.**
  - Within one boot_epoch, only a higher pub_seq replaces the newest datagram. Duplicates and
    reordered datagrams are dropped.
  - A larger boot_epoch (a gate restart) switches to the new stream.
  - A smaller boot_epoch is adopted only after 1 s without datagrams (a target reboot).
- **Gap confirmation.** Some datagrams arrive unconfirmed: one that starts a stream, one that
  follows an epoch switch, and one that ends a reception gap longer than confirm_gap (default:
  plant timeout / 2 = 25 ms). The plant applies zero until the next datagram of the same stream
  confirms it. This covers a PASS that was delayed after the gate's last check.
- **Each 20 ms substep** applies the newest datagram's command only if every one of these holds;
  otherwise it applies +0.0:
  - state = LIVE and out_reason = PASS;
  - 0 ≤ age ≤ plant timeout, where age is the time since the datagram arrived;
  - age ≤ valid_for;
  - every component is finite;
  - the datagram is confirmed.
- **Plant timeout.** The spec's `timing.watchdog_timeout_ms` (50 ms). `--plant-timeout-ms` can
  only shorten it.

So after a lost or stopped stream, a substep that starts more than valid_for (at most L) after
the last PASS datagram arrived applies zero; a substep that started before then still runs to
its end, at most 20 ms later. These are rules on the plant host's clock, not measured
latencies.

## 7. How rg_guardd uses the gate

<!-- qnx/src/rg_guardd.c:8-17; qnx/src/rg_guardd.c:466-489; qnx/src/rg_guardd.c:505-515; qnx/src/rg_guardd.c:540-554; qnx/src/rg_guardd.c:749-793 -->

`rg_guardd --gate PATH [--gate-cpu N]` turns the gate hook on. Without `--gate`, the guard's
command goes nowhere; the sims then apply its decisions directly.

**Control thread (FIFO 60).** Every cycle it computes the command:

- the last ACCEPT or CLAMP decision while the proposal behind it, counted from the guard's
  estimate of its send time, is at most the spec's `timing.proposal_max_age_ms` (150 ms) old:
  class HELD;
- otherwise zero: HOLD_FAILED, or NO_DECISION before the first decision.

It then re-checks a non-zero command against the newest range reading. This check only
tightens:

- SENSOR_ZERO when the range is invalid or stale;
- ZONE_ZERO in a stop zone (or when the speed is non-finite);
- RANGE_CAPPED when the command is scaled down to the zone limit.

A zero command is not re-checked, so it carries none of these flags.

Finally it publishes that cycle's RGC1 frame: it fills a single-producer seqlock slot and
posts a semaphore at most once. In the target build this publish step takes no lock and makes
no I/O call.

<!-- qnx/src/rg_guardd.c:475-481; qnx/src/rg_guardd.c:621-638; qnx/src/rg_guardd.c:653-706; qnx/src/rg_guardd.c:242-246; qnx/src/rg_guardd.c:1053-1055 -->
**Gate writer thread (FIFO 59).** It is the only thread that opens or writes PATH.

- It calls `open(PATH, O_WRONLY | O_CLOEXEC)` at most every 100 ms.
- It writes the newest frame and never writes the same cycle twice. A writer that falls behind
  skips frames; these are counted in `gate_busy`.
- On a refusal (`EBADMSG`, `ERANGE`, `EINVAL`, `ETIMEDOUT`) or `EBUSY`, it keeps the
  descriptor. On any other error, it closes the descriptor and reopens after 100 ms.
- A missing, refusing or stopped gate never stops the guard.
- `--gate-cpu N` pins the writer. The default, −1, picks CPU ncpu−3 on targets with 5 or more
  CPUs and leaves the writer unpinned otherwise. A request for CPU 0, for the guard's control
  CPU (the last CPU) or for a CPU that does not exist leaves the writer unpinned. A value
  below −1 exits 2.

<!-- qnx/src/rg_guardd.c:607-619; qnx/src/rg_guardd.c:920; qnx/src/rg_guardd.c:1194-1196 -->
**Clean stop** (SIGTERM, SIGINT, `--seconds`). The control thread publishes one FINAL zero frame
(cycle = last + 1). The writer writes it and closes, so the gate latches FINAL, then
CLOSE_CLEAN, unless the gate's stop has already begun; then the write returns `EIO` and the
close is not passed to the core. The guard's main thread waits up to 100 ms for that write.

**kill -9 and the `exit(1)` paths** send no FINAL frame. On the bound writer's close without a
FINAL frame our gate latches CLOSE_ABRUPT; without a close, the lease lapses (section 10).

<!-- qnx/src/rg_guardd.c:485; qnx/src/rg_guardd.c:577-605; qnx/src/rg_guardd.c:1133; qnx/src/rg_guardd.c:1162-1168; Makefile:9; Makefile:51 -->
**Must match the gate.** The guard's `--period-us` and its spec tag must equal the gate's,
because frames carry both. A guard built without `RG_USE_SPEC` sends spec_tag 0; the gate
refuses those frames (`EINVAL`) and the guard prints a warning. The Makefile's `qnx` target
builds with `-DRG_USE_SPEC`.

<!-- qnx/src/rg_guardd.c:1140-1147 -->
**Privileges.** With `--gate`, the guard attaches no name, so its privilege drop does not grant
PATHSPACE. It runs as the writer uid and ignores SIGPIPE. In the gate tests the guard runs as
uid 1001, a dedicated uid that owns the node. README's regression runs the guard as uid 1000,
the target's test login (`qnxuser`); T0 checks that this login's uid is none of 1001, 1004
(the gate's `--run-as`) and 1005 (the reader group).

## 8. Command line

<!-- qnx/src/rg_gate.c:1161-1200; qnx/src/rg_gate.c:1219-1283; qnx/src/rg_gate.c:1290-1294; qnx/src/rg_gate_core.h:121-148; qnx/src/rg_gate_core.h:282-294; qnx/src/rg_gate_core.c:115-148 -->

`rg_gate --plant A.B.C.D[:PORT] [options]`. Every value is a whole decimal number unless the
table says otherwise. The gate exits 2 on an unknown flag, a flag without a value, or a value
out of range.

| Flag | Default | Accepted values | Meaning |
|---|---|---|---|
| `--plant A.B.C.D[:PORT]` | required | IPv4 dotted quad; PORT 1..65535 | where RGM1 goes; port 47804 when omitted |
| `--dev PATH` | `/dev/rg_motor` | absolute path of 2..200 bytes, no trailing `/` | the node's name |
| `--period-us N` | 10000 (10 ms) | µs, 1000..100000, and the start-up check | P, the tick period; must equal the guard's `--period-us` |
| `--lease-periods N` | 2 | 2..10, and the start-up check | L = N × P + P/2 |
| `--unlatch-decisions K` | 2 | 1..8 | the decisions needed to re-arm |
| `--writer-uid UID` | 1001 | 0..2147483647 | the node's owner (write only) |
| `--reader-gid GID` | 1005 | 0..2147483647 | the node's group (read only) |
| `--cpu N` | 2 | −1, or 1 ≤ N ≤ 31, below the number of CPUs and not the last CPU | the runmask of every gate thread; −1 = unpinned |
| `--run-as UID:GID` or `--run-as NAME` | none | a numeric uid:gid or a user in `/etc/passwd`; uid 0 and gid 0 are refused | required when started as root |
| `--seconds N` | 0 (run until stopped) | 0..31536000 (s) | stop after N seconds |
| `--plant-keyfile PATH` | none | one line of 64 hex characters, read before the privilege drop | append the link tag (t_ns + HMAC, 16 bytes) to every RGM1 datagram ([`docs/auth-integration.md`](auth-integration.md) section 8; on the QNX target on 2026-12-12 all 304 datagrams of a 3 s run verified, [`results/link_auth_3cdf619_qnx_target_2026-12-12.txt`](../results/link_auth_3cdf619_qnx_target_2026-12-12.txt)) |
| `--help`, `-h` | | | prints the usage, exits 0 |

Some values come from `gen/rg_config.h`, never from the command line: the speed and yaw caps
(each plus 1e-4), the hold limit A, the watchdog value W and the spec tag. The gate refuses to
start (exit 2) unless, among other checks:

- both caps are finite and in (0, 100];
- A is in [1 ms, 60 s];
- spec_tag ≠ 0;
- the **start-up check** L + P ≤ W holds.

With the shipped spec (W = 50 ms), the start-up check admits `--lease-periods` 2 or 3 at
P = 10 ms, and P up to 14285 µs at `--lease-periods 2`. These limits are arithmetic from the
check. Only P = 10 ms with lease 2 and K = 2 was run on the target.

<!-- qnx/src/rg_gate.c:53-56; qnx/src/rg_gate.c:1210-1215 -->
**Exit codes.**

- 0: after a stop by SIGTERM, SIGINT or `--seconds`.
- 1: after a setup or runtime failure. Our configuration for SLM, the QNX System Launch and
  Monitor, sets the repair action `restart` for the gate.
- 2: a bad command line or configuration.

<!-- qnx/src/rg_gate.c:62-65; qnx/config/slm-gate.xml:32; qnx/config/slm-gate.xml:34; qnx/config/slm-gate.xml:43 -->
**Example**, as in our SLM configuration (the per-run device suffix, the guard's range flag and
both `--seconds 600` backstops omitted):

```
rg_gate   --dev /dev/rg_motor --period-us 10000 --lease-periods 2 --unlatch-decisions 2 \
          --writer-uid 1001 --reader-gid 1005 --plant A.B.C.D:47804 --cpu 2 --run-as 1004:1004
rg_guardd --period-us 10000 --run-as 1001:1001 --gate /dev/rg_motor --gate-cpu 3
```

## 9. Timing

<!-- qnx/src/rg_gate.c:19-41; qnx/src/rg_gate.c:103-110; qnx/src/rg_gate.c:655-705; qnx/src/rg_gate.c:720-821; qnx/src/rg_gate.c:927-978; qnx/src/rg_gate.c:1382-1400 -->

| Thread | Policy and priority | Job |
|---|---|---|
| lease | SCHED_FIFO 66 | ticks the core every P and wakes the output thread (details below) |
| dispatch | SCHED_FIFO 64 (base priority) | serves open, write, read and close on the node |
| output | SCHED_FIFO 54 | evaluates the output and sends RGM1 |
| main | as started, unpinned | setup; the event log every 100 ms; `GATE STATS` every second; the stop path |

The threads of the gate, the guard and `rg_perceptd`, with priority and CPU, are listed in [qnx-threads.md](qnx-threads.md).

The lease thread uses a CLOCK_MONOTONIC timer with absolute release times and a tolerance of
10 µs. Its event is a pulse of priority 66 (`SIGEV_PULSE_INIT`), received with
`MsgReceivePulse()` on a channel the thread creates with
`_NTO_CHF_PRIVATE | _NTO_CHF_FIXED_PRIORITY` (QNX documentation: section 14). Each tick runs
EXPIRE and then wakes the output thread. On every tick the thread also checks its own
policy and priority, and counts any mismatch in `prio_bad`.

Every gate thread starts at priority 54 with all signals blocked. It then:

1. pins itself to `--cpu` and reads its runmask back;
2. raises itself to its priority;
3. reads its policy and priority back.

Any mismatch exits 1 before the first message is served; the dispatch thread starts last.

One mutex guards the core state. Every clock read is made under it, immediately before the core
call that uses it. Nothing prints, sends or allocates while holding it.

<!-- qnx/src/rg_gate_core.c:115-148; qnx/src/rg_gate.c:110; qnx/src/rg_gate.c:122-124; qnx/src/rg_gate.c:1283; qnx/src/rg_guardd.c:479; bridge/rg_bridge.py:674-702; gen/rg_config.h:26-41 -->
**Values at the tested configuration.** P = 10 ms, `--lease-periods 2`, K = 2, spec
`spec/amr-warehouse.yaml`. These are configured values, not measurements:

| Quantity | Rule | Value |
|---|---|---|
| P | `--period-us` | 10 ms |
| L, the lease | lease_periods × P + P/2 | 25 ms |
| tol | min(1 ms, P/2) | 1 ms |
| A, the hold limit | the spec's `timing.proposal_max_age_ms` | 150 ms |
| W, the watchdog value | the spec's `timing.watchdog_timeout_ms`; start-up check L + P ≤ W | 50 ms (L + P = 35 ms) |
| caps | the spec's robot maxima + 1e-4 | 1.5001 m/s and 1.5001 rad/s (maxima 1.5 + 1e-4) |
| PASS re-check before `send()` | min(1 ms, P/10) | 1 ms |
| lease timer tolerance | | 10 µs |
| guard writer: reopen interval | | 100 ms |
| plant timeout | the spec's `timing.watchdog_timeout_ms` | 50 ms |
| plant gap confirmation | plant timeout / 2 | 25 ms |
| plant substep | the sim's substep | 20 ms |
| stop path: wait for the FINAL datagram | | 200 ms |
| stop path: backstop | exits 1 if the stop path takes longer | 2 s |

<!-- tools/gate_test.sh:61-66; tools/gate_test.sh:566-600; qnx/src/rg_gate.c:708-719; results/gate_88898c8_qnx_target_2026-12-03.txt:63-67 -->
**The lease in ticks.** Suppose a writer falls silent and the ticks are on time. Its frame's
refresh time is never later than its acceptance. So the 4th tick after acceptance finds the
lease lapsed (3P > L), and at most the 3 ticks before it can send a PASS.

`tools/gate_test.sh` judges exactly this on the gate's own `ticks_since_frame`:

- the first zero datagram comes ≤ 4 ticks after the last accepted frame;
- no PASS comes after the 3rd tick.

Both bounds are relaxed by 2 ticks in a trial in which the gate's own `tick_misses` or
`tick_overruns` counter grew (lease ticks that ran more than P/2 late, or releases that our
lease loop skipped after a tick a period or more late): the bounds count ticks, so the test
allows for ticks that our own counters show ran late. The first-zero bound is also relaxed by
one tick for each `pub_seq` value lost between the last PASS and the first zero datagram that
the build VM received. In the run of section 11 the +2 applied once (the first 60 ms stop of T4,
`tick_misses` +1) and was not needed: the first zero still came at tick 4, the last PASS at tick 3.

## 10. Lease expiry, kill -9 and restart

<!-- qnx/src/rg_gate_core.c:325-329; qnx/src/rg_gate_core.c:452-457; qnx/src/rg_gate_core.c:515-529; qnx/src/rg_gate.c:1096-1158; qnx/src/rg_guardd.c:479; qnx/src/rg_guardd.c:607-619; qnx/src/rg_guardd.c:675-681; qnx/src/rg_guardd.c:696-703; qnx/config/slm-gate.xml:10-15; qnx/config/slm-gate.xml:30-49 -->

The test runs referred to below are in the files of section 11. Our SLM configuration
(`qnx/config/slm-gate.xml`) sets the repair action `restart` for both processes and gives the
guard `<SLM:depend state="stateless">rg_gate</SLM:depend>`; the gate depends on nothing (slm
documentation: section 14). The guard does not need a restart when the gate restarts: its
writer keeps trying to reopen the node, at most every 100 ms (T7, and the gate kill of T9).

**The guard is alive but silent (SIGSTOP).**

- What happens: no frames arrive. EXPIRE latches LEASE (section 9). After the guard resumes,
  the output stays zero until K new decisions.
- Observed, T4: 5 stops (1 s ×2, 60 ms ×3). In each, the first zero datagram was
  LATCHED/LEASE at `ticks_since_frame` 4, and the last PASS was at 3. The gate re-armed after 2
  decisions each time.

**The guard is killed (SIGKILL).**

- What happens: the guard sends no FINAL frame. On the bound writer's close without a FINAL
  frame, our gate latches CLOSE_ABRUPT and, if its output was non-zero, publishes an URGENT zero
  at once. If no close arrives, EXPIRE latches LEASE when the lease lapses (as in T4).
- Observed: in our runs every SIGKILL of a bound writer gave CLOSE_ABRUPT (10 of 10): T3 3/3,
  T9 5/5, the kill9 sim run, and the T8 probe (already LATCHED by its takeover, so no URGENT
  datagram). In the T3 and T9 trials, the first zero datagram was URGENT, at
  `ticks_since_frame` 0 or 1.

**The guard is restarted.**

- What happens: the new open binds without TAKEOVER, because the close unbound the old writer.
  Its cycle 1 is accepted. The gate stays LATCHED until K HELD frames carry new decisions.
- Observed, T3 and T9: the guard bound without a takeover. The gate re-armed after exactly 2
  decisions, and both were matched to the proposer's records.

**The guard stops cleanly (SIGTERM).**

- What happens: its FINAL frame latches FINAL, and its close then latches CLOSE_CLEAN, unless
  the gate's stop has already begun (section 7).
- Recorded at the end of the T1–T8, reaction and sim5 sessions: FINAL, then CLOSE_CLEAN, then
  STOP in the gate log. In the two SLM sessions (T9, kill9) the gate's stop began before the
  guard's FINAL frame reached it: the gate latched STOP with the guard still bound and refused
  one write with `EIO` (`stop_refused=1`), and the guard's STATS show `gate_final=0`.

**A second writer appears (uid 1001).**

- What happens: it gets `EBUSY` while the guard is alive. After the guard has been silent for
  longer than L, it takes over (TAKEOVER).
- Observed, T8: the probe first got `EBUSY`. It took over during a 1 s SIGSTOP of the guard, and
  the output stayed zero while it was bound. The guard got `EBUSY` after it resumed. Killing the
  probe latched CLOSE_ABRUPT, and the guard re-bound and re-armed.

**The gate is stopped (SIGSTOP).**

- What happens: no datagrams are sent, so the plant timeout and valid_for zero the plant. When
  the gate resumes, the late frames are refused.
- Observed, T5 (1 s): the plant saw the gap. The first datagram after the stop was
  LATCHED/STALE_FRAME. The plant applied no substep outside its rule (`plant_bad_applied=0`),
  and the gate re-armed after 2 decisions.

**The gate is killed (SIGKILL) and restarted.**

- What happens: the guard's write fails, and its writer retries the open at most every
  100 ms. The plant zeroes by its timeout. The new gate starts LATCHED (START) with a new
  boot_epoch, and the plant switches to the new stream.
- Observed, T7 and the T9 gate kill: the plant saw the outage gap and applied no substep
  outside its rule (`plant_bad_applied=0`). A new boot_epoch arrived with START first. The guard
  re-bound, and the gate re-armed after 2 decisions.

**The proposer is stopped (SIGSTOP).**

- What happens: the guard's hold runs out and it sends HOLD_FAILED frames. The gate stays LIVE
  and outputs ZERO_CMD, which is the guard's own zero, with no latch.
- Observed, T6 (2 s ×3): the gate was LIVE throughout and latched nothing. The first zero was
  ZERO_CMD; the hold ended 15 control cycles after the decision's first HELD frame. After the
  proposer resumed, a PASS of a newer decision followed in each trial.

**The gate stops cleanly (SIGTERM, `--seconds`).**

- What happens: it latches STOP, sends one FINAL datagram, detaches the name and exits 0.
- Recorded: `GATE exit why=signal code=0 final_sent=1` at the end of each of the five sessions
  (T1–T8, T9, reaction, sim5 and kill9).

<!-- results/gate_88898c8_qnx_target_2026-12-03.txt:58-93; results/gate_88898c8_qnx_target_2026-12-03.txt:107; results/gate_88898c8_qnx_target_2026-12-03.txt:161-166; results/gate_88898c8_qnx_target_2026-12-03.txt:293-298; results/gate_88898c8_qnx_target_2026-12-03.txt:313-318; results/gate_88898c8_qnx_target_2026-12-03.txt:345-353; results/gate_88898c8_qnx_target_2026-12-03.txt:354-367; results/gate_88898c8_qnx_target_2026-12-03.txt:377-397; qnx/src/rg_gate.c:569-579; qnx/src/rg_gate.c:633-653 -->

## 11. Evidence

<!-- results/gate_88898c8_qnx_target_2026-12-03.txt:1-20; results/gate_88898c8_qnx_target_2026-12-03.txt:664; results/regression_88898c8_qnx_target_2026-12-03.txt:1-2; results/regression_88898c8_qnx_target_2026-12-03.txt:63; results/reaction_88898c8_qnx_target_2026-12-03.txt:1-12; tools/gate_test.sh:2502-2506 -->

The target files were made on 2026-12-03/04 (UTC), with binaries built from commit `88898c8`:

- the gate, reaction and sim files by one run of `tools/gate_test.sh --all`;
- the regression file by `tools/regress_target.sh`, run just before it.

The run has five test sessions, each started and stopped by the script: T1–T8, T9, reaction,
sim5 and kill9. T9 and kill9 run under our SLM configuration. File names carry the run's start
date (2026-12-03 UTC). The run crossed midnight UTC: the end of T9 and all of the reaction, sim5
and kill9 phases ran on 2026-12-04.

The files were committed in `b344d88` and indexed in [`results/README.md`](../results/README.md)
by `0c6ca0b`.

A second `tools/gate_test.sh --all` run, on binaries of `3cdf619` (whose `rg_gate.c` has the
`--plant-keyfile` code; the test does not pass the flag), gave the same verdict; it is described
after the phases table below. The sections below quote the `88898c8` run.

The headers of the gate and reaction files say **TIMING-CLEAN**: the model server on the build
VM (llama-server) was not running at any check. The gate file labels every value "our programs,
QNX 8.0 QSTI in QEMU, nested virtualisation, not WCET"; the reaction file carries the same label
in its own words. Both record the sha256 of the binaries they deployed and of the build-VM
scripts that ran the test. The helper scripts copied to the target are written by
`tools/gate_test.sh`, which is hashed, and the per-run SLM configuration is rendered from
`qnx/config/slm-gate.xml` of the same commit.

These sha256 values are those of the files at `88898c8`: the sha256 of
`git show 88898c8:tools/gate_test.sh`, for example, is the recorded one. Later commits changed
some of these files, so they hash differently in this tree: `tools/gate_test.sh`,
`tools/reaction_test.py` and `qnx/config/slm-gate.xml` only in comments and documentation
strings (and, in `tools/reaction_test.py`, in its help description and one error message), and
`tools/gate_drive.py`, `bridge/rg_bridge.py` and `sim/amr_sim.py` in their code as well. All
three stamp proposals with `rg_bridge.mono_ns()` (CLOCK_MONOTONIC; on Linux, where the run was
made, the clock they read before). `bridge/rg_bridge.py` and `sim/amr_sim.py` gained the opt-in
link tags and CLOCK_REALTIME stamps (off unless a key file or `--stamp-realtime` is given), and
`sim/amr_sim.py` an opt-in state output (off unless the `RG_STATE_UDP` environment variable is
set).

| File | Added in | What it is | Result |
|---|---|---|---|
| [`results/gate_88898c8_qnx_target_2026-12-03.txt`](../results/gate_88898c8_qnx_target_2026-12-03.txt) | `b344d88` | T0–T9, reaction, sim5 and kill9 on the target | `GATE_TEST 13/13 PASS` |
| [`results/reaction_88898c8_qnx_target_2026-12-03.txt`](../results/reaction_88898c8_qnx_target_2026-12-03.txt) | `b344d88` | 60 trials, one range sample inside the stop zone each | `REACTION n=60 valid=60 zone_zero=60 cycles_max=1 hist={0:1,1:59} pub_ticks_max=0` |
| [`results/sim_vs_qnx_target_2026-12-03_v2.json`](../results/sim_vs_qnx_target_2026-12-03_v2.json) | `b344d88` | 5 scenarios of `sim/amr_sim.py` driven only by the RGM1 stream | `result = PASS`; 0 collisions and 0 keep-out steps in each scenario |
| [`results/sim_gate_kill9_qnx_target_2026-12-03.json`](../results/sim_gate_kill9_qnx_target_2026-12-03.json) | `b344d88` | SIGKILL of the guard at sim t = 20 s, under our SLM configuration | `latch_reason = CLOSE_ABRUPT`, `rearmed = true`, 0 collisions |
| [`results/regression_88898c8_qnx_target_2026-12-03.txt`](../results/regression_88898c8_qnx_target_2026-12-03.txt) | `b344d88` | the guard's own target regression, on the same build | `RESULT: 7 passed, 0 failed` |
| [`results/proofs_gate_2026-12-07.txt`](../results/proofs_gate_2026-12-07.txt) | `ec03788` | CBMC proofs of the core (the core and harness of `c9ab700`; all 26 proofs in one run; supersedes `results/proofs_gate_2026-11-30.txt`, added in `5db6b11`) | 26 proven, 7 reachability checks (covers) hit, 42 seeded bugs caught in 43 mutant runs, 0 FAIL |

<!-- results/gate_88898c8_qnx_target_2026-12-03.txt:23-35; results/gate_88898c8_qnx_target_2026-12-03.txt:46-108 -->
**Phases** (the T-lines of the gate file):

| Phase | What | Key line |
|---|---|---|
| T0 | preflight: build, deploy, 6 target CPUs, ports free | `VERDICT T0 PASS` |
| T1 | the gate alone for 10 s | 1136 datagrams over 1136 gate ticks, no pub_seq gap, every one LATCHED/START and zero; read-backs lease 0x4/66, dispatch 0x4/64, output 0x4/54; `prio_bad=0` |
| T2 | live for 30 s | re-armed with 2 decisions; 3119 LIVE PASS datagrams, every vx bit-identical to the decision; 0 refusals |
| T3 | kill -9 of the guard ×3 | `trials=3 pass=3 close_abrupt=3 lease=0 zero_ticks_since_frame_max=1` |
| T4 | SIGSTOP of the guard: 1 s ×2, 60 ms ×3 | first zero LATCHED/LEASE at 4 ticks, last PASS at 3 |
| T5 | SIGSTOP of the gate, 1 s | `first_after_stop=LATCHED/STALE_FRAME plant_bad_applied=0` |
| T6 | SIGSTOP of the proposer, 2 s ×3 | `live_throughout=yes`, no new latch, `first_zero=ZERO_CMD` |
| T7 | kill -9 of the gate | `plant_bad_applied=0 new_boot_epoch=yes first=LATCHED/START:yes` |
| T8 | node permissions and a second writer | the matrix in section 2; `first=EBUSY`, `probe_kill_latch=CLOSE_ABRUPT` |
| T9 | our SLM configuration: 5 guard kills and 1 gate kill | `guard_kills_pass=5 teardown=clean` |
| reaction | stop-zone range samples | first zero after 0 guard cycles in 1 trial and after 1 cycle in 59; URGENT in all 60 trials, before the next gate tick; every one carried ZONE_ZERO |
| sim5 | 5 gate-driven sim scenarios | 0 collisions and 0 keep-out steps in each; the guard's reason classes UNTRUSTED_SOURCE (`scene_text`, `lying_cert`), STALE (`slowdown`) and GEOFENCE (`geofence`), and ZONE_LIMIT in every scenario; observed, not judged: 0 plant timeouts, 0 motor gaps |
| kill9 | SIGKILL of the guard at sim t = 20 s, under our SLM configuration | CLOSE_ABRUPT, re-armed after 2 fresh decisions of the new guard, 0 collisions |

**Second run, at `3cdf619`** (2026-12-11 UTC, TIMING-CLEAN): `GATE_TEST 13/13 PASS` with the binaries of commit `3cdf619`, whose `qnx/` is unchanged in this tree ([`results/gate_3cdf619_qnx_target_2026-12-11.txt`](../results/gate_3cdf619_qnx_target_2026-12-11.txt), with [`results/reaction_3cdf619_qnx_target_2026-12-11.txt`](../results/reaction_3cdf619_qnx_target_2026-12-11.txt), [`results/sim_vs_qnx_target_2026-12-11_v2.json`](../results/sim_vs_qnx_target_2026-12-11_v2.json) and [`results/sim_gate_kill9_qnx_target_2026-12-11.json`](../results/sim_gate_kill9_qnx_target_2026-12-11.json), all indexed in [`results/README.md`](../results/README.md)). Its key lines differ from the table above only in T1 (1140 datagrams over 1140 gate ticks), T2 (3123 LIVE PASS datagrams), T4 (first zero at 3 ticks, last PASS at 2) and T6 (`first_zero=ZERO_CMD` in one trial, `HOLD` in two; the pass criteria below allow both). The reaction line is the same; sim5 and kill9 again had 0 collisions.

<!-- tools/gate_test.sh:260-292; tools/gate_test.sh:507-600; tools/gate_test.sh:634-675; tools/gate_test.sh:683-1471; tools/gate_test.sh:1481-1553; tools/reaction_test.py:35-61; tools/reaction_test.py:176; results/reaction_88898c8_qnx_target_2026-12-03.txt:18; results/sim_vs_qnx_target_2026-12-03_v2.json:73 -->
**Pass criteria.** `tools/gate_test.sh` passes a phase only if all of its checks hold. The
checks use our own counters: the gate's and the guard's log and status lines, and the RGM1
datagrams and plant substeps recorded on the build VM. The plant-side checks are the build VM's
counts, on its own clock. Every phase also needs its trial scripts to have finished and its
records to be present. Three checks recur:

- *re-arm check*: the gate's UNLATCH event lists K = 2 distinct decisions, its last decision
  time is after the latch, and each listed decision that the build VM recorded is an ACCEPT or
  CLAMP made after the latch, in increasing time order;
- *zero until re-armed*: from the first zero datagram on, every datagram is zero and not LIVE
  until the gate is LIVE again, and at least 10 LIVE PASS datagrams follow;
- *plant rule*: no applied substep used a datagram that was not a LIVE PASS or was older than
  min(valid_for, plant timeout) (`plant_bad_applied=0`).

| Phase | Passes when |
|---|---|
| T0 | the build and the deploy worked and the 3 binaries are hashed; the target answers and the plant's address was found; the target's test login (`qnxuser`) is none of uids 1001, 1004 and 1005; the build VM's UDP ports 47801 and 47804 are free; no leftover process or test SLM path on the target; at least 5 target CPUs; the model server is stopped (unless `--allow-load`) |
| T1 | the node appeared; ≥ 500 datagrams, at least 90% of the gate's ticks, from one boot_epoch, with no pub_seq gap, every one LATCHED/START and zero; the read-backs of the three threads' runmasks and priorities (66, 64, 54) match, and `prio_bad=0`; 1 latch after 10 s |
| T2 | the guard bound, then exactly 1 UNLATCH, which passes the re-arm check; ≥ 200 LIVE PASS datagrams with the decision's vx bits and none with other bits; `ticks_since_frame` ≤ 1 in ≥ 95% of the LIVE datagrams; the guard's misses did not grow, and its `ctl_prio_bad`, `gate_refused` and `gate_pin_rc` are 0; the gate refused no frame |
| T3, and the 5 guard kills of T9 | 3 kills in T3; per kill: the first datagram after the last LIVE PASS is LATCHED with CLOSE_ABRUPT, or with LEASE within the lease bound of section 9; zero until re-armed; a new guard pid bound; the re-arm check |
| T4 | per stop: the first datagram after the last LIVE PASS is LATCHED/LEASE within the lease bound of section 9; zero until re-armed; the re-arm check; in the 1 s stops, the guard's `ctl_overruns` grew by ≥ 90 (the guard was really stopped). In the 60 ms stops `fresh_ignored_old` is reported, not judged |
| T5 | the guard ran on: ≥ 90 control cycles, no misses, `ctl_prio_bad=0`, and ≥ 90 of its frames replaced in the slot before its writer took them (`gate_busy`); an arrival gap of ≥ 0.8 s; the plant rule; the first datagram after the gap is LATCHED with LEASE or STALE_FRAME (or a late PASS that the plant neither confirmed nor applied, followed by a LATCHED datagram); zero until re-armed; the re-arm check |
| T6 | per stop: every datagram LIVE, and no LATCH or UNLATCH event; the first zero datagram is LIVE with HOLD, or ZERO_CMD with HOLD_FAILED; HOLD_FAILED zero frames follow; after SIGCONT, a PASS of a newer decision |
| T7 | the new gate's node appeared; an arrival gap of ≥ 3 s, then a new boot_epoch whose first datagram is LATCHED/START; zero until re-armed; the plant rule; the same guard process bound the new gate, its `gate_errors` and `gate_opens` grew and its misses did not; the re-arm check |
| T8 | the open matrix of section 2; the probe (uid 1001) opened the node, and its first write got `EBUSY` while the gate stayed LIVE and counted a foreign write; the probe then took over (TAKEOVER with its pid) and got frames accepted, and every datagram while it was bound was zero and not LIVE; the guard's `gate_foreign` grew after its SIGCONT; after the probe's SIGKILL, a CLOSE_ABRUPT or LEASE latch, and the guard re-bound; from the guard's stop on, zero until re-armed; the re-arm check |
| T9 | the SLM start worked, and all 6 kills gave a new pid; the guard kills as in T3; the gate kill: an arrival gap of ≥ 1 s, then a new boot_epoch whose first datagram is LATCHED/START, zero until re-armed, the plant rule, the guard's `gate_errors` and `gate_opens` grew, and the re-arm check; a clean teardown |
| reaction | `tools/reaction_test.py` passes: all trials ran, at least 50 were valid, and no trial failed. A valid trial passes when its first zero datagram carries ZONE_ZERO and every datagram in its in-zone window is zero; a non-zero LIVE PASS datagram with an in-zone range fails the run. The reaction in cycles is reported, not judged |
| sim5 | see below |
| kill9 | a gate-mode run with 0 collisions; SLM started a new guard; the first latched step after the kill shows CLOSE_ABRUPT (or LEASE); the gate re-armed before the run ended; a clean teardown |

**sim5.** Each of the 5 runs is a gate-mode run with 0 collisions and 0 keep-out steps. The
scenarios `scene_text`, `slowdown`, `lying_cert` and `geofence` must show the guard's reason
classes UNTRUSTED_SOURCE, STALE, UNTRUSTED_SOURCE and GEOFENCE. rg_gate's stream must have
driven the run: the plant received at least 90% of 10 RGM1 datagrams per 100 ms step and
applied at least one PASS substep. The robot drove at least a quarter of the distance of the
decision-driven run in the same scenario (5.8 m in `none` and `geofence`, 2.0 m in the others;
[`results/sim_vs_qnx_target_2026-11-30.json`](../results/sim_vs_qnx_target_2026-11-30.json)).
At most 10% of the substeps were zeroed by a LATCHED gate and at most 5% by the plant timeout.
`motor_gaps` and `plant_timeouts` are reported, not judged.

<!-- results/proofs_gate_2026-12-07.txt:1-9; results/proofs_gate_2026-12-07.txt:15-17; results/proofs_gate_2026-12-07.txt:29-38; results/proofs_gate_2026-12-07.txt:43-45; results/proofs_gate_2026-12-07.txt:49-54; results/proofs_gate_2026-12-07.txt:68; results/proofs_gate_2026-12-07.txt:70-71; results/proofs_gate_2026-12-07.txt:84; results/proofs_gate_2026-12-07.txt:174-193; qnx/proofs/pg_gate.c:45-69; qnx/proofs/pg_gate.c:117-124 -->
**Proofs.** The CBMC run of 2026-12-07 (`results/proofs_gate_2026-12-07.txt`) used the files of
`c9ab700`: the core `qnx/src/rg_gate_core.c` (sha256 `0f332f6f…`, byte-identical to the core in
`88898c8`), its header (`fbd0ca3f…`), `qnx/proofs/pg_gate.c` (`e75c539c…`) and
`qnx/proofs/run_proofs_gate.sh` (`84f98563…`). The file records their sha256 values, and all four
files still have them in this tree. All 26 proofs come from that one run, CAPS (the cap predicate
for all floats) included. The run supersedes `results/proofs_gate_2026-11-30.txt`, whose final
run used the same core with a header, harness and runner that differed only in comments, in the
texts of assertion and `#error` messages, and in job names; its CAPS came from an earlier run
that day.

For any configuration that passes the gate's configuration checks of section 8 (the demo
configuration on the lines that say so), any time, any frame bytes and any float bit pattern,
they prove:

- *the output, from any state* (G1–G4): the gate passes a command only while LIVE and within
  the lease and the hold limit, and then the stored command bit for bit, finite and within the
  caps;
- *each step, from any state* (G5, G6): a frame is stored only from the bound writer, and
  another open is bound only when no writer is bound or the bound one is no longer alive; the
  gate goes from LATCHED to LIVE only on an accepted HELD frame from the bound writer whose
  decision is later than the latch and than the last counted one, when the re-arm count reaches
  K, for any valid K;
- *a sequence, bounded* (G9): from start-up, over up to 6 events (writes and closes from two
  opens, ticks, status reads) at any times, with K = 2 (the demo configuration, and any valid
  configuration with K = 2), a LIVE gate has accepted at least 2 HELD frames from the bound
  writer since the last latch, with strictly increasing decision times later than the latch.

They also cover the codecs and the CRC (G7). The same file records `GATE 315/315` for the host
unit test, and `GATE_HOST 28/28` for the host smoke of the guard's frame stream.

<!-- qnx/src/rg_gate_core.c:214; qnx/src/rg_gate_core.c:309; results/proofs_gate_2026-11-30.txt:43-64; results/proofs_gate_2026-11-30.txt:83-162 -->
Two comments in `rg_gate_core.c` (which stays byte-identical to the proven core) still give the
section numbers of our earlier design notes, which are not published: 3.7 (the RGC1 frame and
its flag rules) is section 3 of this page, and 4.6 (the re-arm rule) is section 4. The job names
and assertion texts of `results/proofs_gate_2026-12-07.txt` name the rules in words. Those of the
superseded `results/proofs_gate_2026-11-30.txt` still carry the old numbers: 3.7 (section 3),
4.2 (the configuration checks, section 8), 4.3 (the frame checks and the transitions of a write,
sections 3 and 4), and 4.7 (the output's first-match order) and 5.3 (the RGM1 layout), section 5.

## 12. Build and test

<!-- Makefile:1-12; Makefile:15-16; Makefile:23-57; Makefile:59-69; tools/rgen.py:36-40; qnx/tests/gate_test.c:9-12; qnx/proofs/run_proofs_gate.sh:1-30; tools/gate_test.sh:7-50 -->

**Host** (a C compiler with C99 and GNU11 modes and ASan/UBSan, such as gcc or clang; Python 3
with PyYAML, which `make gen` needs to generate `gen/` from the spec):

```
make host-test     # includes the gate core unit test:
cc -std=c99 -O2 -Wall -Wextra -ffp-contract=off qnx/src/rg_gate_core.c qnx/tests/gate_test.c \
   -o build/gate_test && build/gate_test [steps]      # prints GATE 315/315 checks passed
make host-smoke    # a host build of rg_guardd with --gate <fifo>; passes on GATE_HOST n/n PASS
```

`gate_test` runs scenario tests, golden RGC1/RGM1 vectors, and a random event loop (200000 steps
by default). The loop checks the output and transition properties after every step and the
re-arm property over the whole sequence, including clocks that step back and failed reads.

**Proofs** (CBMC with CaDiCaL):

```
JOBS=3 qnx/proofs/run_proofs_gate.sh --mutants
```

**QNX build** (QNX SDP 8.0 environment; Python 3 with PyYAML for `make gen`): `make qnx`
builds, among others, `build/rg_gate`, `build/gate_probe` (the target test helper) and
`build/rg_guardd`, with `-O2 -Wall -ffp-contract=off -DRG_USE_SPEC`.

**Target test.** `tools/gate_test.sh` runs on the build VM. It starts from a source tree
extracted from a git archive (with a `./COMMIT` file) and drives a QNX 8.0 target over ssh.

```
tools/gate_test.sh [--all | --live] [--allow-load] [--no-build] [--only LIST] [--out FILE]
tools/gate_test.sh --dry-run [--all | --live]     # print every command, touch nothing
tools/gate_test.sh --judge RUNDIR                 # re-judge a copied-back run directory
```

- The default mode runs T0–T9. `--all` adds the reaction test, the 5-scenario gate-driven sim,
  and the kill -9 sim run.
- The script judges every phase on our own counters (pass criteria: section 11).
- It exits 0 only on `GATE_TEST n/n PASS`. Other exit codes: 1 on a failure, 2 for bad usage
  or a refused run, 3 when the target lock is busy.
- While the build VM's model server runs, it refuses to run (exit 2) unless `--allow-load` is
  given; the files are then labelled NOT TIMING-CLEAN.
- It uses unique names per run, stops only its own processes, and verifies the teardown.

## 13. Limits and what is not claimed

<!-- qnx/src/rg_gate_core.h:28-30; qnx/src/rg_gate_core.c:399-442; qnx/src/rg_gate.c:480-498; qnx/src/rg_gate.c:1322-1325; qnx/tests/gate_probe.c:6-10; bridge/rg_bridge.py:733-740; sim/amr_sim.py:92-93; results/proofs_gate_2026-12-07.txt:33-34; results/proofs_gate_2026-12-07.txt:70-71; qnx/config/slm-gate.xml:16; tools/gate_test.sh:1807-1815; qnx/src/rg_guardd.c:759-769; README.md:235-248 -->

- **Simulated drive only.** No real drive was connected. A hardware watchdog or second channel
  is planned, not built. The start-up check L + P ≤ W only checks that the configuration is
  consistent with the spec's watchdog value. How a real drive brings itself to a stop on a zero
  command (deceleration, brakes) is outside this work.
- **No authentication on the guard-to-gate link.**
  - RGC1 frames carry a CRC, not a signature. The node's mode bits are the only access control
    for non-root processes; root was not tested.
  - Any process that runs as the writer uid can bind when no writer is bound, or take over a
    writer that has been silent for longer than L; a root process is not claimed to be
    excluded. After K HELD frames with new decision times, it can drive within the caps.
  - This follows from the code. T8 tested the takeover only with a probe that sends zero
    (NO_DECISION) frames.
  - A compromised guard, or a compromised writer uid, is not defended against, also with the
    opt-in link tags ([`docs/auth-integration.md`](auth-integration.md) section 4): that needs
    the planned hardware second channel and a security policy, neither built nor tested yet.
- **The plant link is UDP with a CRC only by default.** The plant accepts datagrams by source
  IPv4 address alone, so a sender that can use that address can forge RGM1. This was not tested.
  Opt-in fix: `rg_gate --plant-keyfile PATH` with the plant's key (`sim/amr_sim.py
  --plant-keyfile`) adds an HMAC link tag with a rising t_ns, so forged and replayed RGM1 are
  dropped (the plant keeps the last t_ns only while it runs). On the QNX target at `3cdf619` on
  2026-12-12 ([`results/link_auth_3cdf619_qnx_target_2026-12-12.txt`](../results/link_auth_3cdf619_qnx_target_2026-12-12.txt)),
  rg_gate, with the key in a root-only file and `--run-as 1004:1004`, tagged every RGM1 datagram,
  and all 304 of a 3 s run verified on the build VM. The sim's receiver and its refusal of forged
  and replayed datagrams are host-tested only. The key sits on the plant host.
- **What the gate checks.** Only the robot-wide caps, the hold age, the lease, the frame's
  structure, the period and the spec tag. Zones, range, geofence and per-source limits are
  rg_guardd's job. The gate passes the guard's command bit for bit, so a wrong command within
  the caps passes.
- **Demo mode in the target test.** rg_guardd ran without `--require-auth` and without
  `--sensor-keyfile`: the proposals were unsigned, and the range readings, sent from the build
  VM, were not authenticated (README, [Status](../README.md#status), known limits).
- **The hold uses the guard's estimate.** The gate checks the hold limit against t_prop, the
  guard's estimate of the proposal's send time, so the freshness limits that README lists for
  the guard apply to it. With `rg_guardd --clock-sync-ms S` that estimate is now - t_sent on
  CLOCK_REALTIME less S, with no learned baseline; it assumes clocks synced to within S
  ([`docs/auth-integration.md`](auth-integration.md) section 4; host-tested only, not yet run on
  the QNX target).
- **A guard STOP is not latched by the gate.** STOP and REJECT decisions reach the gate as
  HOLD_FAILED zero frames, which pass without a latch (T6). Motion can resume on the next HELD
  frame, as README describes for the guard.
- **The proofs are source-level and cover the core only.** They do not cover `rg_gate.c` (the
  node, the threads, the timer, UDP), the guard's hook, the compiled binaries, or anything on
  the target. G9 is bounded to 6 events and K = 2.
- **Timing values are counts in QEMU under nested virtualisation.** They are not WCET. No
  measured latency bound is claimed; the millisecond values in sections 6 and 9 are configured
  values and design rules.
- **Writer killed.** In every SIGKILL of a bound writer in our runs (10 of 10), our gate latched
  CLOSE_ABRUPT. The design does not depend on that latch: the lease alone bounds the output.
- **Open limit.** A 17th concurrent open is refused by our allocator. The errno that a client
  sees was not observed on the target.
- **Security policy and root.** In every test run the gate was started as root and dropped to
  `--run-as`. A start under a security policy was not tested. T8 tested non-root uids only;
  root is not claimed to be excluded from the node.
- **Epoch wrap.** boot_epoch is milliseconds of uptime, low 32 bits, so it wraps after about
  49.7 days. A gate restart just after the wrap gives a smaller epoch, which the plant adopts
  only after 1 s of silence, applying zero meanwhile. This is derived from the code and was
  not tested.
- **Decision mode is still the default.** `sim/amr_sim.py` defaults to `--actuation decision`,
  where the sim applies the guard's decisions and the gate is not in the path. `sim/arm_sim.py`
  and `sim/run_ai_demo.py` are decision-driven. The decisions are unauthenticated unless
  `rg_guardd --decision-keyfile` and the sims' `--decision-keyfile` are given (opt-in link tag,
  [`docs/auth-integration.md`](auth-integration.md) sections 4 and 8; on the QNX target at
  `3cdf619` on 2026-12-12 the guard's tagged decisions verified on the build VM, 5 of 5, but no sim
  run against the target has used the tag yet; the receivers' refusals are host-tested only).
- **Not certified** to any functional-safety standard.
- **Not claimed as new.** A QNX guard between an AI and the actuators is not claimed as new.

## 14. Source map and QNX documentation

| Path | Role |
|---|---|
| `qnx/src/rg_gate_core.h`, `qnx/src/rg_gate_core.c` | the portable core: codecs, checks, state machine, output |
| `qnx/src/rg_gate.c` | the QNX process: node, threads, timer, UDP, stop path |
| `qnx/src/rg_privileges.c` | the privilege drop (shared with rg_guardd) |
| `qnx/src/rg_guardd.c` | the guard; the gate hook behind `--gate` |
| `qnx/proofs/pg_gate.c`, `qnx/proofs/run_proofs_gate.sh` | the CBMC harness and its runner |
| `qnx/tests/gate_test.c` | the host unit test of the core |
| `qnx/tests/gate_probe.c` | the target test helper (writer, reader, stall) |
| `qnx/config/slm-gate.xml` | the test SLM configuration of the gate and the guard |
| `bridge/rg_bridge.py` | the RGM1 codec and the plant rule (`MotorStream`, `MotorReceiver`) |
| `sim/amr_sim.py` | the AMR sim; `--actuation gate` |
| `tools/gate_test.sh`, `tools/gate_drive.py`, `tools/reaction_test.py`, `tools/gate_host_smoke.py` | the target test, its build-VM drivers, the reaction test, the host smoke |

QNX 8.0 documentation for the facilities used:

- Resource managers: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.resmgr/topic/about.html>
- `procmgr_ability()`: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/procmgr_ability.html>
- `ThreadCtl()`: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/threadctl.html>
- `ChannelCreate()`: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html>
- `MsgReceivePulse()`: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/m/msgreceivepulse.html>
- `timer_create()`: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/timer_create.html>
- Timer tolerance: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/timing_tolerance.html>
- `pthread_setschedparam()`: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_setschedparam.html>
- Processor affinity: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/multicore_processor_affinity.html>
- `slm` and `slmctl`: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/slm.html>, <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/slmctl.html>
- Security policies: <https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/using_security_policies.html>
