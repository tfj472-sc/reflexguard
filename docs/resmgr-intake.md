# Resource-manager intake (`/dev/reflexguard`)

> **Status (2026-11-30): selftest run on the QNX 8.0 target, 19/19 PASS, plain
> and with a dispatch-thread runmask** ([Result on the QNX target](#result-on-the-qnx-target-2026-11-30),
> log in [`results/resmgr_selftest_qnx_target_2026-11-30.txt`](../results/resmgr_selftest_qnx_target_2026-11-30.txt)).
> The module and its selftest compile for QNX 8.0 (x86_64) with `-Wall -Wextra` and
> **0 warnings**. The module is **not yet hooked into `rg_guardd`** (Remaining step 2), so the
> guard daemon still takes proposals only over UDP. Functional checks only: there are no
> timing measurements in this document.

## Why

`rg_guardd` takes proposals over UDP (port 47800) because the AI runs on a separate
Linux host. A proposer that runs **on the QNX side** should not need a socket: the
QNX-idiomatic local interface is a **resource manager**, a pathname that ordinary
`open()/write()/read()` reach through QNX message passing. This module adds that local
intake next to the UDP path; UDP stays for the off-target AI host (a resource-manager
path is local to the node).

Who would use it: **a future on-target proposer; none exists yet.** `rg_perceptd` is not
one (it publishes 48-byte perception datagrams, by default to UDP 127.0.0.1:47803, not
64-byte proposals). An AI-facing process on the QNX side would run as `ai_bridge_peer_t`, which
`qnx/config/secpol/reflexguard.policy` deliberately leaves without any `channel connect`
rule, so under an installed policy it cannot reach `/dev/reflexguard` at all. A local
proposer needs its own type and a connect rule that reaches the proposal node only,
which in turn needs the proposal node on its own channel (see
[Permissions](#permissions) and Remaining step 4).

What the resource-manager path gives us that our UDP path does not:

* **A synchronous decision without sockets.** `write()` of a proposal runs `decide()` in
  the server's handler; the next `read()` on the same file descriptor returns the 48-byte
  decision. That is two short message round trips (write, then read). No socket, no port,
  no peer-address checks. A `devctl()` variant (not implemented) would make it one.
* **Priority travels with the request** (documented QNX message-passing behaviour our design
  relies on; see [Priority](#priority-what-our-handler-relies-on)).
* **Pathname permissions apply per node** (owner/group/mode of each name), and the
  security policy can gate who connects to the channel (`allow_attach` /
  `channel connect` rules); see [Permissions](#permissions) for what that does and does
  not separate today.

## Files

| File | What |
|---|---|
| `qnx/src/rg_resmgr.h` | API (no QNX resmgr types in the header) |
| `qnx/src/rg_resmgr.c` | the resource manager: dispatch channel, two names, extended OCB, own dispatch thread |
| `qnx/tests/resmgr_selftest.c` | `--server` (module + `rg_decide()` with `rg_config_demo()`) and `--client` (checks, `RESMGR SELFTEST n/n PASS\|FAIL`) |
| `tools/resmgr_smoke.sh` | runs the selftest on the QNX target from the build host (the Linux VM that runs QEMU with the target; [README §2](../README.md#2-build-for-qnx)): 19/19 PASS, [`results/resmgr_selftest_qnx_target_2026-11-30.txt`](../results/resmgr_selftest_qnx_target_2026-11-30.txt) |

## API

```c
typedef int (*rg_resmgr_decide_fn)(const uint8_t in[64], size_t n, uint8_t out[48], void *ctx);
typedef int (*rg_resmgr_stats_fn)(char *buf, size_t len, void *ctx);

typedef struct {
    const char *prefix;          /* NULL = "/dev/reflexguard" */
    rg_resmgr_decide_fn decide;  /* required; runs in the handler, must be bounded */
    rg_resmgr_stats_fn stats;    /* optional; text appended to <prefix>/status */
    void *ctx;                   /* passed to both callbacks */
    mode_t proposal_mode;        /* default 0660 */
    uid_t proposal_uid;          /* (uid_t)-1 = this process's euid */
    gid_t proposal_gid;          /* the proposers' group; (gid_t)-1 = this process's egid */
    mode_t status_mode;          /* default 0440 */
    uid_t status_uid;            /* (uid_t)-1 = this process's euid */
    gid_t status_gid;            /* the readers' group; (gid_t)-1 = this process's egid */
    int sched_policy;            /* SCHED_FIFO (default) or SCHED_RR */
    int priority;                /* dispatch thread base priority (default 10) */
    unsigned runmask;            /* 0 = unchanged; else ThreadCtl(_NTO_TCTL_RUNMASK) mask */
} rg_resmgr_cfg_t;

void rg_resmgr_cfg_default(rg_resmgr_cfg_t *cfg);
int  rg_resmgr_start(const rg_resmgr_cfg_t *cfg);   /* 0, or -1 with errno; nothing stays attached on failure */
void rg_resmgr_stop(void);                          /* detaches, wakes the thread with a pulse, joins, destroys the channel */
void rg_resmgr_get_stats(rg_resmgr_stats_t *out);   /* opens, writes, decisions, einval, reads, ..., loop_errno */
```

`decide()` returns 0 after filling `out`; any other value fails that `write()` (a
positive value is used as the errno, otherwise `EIO`) and stores no decision.
`stats()` is snprintf-style; it is called only when a reader starts at offset 0.
The caller of `rg_resmgr_start()` must call `rg_resmgr_stop()` when `loop_errno` becomes non-zero (see
[Bounded work](#bounded-work-in-the-handlers)).

Implementation, all with the standard QNX 8.0 iofunc/dispatch API (headers read from the
QNX SDP 8.0 on the build host: `sys/iofunc.h`, `sys/resmgr.h`, `sys/dispatch.h`):

* `dispatch_create()`, `iofunc_func_init()`, `iofunc_attr_init()`, two `resmgr_attach()`
  calls (`<prefix>/proposal`, `<prefix>/status`) on the same channel, each name with its
  own `iofunc_attr_t` (owner, group, mode);
* an **extended OCB** (`struct rg_ocb`, `iofunc_ocb_t` first) handed out through
  `iofunc_mount_t.funcs->ocb_calloc/ocb_free` from a **static pool** of 16, so our code
  allocates nothing, neither per `open()` nor per message;
* `io_write`: `iofunc_write_verify()`, `_IO_WRITE_GET_NBYTES()`, `resmgr_msgget()` of the
  64 payload bytes, `_IO_SET_WRITE_NBYTES()`;
* `io_read`: `iofunc_read_verify()`, `resmgr_msgwrite()`, `_IO_SET_READ_NBYTES()`;
* one **dedicated thread** running `dispatch_block()` / `dispatch_handler()`, created with
  `PTHREAD_EXPLICIT_SCHED` + policy + priority from the config (never inherited from the
  caller), all signals blocked, optional runmask; the thread reads its policy, priority
  and runmask back at start (the runmask with `ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET)`
  and a 0 mask, which only queries) and `status` reports them (`thread_policy=`,
  `thread_prio=`, `thread_runmask=` = the read-back, `runmask_cfg=` = as configured,
  `0x0` = not set); `rg_resmgr_get_stats()` returns the read-back as `thread_runmask`;
* stop: `pulse_attach(MSG_FLAG_ALLOC_PULSE)` + `message_connect(MSG_FLAG_SIDE_CHANNEL)`;
  `rg_resmgr_stop()` first `resmgr_detach()`es both names (while the thread still runs),
  then sends that pulse, joins the thread, and finally `dispatch_destroy()`;
* name removal (`detach_names()`) can run in the dispatch thread (loop error) or in the
  caller of `rg_resmgr_stop()`; a mutex serialises it.

## Message flow

```
 local proposer (any priority P)                rg_resmgr dispatch thread (base priority B)
 ───────────────────────────────                ──────────────────────────────────────────
 fd = open("/dev/reflexguard/proposal", O_RDWR) ─▶ connect msg → iofunc_open_default → OCB from pool
                                                 (owner/group/mode of the proposal node checked here)
 round trip 1:
 write(fd, proposal, 64)  ── _IO_WRITE ────────▶ runs at P (documented priority inheritance, see Priority)
                                                 size == 64 ? else EINVAL (decide() not called)
                                                 resmgr_msgget(64 bytes) → decide(in, 64, out, ctx)
                                                 out → this OCB's decision slot
                          ◀── MsgReply(64) ─────
 round trip 2:
 read(fd, buf, 48+)       ── _IO_READ ─────────▶ slot full ? resmgr_msgwrite(48 bytes), slot cleared
                          ◀── MsgReply(48) ───── (slot empty → 0 bytes, never blocks)

 cat /dev/reflexguard/status ── _IO_READ ──────▶ offset 0 → fresh snapshot (module counters + stats())
                          ◀── chunks, then 0 ── offset advances; 0 bytes at the end (EOF)
```

## Per-OCB semantics

State lives in the OCB, i.e. per `open()`. Two clients (or two `open()`s in one client)
never see each other's decisions.

| Operation on `<prefix>/proposal` | Result |
|---|---|
| `read()` before any write | 0 bytes |
| `write()` of exactly 64 bytes | `decide()` runs in the handler; returns 64; decision stored in this OCB |
| `write()` of any other size | `EINVAL`; `decide()` is not called; any pending decision is cleared |
| message announcing 64 bytes but carrying fewer | `EBADMSG` (counted as `bad_msg`) |
| `read()` after a successful write | the 48-byte decision for **that** write, once |
| `read()` again, or after a refused write | 0 bytes |
| `read()` of 0 bytes | 0 bytes; a pending decision stays pending |
| `read()` with a buffer of 1–47 bytes | `EINVAL`; the decision stays pending |
| `pread()`/`pwrite()` (offset xtype) | `ENOSYS` |

Every write clears the previous answer first, so a reader can never pick up a decision
that belongs to an earlier proposal. The selftest checks this with a decision **pending**
(it writes seq 5, does not read it, sends a 63-byte write, and expects the next read to
return 0 bytes), so the check would fail if that clear were removed. Threads that share
one file descriptor share its slot; each proposer thread should use its own `open()`.

`<prefix>/status`: `read()` honours the OCB offset; a read at offset 0 takes a new
snapshot, later reads continue in that snapshot, the end returns 0 bytes, so `cat`
works and small-buffer readers see consistent text. Writes give `ENOSYS`.

## Bounded work in the handlers

* No allocation per message (fixed buffers in the OCB; OCBs from the static pool; open
  fails once all 16 slots are in use, counted as `open_rejects`).
* No blocking calls in the handlers: the payload is already in the 2048-byte receive
  buffer (`msg_max_size`), `resmgr_msgwrite()` writes into a client that is already
  reply-blocked, and the selftest's `decide()` only calls `rg_decide()` (bounded by the
  number of zones and keep-out boxes). In `rg_guardd`, the decide callback will take the
  same short mutex as the UDP path (see Remaining steps); that is the only wait it adds.
* The pool search is at most 16 slots; the status snapshot is one `snprintf` plus one
  `stats()` call into a 1024-byte buffer.
* **If the dispatch loop fails** (`dispatch_block()` returns an error other than
  `EINTR`), nobody receives on the channel any more. The thread then records the errno
  (`loop_errno` in `rg_resmgr_get_stats()`, `EIO` if errno was 0), detaches both names
  itself, so new `open()`s fail at once (expected `ENOENT`) instead of blocking, and
  ends. Clients that already hold a node open would still block on their next request,
  so the caller must poll `loop_errno` and then call `rg_resmgr_stop()`: its
  `dispatch_destroy()` removes the channel (QNX 8.0
  [`dispatch_destroy()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/d/dispatch_destroy.html) reference), and the QNX 8.0
  [`ChannelDestroy()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channeldestroy.html)
  reference says threads blocked on a destroyed channel are unblocked with an error and
  later sends on its connections fail; our stop path relies on that. The selftest
  server polls `loop_errno` every 100 ms and stops when it is set. Not exercised yet: nothing in the selftest makes
  `dispatch_block()` fail.

## Priority: what our handler relies on

* The dispatch thread's scheduling is **explicit**: `pthread_attr_setinheritsched(PTHREAD_EXPLICIT_SCHED)`,
  `pthread_attr_setschedpolicy()`, `pthread_attr_setschedparam()` from the config.
* The channel comes from `dispatch_create()`; our code passes it no channel flags. The
  design relies on the channel having neither of two flags that the QNX 8.0
  [`ChannelCreate()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html)
  reference describes: `_NTO_CHF_FIXED_PRIORITY` suppresses priority inheritance, and
  `_NTO_CHF_INHERIT_RUNMASK` makes the receiving thread take the sender's runmask.
  Per that reference, without `_NTO_CHF_FIXED_PRIORITY` the receiving thread takes the
  sender's priority. Our design relies on this: the `decide()` for a proposal from a
  priority-52 proposer is expected to run at 52, and one from a priority-8 tool at 8.
  Without `_NTO_CHF_INHERIT_RUNMASK` the dispatch thread is expected to keep **its own**
  runmask whoever sends; the smoke run checks our dispatch thread's runmask with `pidin`
  ([result](#result-on-the-qnx-target-2026-11-30)).
* Our UDP intake does not have this property: `rg_guardd`'s intake thread is fixed at
  FIFO 50 and spends that priority on every datagram, from whoever sent it.
* **Flooding and high-priority clients** (design reasoning, not yet tested).
  * A client gets each request handled at *its own* priority, so it cannot use the
    intake to run work above the priority it already has. That is **not** the same as
    "below the control loop": our policy file assumes an unprivileged priority limit of
    63, above the control loop's FIFO 60 (an assumption of our configuration, not
    checked on the target). With that limit, an unprivileged local client at 61–63
    gets its `decide()` run at 61–63.
  * Such a client can already pre-empt the control loop without the intake, on any CPU
    it runs on. The intake adds no new power **only while the
    dispatch thread cannot run on the control loop's CPU**, which a channel without
    `_NTO_CHF_INHERIT_RUNMASK` makes possible (above). Hence a **requirement** for the
    `rg_guardd` hook (Remaining step 2): a dispatch-thread runmask that excludes CPU 0
    and the control loop's CPU (`rg_guardd` pins its control thread to the last CPU,
    `pin_last_cpu()`), visible in `status` as `thread_runmask=`. With fewer than three
    CPUs no such mask exists, and the hook should then leave the intake off. Our
    configuration on the 6-CPU target pins the dispatch thread to CPU 1 (`0x2`), which
    excludes CPU 0 and the control loop's CPU 5
    ([result](#result-on-the-qnx-target-2026-11-30)).
  * Keeping unprivileged processes from pre-empting the control loop at all (a control
    priority above the unprivileged range, or a lower unprivileged limit) is a system
    setting outside this module.
  * One single-threaded dispatch loop serves all clients, so a flood delays other
    clients' requests. The pool caps concurrent opens at 16 (`open_rejects`). The
    module has no rate limit and no ceiling on the sender's priority yet (Remaining
    step 5).

## Permissions

* `resmgr_attach()` needs `PROCMGR_AID_PATHSPACE` (QNX 8.0
  [Abilities Reference](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/abilities_reference.html)).
  `qnx/src/rg_privileges.c` no longer keeps it after the privilege drop
  (`need_pathspace` defaults to 0, code review CR9), so the hook (Remaining step 2) must
  attach before `rg_priv_drop()` or set `need_pathspace = 1`. The policy grants
  `pathspace` to `rg_guardd_t`.
* `qnx/config/secpol/reflexguard.policy` has `allow_attach rg_guardd_t /dev/reflexguard rg_status_t;`.
  The module attaches `/dev/reflexguard/proposal` and `/dev/reflexguard/status`.
  **Not verified:** whether that rule also covers the two names below `/dev/reflexguard`;
  if not, the policy needs the two paths (or a wildcard) when a policy is installed.
* The policy's `mount_point` owner/mode applies to `secpol_resmgr_attach()`; this module
  uses `resmgr_attach()` and sets owner, group and mode itself, **per node**
  (`proposal_uid`/`proposal_gid`/`proposal_mode`, `status_uid`/`status_gid`/`status_mode`).
  Defaults: proposal 0660, status 0440, both owned by the process's euid/egid, so by
  default only the guard's own user and group can open either node. The selftest server
  uses 0666/0444 so an unprivileged client can run the checks.
* **Readers and proposers are different groups.** Being allowed to read status must not
  imply being allowed to write proposals. For the SLM deployment
  (`qnx/config/slm-reflexguard.xml`, a pre-gate sketch that has not run: `rg_guardd` 1001:1001,
  `rg_telemetry` 1003:1003) the
  hook would set status to 1001:1003, mode 0440 (rg_telemetry's group may read), and
  proposal to 1001:*G*, mode 0660, where *G* is a group that only local proposers are in
  (none is defined yet). `rg_telemetry` is then "other" on the proposal node, so its
  `open()` of it is refused by the permission check in `iofunc_open_default()` (not yet
  run). Before this fix both nodes had one owner and group, so a status reader in that
  group could also have written proposals.
* **What the security policy separates today, and what it does not.** Both names are on
  one channel, so a `channel connect` rule cannot tell them apart:
  `allow rg_telemetry_t rg_status_t:channel connect;` lets telemetry reach the channel
  that also serves the proposal node, and only the proposal node's owner/group/mode
  stands between them. Of the ReflexGuard types, `rg_telemetry_t` is the only one with a
  connect rule for that channel; `ai_bridge_peer_t` has none (policy section 5), so an
  AI-facing process on the QNX side cannot reach either node under an installed policy.
  Making the policy itself keep telemetry away from proposals needs the proposal node on
  its own channel with its own type (Remaining step 4). Without an installed policy
  (deployment mode A, the QSTI default) only the mode bits apply.

## Build (what was run)

On the build host, from a copy of the working tree before it was committed (the module
was then committed as `c9238e4`), after sourcing the SDP environment
(`. ~/qnx800/qnxsdp-env.sh`):

1. The command as planned (no `-lm`):

   ```
   qcc -Vgcc_ntox86_64 -std=gnu11 -O2 -Wall -Wextra -Iqnx/src -DRG_USE_SPEC -Igen qnx/src/rg_resmgr.c qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/resmgr_selftest.c -o build/resmgr_selftest
   ```

   No compiler warnings, but the link fails (`rc=1`): `rg_monitor.c` needs the maths
   library (`undefined reference to '__isfinitef'` in `rg_config_validate` and
   `rg_decide`, `undefined reference to 'sqrtf'` in `rg_decide`). The `Makefile` and
   README QNX lines link `rg_monitor.c` with `-lm` too; step 2 is the build we use.

2. The same command with `-lm`:

   ```
   qcc -Vgcc_ntox86_64 -std=gnu11 -O2 -Wall -Wextra -Iqnx/src -DRG_USE_SPEC -Igen qnx/src/rg_resmgr.c qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/resmgr_selftest.c -o build/resmgr_selftest -lm
   ```

   Output: nothing (0 warnings), `rc=0`;
   `build/resmgr_selftest: ELF 64-bit LSB pie executable, x86-64, version 1 (SYSV), dynamically linked, interpreter /usr/lib/ldqnx-64.so.2`
   (42992 bytes).

3. The module alone:

   ```
   qcc -Vgcc_ntox86_64 -std=gnu11 -O2 -Wall -Wextra -Iqnx/src -c qnx/src/rg_resmgr.c -o build/rg_resmgr.o
   ```

   Output: nothing (0 warnings), `rc=0`; `build/rg_resmgr.o` (15064 bytes, ELF 64-bit relocatable, x86-64).

`ntox86_64-nm -u build/resmgr_selftest` lists the QNX calls the binary uses:
`dispatch_create`, `dispatch_context_alloc`, `dispatch_block`, `dispatch_handler`,
`dispatch_context_free`, `dispatch_destroy`, `iofunc_func_init`,
`iofunc_attr_init_sized`, `iofunc_read_verify`, `iofunc_write_verify`, `resmgr_attach`,
`resmgr_detach`, `resmgr_msgget`, `resmgr_msgwrite`, `pulse_attach`, `pulse_detach`,
`message_connect`, `MsgSendPulse`, `ConnectDetach`, `ThreadCtl`.

`bash -n tools/resmgr_smoke.sh`: no output, `rc=0` (on the development machine and on
the build host). The outputs above are from the build of the final sources on
2026-11-30, repeated from a fresh copy with the same results (step 1 `rc=1` with only
the libm link errors; steps 2 and 3 `rc=0`, 0 output lines, 42992 and 15064 bytes).
md5 of `rg_resmgr.c` 2ac2c62e…, `rg_resmgr.h` 0404d341…, `resmgr_selftest.c`
0e52da5b…, identical on both machines; `resmgr_smoke.sh` 599c86a3… after a last
comment-only edit, checked again with `bash -n` on both.

## Selftest

Server: `resmgr_selftest --server --prefix P --seconds N [--priority 10] [--runmask 0x2]`
(root; `decide()` = `rg_decide()` with `rg_config_demo()`, range 3.0 m valid, age 0,
robot at (1.0, 5.0); `stats()` counts its own and `decide()`'s calls). It stops after N
seconds, on SIGTERM/SIGINT, or when `loop_errno` is set; a backstop alarm ends the
process N+10 s after start even if `rg_resmgr_stop()` hangs.

Client: `resmgr_selftest --client --prefix P [--client-priority 8] [--seconds 20]`
(unprivileged), one line per check:

| Check | Expected |
|---|---|
| open `P/proposal` O_RDWR | succeeds |
| read before any write | 0 bytes |
| planner 0.8 m/s | ACCEPT/OK, seq echoed, decision CRC valid |
| scene_text 0.5 m/s | REJECT/UNTRUSTED_SOURCE |
| bit-flipped CRC | REJECT/BAD_CRC |
| 47-byte read while seq 4's decision is pending | `EINVAL` |
| then a 64-byte read | seq 4's decision (ACCEPT/OK): the refused read kept it |
| write seq 5 and leave its decision unread | 64 |
| 63-byte write | `EINVAL` |
| read after the refused write | 0 bytes: the refused write dropped seq 5's pending answer |
| 65-byte write | `EINVAL` |
| refused writes | `decide_calls` in `P/status` unchanged |
| second `open()` while the first has a pending decision | second reads 0 bytes |
| interleaved write on the second open | 64 |
| second open reads back | its own decision (REJECT/UNTRUSTED_SOURCE, seq 11) |
| first open reads back | its own decision (ACCEPT/OK, seq 10) |
| planner 0.8 m/s (priority probe) | ACCEPT/OK |
| our selftest's check of our design assumption on the handler's priority ([Priority](#priority-what-our-handler-relies-on); [ChannelCreate()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html)) | `decide()` reads its own `sched_curpriority`; the check expects the client's priority, which differs from the thread's base |
| read `P/status` in 16-byte reads | text with the module counters and `decide_calls=` |

Last line: `RESMGR SELFTEST n/n PASS` or `RESMGR SELFTEST k/n FAIL`. If the client's own
`--seconds` bound fires first (for example on a server whose dispatch loop died), it
prints `RESMGR SELFTEST TIMEOUT after N s: hard time bound, exiting` and exits 3. Do
not count on the alarm to end a request that a hung handler never replies to: per the
8.0 `ChannelCreate()` reference, on a channel with `_NTO_CHF_UNBLOCK` a reply-blocked
client stays blocked until the server replies (the server only gets an unblock pulse),
and our code does not choose the channel's flags. Killing the server ends those.

On the build host: `tools/resmgr_smoke.sh build/resmgr_selftest` (it takes a local
lock file itself, copies the binary to `/tmp/rg_resmgr_selftest_<suffix>`,
starts the server detached via `sudo` + `nohup` + `--seconds`, waits for `P/proposal`,
runs the client as `qnxuser` with `--seconds` (`CLIENT_SECONDS`, default 20), `cat`s
`P/status`, then stops our processes with `slay -f -Q rg_resmgr_selftest_<suffix>`.
Client and server carry that same unique name; without `-f`, slay asks which one to
signal, reads EOF from `/dev/null` and signals neither. If the server log shows no end 15 s
later, the script sends SIGKILL to the same name (only our two processes can match it),
which also releases a client blocked on the server. It prints both logs. The default
prefix is `/dev/rg_selftest_<suffix>`, so it does not collide with `rg_guardd`.

## Result on the QNX target (2026-11-30)

First on-target run (2026-11-30, commit `d4b5e3e`), QNX 8.0.0 Quick Start Target in QEMU,
6 CPUs (`pidin info`: `Processor1` … `Processor6`). Full output of the runs below, the
commands, host load and the binary's sha256 are in
[`results/resmgr_selftest_qnx_target_2026-11-30.txt`](../results/resmgr_selftest_qnx_target_2026-11-30.txt).
**The module is not yet hooked into `rg_guardd`** (Remaining step 2): these runs exercise
the selftest server, not the guard daemon. Functional checks only, no timing.

Build (a copy of the working tree on the build host; output: nothing, `rc=0`, 0 warnings; sha256
`837d5087032363af74ad33ec862af7e9725d776c75573ba144b1674b329cfe13`, 42992 bytes):

```
qcc -Vgcc_ntox86_64 -std=gnu11 -O2 -Wall -Wextra -ffp-contract=off -Iqnx/src -DRG_USE_SPEC -Igen qnx/src/rg_resmgr.c qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/resmgr_selftest.c -o build/resmgr_selftest -lm
```

| Run (`tools/resmgr_smoke.sh build/resmgr_selftest`) | Client's last line | Runmask of the dispatch thread |
|---|---|---|
| `SUFFIX=r2rt_1` (plain) | `RESMGR SELFTEST 19/19 PASS` | read-back `0x3f` (all 6 CPUs, the default) |
| `SUFFIX=r2rt_3` (plain) | `RESMGR SELFTEST 19/19 PASS` | read-back `0x3f` |
| `SUFFIX=r2rt_2b RUNMASK=0x2` | `RESMGR SELFTEST 19/19 PASS` | read-back `0x2`; `pidin rmasks` tid 2 `0x00000002` |
| `SUFFIX=r2rt_2c RUNMASK=0x2` (repeat: the `cat` in 2b timed out in ssh) | `RESMGR SELFTEST 19/19 PASS` | read-back `0x2`; `pidin rmasks` tid 2 `0x00000002` |
| `SUFFIX=r2rt_4` (plain, final script) | `RESMGR SELFTEST 19/19 PASS` | read-back `0x3f` |

`cat /dev/rg_selftest_r2rt_2c/status` as `qnxuser` (run r2rt_2c; the two priority fields
at the end of the second line are cut here, marked `[…]`):

```
resmgr prefix=/dev/rg_selftest_r2rt_2c thread_policy=FIFO thread_prio=10 thread_runmask=0x2 runmask_cfg=0x2 runmask_rb_errno=0 opens=10 open_rejects=0 writes=10 decisions=8 einval=2 bad_msg=0 decide_errors=0 reads=11 empty_reads=3 status_reads=133
selftest decide_calls=8 stats_calls=7 […]
```

What the runs showed:

* All 19 client checks of the table under [Selftest](#selftest) passed in each of the
  five runs: per-OCB decisions, the 47/63/65-byte `EINVAL` cases,
  the refused write dropping a pending answer, refused writes never calling `decide()`,
  the CRC and provenance rejects, the status node read in 16-byte pieces, and our
  selftest's check of our design assumption on the handler's priority ([Priority](#priority-what-our-handler-relies-on);
  [ChannelCreate()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html)). `SERVER stopped (signal)` with `loop_errno=0` each time (stop by
  SIGTERM via `slay -f -Q <unique name>`).
* **Runmask, checked twice.** The dispatch thread now reads its runmask back itself
  (`ThreadCtl(_NTO_TCTL_RUNMASK_GET_AND_SET)` with 0, which only queries); the selftest
  prints it on the `SERVER up` line (`runmask_readback=0x2`) and the smoke script fails
  the run unless it equals `RUNMASK`. The script also asks the OS (`pidin -p <pid>
  rmasks`, as root) and requires the Runmask of tid 2, the dispatch thread, to equal
  `RUNMASK`: tid 2 `0x00000002`, tid 1 (main) `0x0000003f`.
* **Our configuration.** The target has 6 CPUs, and `rg_guardd` pins its control loop to
  the last one, CPU 5. The `RUNMASK=0x2` runs pin the dispatch thread to CPU 1 (`0x2`),
  which excludes CPU 0 and CPU 5, as [Priority](#priority-what-our-handler-relies-on)
  requires: `RESMGR SELFTEST 19/19 PASS` in both runs. The `rg_guardd` hook (not written
  yet, Remaining step 2) is to use the same configuration: one CPU that is neither CPU 0
  nor the last CPU.
* The `Makefile`'s `qnx` target (since `de6f4a4`) builds it with
  `$(QCC) $(QFLAGS) -std=gnu11 -Wextra -Iqnx/src qnx/src/rg_resmgr.c qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/resmgr_selftest.c -o $(B)/resmgr_selftest -lm`.
  With the `Makefile`'s `QFLAGS ?= -O2 -Wall -ffp-contract=off -DRG_USE_SPEC -Igen` and
  `QCC ?= qcc -Vgcc_ntox86_64`, that is the same set of flags as the build line above,
  in another order, so the `Makefile` line needs no change for this module.

Not covered yet: the `rg_guardd` hook (Remaining step 2), flooding and many concurrent clients, a
client at a priority above the dispatch thread's, permissions with separate groups
(the selftest uses 0666/0444), and the stop path with a client blocked in a request.

## Remaining steps

1. ~~**Target run**~~: done 2026-11-30, see
   [Result on the QNX target](#result-on-the-qnx-target-2026-11-30).
2. **Hook into `rg_guardd`** (one decision path for both intakes): move the body of
   `intake_thread()` after `recvfrom()` into one function used by the UDP loop and by the
   module's `decide()` callback, so both share authentication (`rg_auth_verify`, source
   relabelling), replay state, clock-offset/age, `rg_decide()`, the per-decision deadline,
   perception tightening (`percept_apply`), the `last` decision handed to the control
   loop, and the STATS counters (plus a counter per intake). Requirements for that step:
   * the dispatch thread's runmask excludes CPU 0 and the control loop's CPU (the last
     CPU); on a target with fewer than three CPUs the intake stays off (see Priority);
     our configuration is a single CPU, CPU 1 (`0x2`) on the 6-CPU target (see
     [Result](#result-on-the-qnx-target-2026-11-30)), and the hook should check
     `rg_resmgr_get_stats().thread_runmask` against it;
   * the dispatch thread's base priority is below the control loop's 60 (for example the
     UDP intake's 50);
   * per-node owner/group as in Permissions (status readable by rg_telemetry's group,
     proposal only by a proposers' group);
   * poll `rg_resmgr_get_stats().loop_errno` (for example on each STATS tick) and call
     `rg_resmgr_stop()` when it is set; call it on exit; append the module's counters to
     the STATS line.

   Open question: local clients share the target's clock, so their proposal age can be
   computed directly instead of through the learned offset.
3. **Makefile**: `make qnx` already builds `resmgr_selftest` (see
   [Result on the QNX target](#result-on-the-qnx-target-2026-11-30)). Add
   `qnx/src/rg_resmgr.c` to the `rg_guardd` link line once the hook (step 2) is in.
4. **Policy / SLM**:
   * Put the proposal node on **its own channel**: a second `dispatch_create()` and
     dispatch thread for `<prefix>/proposal`, attached under its own `allow_attach` type
     (for example `rg_proposal_t`), and `allow <local proposer type> rg_proposal_t:channel connect;`
     for the local proposer type only, never for `rg_telemetry_t` or `ai_bridge_peer_t`.
     Then the security policy, not only the mode bits, keeps telemetry away from
     proposals. Needs a local proposer type and group, which do not exist yet.
   * Confirm or widen the `allow_attach` rule for the names below `/dev/reflexguard`
     (the policy's io-sock example uses a wildcard, `/dev/socket/*`).
   * The SLM file waits for `/dev/reflexguard` and passes `/dev/reflexguard` to the
     telemetry reader, which would become `/dev/reflexguard/status`
     (`/dev/reflexguard/proposal` for the wait). Not checked yet.
5. Not implemented: a `devctl()` interface (one round trip per decision),
   `select()`/`ionotify()` for decisions, a per-client rate limit, a ceiling on the
   sender's priority (refusing requests whose sender priority, `ctp->info.priority`, is
   above a configured maximum), more than one dispatch thread.
