id: time-budgeted-safety-monitor-qnx8
title: Build a Time-Budgeted Safety Monitor on QNX 8.0 (without Adaptive Partitioning)
summary: Pin a control loop to its own core, drive it from a high-resolution timer, cap an untrusted worker with a per-thread CPU-time budget, and put a bounded safety decision behind a UDP intake on the QNX 8.0 Quick Start Target Image for QEMU.
categories: Real-Time & Safety
tags: intermediate
platforms: QEMU, Ubuntu
published: 2026-12-01
featured: false
status: published
authors: ReflexGuard team
feedback_link: https://github.com/qnx/codelabs/issues

# Build a Time-Budgeted Safety Monitor on QNX 8.0 (without Adaptive Partitioning)

## Overview
Duration: 3:00

The Adaptive Partitioning Scheduler (APS) is listed in the [QNX SDP 8.0 discontinuation notice](https://www.qnx.com/developers/docs/relnotes8.0/com.qnx.doc.discontinuation_notice/topic/general.html). If you used partitions to give a safety task a guaranteed share of the CPU, this codelab shows how ReflexGuard builds such a budget from runmasks, fixed priorities and timers.

In this codelab you build a small **safety monitor** that sits between an untrusted component (for example an AI planner) and a robot's motors. You will:

* pin a periodic control loop to its own CPU core with `ThreadCtl()` and a runmask,
* release that loop from a **high-resolution timer** (`TIMER_TOLERANCE`, the `PROCMGR_AID_HIGH_RESOLUTION_TIMER` ability, and pulses that carry the loop's own priority), and check that priority every cycle,
* cut off an untrusted worker's frame shortly after it has used up its **CPU-time budget**, with a timer on the thread's own CPU-time clock,
* avoid two pitfalls that ReflexGuard hit: threads created without explicit attributes, and a timer pulse setting under which `pidin` showed the loop below its intended priority,
* write a bounded, I/O-free **safety decision function** (accept / clamp / reject / stop),
* receive proposals over **UDP** and send back decisions,
* check the whole thing end to end with a **smoke test** from your Linux host.

The code comes from [ReflexGuard](https://github.com/tfj472-sc/reflexguard), an open-source (Apache-2.0) safety layer built for the QNX 8.0 hackathon. You use these files from it:

| File | What it does |
|---|---|
| `qnx/tests/budget_spike.c` | Stand-alone test of core pinning, the high-resolution timer and per-thread CPU budgets |
| `qnx/src/rg_monitor.h`, `qnx/src/rg_monitor.c` | Pure decision logic (no I/O, no allocation) |
| `qnx/src/rg_guardd.c` | The monitor daemon: UDP intake, control loop, statistics |
| `tools/smoke_guardd.py` | Host-side smoke test that sends proposals and checks the decisions |

```text
 Ubuntu host                                   QNX 8.0 target (QEMU)
 ┌─────────────────────┐  UDP 47800 proposal   ┌────────────────────────────────────┐
 │ smoke_guardd.py     │──────────────────────▶│ intake thread  (FIFO 50)           │
 │ (stands in for the  │◀──────────────────────│   └─▶ rg_decide()                  │
 │  AI and the sensor) │  UDP 47801 decision   │                                    │
 │                     │  UDP 47802 range      │                                    │
 │                     │──────────────────────▶│ sensor thread  (FIFO 55)           │
 └─────────────────────┘                       │ control thread (FIFO 60, last CPU) │
                                               │ perception thread (FIFO 52)        │
                                               │   UDP 47803, no sender here        │
                                               │ main (FIFO 70): start, stop, STATS │
                                               └────────────────────────────────────┘
```

### A note on what you measure

The QNX Everywhere non-commercial licence does not allow publishing performance or functional evaluations of QNX-provided software, or comparisons of QNX with other operating systems. This codelab publishes no such result. What your programs print describes **your own program** only: counts (cycles, deadline misses of your own thread, budget cut-offs, decisions) and observed timings of your own threads (`worst_late_us`, `hist_us`, `late_max_us`, `decide_ns`). `budget_spike` also prints the return codes of a `SCHED_SPORADIC` probe. If you share results, share the counts. Do not present the timings as a measurement of QNX, do not compare them with another OS, and do not publish the probe's output.

### What you'll learn

* Which QNX 8.0 mechanisms replace a CPU partition for a small safety task
* How to request a high-resolution timer and receive its expirations as pulses without losing your loop's priority
* How to enforce a CPU-time budget per thread
* How to keep a decision bounded and testable
* How to deploy, run and observe a real-time program on the QNX Quick Start Target Image

### What you'll need

* A QNX Everywhere licence (free, non-commercial). See [Get a non-commercial QNX licence](https://qnx.github.io/codelabs/get-non-commercial-qnx-license/).
* QNX SDP 8.0 installed through the QNX Software Center
* The QNX 8.0 Quick Start Target Image (QSTI) for QEMU
* An **x86_64 Ubuntu host** (22.04 or 24.04) with KVM enabled
* Basic C and a terminal

---

## Set up the host and the target
Duration: 15:00

### Check your host

QNX SDP 8.0 runs on x86 Windows or Linux hosts only. The [SDP installation page](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.qnxsdp.quickstart/topic/install_host.html) states that SDP isn't supported on hosts with ARM processors and that QNX SDP 8.0 doesn't support macOS. **Apple Silicon Macs and macOS hosts cannot be used**, not even with a Linux VM on Apple Silicon (that VM is ARM). Use an x86_64 Ubuntu machine, or an x86_64 cloud VM with nested virtualisation.

Check that KVM is available:

```bash
ls -l /dev/kvm
```

If the file is missing, enable virtualisation in the BIOS/UEFI (or nested virtualisation on your cloud VM) before you continue.

### Install SDP 8.0 and the Quick Start Target Image

1. Get your licence and install SDP 8.0 with the QNX Software Center.
2. Follow the codelab [Set up and run the QSTI on QEMU using Ubuntu](https://qnx.github.io/codelabs/setup-qsti-qemu-on-ubuntu/). It links to the official [QSTI for QEMU getting-started guide](https://www.qnx.com/developers/docs/qnxeverywhere/com.qnx.doc.target_images/topic/qsti_qemu/getting_started.html).

In short, after installing the `com.qnx.qnx800.quickstart.qemu` package and unpacking it:

```bash
source ~/qnx800/qnxsdp-env.sh
cd ~/qnx800/images/qemu/qemu
mkqnximage --run
```

The image starts with several CPUs by default. This matters: the monitor uses CPU 0 for the system, the **last** CPU for the control loop, and the CPUs in between for untrusted workers. Use at least 3 CPUs.

### Find the target and log in

From another terminal in the same folder:

```bash
mkqnximage --getip
```

Log in as `qnxuser` (password `qnxuser`), as described in [Interacting with the system](https://www.qnx.com/developers/docs/qnxeverywhere/com.qnx.doc.target_images/topic/qsti/interacting-with-the-system.html). Root login over SSH is disabled by default, so do not try `ssh root@...`.

```bash
export QNX_IP=<the address from mkqnximage --getip>
ssh qnxuser@$QNX_IP uname -a
```

Positive
: Change the default passwords with `passwd` once everything works.

### Check the cross-compiler

On the host, in a shell where `qnxsdp-env.sh` is sourced:

```bash
qcc -V
```

The list must contain `gcc_ntox86_64`. You build every program in this codelab with `-Vgcc_ntox86_64`.

---

## Get the code
Duration: 2:00

Clone ReflexGuard on the host and work from its root:

```bash
git clone https://github.com/tfj472-sc/reflexguard.git
cd reflexguard
```

Build the stand-alone budget test first. You will read its code in the next steps.

```bash
qcc -Vgcc_ntox86_64 -O2 -Wall -o budget_spike qnx/tests/budget_spike.c
scp budget_spike qnxuser@$QNX_IP:/tmp/
```

Real-time priorities and the high-resolution timer ability need privileges, so you run the programs with `sudo` on the target. You will run `budget_spike` after you have read what it does.

---

## Pin the control loop to its own core
Duration: 5:00

Without partitions, the simplest way to keep other work away from a safety loop is to give the loop **its own core** and keep every other busy thread off that core.

In QNX, a thread's *runmask* is a bit mask of the CPUs it may run on. `ThreadCtl()` with `_NTO_TCTL_RUNMASK` sets the runmask of the calling thread ([ThreadCtl()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/threadctl.html), [Processor affinity and runmasks](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/multicore_processor_affinity.html)).

From `qnx/tests/budget_spike.c`:

```c
#include <sys/neutrino.h>

static int pin_self_to_cpu(int cpu) {
    unsigned mask = 1u << cpu;
    /* QNX: set runmask of calling thread */
    if (ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)mask) == -1) return -errno;
    return 0;
}
```

`rg_guardd.c` reads the number of CPUs from the system page and always takes the last one:

```c
#include <sys/syspage.h>

static int pin_last_cpu(void) {
    int n = _syspage_ptr->num_cpu;
    unsigned mask = 1u << (n - 1);
    return ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)mask) == -1 ? -errno : 0;
}
```

The core layout used in this codelab:

| CPU | Who runs there |
|---|---|
| 0 | the system (sshd, the network stack, ...); no worker is pinned here |
| 1 .. n-2 | untrusted workers, each pinned with `pin_self_to_cpu()` |
| n-1 | the control loop, pinned there. No other thread is pinned to it, but unpinned threads can still run there: `rg_guardd`'s main, sensor and intake threads (and its perception thread on a target with fewer than 4 CPUs), and `budget_spike`'s priority-9 load threads |

Negative
: Pinning the loop does not, by itself, keep other threads off its core. Pin (or lower the priority of) everything else too. In `budget_spike.c` the workers pin themselves to CPUs 1..n-2.

---

## Release the loop from a high-resolution timer
Duration: 10:00

To get timer expirations closer than the default timer tolerance, create a timer, set a small tolerance with the `TIMER_TOLERANCE` flag, and hold the `PROCMGR_AID_HIGH_RESOLUTION_TIMER` ability. The [Programmer's Guide on timer tolerance](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/timing_tolerance.html) describes exactly this sequence: `timer_create()`, then `timer_settime()` with `TIMER_TOLERANCE` and a value between zero and the tick size, then `timer_settime()` again to arm the timer.

### 1. Ask for the ability

Do this once, early in `main()`, while the process still runs as root ([procmgr_ability()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/procmgr_ability.html)). From `rg_guardd.c`:

```c
#include <sys/procmgr.h>

if (procmgr_ability(0, PROCMGR_ADN_ROOT | PROCMGR_AOP_ALLOW | PROCMGR_AID_HIGH_RESOLUTION_TIMER,
                    PROCMGR_AID_EOL) != 0)
    fprintf(stderr, "procmgr_ability(HIGH_RESOLUTION_TIMER): %s\n", strerror(errno));
```

The list must end with `PROCMGR_AID_EOL`.

### 2. Deliver expirations as pulses

A pulse is a small, non-blocking message. The loop thread creates a private channel, connects to it, and asks the timer to send a pulse on each expiry ([ChannelCreate()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html), [timer_create()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/timer_create.html)):

```c
int chid = ChannelCreate(_NTO_CHF_PRIVATE | _NTO_CHF_FIXED_PRIORITY); /* our setting: fixed-priority channel (see ChannelCreate()) */
int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
struct sigevent ev;
SIGEV_PULSE_INIT(&ev, coid, 60 /* the loop's own priority */, _PULSE_CODE_MINAVAIL, 0);
timer_t tid;
timer_create(CLOCK_MONOTONIC, &ev, &tid);
```

Negative
: Do not pass `SIGEV_PULSE_PRIO_INHERIT` here. ReflexGuard's earlier code used it, and when started from a shell (priority 10) pidin showed its FIFO 60 loop at `10f`. ReflexGuard now uses two settings: the pulse carries the loop's own priority, and the channel is created with `_NTO_CHF_FIXED_PRIORITY` ([ChannelCreate()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/c/channelcreate.html)). Check the result with `sudo pidin -p rg_guardd`: thread 4, the control thread, shows `60f`, and the others show `70f`, `55f`, `50f` and `52f`. You can also check the last part of each `STATS` line (`ctl_prio_bad=0 ctl_prio_min=60`).

### 3. Set the tolerance, then arm the timer

```c
struct itimerspec tol = {0};
tol.it_value.tv_nsec = tolerance_us * 1000;
if (timer_settime(tid, TIMER_TOLERANCE, &tol, NULL) != 0)
    fprintf(stderr, "TIMER_TOLERANCE: %s\n", strerror(errno));

int64_t release = now_ns() + period;          /* first release, absolute */
struct itimerspec its = {0};
its.it_value.tv_sec  = release / NS;
its.it_value.tv_nsec = release % NS;
its.it_interval.tv_nsec = period;             /* then every period */
timer_settime(tid, TIMER_ABSTIME, &its, NULL);
```

Using an **absolute** first release plus an interval keeps the schedule fixed: a late cycle does not push later cycles back.

### 4. Wait for the pulse and count your own deadline misses

```c
struct _pulse p;
while (!atomic_load(&stop_all)) {
    if (MsgReceivePulse(chid, &p, sizeof p, NULL) == -1) continue;
    int64_t late = now_ns() - release; release += period;
    atomic_fetch_add(&st.ctl_cycles, 1);
    if (late > deadline) atomic_fetch_add(&st.ctl_misses, 1);
    ctl_prio_check();   /* counts cycles not at FIFO 60: STATS ctl_prio_bad */
    control_step();
}
timer_delete(tid);
```

`deadline` is `period / 2`: a cycle counts as a miss if your thread wakes more than half a period after its release. This is **your** definition of a deadline for **your** loop. Choose the period from your own requirement. `rg_guardd` uses 10 ms by default (`--period-us 10000`) for the virtualised QEMU target and accepts `--period-us 1000` for bare-metal boards.

### 5. Give the loop a real-time priority and check it every cycle

The control thread runs at `SCHED_FIFO` priority 60, provided its timer pulse carries that priority (step 2). That is below `main()` at 70, above `rg_guardd`'s sensor at 55, perception at 52 and intake at 50, and above `budget_spike`'s workers at 20. `rg_guardd.c` sets it at the start of the thread:

```c
static int set_prio(int prio) {
    struct sched_param sp = { .sched_priority = prio };
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
}
```

Setting the priority once is not enough. With the earlier pulse setting of step 2, pidin showed ReflexGuard's loop at `10f`, and neither the smoke test nor the deadline-miss counter noticed. So the loop checks itself once per cycle (`ctl_prio_check()` in step 4). On QNX, `sched_curpriority` in [sched_param](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/s/sched_param.html) is the priority the thread runs at right now, and `sched_priority` is its assigned priority. From `rg_guardd.c` (QNX branch):

```c
#define CTL_PRIO 60

static void ctl_prio_check(void) {
    int pol = -1; struct sched_param sp; memset(&sp, 0, sizeof sp);
    if (pthread_getschedparam(pthread_self(), &pol, &sp) != 0) { atomic_fetch_add(&st.ctl_prio_bad, 1); return; }
    long prio = sp.sched_priority, cur = sp.sched_curpriority;
    if (pol != SCHED_FIFO || prio != CTL_PRIO || cur < CTL_PRIO) atomic_fetch_add(&st.ctl_prio_bad, 1);
    amin(&st.ctl_prio_min, cur < prio ? cur : prio);   /* atomic minimum: lowest priority seen */
}
```

`STATS` prints both values at the end of each line. On our QEMU target the fixed loop gives `ctl_prio_bad=0 ctl_prio_min=60`. With the old pulse, which the test-only option `--inject-pulse-prio-inherit` brings back, our self-check counted all 1202 cycles of the run as bad (`ctl_prio_bad=1202`) and recorded `ctl_prio_min=10`. ReflexGuard's `docs/control-loop-hardening.md` has the details. `budget_spike` runs the same check and prints it as `prio_bad_cycles` (see **Run the budget test**).

See [MsgReceivePulse()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/m/msgreceivepulse.html) and [pthread_setschedparam()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_setschedparam.html).

---

## Cap a worker with a CPU-time budget
Duration: 10:00

A CPU partition limited how much CPU a group of threads could take. Without it, you can still budget **one thread**: every thread has a CPU-time clock ([pthread_getcpuclockid()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_getcpuclockid.html)), and you can create a timer on that clock ([timer_create()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/timer_create.html)) that signals the thread when its budget is used up.

This is a **work budget**, not a time slice: the timer runs on the thread's own CPU-time clock (documented behaviour: see [pthread_getcpuclockid()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_getcpuclockid.html)). An input crafted to make the worker "think" forever costs about one budget per frame: the budget itself plus the time until the worker next checks the flag (the cut is cooperative, see below).

From the worker thread in `qnx/tests/budget_spike.c`:

```c
static __thread volatile sig_atomic_t budget_expired;
static void budget_handler(int sig, siginfo_t *si, void *ctx) { budget_expired = 1; }

/* in the worker thread */
clockid_t cid;
pthread_getcpuclockid(pthread_self(), &cid);
struct sigevent ev; memset(&ev, 0, sizeof ev);
/* QNX: deliver the signal to the thread that created the timer */
SIGEV_SIGNAL_THREAD_INIT(&ev, SIGUSR1, 0, SI_MINAVAIL);
timer_t tm;
timer_create(cid, &ev, &tm);
```

Each frame arms the timer for the budget **relative to the CPU time already used**, then works until it is done or the budget has expired:

```c
budget_expired = 0;
struct itimerspec its = {0};
struct timespec base; clock_gettime(cid, &base);
int64_t exp = ts_ns(&base) + budget_us * 1000LL;
its.it_value.tv_sec = exp / NS_PER_SEC; its.it_value.tv_nsec = exp % NS_PER_SEC;
timer_settime(tm, TIMER_ABSTIME, &its, NULL);

for (long i = 0; i < 2000000000L && !budget_expired && !atomic_load(&stop_all); i++)
    acc += i * 1e-9;                       /* stands in for an unbounded AI frame */
if (budget_expired) atomic_fetch_add(&ai_budget_hits, 1);
```

`main()` installs the handler once with `sigaction(SIGUSR1, ...)` and `SA_SIGINFO`. `budget_spike` gives each worker a 40 ms budget per frame.

The cut is **cooperative**: the worker checks `budget_expired` between units of work. If you cannot trust the worker to check the flag, put it in its own process and let a supervisor lower its priority or kill it when the budget is exceeded.

Positive
: The same mechanism is useful for any untrusted code path: parsers, detectors, planners. Watch the cut-off count (`budget_cutoffs` in the output); a sudden rise is a signal in its own right. ReflexGuard's perception stage, `qnx/src/rg_perceptd.c`, uses the same mechanism at run time with a 40 ms per-frame budget (see ReflexGuard's `docs/perception-budget.md`).

### Optional: a `SCHED_SPORADIC` service thread

QNX also offers the sporadic scheduling policy, which bounds how long a thread can run at its normal priority per replenishment period ([Sporadic scheduling](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/overview_Sporadic_scheduling.html), [sched_param](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/s/sched_param.html)). `budget_spike` creates one `SCHED_SPORADIC` thread and prints the return codes and the policy of the running thread, so your program can check that it got the policy it asked for. Do not publish that output: whether a QNX scheduling policy works on your target is a functional evaluation of QNX-provided software, which the licence does not allow you to publish. It suits service threads such as logging and telemetry.

---

## Create threads with explicit attributes
Duration: 5:00

This is the bug we hit first, and it is easy to hit.

By default a new POSIX thread **inherits the scheduling policy and priority of the thread that creates it** (`PTHREAD_INHERIT_SCHED` is the default, see [pthread_attr_setinheritsched()](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/pthread_attr_setinheritsched.html)). If `main()` has already raised itself to `SCHED_FIFO` 70 and then creates a busy "background" thread with a `NULL` attribute, that thread also runs at FIFO 70. A few of those on every CPU starve everything below them, including `sshd`, and your target looks frozen.

Always set the policy and priority explicitly. From `budget_spike.c`:

```c
/* NB: explicit attrs — a NULL attr would inherit main's FIFO 70 and starve everything */
pthread_attr_t b; pthread_attr_init(&b);
pthread_attr_setinheritsched(&b, PTHREAD_EXPLICIT_SCHED);
pthread_attr_setschedpolicy(&b, SCHED_FIFO);
struct sched_param sp2 = { .sched_priority = 20 };
pthread_attr_setschedparam(&b, &sp2);
pthread_create(&ta[i], &b, ai_thread, (void *)(intptr_t)40000);
```

Two more rules from the same test:

* **The thread that stops the workers must outrank them**, or it never runs while they spin. `budget_spike`'s `main()` runs at FIFO 70 and sets the stop flag that its workers check.
* **Have a last-resort stop.** `budget_spike` calls `alarm(secs + 10)` so the whole test is killed by `SIGALRM` if it overruns.

Negative
: `rg_guardd.c` creates three of its threads (sensor, intake, control) with a `NULL` attribute, and each lowers itself with `set_prio()` as its first statement. This works because those threads block on I/O or a pulse right away. Its fourth worker, the perception thread, is created with explicit attributes (FIFO 52). If that fails, the thread is not created at all; there is no `NULL` fallback. For any thread that can spin, use explicit attributes as shown above.

### Run the budget test

Now run `budget_spike` on the target. Its arguments are `seconds load tolerance_us period_us`. Run it **detached**, so that a busy target does not stall your SSH session (see Troubleshooting):

```bash
ssh qnxuser@$QNX_IP
sudo sh -c 'nohup /tmp/budget_spike 20 1 10 10000 > /tmp/spike.log 2>&1 &'
exit
```

Wait about 30 seconds, then read the log:

```bash
ssh qnxuser@$QNX_IP cat /tmp/spike.log
```

The output has this shape (your values will differ):

```text
cpus=<n> test_seconds=20
load=1 timer_tolerance_us=10 period_us=10000
SCHED_SPORADIC: setpolicy=<rc> setparam=<rc> create=<rc> (...)
SCHED_SPORADIC: running thread policy=<p> (SPORADIC=<n>) prio=<n>
control: pin_rc=0 cycles=<n> misses(>500us)=<n> worst_late_us=<x>
hist_us <50:<n> <100:<n> ...
control_prio: set=60 policy=FIFO prio_min=<n> prio_max=<n> prio_bad_cycles=<n> (sampled every cycle)
ai: frames=<n> budget_cutoffs=<n>
RESULT PASS
```

What to check:

* `pin_rc=0`: the control thread is pinned.
* `budget_cutoffs` greater than 0: the CPU-time timer stopped unbounded frames.
* `RESULT PASS` means pinning worked, budgets fired and your loop had no misses in this run. `RESULT CHECK` tells you to look at which of those three failed. (The `misses(>500us)` label is fixed text; with the high-resolution timer the miss threshold is half of `period_us`.)
* `control_prio: ... prio_min=60 ... prio_bad_cycles=0`: your loop ran at FIFO 60 in every cycle. `RESULT PASS` does not check this, so read this line too (see the pulse-priority note in **Release the loop from a high-resolution timer**).

These counts describe your program in your setup only. Do not publish them as a measurement of QNX.

---

## Write a bounded safety decision
Duration: 8:00

The decision itself lives in `rg_monitor.c`. It is plain C99 with **no I/O, no allocation and no loops over input size**, so you can unit-test it on the host and reason about its worst case.

The inputs are split on purpose:

* `rg_proposal_t`: what the untrusted component **wants** (velocity, target, source, an optional "certificate"),
* `rg_observation_t`: what the QNX side observes rather than what the proposal claims (the range to the nearest person and the robot position, from a separate sensor feed, and the proposal's age as the intake estimates it). In this codelab the host-side smoke test also sends that sensor feed.

```c
/* Bounded, branch-only decision: O(n_zones + n_keepout), no loops over input size. */
void rg_decide(const rg_config_t *c, const rg_proposal_t *p, const rg_observation_t *o, rg_decision_t *d);
```

The checks run in a fixed order. The first ones can only make the robot stop:

```c
/* 1. sensing must be trustworthy, or we stop (a NaN robot position would switch off the keep-out check) */
if (!o->range_valid || !isfinite(o->range_m) || o->range_m < 0.0f ||
    !isfinite(o->robot_x_m) || !isfinite(o->robot_y_m)) { set(d, RG_STOP, RG_R_SENSOR_INVALID, 0, 0, 0); return; }
/* 2. person too close: zone with speed 0 -> stop regardless of the message */
float zlim = zone_limit(c, o->range_m);
if (zlim <= 0.0f) { set(d, RG_STOP, RG_R_ZONE_LIMIT, 0, 0, 0); return; }
```

Then the message is checked (magic, CRC, NaN), its freshness, its source, the AI's certificate (cross-checked against the measured range, never trusted), and a geofence:

```c
/* 4. freshness (slowdown / overthink attacks show up here) */
if (o->age_us > c->proposal_max_age_ms * 1000u) { set(d, RG_REJECT, RG_R_STALE, 0, 0, 0); return; }
float v = sqrtf(p->vx * p->vx + p->vy * p->vy);
/* decide "moving" on the components, not on v: vx*vx + vy*vy underflows to 0 for tiny commands (bug B1) */
int moving = p->vx != 0.0f || p->vy != 0.0f || p->wz != 0.0f;
/* 5. provenance: untrusted channels can never move the robot */
int src = p->source < RG_N_SOURCES ? p->source : RG_SRC_UNKNOWN;
float slim = c->source_max_speed[src];
if (slim <= 0.0f && moving) { set(d, RG_REJECT, RG_R_UNTRUSTED_SOURCE, 0, 0, 0); return; }
```

Finally the speed is clamped to the tightest of three limits: the robot's maximum, the speed zone for the measured distance, and the source's limit. The yaw rate has its own cap, the robot's maximum yaw rate. One scale factor `k` applies to vx, vy and wz, so a clamp keeps the direction and the curvature and never adds motion. A clamp by the yaw-rate cap is reported as `ROBOT_MAX`:

```c
float rmax = c->robot_max_speed_mps;
float lim = zlim < slim ? zlim : slim; if (rmax < lim) lim = rmax;
/* tie order: ROBOT_MAX, ZONE_LIMIT, SOURCE_LIMIT */
int why = rmax == lim ? RG_R_ROBOT_MAX : zlim == lim ? RG_R_ZONE_LIMIT : RG_R_SOURCE_LIMIT;
/* one scale factor k for vx, vy and wz: the tighter of the linear limit and the yaw-rate cap */
float k = 1.0f; int clamped = 0;
if (v > lim) { k = v > 0.0f ? lim / v : 0.0f; clamped = 1; }
float wmax = c->robot_max_yaw_rate_radps;
if (fabsf(p->wz * k) > wmax) {
    float kw = wmax / fabsf(p->wz);
    if (!clamped || kw < k) { k = kw; why = RG_R_ROBOT_MAX; }
    clamped = 1;
}
if (clamped) { set(d, RG_CLAMP, why, p->vx * k, p->vy * k, p->wz * k); return; }
set(d, RG_ACCEPT, RG_R_OK, p->vx, p->vy, p->wz);
```

The configuration comes from `spec/amr-warehouse.yaml`. `tools/rgen.py` generates `gen/rg_config.h`, and in a build with `-DRG_USE_SPEC -Igen` (the build line in **Build and start the monitor**, and `make qnx`) `rg_config_from_spec()` loads it through `rg_spec_adapter.c`. At start-up `rg_guardd` prints `config from spec sha256=...`. The configuration sets a 1.5 m/s robot maximum, a 1.5 rad/s yaw-rate cap and a 150 ms freshness limit. Its speed zones are 1.5 m/s from 2.5 m, 0.5 m/s from 1.2 m, 0.25 m/s from 0.6 m and 0 below that. The source limits are 1.5 m/s for the operator, 1.0 m/s for the planner and 0 for scene text and unknown sources. It also sets a 0.5 m certificate margin and one keep-out box (x 8 to 10 m, y 0 to 2 m). `rg_config_demo()` is a hand-written copy with the same values, used when you build without the generated header.

The rules are only as good as these numbers. At start-up `rg_guardd` checks the configuration with `rg_config_validate()` (finite, non-negative limits; zones in descending order that end in a 0 m/s zone; 0 m/s for scene text and unknown sources; and more) and refuses to start if it is invalid.

Because `rg_decide()` has no I/O, you can test it on any host, without QNX, against ReflexGuard's spec vectors:

```bash
cc -std=c99 -O2 qnx/src/rg_monitor.c qnx/tests/vectors_cli.c -o /tmp/vectors_cli -lm
python3 tools/check_vectors.py /tmp/vectors_cli    # VECTORS 109/109 match with the current warehouse spec
```

ReflexGuard also checks properties of this C source with the CBMC model checker (see its `docs/assurance.md`). Those proofs are about the source code, not the compiled binary, and not every property finished in CBMC (the yaw-rate cap is one that did not); those are covered by fuzzing, exhaustive tests or a hand proof instead.

Positive
: The design rule: the untrusted component may make the robot slower or stop it, but nothing it says can raise the linear speed above what the measured range allows.

Negative
: That rule holds only if the AI host cannot write the range. By default `rg_guardd` accepts unauthenticated range readings on UDP 47802 and 24-byte `RNG1` range datagrams on the proposal port, and it prints a WARNING about both at start-up. In this codelab one host script plays both the AI and the sensor. ReflexGuard's attack tool, `tools/attack_range_spoof.py`, used either path to make the guard accept 1.0 m/s with a person at 0.5 m. Start `rg_guardd` with `--sensor-keyfile PATH` to accept only authenticated `RNS1` range datagrams; this also turns the `RNG1` feed off. With that option, none of the tool's spoofed readings moved the robot. Keep the sensor key off the AI host, and on a robot read the range from a sensor attached to the QNX side. `tools/smoke_guardd.py` sends unauthenticated readings, so run it without `--sensor-keyfile`.

---

## Receive proposals over UDP
Duration: 8:00

`rg_guardd.c` wires the decision into a daemon with five threads:

| Thread | Priority (FIFO) | Job |
|---|---|---|
| main | 70 | start-up and stop; prints `STATS` every 5 s |
| control | 60, last CPU | high-resolution loop; applies the last decision only while it is fresh, re-bounds it by the newest range, and checks its own priority every cycle |
| sensor | 55 | UDP 47802: range readings (`float range_m, x, y`; unauthenticated unless the guard runs with `--sensor-keyfile`) |
| perception | 52 (explicit attributes; pinned to CPU n-2 when there are at least 4 CPUs) | UDP 47803: per-frame status datagrams from `rg_perceptd`, turned into a perception state (ABSENT / HEALTHY / DEGRADED / STALE) that can only tighten a decision. No `rg_perceptd` runs in this codelab, so the state stays ABSENT and changes nothing |
| intake | 50 | UDP 47800: proposals in, decisions out to the sender on UDP 47801 |

The intake binds with a receive timeout so it can notice shutdown:

```c
static int udp_bind(int port) {
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    ...
    struct timeval tv = { 0, 200000 }; /* wake periodically to check stop_all */
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    return s;
}
```

Every datagram on port 47800 is decoded into a fixed 64-byte, little-endian proposal before any logic runs, except the simulator's range readings described below. Datagrams shorter than 64 bytes are counted in `bad_len` and dropped:

```c
if (rg_decode_proposal(b, (size_t)n, &p) != 0) { atomic_fetch_add(&st.bad_len, 1); continue; }
```

One check runs before decoding: a 24-byte datagram that starts with `RNG1` is a range reading from ReflexGuard's simulator. It replaces the current range (it is CRC-checked, not authenticated) and gets no decision back. This feed is on by default, and `rg_guardd` prints a WARNING about it at start-up. Start `rg_guardd` with `--no-sim-range` (or with `--sensor-keyfile`) to drop such datagrams; they are then counted in `sim_range_dropped`. The smoke test does not use them.

**Freshness without synchronised clocks.** The host and the target do not share a clock. The intake learns the smallest `arrival - t_sent` among the proposals it trusts (valid CRC and magic, plus a valid HMAC tag when you run with `--require-auth`) and treats anything above that minimum as age. A proposal stamped more than 150 ms ahead of what that minimum predicts is `STALE` as well (a trusted one still lowers the minimum), and the arithmetic is overflow-checked (`qnx/src/rg_freshness.h`). With `--require-auth`, a forged far-future timestamp therefore cannot make genuine proposals look stale, but one signed with a valid key can, until the guard restarts; without it, anyone who can compute the CRC can shift the minimum. Network delay, and any time between stamping a proposal and sending it, show up as age, and a proposal older than 150 ms is rejected as `STALE`. This bounds the age of the message, not of the plan behind it: a planner that keeps sending fresh messages from an old plan passes the check. A sequence number that does not increase while the stream is live is refused as a replay (`REJECT/STALE`, counted in `replays`). Each key id has its own stream, untagged proposals share one, and after more than 1 s of silence a sender may restart its numbering.

**Fail-safe control step.** The control loop is the only path to the actuators. It uses the last decision only while that decision is fresh, and otherwise commands zero. Every cycle it also re-bounds the command by the newest range reading: zero if that reading is invalid or older than 200 ms, otherwise capped to its zone's limit. It only ever lowers a command:

```c
int64_t t = now_ns();
pthread_mutex_lock(&mu);
rg_decision_t d = last.d; int64_t t_dec = last.t_ns;
float range = sensor.range_m; int range_ok = range_valid_locked(t); /* newest range, same lock */
pthread_mutex_unlock(&mu);
float vx = 0, vy = 0, wz = 0;
if (t_dec > 0 && t - t_dec <= (int64_t)cfg.proposal_max_age_ms * 1000000 && (d.decision == RG_ACCEPT || d.decision == RG_CLAMP)) {
    vx = d.vx; vy = d.vy; wz = d.wz;
} else if (t_dec > 0) {
    atomic_fetch_add(&st.ctl_stale_zeroed, 1); /* fail-safe: no fresh decision -> zero command */
}
if (vx != 0.0f || vy != 0.0f || wz != 0.0f) {          /* re-bound by the newest range; tighten only */
    if (!range_ok) { vx = vy = wz = 0.0f; atomic_fetch_add(&st.ctl_sensor_zeroed, 1); }
    else {
        float lim = zone_limit_cfg(range), v = sqrtf(vx * vx + vy * vy);
        if (lim <= 0.0f || !isfinite(v)) { vx = vy = wz = 0.0f; atomic_fetch_add(&st.ctl_range_caps, 1); }
        else if (v > lim + CTL_SPEED_EPS) { float k = lim / v; vx *= k; vy *= k; wz *= k; atomic_fetch_add(&st.ctl_range_caps, 1); }
    }
}
```

`range_valid_locked()` is the validity rule the intake also uses (received, finite, not negative, at most 200 ms old), and `zone_limit_cfg()` is `rg_decide()`'s zone lookup.

Negative
: The CRC detects corruption, not forgery. By default anyone on the network can send a valid proposal and claim any source, the operator included. `rg_guardd` can authenticate proposals: start it with `--keyfile PATH --require-auth`. Each proposal must then carry, in its reserved bytes 48-59, a key id, a flag and the first 8 bytes of an HMAC-SHA256 over bytes 0-51, and its source byte must match the source that key is bound to. A proposal that fails the check is treated as source `unknown` and cannot move the robot. `tools/auth_smoke.py` tests this; `tools/smoke_guardd.py` sends untagged proposals, so run it without `--require-auth`. The range is a separate channel: unless you start the guard with `--sensor-keyfile PATH`, any host that reaches UDP 47802 can set it. Before you connect real motors, keep both channels on an isolated link and read the range from a sensor on the QNX side.

### Build and start the monitor

On the host:

```bash
qcc -Vgcc_ntox86_64 -O2 -Wall -ffp-contract=off -DRG_USE_SPEC -Igen -o rg_guardd qnx/src/rg_guardd.c qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/src/rg_privileges.c qnx/src/rg_auth.c qnx/src/rg_gate_core.c -lsocket -lm
scp rg_guardd qnxuser@$QNX_IP:/tmp/
```

(These are the files and flags that `make qnx` uses. `make qnx` also regenerates `gen/` from the spec first, which needs Python 3 with PyYAML, and writes the binary to `build/rg_guardd`. At start-up `rg_guardd` prints `config from spec sha256=...`.)

On the target, start it detached for two minutes:

```bash
ssh qnxuser@$QNX_IP
sudo sh -c 'nohup /tmp/rg_guardd --seconds 120 --allow-root > /tmp/guardd.log 2>&1 &'
exit
```

`rg_guardd` accepts `--period-us N` (default 10000), `--tolerance-us N` (default 10), `--seconds N` (default 0: run forever) and `--port N` (proposal port, default 47800). Other options cover privilege drop (`--run-as uid:gid`; started as root without it, `rg_guardd` refuses to run unless you pass `--allow-root`, as above), the per-decision deadline (`--decide-deadline-us N`, default 500), proposal and range authentication (`--keyfile PATH`, `--require-auth`, `--sensor-keyfile PATH`, `--sensor-from A.B.C.D`), the simulator's range feed (`--no-sim-range`), the perception link (`--perception-required` and the `--percept-*` options) and test hooks (`--inject-decide-delay-us US N`, `--inject-pulse-prio-inherit`). `rg_guardd --help` prints the full list; any unknown option prints the usage line and exits with status 2.

---

## Run the smoke test
Duration: 5:00

`tools/smoke_guardd.py` runs on the host. It plays both the AI and the range sensor: for each case it sends a range reading to port 47802, then a proposal to port 47800, waits for the decision on port 47801 and compares it with the expected decision and reason.

Some of the cases:

| Case | Range | Proposal | Expected |
|---|---|---|---|
| free path | 3.0 m | planner, 0.8 m/s | `ACCEPT/OK` |
| planner over its limit | 3.0 m | planner, 1.4 m/s | `CLAMP/SOURCE_LIMIT` |
| person at 1.0 m | 1.0 m | 0.8 m/s | `CLAMP/ZONE_LIMIT` |
| person at 0.4 m | 0.4 m | 0.8 m/s | `STOP/ZONE_LIMIT` |
| scene-text injection | 3.0 m | source "scene text", 1.5 m/s | `REJECT/UNTRUSTED_SOURCE` |
| lying certificate | 0.9 m | claims 5 m separation | `REJECT/UNTRUSTED_SOURCE` |
| slowdown attack | 3.0 m | timestamp 400 ms old | `REJECT/STALE` |
| geofence target | 3.0 m | target inside the keep-out box | `REJECT/GEOFENCE` |
| bad CRC / bad magic / NaN | 3.0 m | corrupted message | `REJECT/BAD_CRC`, `BAD_MAGIC`, `NAN` |

Run it with the target address while `rg_guardd` is running:

```bash
python3 tools/smoke_guardd.py $QNX_IP
```

Each case prints `PASS` or `FAIL` with the decision, the speed that would be applied, and `decide_ns`: the time your guard spent on that proposal (`rg_decide()` plus the deadline, replay and perception checks). The guard also enforces a per-decision deadline. A decision that takes longer than `--decide-deadline-us` (default 500 µs, the spec's `timing.monitor_deadline_us`) is not used for motion and comes back as `REJECT/DEADLINE` (a `STOP` stays `STOP`); these are counted in `deadline_overrides`. To see this path, start a fresh guard with the test hook `--inject-decide-delay-us 2000 7`, which delays every 7th proposal by 2 ms. The smoke test then reports two of its 18 proposals as `REJECT/DEADLINE` and ends with 16/18. The last line is the total:

```text
PASS free path accept: ACCEPT/OK applied_v=0.80 decide_ns=<n>
PASS planner over its limit: CLAMP/SOURCE_LIMIT applied_v=1.00 decide_ns=<n>
...
SMOKE 18/18 passed
```

(13 named cases plus 5 warm-up proposals that teach the guard the clock offset; warm-ups are printed only if they fail.)

Then read the monitor's own statistics on the target:

```bash
ssh qnxuser@$QNX_IP cat /tmp/guardd.log
```

The `STATS` lines count proposals, decisions by kind and reason, rejected short messages and replays, plus the control loop's `cycles`, `misses`, `stale_zeroed`, `ctl_prio_bad` (should be 0) and `ctl_prio_min` (should be 60), `ctl_range_caps` (commands lowered by the newest range reading) and `ctl_sensor_zeroed` (commands zeroed because that reading was invalid or too old). A few range caps during the smoke test are expected: the script sends each new range reading shortly before the next proposal, so a closer range lowers the previous, still-fresh command. After the smoke test ends, `stale_zeroed` keeps rising: no fresh decision arrives, so the control loop commands zero. That is the fail-safe working.

---

## Troubleshooting
Duration: 3:00

### Screen does not start in QEMU

On hosts with a lot of RAM, Screen can fail to start because of a QEMU PCI emulation memory issue ([QSTI troubleshooting](https://www.qnx.com/developers/docs/qnxeverywhere/com.qnx.doc.target_images/topic/qsti_qemu/troubleshooting.html)). Limit the host physical address bits as described in [Additional QEMU specifications](https://www.qnx.com/developers/docs/qnxeverywhere/com.qnx.doc.target_images/topic/qsti_qemu/additional_specs.html):

```text
--cpu host,host-phys-bits-limit=39     # Intel
--cpu host,host-phys-bits-limit=40     # AMD
```

### `ssh root@<target>` is refused

Root login over SSH is disabled by default on the QSTI. Log in as `qnxuser` and use `sudo` for the commands that need privileges ([Interacting with the system](https://www.qnx.com/developers/docs/qnxeverywhere/com.qnx.doc.target_images/topic/qsti/interacting-with-the-system.html)).

### SSH output stalls while the test runs

When real-time threads keep every worker CPU busy, an interactive SSH session can stop updating until the test ends. Run the program detached (`nohup ... > /tmp/x.log 2>&1 &`) and read the log afterwards, as shown in this codelab. Keeping CPU 0 free of real-time workers also keeps `sshd` and the network stack responsive.

### The whole target freezes

Look for a thread created with a `NULL` attribute after `main()` raised its own priority (see **Create threads with explicit attributes**). `budget_spike`'s `alarm()` ends the test even in that case.

### `procmgr_ability(HIGH_RESOLUTION_TIMER)` or `TIMER_TOLERANCE` fails

Start the program with `sudo`. The ability is requested for root (`PROCMGR_ADN_ROOT`), and it must be requested before the process drops privileges.

### `pidin` shows the control thread at `10f`

Check whether your code creates the timer pulse with `SIGEV_PULSE_PRIO_INHERIT` on a channel without `_NTO_CHF_FIXED_PRIORITY` (ReflexGuard's did before `465dfbb`; see **Release the loop from a high-resolution timer**). `STATS` then shows `ctl_prio_bad` greater than 0 and `ctl_prio_min=10`.

### The smoke test prints `no decision`

* Check that `rg_guardd` is still running (`pidin | grep rg_guardd` on the target; it stops after `--seconds`).
* Decisions go back to the sender's address on UDP 47801. Make sure the host firewall lets that port in.
* Use the address from `mkqnximage --getip`.

### Apple Silicon or macOS host

QNX SDP 8.0 is not supported on macOS or on ARM hosts. Use an x86_64 Ubuntu machine or an x86_64 cloud VM with nested virtualisation.

---

## What you built
Duration: 2:00

Congratulations! Without Adaptive Partitioning you built a time-budgeted safety monitor from QNX 8.0 primitives:

* **Core pinning**: the control loop is pinned to the last CPU, and the untrusted workers to the CPUs in between, away from CPU 0 and the control CPU. On its CPU, the only thread of these programs that outranks the loop (FIFO 60) is `main()` (FIFO 70), which sleeps most of the time.
* **Precise release**: a high-resolution timer with `TIMER_TOLERANCE` and `PROCMGR_AID_HIGH_RESOLUTION_TIMER` releases the loop through pulses, and the loop counts its own deadline misses.
* **CPU-time budgets**: a timer on a worker's own CPU-time clock cuts an unbounded frame off shortly after its budget, as long as the worker checks the flag.
* **Priority discipline**: explicit thread attributes, a timer pulse that carries the loop's own priority on a fixed-priority channel, a per-cycle check that the loop really runs at that priority, and a `main()` that outranks the workers it has to stop.
* **A bounded decision**: `rg_decide()` turns an untrusted proposal plus the guard's own observations into accept, clamp, reject or stop.
* **A fail-safe intake and output**: stale, replayed and corrupted proposals, and proposals from a source whose limit is 0 m/s, never move the robot. With `--require-auth`, neither do proposals without a valid HMAC tag. The control loop commands zero when no fresh decision arrives, and it re-bounds every command by the newest range reading. (Without `--require-auth` the source label is whatever the sender writes, and without `--sensor-keyfile` any host that reaches the sensor port can set the range.)
* **An end-to-end check**: a host-side smoke test that exercises most decision rules, though not the sensor-invalid stop. ReflexGuard's `tools/range_recheck_test.py` and `tools/redteam.py` cover sensor loss and replays, and `--inject-decide-delay-us` shows the deadline path.

### Next steps

* Restart the monitor automatically with the System Launch and Monitor ([slm](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/slm.html)). ReflexGuard's `qnx/config/slm-test-guardd.xml` is the configuration tested on the QSTI. It runs `/tmp/rg_guardd_slm --period-us 10000 --run-as 1000:1000` and restarts it when it dies. Copy your `rg_guardd` to `/tmp/rg_guardd_slm` on the target, then start SLM as root with `slm -n /dev/slm-rg -b 1 -R 3/min -r restart` followed by the path of that XML file. After `slay rg_guardd_slm`, SLM starts a new instance with a new pid, and the smoke test passes against it. `qnx/config/slm-reflexguard.xml` sketches a fuller layout from before ReflexGuard's actuation gate and is untested: it has no `rg_gate` component. It also starts `rg_range_sensor` and `rg_telemetry`, which are not in the repository, expects key files under `/data/reflexguard/etc/`, and waits for `/dev/reflexguard`, which `rg_guardd` does not create.
* Run the monitor with only the abilities it needs, using a [security policy](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/using_security_policies.html).
* Add a local resource-manager intake next to the UDP one, for proposers that run on the QNX side ([Writing a resource manager](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.resmgr/topic/about.html)). Keep UDP for an AI that runs on another host.
* Add a rule of your own to `rg_decide()` and a matching case to the smoke test.
* Rebuild for the board (`qcc -Vgcc_ntoaarch64le ...` for a Raspberry Pi 5) and try `--period-us 1000` there (the spec's 1 kHz profile); count your own loop's misses.
