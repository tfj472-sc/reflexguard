/*
 * librg: the ReflexGuard safety core as a library.
 *
 * The decisions that rg_guardd and rg_gate make on QNX 8.0, as plain C99 that any program can
 * link (no QNX headers). The decisions themselves, rg_decide() and the gate's state machine, do
 * no I/O, allocate nothing and bound every loop by a constant. Of the helpers, rg_link_load_key()
 * reads a key file, rg_link_realtime_ns() reads CLOCK_REALTIME and rg_nms_reference() (the
 * classic NMS, kept as the baseline) allocates. On QNX the same sources are compiled into the two
 * daemons (`make qnx`), which add what a library cannot: the timed control loop, the
 * /dev/rg_motor resource manager, privileges and SLM restart.
 *
 *   rg_monitor.h    the guard: rg_decide() turns one AI motion proposal plus the safety side's
 *                   own range reading into ACCEPT, CLAMP, REJECT or STOP; rg_config_validate()
 *                   checks a configuration. For every config it accepts, CBMC proves P2-P5 (zero
 *                   speed for an invalid range, an untrusted source, a stale or a corrupt
 *                   proposal), zero speed in a zone with a 0 limit, robot-in-keep-out and finite
 *                   outputs. For rg_config_demo() (the warehouse spec) only, it proves the speed
 *                   bound P1 for bound 0 on every decision and for bounds above 0 on every
 *                   decision except CLAMP, P1b (wz) for bound 0 and the yaw cap (P8); not the
 *                   CLAMP branch or P1b above 0 (docs/assurance.md). A robot max of 0 is not
 *                   covered: with robot_max_speed_mps 0, which rgen never writes, rg_decide()
 *                   accepts a 1e-30 m/s command unchanged (check Q1 in tests/fuzz/fuzz_decide.c)
 *   rg_gate_core.h  the gate in front of the drive: rg_gate_on_write() / rg_gate_tick() /
 *                   rg_gate_output() pass the guard's command only while fresh decisions arrive
 *                   (lease), and latch to zero otherwise
 *   rg_auth.h, rg_linkauth.h   HMAC-SHA256 tags for proposals and links (own C99 code)
 *   rg_freshness.h  proposal age without synchronised clocks (header only)
 *   rg_advice.h     advice that can only tighten a decision (not yet called by rg_guardd)
 *   rg_nms.h        work-bounded NMS for a time-budgeted perception stage
 *
 * One control cycle (examples/librg_minimal.c runs it with simulated time):
 *   1. Once: rg_config_from_spec(&cfg) and rg_config_validate(&cfg), both 0 (see below).
 *   2. rg_proposal_t p, zeroed: what the AI asks for. rg_decode_proposal() fills it from the
 *      64-byte wire packet. Filled by hand: magic = RG_PROPOSAL_MAGIC and crc_ok = 1 (or it is
 *      REJECTed), seq, source (RG_SRC_*, who asks: scene text never moves the robot), vx and vy
 *      in m/s, wz in rad/s, and target_x_m, target_y_m, where the motion goes. Leave the rest 0.
 *   3. rg_observation_t o, measured by the safety side, never taken from the AI: range_m, the
 *      distance to the nearest person, and range_valid (0: STOP); age_us, the proposal's age
 *      (rg_freshness.h estimates it without a shared clock); robot_x_m, robot_y_m. Positions are
 *      in the frame of the spec's keep-out boxes: a motion from or to a point inside one is
 *      REJECTed.
 *   4. rg_decide(&cfg, &p, &o, &d): d.decision and d.reason, and d.vx, d.vy, d.wz, the only
 *      command that may go on (zero unless ACCEPT or CLAMP).
 *   5. The gate, every control period: the newest decision as one 80-byte RGC1 frame
 *      (rg_gate_cmd_encode) into rg_gate_on_write(), then rg_gate_tick(). The drive gets
 *      rg_gate_output().v, which is zero until fresh decisions arrive and again when they stop.
 *
 * The robot's limits come from its YAML spec: `make lib SPEC=spec/<robot>.yaml` generates the
 * header and links it in, and rg_config_from_spec() returns it. Without a spec, fill an
 * rg_config_t yourself and call rg_config_validate() before the first rg_decide().
 *
 * Build: `make lib` -> build/librg.a and build/include/; compile with -Ibuild/include, link with
 * -Lbuild -lrg -lm. Example: examples/librg_minimal.c (`make lib-example`). To compile the
 * sources in your own build, keep -ffp-contract=off: without fused multiply-add the binary
 * computes the C semantics that the proofs and the Python twin use (Makefile, finding F3).
 *
 * C++ (a ROS 2 node, say): include this header, not the core headers one by one; it wraps them
 * in extern "C". examples/librg_cxx_check.cpp builds and runs as C++17 (`make lib-cxx-check`).
 *
 * Threads: the one piece of mutable global state is the table that rg_crc32() (also called by
 * rg_decode_proposal() and rg_encode_decision()) fills on first use, without a lock, so call
 * rg_crc32(NULL, 0) once before starting threads. Everything else works only on the structs it is
 * passed: a struct that a call changes (an rg_gate_t, say) needs a lock when threads share it.
 *
 * Scope: one planar velocity command (vx, vy, wz), one distance to the nearest person, keep-out
 * boxes in the plane. Not a certified component.
 */
#ifndef REFLEXGUARD_H
#define REFLEXGUARD_H
#include <stddef.h>   /* the C library headers first, outside the extern "C" block */
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#include "rg_monitor.h"
#include "rg_gate_core.h"
#include "rg_auth.h"
#include "rg_linkauth.h"
#include "rg_freshness.h"
#include "rg_advice.h"
#include "rg_nms.h"
#ifdef __cplusplus
}
#endif
#endif
