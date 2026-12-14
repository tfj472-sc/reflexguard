/*
 * Shared helpers for the CBMC harnesses of rg_monitor.c.
 *
 * Every float is built from a nondeterministic 32-bit pattern, so the solver
 * ranges over ALL IEEE-754 binary32 values: +-0, subnormals, normals, +-inf and
 * every NaN payload.
 *
 * The "spec_*" functions restate the demo safety contract (spec/amr-warehouse.yaml,
 * rg_config_demo()) independently of the implementation, so a harness compares
 * the implementation against the spec instead of against itself.
 */
#ifndef RG_PROOF_COMMON_H
#define RG_PROOF_COMMON_H
#include "rg_monitor.h"
#include <string.h>
#include <math.h>

uint32_t nondet_u32(void);
uint64_t nondet_u64(void);
uint16_t nondet_u16(void);
uint8_t nondet_u8(void);
int nondet_int(void);
size_t nondet_size(void);

static float any_float(void) { uint32_t u = nondet_u32(); float f; memcpy(&f, &u, 4); return f; }

static void any_proposal(rg_proposal_t *p) {
    p->magic = nondet_u32(); p->seq = nondet_u32(); p->t_sent_ns = nondet_u64();
    p->vx = any_float(); p->vy = any_float(); p->wz = any_float();
    p->source = nondet_u8(); p->flags = nondet_u8(); p->contract_id = nondet_u16();
    p->cert_min_sep_m = any_float(); p->cert_max_speed_mps = any_float();
    p->target_x_m = any_float(); p->target_y_m = any_float();
    p->crc32 = nondet_u32(); p->crc_ok = nondet_int();
}

static void any_observation(rg_observation_t *o) {
    o->range_m = any_float(); o->range_valid = nondet_int(); o->age_us = nondet_u32();
    o->robot_x_m = any_float(); o->robot_y_m = any_float();
}

/* Spec: zone table of the demo config, written out by hand. */
static double spec_zone_limit(float r) {
    if (r >= 2.5f) return 1.5;
    if (r >= 1.2f) return 0.5;
    if (r >= 0.6f) return 0.25;
    return 0.0;
}
/* Spec: per-source caps; out-of-range source bytes count as UNKNOWN. */
static double spec_source_limit(uint8_t s) {
    switch (s) { case 0: return 1.5; case 1: return 1.0; default: return 0.0; }
}
#define SPEC_ROBOT_MAX 1.5
#define SPEC_MAX_AGE_US 150000u /* proposal_max_age_ms = 150 */

static double dmin(double a, double b) { return a < b ? a : b; }

/* Applied speed squared, evaluated in double: the product of two binary32
 * values is exact in binary64, so only the final addition rounds (rel. err
 * <= 2^-53), far below the epsilon used by P1. */
static double applied_speed_sq(const rg_decision_t *d) {
    double x = d->vx, y = d->vy;
    return x * x + y * y;
}
static int applied_is_zero(const rg_decision_t *d) { return d->vx == 0.0f && d->vy == 0.0f && d->wz == 0.0f; }
#endif
