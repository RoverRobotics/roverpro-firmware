/* Native test of closed_loop_control/speed_ctrl.c (20004) against a simulated
 * track: first-order motor, break-away dead band, tach edges with the IC
 * module's rules (16 us period, 253 ms stale -> 65534, first edge after
 * stale -> 65535), Timer4 elapsed counter, controller at 100 Hz. */
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "speed_ctrl.h"
#include "fw_params.h"

#ifndef TAU_S
#define TAU_S 0.12
#endif
static int fails = 0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

typedef struct {
  double G, db, db_rev, tau;  /* ERPM per duty above break-away, break-away duty fwd/rev, s */
  double v;              /* ERPM, signed */
  double phase;          /* edges */
  double t_last_edge;    /* s */
  int have_edge;
  uint16_t period;       /* as IC_period() */
  int blocked;           /* stalled track */
  int tach_dead;         /* sensor unplugged */
  int exact_period;      /* 20007: period from the speed, not from 1 ms-quantised edge times (fast tracks) */
} plant_t;

static double now = 0;   /* s */

static void plant_init(plant_t *p, double G, double db) {
  p->G = G; p->db = db; p->db_rev = db; p->tau = TAU_S; p->v = 0; p->phase = 0;
  p->t_last_edge = -10; p->have_edge = 0; p->period = 65534; p->blocked = 0; p->tach_dead = 0;
  p->exact_period = 0;
}
static double v_ss(const plant_t *p, double u) {
  double a = fabs(u) - (u < 0 ? p->db_rev : p->db);
  if (a <= 0) return 0;
  return (u > 0 ? 1 : -1) * p->G * a;
}
/* 1 ms step */
static void plant_step(plant_t *p, double u) {
  double dt = 0.001;
  if (p->blocked) p->v = 0;
  else p->v += (v_ss(p, u) - p->v) * dt / p->tau;
  /* edge interval = X*16us with X = 1250000/ERPM -> edges/s = ERPM/20 */
  p->phase += fabs(p->v) * dt / 20.0;
  if (p->phase >= 1.0 && !p->tach_dead) {
    p->phase -= floor(p->phase);
    double iv = now - p->t_last_edge;
    if (p->period == 65534 || !p->have_edge) p->period = 65535;   /* first edge after stale */
    else if (p->exact_period) p->period = (uint16_t)fmin(65533.0, floor(1250000.0 / fabs(p->v) + 0.5));
    else p->period = (uint16_t)fmin(65533.0, iv / 16e-6);
    /* exact mode: the last edge happened phase*interval ago, not on the 1 ms grid;
     * the Timer4 count since then is then quantised like the hardware's */
    p->t_last_edge = p->exact_period ? now + 0.001 - p->phase * 20.0 / fabs(p->v) : now; p->have_edge = 1;
  } else if (p->phase >= 1.0) {
    p->phase -= floor(p->phase);
  }
  if (now - p->t_last_edge > 0.253) { p->period = 65534; }
}
static uint32_t since_t4(const plant_t *p) {
  double s = now - p->t_last_edge;
  if (p->period == 65534) return 0;
  return (uint32_t)(s * 3951.6);
}

/* defaults of fw_params.c (B8 bench feedforward, PI tuned on this model) */
static void gains_default(sc_gains_t *g, double ks) {
  /* same conversion as closed_loop_apply_params(), from the real table */
  memset(g, 0, sizeof *g);   /* 20008: fields this suite does not set stay 0 (= the 20007 controller) */
  g->kp = fwp_meta[FWP_KP].def * 1.0e-4f; g->ki = fwp_meta[FWP_KI].def * 1.0e-3f;
  g->ks = (float)ks; g->ks_rev = (float)ks; g->kv = fwp_meta[FWP_KV_L].def * 1.0e-5f;
  g->i_max = fwp_meta[FWP_I_MAX].def; g->u_max = fwp_meta[FWP_U_MAX].def;
  g->alpha = fwp_meta[FWP_MEAS_ALPHA].def * 1.0e-3f;
  /* 20007: sections 1..8 test the controller core with both slews and the
   * effort rise limit off (the 20004..20006 defaults); the 20007 defaults
   * are applied in gains_20007() and tested from section 9 on */
  g->accel = 0; g->decel = 0; g->u_slew = 0;
  g->tach_fault_u = 150.0f;   /* 2.0.9: the guard tests keep the 2.0.8 threshold (default now 400, test_stickslip) */ g->tach_fault_n = fwp_meta[FWP_TACH_FAULT_MS].def / 10u;
  g->ilim = fwp_meta[FWP_ILIM_L].def;
}

typedef struct { plant_t p; sc_gains_t g; sc_side_t s; double u; int against; int8_t dir; } side_t;

static void gains_20007(sc_gains_t *g) {
  g->accel = fwp_meta[FWP_SP_ACCEL].def; g->decel = fwp_meta[FWP_SP_DECEL].def;
  g->u_slew = fwp_meta[FWP_U_SLEW].def;
}

static void side_init(side_t *x, double G, double db, double ks) {
  plant_init(&x->p, G, db); gains_default(&x->g, ks); sc_reset(&x->s, &x->g);
  x->s.meas = 0; x->u = 0; x->against = 0; x->dir = 1;
}

/* run for T seconds with a fixed setpoint; record mean |error| in the last window */
static void bench_init(side_t *lr);
typedef struct { double mean_last, max_v, min_v, t_reach; } stats_t;
static stats_t run(side_t *x, int n, double sp, double T, double reach_frac,
                   double win, uint16_t current, int stop_now) {
  stats_t st = {0, -1e9, 1e9, -1};
  double t0 = now, acc[2] = {0, 0}; int cnt = 0;
  int steps = (int)(T * 1000 + 0.5);
  for (int k = 0; k < steps; k++) {
    for (int i = 0; i < n; i++) plant_step(&x[i].p, x[i].u);
    now += 0.001;
    if (k % 10 == 9) {
      for (int i = 0; i < n; i++) {
        float v; uint8_t ts = sc_tach(x[i].p.period, since_t4(&x[i].p), x[i].p.v < 0 ? -1 : 1, &v);
        x[i].u = sc_step(&x[i].s, &x[i].g, (float)sp, v, ts, current, (uint8_t)stop_now);
        if (x[i].u * x[i].s.sp < 0) x[i].against++;   /* vs the slewed setpoint */
      }
    }
    for (int i = 0; i < n; i++) {
      if (x[i].p.v > st.max_v) st.max_v = x[i].p.v;
      if (x[i].p.v < st.min_v) st.min_v = x[i].p.v;
    }
    if (st.t_reach < 0 && sp != 0 && fabs(x[0].p.v - sp) <= reach_frac * fabs(sp) &&
        (n < 2 || fabs(x[1].p.v - sp) <= reach_frac * fabs(sp))) st.t_reach = now - t0;
    if (now - t0 > T - win) { for (int i = 0; i < n; i++) acc[i] += fabs(x[i].p.v - sp); cnt++; }
  }
  st.mean_last = cnt ? (acc[0] + acc[n - 1]) / (2.0 * cnt) : 0;
  return st;
}

static void bench_init(side_t *lr) {
  side_init(&lr[0], 54.25, 64.0, fwp_meta[FWP_KS_L].def * 0.1); lr[0].p.db_rev = 72.0; lr[0].g.ks_rev = fwp_meta[FWP_KS_L_REV].def * 0.1f;
  side_init(&lr[1], 54.0, 72.0, fwp_meta[FWP_KS_R].def * 0.1);  lr[1].p.db_rev = 72.0; lr[1].g.ks_rev = fwp_meta[FWP_KS_R_REV].def * 0.1f;
}

int main(void) {
  side_t lr[2]; stats_t st; float v; uint8_t ts; int i;

  /* --- 0. setpoint mapping and units ------------------------------------ */
  CHECK(fwp_meta[FWP_KS_L].def == 640 && fwp_meta[FWP_KS_L_REV].def == 720 && fwp_meta[FWP_KS_R].def == 720 &&
        fwp_meta[FWP_KS_R_REV].def == 720 && fwp_meta[FWP_KV_L].def == fwp_meta[FWP_KV_R].def,
        "defaults: kS L fwd/rev 64/72, R 72/72 duty (1-byte break-away sweep 8/9/9/9), kV shared");
  CHECK(fabs(125 * 2817 * 0.1 - 35212.5) < 0.01, "byte 250 -> 35212 ERPM = 2.50 m/s at SP_SCALE 2817");
  ts = sc_tach(1250, 0, 1, &v);  CHECK(ts == SC_TACH_OK && fabs(v - 1000) < 0.01, "period 1250 ticks = 1000 ERPM");
  ts = sc_tach(1250, 0, -1, &v); CHECK(v < -999.9, "direction sign applied");
  ts = sc_tach(65534, 0, 1, &v); CHECK(ts == SC_TACH_NONE && v == 0, "stale period -> no tach, 0");
  ts = sc_tach(65535, 0, 1, &v); CHECK(ts == SC_TACH_NONE && v == 0, "first-edge/DIRO period -> no tach, 0");
  ts = sc_tach(10, 0, 1, &v);    CHECK(ts == SC_TACH_BAD, "period < 20 ticks -> implausible");
  ts = sc_tach(1250, 400, 1, &v); CHECK(ts == SC_TACH_OK && v < 200, "no edge for 100 ms: estimate decays to <= 1/t bound");

  /* --- 1. bench-measured track (B8): low-speed step below the open-loop dead band */
  printf("model bench: L 54.25 ERPM/duty above 64 fwd / 72 rev duty, R 54.0 above 72 / 72, tau 120 ms\n");
  now = 0; bench_init(lr);
  CHECK(v_ss(&lr[0].p, 7 * 8) == 0 && v_ss(&lr[1].p, 8 * 8) == 0 && v_ss(&lr[0].p, -8 * 8) == 0, "open loop: below break-away (L +7/-8, R +8 bytes) does not move");
  st = run(lr, 2, 3 * 281.7, 3.0, 0.10, 1.0, 0, 0);
  printf("     sp 845 ERPM (0.06 m/s): reach10%% %.2f s, mean |e| last 1 s %.0f ERPM, peak %.0f\n", st.t_reach, st.mean_last, st.max_v);
  CHECK(st.t_reach > 0 && st.t_reach < 0.8, "FF+PI: both tracks within 10% of 0.06 m/s in < 0.8 s");
  CHECK(st.mean_last < 0.05 * 845, "steady-state mean error < 5% at 0.06 m/s");
  CHECK(st.max_v < 1.25 * 845, "overshoot < 25%");

  now = 0; bench_init(lr);
  st = run(lr, 2, 1 * 281.7, 4.0, 0.15, 1.0, 0, 0);
  printf("     sp 282 ERPM (0.02 m/s, 1 byte): reach15%% %.2f s, mean |e| %.0f ERPM\n", st.t_reach, st.mean_last);
  CHECK(st.t_reach > 0 && st.mean_last < 0.12 * 282, "crawl at 1 byte step (0.02 m/s) holds within 12%");
  now = 0; bench_init(lr);
  st = run(lr, 2, -3 * 281.7, 3.0, 0.10, 1.0, 0, 0);
  printf("     sp -845 ERPM (reverse, stiffer L break-away): reach10%% %.2f s, mean |e| %.0f, final L %.0f R %.0f\n", st.t_reach, st.mean_last, lr[0].p.v, lr[1].p.v);
  CHECK(st.t_reach > 0 && st.t_reach < 0.8 && st.mean_last < 0.05 * 845 && lr[0].against == 0, "reverse 0.06 m/s: per-direction kS, both tracks within 10% in < 0.8 s");
  /* per-direction kS really used: steady integral small in both directions */
  CHECK(lr[0].s.integ < 5.0 && lr[0].s.integ > -5.0, "reverse: |I| < 5 duty at steady state (feedforward carries the break-away)");

  /* --- 2. spec model: dead band +-7 bytes (56 duty) both, right gain 25 % lower */
  printf("model spec: dead band 56 duty both sides, G_R = 0.75 G_L, shared defaults\n");
  for (int stepb = 3; stepb <= 10; stepb += 7) {
    now = 0; side_init(&lr[0], 54.25, 56, 57.6); side_init(&lr[1], 0.75 * 54.25, 56, 64.0);
    double sp = stepb * 281.7;
    st = run(lr, 2, sp, 3.0, 0.10, 1.0, 0, 0);
    double eL = fabs(lr[0].p.v - sp) / sp, eR = fabs(lr[1].p.v - sp) / sp;
    printf("     sp %.0f ERPM: reach10%% %.2f s, final L %.0f R %.0f\n", sp, st.t_reach, lr[0].p.v, lr[1].p.v);
    CHECK(st.t_reach > 0 && st.t_reach < 1.2 && eL < 0.05 && eR < 0.05,
          stepb == 3 ? "25% L/R gain mismatch: both sides at 0.06 m/s within 5% (straight)" :
                       "25% L/R gain mismatch: both sides at 0.20 m/s within 5% (straight)");
  }

  /* --- 3. 20003 feedforward (kS 6.7, kV 0.056) still converges through PI */
  now = 0; side_init(&lr[0], 54.25, 57.6, 6.7); lr[0].g.kv = 0.056f;
  st = run(lr, 1, 5 * 281.7, 3.0, 0.10, 1.0, 0, 0);
  printf("     20003 FF, sp 1408: reach %.2f s, mean |e| %.0f\n", st.t_reach, st.mean_last);
  CHECK(st.t_reach > 0 && st.mean_last < 0.05 * 1408, "with the 20003 feedforward the PI still reaches the setpoint");

  /* --- 4. no windup ------------------------------------------------------ */
  /* (a) stalled track: no edges while driving -> FF only, integral 0 */
  now = 0; side_init(&lr[0], 54.25, 57.6, 57.6); lr[0].p.blocked = 1;
  st = run(lr, 1, 2000, 1.5, 0.1, 0.1, 0, 0);
  printf("     stalled 1.5 s: faults 0x%02x integ %.1f u %.1f (FF %.1f)\n", lr[0].s.faults, lr[0].s.integ, lr[0].u, 57.6 + 0.01843 * 2000);
  CHECK((lr[0].s.faults & SC_F_TACH) && lr[0].s.integ == 0 && fabs(lr[0].u - (57.6 + 0.01843 * 2000)) < 0.5,
        "stall: tach fault, integral cleared, effort = feedforward");
  lr[0].p.blocked = 0;
  st = run(lr, 1, 2000, 2.0, 0.10, 0.5, 0, 0);
  printf("     released: reach %.2f s, peak %.0f ERPM, faults 0x%02x\n", st.t_reach, st.max_v, lr[0].s.faults);
  CHECK(st.max_v < 1.15 * 2000 && !(lr[0].s.faults & SC_F_TACH) && st.mean_last < 0.05 * 2000,
        "after release: fault clears, no overshoot > 15%, back on setpoint");
  /* (b) saturation: unreachable setpoint, then a reachable one */
  now = 0; side_init(&lr[0], 54.25, 57.6, 57.6); lr[0].g.u_max = 300;   /* max ~13150 ERPM */
  st = run(lr, 1, 20000, 2.0, 0.1, 0.1, 0, 0);
  printf("     saturated: integ %.1f (i_max 1000), u %.0f, faults 0x%02x\n", lr[0].s.integ, lr[0].u, lr[0].s.faults);
  CHECK(lr[0].s.integ <= 1.0 && (lr[0].s.faults & SC_F_SAT), "saturated: SAT flag, integral not charged");
  st = run(lr, 1, 5000, 1.5, 0.10, 0.5, 0, 0);
  printf("     step down to 5000: reach %.2f s, min %.0f\n", st.t_reach, st.min_v);
  CHECK(st.t_reach > 0 && st.t_reach < 1.0 && st.min_v > 0.85 * 5000 && st.mean_last < 0.05 * 5000,
        "after saturation: settles at the new setpoint within 1 s, no undershoot > 15%");

  /* --- 5. clean stops ---------------------------------------------------- */
  now = 0; side_init(&lr[0], 54.25, 57.6, 57.6);
  run(lr, 1, 5000, 1.5, 0.1, 0.1, 0, 0);
  run(lr, 1, 0, 0.010, 0.1, 0.01, 0, 0);
  CHECK(lr[0].u == 0 && lr[0].s.integ == 0 && lr[0].s.sp == 0, "setpoint 0: effort 0 and integral 0 on the first sample");
  { int moved = 0; for (i = 0; i < 200; i++) { run(lr, 1, 0, 0.010, 0.1, 0.01, 0, 0); if (lr[0].u != 0) moved++; }
    CHECK(moved == 0 && fabs(lr[0].p.v) < 50.0, "zero setpoint: effort stays 0 for 2 s, track coasts down (no creep)"); }
  /* with decel slew 10000 ERPM/s */
  now = 0; side_init(&lr[0], 54.25, 57.6, 57.6); lr[0].g.decel = 10000;
  run(lr, 1, 5000, 1.5, 0.1, 0.1, 0, 0);
  /* 20007: the decel slew shapes reductions to a non-zero setpoint; a zero
   * command stops at once (as open loop) */
  { int n0 = -1; for (i = 0; i < 100; i++) { run(lr, 1, 500, 0.010, 0.1, 0.01, 0, 0); if (lr[0].s.sp <= 500.0f && n0 < 0) n0 = i + 1; }
    printf("     decel 10000 ERPM/s from 5000 to 500: setpoint there after %d samples (expect 45)\n", n0);
    CHECK(n0 >= 44 && n0 <= 46, "decel slew: setpoint ramps 5000 -> 500 in 0.45 s"); }
  run(lr, 1, 0, 0.010, 0.1, 0.01, 0, 0);
  CHECK(lr[0].u == 0 && lr[0].s.sp == 0 && lr[0].s.integ == 0, "20007: zero command with a decel slew: effort 0 on the first sample");
  now = 0; side_init(&lr[0], 54.25, 57.6, 57.6); lr[0].g.decel = 1000;
  run(lr, 1, 5000, 1.5, 0.1, 0.1, 0, 0);
  run(lr, 1, 0, 0.010, 0.1, 0.01, 0, 1);
  CHECK(lr[0].u == 0 && lr[0].s.sp == 0, "comms-lost stop bypasses the decel slew");
  /* reversal through zero: no effort against the setpoint ever */
  now = 0; side_init(&lr[0], 54.25, 57.6, 57.6); lr[0].g.accel = 20000; lr[0].g.decel = 20000;
  run(lr, 1, 3000, 1.0, 0.1, 0.1, 0, 0);
  run(lr, 1, -3000, 1.5, 0.1, 0.1, 0, 0);
  CHECK(lr[0].against == 0 && lr[0].p.v < -2700, "reversal +3000 -> -3000 with slew: never drives against the setpoint");

  /* --- 6. tach sensor dead while driving -------------------------------- */
  now = 0; side_init(&lr[0], 54.25, 57.6, 57.6);
  run(lr, 1, 3000, 1.0, 0.1, 0.1, 0, 0);
  lr[0].p.tach_dead = 1;
  { double tf = -1; for (i = 0; i < 200; i++) { run(lr, 1, 3000, 0.010, 0.1, 0.01, 0, 0); if (tf < 0 && (lr[0].s.faults & SC_F_TACH)) tf = (i + 1) * 0.01; }
    printf("     tach unplugged at speed: fault after %.2f s (253 ms stale + 500 ms)\n", tf);
    CHECK(tf > 0.5 && tf < 0.9, "dead tach: fault bit within stale + TACH_FAULT_MS");
    CHECK(fabs(lr[0].u - (57.6 + 0.01843 * 3000)) < 0.5 && lr[0].s.integ == 0, "dead tach: effort = feedforward only"); }

  /* --- 7. current-limit foldback ---------------------------------------- */
  now = 0; side_init(&lr[0], 54.25, 57.6, 57.6); lr[0].g.ilim = 300;
  run(lr, 1, 8000, 1.0, 0.1, 0.1, 400, 0);
  CHECK((lr[0].s.faults & SC_F_ILIM) && lr[0].u <= 1.0 + 1e-6, "current above limit: ILIM flag, effort folded back");
  run(lr, 1, 8000, 2.0, 0.1, 0.5, 100, 0);
  printf("     ilim released: v %.0f u %.1f cap %.0f faults 0x%02x\n", lr[0].p.v, lr[0].u, lr[0].s.u_cap, lr[0].s.faults);
  CHECK(!(lr[0].s.faults & SC_F_ILIM) && fabs(lr[0].p.v - 8000) < 400, "current below limit: effort recovers");

  /* --- 8. measured speed after an abrupt stop ---------------------------- */
  now = 0; side_init(&lr[0], 54.25, 57.6, 57.6);
  run(lr, 1, 2000, 1.0, 0.1, 0.1, 0, 0);
  lr[0].p.blocked = 1;
  { double t10 = -1; for (i = 0; i < 40; i++) { run(lr, 1, 2000, 0.010, 0.1, 0.01, 0, 0); if (t10 < 0 && fabs(lr[0].s.meas) < 200) t10 = (i + 1) * 0.01; }
    printf("     track blocked at 2000 ERPM: measured < 10%% after %.2f s\n", t10);
    CHECK(t10 > 0 && t10 <= 0.25, "1/t decay: measured speed < 10% within 250 ms of a stop"); }

  /* --- 9. 20007: effort rise limit (U_SLEW) ------------------------------ */
  now = 0; side_init(&lr[0], 54.25, 64.0, 64.0); gains_20007(&lr[0].g); lr[0].g.accel = 0;   /* worst case: setpoint step */
  { double umax_rate = 0; double prev = 0; int k;
    for (k = 0; k < 150; k++) { run(lr, 1, 28170, 0.010, 0.1, 0.01, 0, 0);
      if (k > 0 && fabs(lr[0].u) - prev > umax_rate) umax_rate = fabs(lr[0].u) - prev;
      prev = fabs(lr[0].u); }
    printf("     +100 bytes setpoint step, no setpoint slew, U_SLEW 660: max effort rise %.1f duty per sample after the first\n", umax_rate);
    CHECK(umax_rate <= 6.6 + 1e-3, "U_SLEW: effort rises <= 660 duty/s (6.6 per 10 ms) above kS even for a setpoint step"); }
  now = 0; side_init(&lr[0], 54.25, 64.0, 64.0); gains_20007(&lr[0].g); lr[0].p.exact_period = 1;
  run(lr, 1, 28170, 0.010, 0.1, 0.01, 0, 0);
  CHECK(lr[0].u > 0 && lr[0].u <= 64.0 + 6.6 + 1e-3, "U_SLEW: first sample may jump to kS (+ one slew step), not to the PI output");
  st = run(lr, 1, 28170, 3.0, 0.05, 0.5, 0, 0);
  printf("     20007 defaults, +100 bytes (28170 ERPM) from rest: reach5%% %.2f s, peak %.0f, mean |e| %.0f\n", st.t_reach, st.max_v, st.mean_last);
  CHECK(st.t_reach > 0 && st.t_reach < 2.5 && st.max_v < 1.10 * 28170 && st.mean_last < 0.02 * 28170, "20007 defaults: +100 bytes reached within 2.5 s, < 10 % overshoot");
  /* small steps keep their speed: kS at once */
  now = 0; side_init(&lr[0], 54.25, 64.0, 64.0); gains_20007(&lr[0].g);
  st = run(lr, 1, 845, 1.5, 0.10, 0.5, 0, 0);
  printf("     20007 defaults, 0.06 m/s: reach10%% %.2f s, mean |e| %.0f\n", st.t_reach, st.mean_last);
  CHECK(st.t_reach > 0 && st.t_reach < 0.3 && st.mean_last < 0.05 * 845, "20007 defaults: creep 0.06 m/s still within 10 % in < 0.3 s");

  /* --- 10. 20007: wide speed range (no 16-bit saturation in the loop) ---- */
  { double scales[2] = {3521, 5000}; int k;
    for (k = 0; k < 2; k++) {
      double sp = 125 * scales[k] * 0.1;           /* byte 250 */
      int16_t tel;
      now = 0; side_init(&lr[0], 54.25, 64.0, 64.0); gains_20007(&lr[0].g); lr[0].p.exact_period = 1;
      if (sp > 54.25 * (1000 - 64)) sp = 54.25 * (1000 - 64) * 0.95;   /* keep it reachable at U_MAX */
      st = run(lr, 1, sp, 5.0, 0.02, 1.0, 0, 0);
      tel = (int16_t)(lr[0].s.meas * 0.25f);
      printf("     SP_SCALE %.0f byte 250 -> sp %.0f ERPM (%.2f m/s): reach2%% %.2f s, final %.0f, mean |e| %.0f, reg 120 = %d (x4 = %d)\n",
             scales[k], sp, sp / 14085.0, st.t_reach, lr[0].p.v, st.mean_last, tel, tel * 4);
      CHECK(sp > 32767 && st.t_reach > 0 && st.mean_last < 0.02 * sp && st.min_v > -1.0 && lr[0].s.sp > 32767.0f,
            "setpoint above 32767 ERPM tracks within 2 %, no wrap or sign flip");
      CHECK(tel > 8000 && fabs(tel * 4.0 - lr[0].s.meas) <= 4.0, "telemetry ERPM >> 2 fits int16 and converts back within 4 ERPM");
    }
  }

  /* --- 11. 20007: battery-overcurrent trip oscillation ------------------- */
  {
    /* Battery-side current model, one track per pack side (the pack sides
     * run in parallel; bench open +125: total 313, A 171, B 191 raw):
     *   I_side = 11 (idle) + k_i * (u/1000) * max(0, u - v/G)
     * (armature current ~ applied minus back-EMF voltage, times the PWM
     * duty on the battery side).  k_i is fitted so the open-loop ramp
     * (660 duty/s, 0 -> 1000) peaks at 180 raw, as on the bench.  The board
     * check is the firmware's: >= BAT_OC_TRIP for > 10 ms -> OverCurrent,
     * bridge off, released after 100 ms below; reset counter at 2/3. */
    double k_i = 1.0, peak;
    int k;
    for (k = 0; k < 2; k++) {
      double u = 0;
      plant_t p; plant_init(&p, 54.25, 64.0);
      peak = 0;
      for (i = 0; i < 2000; i++) {
        u += 0.660; if (u > 1000) u = 1000;
        plant_step(&p, u);
        double I = 11 + k_i * (u / 1000.0) * fmax(0.0, u - p.v / p.G);
        if (I > peak) peak = I;
      }
      if (k == 0) k_i = (180.0 - 11) / (peak - 11);
    }
    printf("     current model: k_i %.3f, open-loop ramp peak %.0f raw per side\n", k_i, peak);

    /* closed loop, 1 ms simulation incl. the board trip and the 20007 back-off */
    typedef struct { int trips, oc_ms, latched_ms; double peak; double v_end; int resumed; } ocres_t;
    #define OC_SIM(res, gsetup, use_guard, trip, sp_erpm, T_s) do { \
      side_t x; sc_oc_t oc; int cnt = 0, oc_on = 0, rec = 0, oc_total = 0, ms; uint16_t ntrip = 0; double cur; float base_slew; \
      now = 0; side_init(&x, 54.25, 64.0, 64.0); x.p.exact_period = 1; gsetup; sc_oc_init(&oc, 0); base_slew = x.g.u_slew; \
      if (oc_ramp_override > 0) sc_oc_config(&oc, 500, oc_ramp_override, 3, 10000); \
      res.trips = 0; res.oc_ms = 0; res.latched_ms = 0; res.peak = 0; res.resumed = 0; \
      for (ms = 0; ms < (int)((T_s) * 1000); ms++) { \
        double uu = oc_on ? 0.0 : x.u; \
        plant_step(&x.p, uu); now += 0.001; \
        cur = 11 + k_i * (fabs(uu) / 1000.0) * fmax(0.0, fabs(uu) - fabs(x.p.v) / x.p.G); \
        if (cur > res.peak) res.peak = cur; \
        if (cur >= (trip)) { if (++cnt > 10) { if (!oc_on) { ntrip++; res.trips++; } oc_on = 1; rec = 0; } } \
        else if (cur <= (trip) * 2.0 / 3.0) cnt = 0; \
        if (oc_on && cnt <= 10 && ++rec >= 100) { oc_on = 0; rec = 0; } \
        if (oc_on) oc_total++; \
        if (ms % 10 == 9) { \
          float vv; uint8_t tss = sc_tach(x.p.period, since_t4(&x.p), x.p.v < 0 ? -1 : 1, &vv); \
          uint8_t hold = (use_guard) ? sc_oc_step(&oc, (uint8_t)oc_on, ntrip, 0) : 0; \
          if (use_guard) x.g.u_slew = sc_oc_u_slew(&oc, base_slew); \
          x.u = sc_step(&x.s, &x.g, (float)(sp_erpm), vv, tss, 0, (uint8_t)(oc_on || hold)); \
          if (oc.state == SC_OC_LATCHED) res.latched_ms += 10; \
        } \
      } \
      res.oc_ms = oc_total; res.v_end = x.p.v; \
    } while (0)

    ocres_t r06, r07, r07l, r07n, r07w;
    float oc_ramp_override = 0;
    /* the bench case: +80 bytes (22536 ERPM) after the pack had been loaded
     * hard; modelled by a lowered trip level (BAT_OC_TRIP 250, a legal
     * setting) so that the 20006 behaviour trips */
    OC_SIM(r06, (void)0, 0, 250.0, 22536.0, 3.0);
    printf("     20006 (slews 0, no back-off), trip 250: %d trips in 3 s, bridge off %d ms, peak %.0f raw, final %.0f ERPM\n",
           r06.trips, r06.oc_ms, r06.peak, r06.v_end);
    CHECK(r06.trips >= 8, "reproduced: 20006 re-pushes full effort after every trip (>= 8 trips in 3 s, ~0.1-0.3 s apart)");
    /* the back-off alone (setpoint slew and U_SLEW off as in 20006): hold-off + ramp-back must stop the oscillation by itself */
    OC_SIM(r07, (void)0, 1, 250.0, 22536.0, 4.0);
    printf("     20007 back-off alone (slews off), trip 250: %d trips, bridge off %d ms, latched %d ms, peak %.0f raw, final %.0f ERPM\n",
           r07.trips, r07.oc_ms, r07.latched_ms, r07.peak, r07.v_end);
    CHECK(r07.trips == 1 && r07.latched_ms == 0 && fabs(r07.v_end - 22536) < 0.05 * 22536,
          "20007 back-off alone: one trip, then hold-off + ramp-back (330 duty/s) reach the setpoint without a re-trip");
    /* latch: ramp-back made ineffective (OC_RAMP far above anything safe) */
    oc_ramp_override = 100000.0f;
    OC_SIM(r07l, (void)0, 1, 250.0, 22536.0, 4.0);
    oc_ramp_override = 0;
    printf("     20007 latch with an ineffective ramp-back, trip 250: %d trips, latched %d ms\n", r07l.trips, r07l.latched_ms);
    CHECK(r07l.trips == (int)SC_OC_LATCH_N && r07l.latched_ms > 1500, "repeated trips anyway: latched at effort 0 after OC_LATCH_N = 3 (no oscillation)");
    { ocres_t rmax;
      OC_SIM(rmax, (gains_20007(&x.g), x.g.accel = 32000, x.g.u_slew = 10000), 1, 250.0, 22536.0, 3.0);
      printf("     20007 with SP_ACCEL and U_SLEW at their maxima, trip 250: %d trips, peak %.0f raw\n", rmax.trips, rmax.peak);
      CHECK(rmax.trips <= (int)SC_OC_LATCH_N, "20007 with both slews at their maxima: no oscillation"); }
    OC_SIM(r07n, gains_20007(&x.g), 1, 250.0, 22536.0, 3.0);
    printf("     20007 defaults, trip 250: %d trips, peak %.0f raw, final %.0f ERPM\n", r07n.trips, r07n.peak, r07n.v_end);
    CHECK(r07n.trips <= (int)SC_OC_LATCH_N, "20007 defaults at the lowered trip level: no oscillation");
    OC_SIM(r07w, gains_20007(&x.g), 1, 512.0, 28170.0, 4.0);
    printf("     20007 defaults, trip 512 (default), +100 bytes: %d trips, peak %.0f raw, final %.0f ERPM\n", r07w.trips, r07w.peak, r07w.v_end);
    CHECK(r07w.trips == 0 && fabs(r07w.v_end - 28170) < 0.03 * 28170, "20007 defaults at the default trip: +100 bytes from rest without a trip");
  }

  /* --- 12. 20007: back-off state machine --------------------------------- */
  { sc_oc_t o; uint8_t h; int k, n_hold = 0;
    sc_oc_init(&o, 0);
    CHECK(sc_oc_step(&o, 0, 0, 0) == 0 && o.state == SC_OC_NORMAL, "no trip: no hold");
    h = sc_oc_step(&o, 1, 1, 0); CHECK(h && o.state == SC_OC_TRIPPED, "trip: controllers held");
    for (k = 0; k < 10; k++) sc_oc_step(&o, 1, 1, 0);
    for (k = 0; k < 100; k++) { if (sc_oc_step(&o, 0, 1, 0)) n_hold++; else break; }
    printf("     hold after the board released the trip: %d samples\n", n_hold);
    CHECK(n_hold == (int)SC_OC_HOLDOFF, "hold-off 0.5 s after the trip clears (OC_HOLDOFF_MS 500)");
    CHECK(o.state == SC_OC_RAMPBACK && sc_oc_u_slew(&o, 660.0f) == 330.0f && sc_oc_u_slew(&o, 200.0f) == 200.0f,
          "then ramp-back: effort rise limited to OC_RAMP 330 duty/s (never above U_SLEW)");
    { int n_rb = 0; while (o.state == SC_OC_RAMPBACK && n_rb < 1000) { sc_oc_step(&o, 0, 1, 0); n_rb++; }
      printf("     ramp-back lasted %d samples (1000 duty at 330 duty/s = 303)\n", n_rb);
      CHECK(n_rb >= 302 && n_rb <= 304 && sc_oc_u_slew(&o, 660.0f) == 660.0f, "ramp-back ends after a full-scale ramp at OC_RAMP; U_SLEW again"); }
    sc_oc_step(&o, 1, 2, 0); for (k = 0; k < 70; k++) sc_oc_step(&o, k < 10, 2, 0);
    CHECK((o.state == SC_OC_NORMAL || o.state == SC_OC_RAMPBACK) && o.in_window == 2, "second trip: hold again, two in the window");
    sc_oc_step(&o, 1, 3, 0);
    CHECK(o.state == SC_OC_LATCHED, "third trip within 10 s: latched");
    for (k = 0; k < 500; k++) h = sc_oc_step(&o, 0, 3, 0);
    CHECK(h && o.state == SC_OC_LATCHED, "latched while the command is not 0 (5 s)");
    h = sc_oc_step(&o, 0, 3, 1);
    CHECK(!h && o.state == SC_OC_NORMAL && o.in_window == 0, "command 0 on both sides releases the latch");
    sc_oc_init(&o, 0);
    sc_oc_step(&o, 1, 1, 0); for (k = 0; k < 1100; k++) sc_oc_step(&o, 0, 1, 0);
    sc_oc_step(&o, 1, 2, 0); for (k = 0; k < 1100; k++) sc_oc_step(&o, 0, 2, 0);
    sc_oc_step(&o, 1, 3, 0);
    CHECK(o.state != SC_OC_LATCHED, "trips more than 10 s apart never latch");
    /* parameters: 1 trip latches, 2 s window, 1 s hold-off */
    sc_oc_init(&o, 0); sc_oc_config(&o, 1000, 100.0f, 1, 2000);
    sc_oc_step(&o, 1, 1, 0);
    CHECK(o.state == SC_OC_LATCHED, "OC_LATCH_N 1: the first trip latches");
    sc_oc_init(&o, 0); sc_oc_config(&o, 1000, 100.0f, 2, 2000);
    sc_oc_step(&o, 1, 1, 0); for (k = 0; k < 10; k++) sc_oc_step(&o, 1, 1, 0);
    n_hold = 0; for (k = 0; k < 300; k++) { if (sc_oc_step(&o, 0, 1, 0)) n_hold++; else break; }
    CHECK(n_hold == 100, "OC_HOLDOFF_MS 1000: 100 samples of hold");
    for (k = 0; k < 250; k++) sc_oc_step(&o, 0, 1, 0);
    sc_oc_step(&o, 1, 2, 0);
    CHECK(o.state != SC_OC_LATCHED, "OC_WINDOW_MS 2000: a second trip 3.6 s later does not latch");
    /* 2.0.9: ramps below ~1.53 duty/s gave a ramp-back count above 65535
     * (float -> uint16_t, undefined); now clamped (OC_RAMP 50..2000 never got there) */
#ifdef SC_FL_STICK   /* 2.0.9 tree */
    sc_oc_config(&o, 500, 1.2f, 3, 10000);
    CHECK(o.rampback_n == 65535u, "OC ramp 1.2 duty/s: ramp-back count clamped to 65535 (before: undefined conversion)");
#endif
    sc_oc_config(&o, 500, 330.0f, 3, 10000);
    CHECK(o.rampback_n == 303u, "OC ramp 330 duty/s (default): ramp-back 303 samples as before");
  }

  printf(fails ? "\n%d FAILURES\n" : "\nALL PASS\n", fails);
  return fails != 0;
}
