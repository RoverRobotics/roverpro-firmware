/* Start-from-rest / reversal test of the 20008 speed estimate: the real
 * IC1_ISR + IC_UpdatePeriods (extracted from InputCapture.c) feeding the
 * edge ring, and sc_est() of speed_ctrl.c, with hall-edge sequences that
 * mimic the jack steps:
 *   - forward at 0.5 m/s, stop, pause, start in reverse at 0.1 m/s
 *     (DIRO change -> 5-edge filter), with and without the track stopping
 *     again right after the first readings (the controller cuts the effort
 *     on a high reading);
 *   - the same start in the same direction;
 *   - a reversal through zero without a stop;
 *   - creep (0.04 m/s) with a 37/63 rise/fall asymmetry of the tach signal.
 * Spike = a reading above 2x the true speed or of the wrong sign.
 * The 2.0.8 first candidate fails the start and creep checks; 2.0.8-rc2 must pass all. */
#include <stdio.h>
#include <stdint.h>
#include <limits.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#undef UINT_MAX
#define UINT_MAX 65535u  /* PIC24: 16-bit unsigned int */
#define MAX_NUM_IC_PINS 9
#define T4_TICKS_PER_MS 4
#define STALL_PROTECTION_CYCLES 5
#define __builtin_disi(x)
#define Nop()
#define NO 0
#define YES 1
static unsigned _IC1IF, _IC2IF, IC1BUF, IC2BUF, M1_DIRO, M2_DIRO;
#include "speed_ctrl.h"
#include "tach_extracted.c"

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } else printf("ok  : %s\n", m); } while (0)

/* ---- time base: 1 us resolution, Timer5 = t/16 us, main loop every 1 ms ---- */
static double t_us;          /* now */
static double next_edge;     /* time of the next tach edge, < 0 = none */
static double erpm_true;     /* signed true speed (for the edge spacing and the checks) */
static double asym;          /* 0 = even spacing; 0.13 = intervals 0.37 / 0.63 of a cycle */
static long edge_k;
static double t4_acc;

static uint16_t t5(double t) { return (uint16_t)((uint64_t)floor(t / 16.0) & 0xFFFFu); }

static double interval_us(void) {
  double base = 20.0e6 / fabs(erpm_true);            /* one edge per 20/ERPM s */
  return base * (1.0 + ((edge_k & 1) ? asym : -asym));
}

static void ms_step(void) {
  double end = t_us + 1000.0;
  while (next_edge >= 0 && next_edge <= end) {
    M1_DIRO = erpm_true < 0 ? 1u : 0u;
    IC1BUF = t5(next_edge);
    IC1_ISR();
    edge_k++;
    next_edge = erpm_true != 0.0 ? next_edge + interval_us() : -1.0;
  }
  t_us = end;
  t4_acc += 3.951; while (t4_acc >= 1.0) { time++; t4_acc -= 1.0; }
  IC_UpdatePeriods();
}

static void set_speed(double erpm) {
  erpm_true = erpm;
  if (erpm == 0.0) next_edge = -1.0;
  else if (next_edge < 0) next_edge = t_us + interval_us();
}

/* the main-loop glue of device_robot_motor_loop.c for the left side */
static uint8_t est(float *v, uint8_t *used) {
  sc_edges_t e;
  sc_ring_copy(&edge_ring[0], &e);
  e.now = t5(t_us);
  int8_t sign = measuredMotorDirection[0] > 0 ? -1 : 1;   /* MotorDirection(0) */
  return sc_est(&e, periods[0], sign, 6, 40 * 125 / 2, 150, v, used);
}

typedef struct { int spikes, readings; double max_ratio; } run_t;

/* run ms milliseconds, a reading every 10 ms; ref = the speed the reading
 * may not exceed twice (|setpoint| of the step) */
static void run(int ms, double ref, run_t *r, int verbose) {
  for (int k = 0; k < ms; k++) {
    ms_step();
    if ((k % 10) == 9) {
      float v; uint8_t used, ts = est(&v, &used);
      if (ts == SC_TACH_OK && v != 0.0f) {
        r->readings++;
        double ratio = v / ref;                        /* ref carries the commanded sign */
        if (fabs(ratio) > r->max_ratio) r->max_ratio = fabs(ratio);
        if (ratio > 2.0 || ratio < 0.0) {
          r->spikes++;
          if (verbose) printf("      t %.3f s: reading %.0f ERPM (true %.0f, k %u)\n", t_us / 1e6, v, erpm_true, used);
        }
      }
    }
  }
}

static void reset_world(void) {
  t_us = 0; next_edge = -1; erpm_true = 0; asym = 0; edge_k = 0; t4_acc = 0;
  timeouts[0] = 250; periods[0] = UINT_MAX - 1;
  measuredMotorDirection[0] = 0; M1_DIRO = 0;
  sc_ring_reset(&edge_ring[0]);
}

/* fwd 0.5 m/s for 1 s, stop, pause, start at `start` ERPM; if cut_ms > 0
 * the track stops again cut_ms after the first edge of the start (the
 * controller dropping the effort on a high reading), then restarts after
 * 300 ms */
static run_t start_case(double pause_ms, double start, int cut_ms, int verbose) {
  run_t r; memset(&r, 0, sizeof r);
  reset_world();
  set_speed(7042); run(1000, 7042, &r, 0);
  set_speed(0);
  memset(&r, 0, sizeof r);
  run((int)pause_ms, 7042, &r, 0);
  set_speed(start);
  if (cut_ms > 0) {
    run(cut_ms, start, &r, verbose);
    set_speed(0); run(300, start, &r, verbose);
    set_speed(start);
  }
  run(1000, start, &r, verbose);
  return r;
}

int main(void) {
  run_t r;
  (void)_IC2IF; (void)IC2BUF; (void)M2_DIRO;
  int i, sp_cl = 0, n = 0;

  /* 1. the jack case: rev 0.10 from rest after fwd 0.50; pause chosen so
   * that the pre-stop edge is 2 Timer5 wraps (2.097 s) + ~0.5 ms before the
   * first accepted reverse edge */
  printf("     start in reverse, pause 2.0 s, track stops 105 ms after the start (just after the 7th edge):\n");
  r = start_case(2000, -1408, 105, 1);
  CHECK(r.spikes == 0, "reverse start from rest (jack rev0.10 case): no reading above 2x the setpoint");

  /* 2. pause sweep 1.9..2.3 s in 1 ms steps, edges continue (no cut) and with a cut */
  for (i = 0; i < 400; i++) { r = start_case(1900 + i, -1408, 0, 0); sp_cl += r.spikes > 0; n++; }
  printf("      pause sweep, reverse start, edges continue: %d of %d starts with a spike\n", sp_cl, n);
  CHECK(sp_cl == 0, "pause sweep 1.9..2.3 s, reverse start: spike count 0");
  sp_cl = 0; n = 0;
  for (i = 0; i < 400; i++) { r = start_case(1900 + i, -1408, 120, 0); sp_cl += r.spikes > 0; n++; }
  printf("      pause sweep, reverse start, track stops after 120 ms: %d of %d starts with a spike\n", sp_cl, n);
  CHECK(sp_cl == 0, "pause sweep, reverse start with effort cut: spike count 0");
  sp_cl = 0; n = 0;
  for (i = 0; i < 400; i++) { r = start_case(1900 + i, 1408, 120, 0); sp_cl += r.spikes > 0; n++; }
  printf("      pause sweep, forward start: %d of %d starts with a spike\n", sp_cl, n);
  CHECK(sp_cl == 0, "pause sweep, start in the same direction: spike count 0");

  /* 3. reversal through zero without a stop: +1408 -> -1408 over 0.2 s */
  { run_t rr; memset(&rr, 0, sizeof rr); int bad = 0;
    reset_world(); set_speed(1408); run(1000, 1408, &rr, 0);
    for (i = 0; i < 20; i++) {
      double v = 1408.0 - 2816.0 * (i + 1) / 20.0;
      if (fabs(v) < 150) v = v < 0 ? -150 : 150;         /* slowest edge spacing used: 133 ms */
      erpm_true = v;
      for (int k = 0; k < 10; k++) {
        ms_step();
        if (k == 9) { float m; uint8_t u, ts = est(&m, &u);
          if (ts == SC_TACH_OK && fabs(m) > 2.0 * 1408) bad++; }
      }
    }
    memset(&rr, 0, sizeof rr); run(1000, -1408, &rr, 1);
    CHECK(bad == 0 && rr.spikes == 0, "reversal through zero without a stop: no reading above 2x the speed, none of the wrong sign after it");
    CHECK(rr.readings > 50, "  and readings resume after the reversal"); }

  /* 4. first reading after the direction filter: 7th edge, one interval */
  { run_t rr; memset(&rr, 0, sizeof rr); float v; uint8_t u, ts;
    reset_world(); set_speed(7042); run(500, 7042, &rr, 0); set_speed(0); run(2000, 7042, &rr, 0);
    set_speed(-1408);
    int first_ms = -1;
    for (i = 0; i < 300 && first_ms < 0; i++) { ms_step(); ts = est(&v, &u); if (ts == SC_TACH_OK) first_ms = i; }
    printf("      first reading %d ms after the reverse start: %.0f ERPM (true -1408), %u interval(s)\n", first_ms, v, u);
    CHECK(first_ms > 0 && fabsf(v + 1408.0f) < 30.0f, "first reading after a reversal from rest is the true interval"); }

  /* 5. creep with a 37/63 rise/fall asymmetry (right tach on the jack) */
  { double s = 0, s2 = 0; int m = 0; float v; uint8_t u;
    reset_world(); asym = 0.13; set_speed(563);
    for (i = 0; i < 3000; i++) { ms_step(); if (i > 1000 && (i % 10) == 9 && est(&v, &u) == SC_TACH_OK) { s += v; s2 += (double)v * v; m++; } }
    double mean = s / m, sd = sqrt(s2 / m - mean * mean);
    printf("      creep 563 ERPM, 37/63 asymmetry: mean %.1f, ripple %.1f %%\n", mean, sd / 563 * 100);
    CHECK(sd / 563 < 0.03 && fabs(mean / 563 - 1) < 0.02, "creep with rise/fall asymmetry: ripple < 3 %, mean within 2 %"); }

  /* 6. estimator contract without the ISR */
  { sc_edges_t e; float v; uint8_t u, ts;
    memset(&e, 0, sizeof e); e.n = 1; e.ts[0] = 1000; e.now = 1100;
    ts = sc_est(&e, 32, 1, 6, 2500, 150, &v, &u);
    CHECK(ts == SC_TACH_NONE && v == 0.0f, "one edge in the ring and a valid IC period: no reading (20008-cl used the period)"); }

  printf(fails ? "%d FAILURES\n" : "ALL PASS\n", fails);
  return fails ? 1 : 0;
}
