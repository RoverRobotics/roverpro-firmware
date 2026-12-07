/* Native tests of the 20008-cl additions in closed_loop_control/speed_ctrl.c:
 * edge ring, multi-edge estimate, friction blend, ka, slew-aware integration,
 * start without P, and the 20007 safety behaviour with all of them on. */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "speed_ctrl.h"
#include "fw_params.h"

static int fails = 0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

static void defaults(sc_gains_t *g, int side) {
  memset(g, 0, sizeof *g);   /* as closed_loop_apply_params() with the table defaults */
  g->kp = fwp_meta[FWP_KP].def * 1e-4f; g->ki = fwp_meta[FWP_KI].def * 1e-3f;
  g->ks = fwp_meta[side ? FWP_KS_R : FWP_KS_L].def * 0.1f; g->ks_rev = fwp_meta[side ? FWP_KS_R_REV : FWP_KS_L_REV].def * 0.1f;
  g->kv = fwp_meta[side ? FWP_KV_R : FWP_KV_L].def * 1e-5f;
  g->i_max = fwp_meta[FWP_I_MAX].def; g->u_max = fwp_meta[FWP_U_MAX].def; g->alpha = fwp_meta[FWP_MEAS_ALPHA].def * 1e-3f;
  g->accel = fwp_meta[FWP_SP_ACCEL].def; g->decel = fwp_meta[FWP_SP_DECEL].def; g->u_slew = fwp_meta[FWP_U_SLEW].def;
  g->tach_fault_u = fwp_meta[FWP_TACH_FAULT_U].def; g->tach_fault_n = fwp_meta[FWP_TACH_FAULT_MS].def / 10u;
  g->ks_run = fwp_meta[side ? FWP_KS_RUN_R : FWP_KS_RUN_L].def * 0.1f;
  g->ks_run_rev = fwp_meta[side ? FWP_KS_RUN_R_REV : FWP_KS_RUN_L_REV].def * 0.1f;
  g->v_break = fwp_meta[FWP_V_BREAK].def; g->ka = fwp_meta[FWP_KA].def * 1e-6f;
  g->kv_hi = fwp_meta[FWP_KV_HI].def * 1e-5f; g->v_knee = fwp_meta[FWP_V_KNEE].def;
  g->kp_lo = fwp_meta[FWP_KP_LO].def * 1e-4f; g->v_sched = fwp_meta[FWP_V_SCHED].def;
  g->flags = 3;   /* the 20008 default (bits 0/1); 2.0.9 defaults to 15, this suite checks the 20008 additions */
}

static void edges_from(sc_edges_t *e, const uint16_t *ts_oldest_first, int n, uint16_t now) {
  sc_ring_t r; memset(&r, 0, sizeof r);
  for (int i = 0; i < n; i++) sc_ring_push(&r, ts_oldest_first[i]);
  sc_ring_copy(&r, e); e->now = now;
}

int main(void) {
  sc_edges_t e; float v; uint8_t used, ts;

  /* --- ring ------------------------------------------------------------ */
  { sc_ring_t r; memset(&r, 0, sizeof r); int i;
    for (i = 0; i < 11; i++) sc_ring_push(&r, (uint16_t)(100 * i));
    sc_ring_copy(&r, &e);
    CHECK(e.n == SC_RING_N && e.ts[0] == 1000 && e.ts[7] == 300, "ring keeps the newest 8 captures, newest first");
    sc_ring_reset(&r); sc_ring_copy(&r, &e);
    CHECK(e.n == 0, "ring reset empties it"); }

  /* --- estimate ------------------------------------------------------- */
  { uint16_t t[8]; int i;
    /* 2000 ERPM = 625 ticks per edge, every other edge 62 ticks late: intervals alternate +-10 % */
    for (i = 0; i < 8; i++) t[i] = (uint16_t)(1000 + 625 * i + ((i & 1) ? 62 : 0));
    edges_from(&e, t, 8, (uint16_t)(t[7] + 100));
    ts = sc_est(&e, 563, 1, 6, 4000, 150, &v, &used);
    CHECK(ts == SC_TACH_OK && used == 6 && fabsf(v - 2000.0f) < 25.0f, "6 intervals averaged: alternating 10 % spacing error cancels to < 1.3 %");
    ts = sc_tach(563, 0, 1, &v);
    CHECK(fabsf(v - 2000.0f) > 150.0f, "  (the 20007 single period reads the 10 % error)");
    ts = sc_est(&e, 563, 1, 6, 1300, 150, &v, &used);
    CHECK(used == 2, "window 1300 ticks (20.8 ms) limits the average to 2 intervals");
    ts = sc_est(&e, 563, -1, 6, 4000, 150, &v, &used);
    CHECK(v < -1975.0f, "sign applied");
    /* wrap of Timer5 */
    for (i = 0; i < 8; i++) t[i] = (uint16_t)(65535u - 1000u + 625u * (unsigned)i);
    edges_from(&e, t, 8, (uint16_t)(t[7] + 10));
    ts = sc_est(&e, 625, 1, 7, 6000, 150, &v, &used);
#ifdef SC_EST_RC2
    CHECK(ts == SC_TACH_OK && used == 6 && fabsf(v - 2000.0f) < 0.5f, "Timer5 wrap inside the window: exact (2.0.8-rc2: even count, 6 of 7)");
#else
    CHECK(ts == SC_TACH_OK && used == 7 && fabsf(v - 2000.0f) < 0.5f, "Timer5 wrap inside the window: exact");
#endif
    /* decay: no edge for 3 mean periods -> at most 1.5 edges per elapsed time */
    edges_from(&e, t, 8, (uint16_t)(t[7] + 3 * 625));
    ts = sc_est(&e, 625, 1, 6, 6000, 150, &v, &used);
    CHECK(fabsf(v - 1000.0f) < 1.0f, "3 periods without an edge: 1.5 / 3 of the speed");
    edges_from(&e, t, 8, (uint16_t)(t[7] + 900));
    ts = sc_est(&e, 625, 1, 6, 6000, 150, &v, &used);
    CHECK(fabsf(v - 2000.0f) < 0.5f, "1.44 periods without an edge: no decay yet (margin 1.5)");
    /* no ring data */
    edges_from(&e, t, 1, (uint16_t)(t[0] + 50000));
    ts = sc_est(&e, 1250, 1, 6, 6000, 150, &v, &used);
#ifdef SC_EST_RC2
    CHECK(ts == SC_TACH_NONE && v == 0.0f && used == 0, "fewer than 2 edges: no reading (2.0.8-rc2; the first 2.0.8 candidate held the IC period)");
    /* 2 edges: one interval; 3 edges: two intervals even beyond the window */
    edges_from(&e, t, 2, (uint16_t)(t[1] + 10));
    ts = sc_est(&e, 625, 1, 6, 300, 150, &v, &used);
    CHECK(ts == SC_TACH_OK && used == 1 && fabsf(v - 2000.0f) < 0.5f, "2 edges: one interval");
    edges_from(&e, t, 3, (uint16_t)(t[2] + 10));
    ts = sc_est(&e, 625, 1, 6, 300, 150, &v, &used);
    CHECK(ts == SC_TACH_OK && used == 2 && fabsf(v - 2000.0f) < 0.5f, "3 edges, window shorter than one interval: still a full cycle (2 intervals)");
#else
    CHECK(ts == SC_TACH_OK && fabsf(v - 1000.0f) < 0.01f && used == 1, "fewer than 2 edges: the IC period, as 20007");
#endif
    ts = sc_est(&e, 65534, 1, 6, 6000, 150, &v, &used);
    CHECK(ts == SC_TACH_NONE && v == 0.0f, "stale period: no reading, 0");
    ts = sc_est(&e, 65535, 1, 6, 6000, 150, &v, &used);
    CHECK(ts == SC_TACH_NONE && v == 0.0f, "first edge / direction filter: no reading, 0");
    ts = sc_est(&e, 10, 1, 6, 6000, 150, &v, &used);
    CHECK(ts == SC_TACH_BAD, "implausible period: BAD, as 20007");
    for (i = 0; i < 8; i++) t[i] = (uint16_t)(5 * i);
    edges_from(&e, t, 8, 100);
    ts = sc_est(&e, 25, 1, 6, 6000, 150, &v, &used);
    CHECK(ts == SC_TACH_BAD, "implausible averaged span: BAD");
    /* 3.1 m/s = 43 664 ERPM = 28.6 ticks per edge: 7 intervals = 200 ticks, quantisation 0.5 % */
    for (i = 0; i < 8; i++) t[i] = (uint16_t)floor(1000 + 28.627 * i);
    edges_from(&e, t, 8, (uint16_t)(t[7] + 5));
    ts = sc_est(&e, 28, 1, 7, 2500, 150, &v, &used);
#ifdef SC_EST_RC2
    CHECK(used == 6 && fabsf(v - 43664.0f) / 43664.0f < 0.007f, "3.1 m/s: 6 intervals within 0.7 % (single period: 3.5 % steps)");
#else
    CHECK(fabsf(v - 43664.0f) / 43664.0f < 0.006f, "3.1 m/s: 7 intervals within 0.6 % (single period: 3.5 % steps)");
#endif
  }

  /* --- controller ----------------------------------------------------- */
  { sc_gains_t g; sc_side_t s; float u;
    defaults(&g, 0); sc_reset(&s, &g); s.meas = 0;
    u = sc_step(&s, &g, 2817.0f, 0.0f, SC_TACH_NONE, 0, 0);
    CHECK(u > 0.0f && u <= g.ks + g.u_slew * SC_DT_S + 0.01f, "start: effort within kS + one rise step");
    CHECK(fabsf(s.integ) < 1e-6f, "start without a reading: no integration while the first two edges are due");
    { int k; for (k = 0; k < 30; k++) u = sc_step(&s, &g, 2817.0f, 0.0f, SC_TACH_NONE, 0, 0); }
    CHECK(s.integ > 0.0f, "no reading after 0.3 s: the integral raises the effort (break-away search)");
    u = sc_step(&s, &g, 0.0f, 2800.0f, SC_TACH_OK, 0, 0);
    CHECK(u == 0.0f && s.integ == 0.0f && s.sp == 0.0f, "zero command: effort 0 and I = 0 on the same sample (all 20008 features on)");
    sc_step(&s, &g, 7042.0f, 7000.0f, SC_TACH_OK, 0, 0);
    u = sc_step(&s, &g, 7042.0f, 7000.0f, SC_TACH_OK, 0, 1);
    CHECK(u == 0.0f, "stop_now (watchdog, battery trip, hold-off): effort 0 at once");
    /* ka: FF follows the setpoint ramp; never against the setpoint on a fast reduction */
    defaults(&g, 0); sc_reset(&s, &g); s.meas = 5000;
    { int k; for (k = 0; k < 100; k++) u = sc_step(&s, &g, 7042.0f, 7042.0f, SC_TACH_OK, 0, 0); }
    g.decel = 0;
    u = sc_step(&s, &g, 1408.0f, 7042.0f, SC_TACH_OK, 0, 0);
    CHECK(u >= 1.0f, "setpoint 0.5 -> 0.1 m/s unlimited: ka clamp keeps the effort >= 1 duty in the setpoint direction");
    defaults(&g, 0); sc_reset(&s, &g); s.meas = 0;
    { int k, against = 0; float sp = 5000;
      for (k = 0; k < 400; k++) { if (k == 200) sp = -5000; u = sc_step(&s, &g, sp, k < 200 ? 4000.0f : -1000.0f, SC_TACH_OK, 0, 0);
        if (u * s.sp < 0) against++; }
      CHECK(against == 0, "slewed reversal: never drives against the setpoint"); }
    /* slew-aware integration: noisy reading around the setpoint at the rise limit keeps I unbiased */
    defaults(&g, 0); sc_reset(&s, &g);
    { int k; double ia = 0, ib = 0; uint32_t r = 12345;
      sc_gains_t g7 = g; sc_side_t s7; g7.flags = 0; sc_reset(&s7, &g7);
      /* start at steady state (setpoint reached, effort = feedforward) */
      s.sp = s7.sp = 7042.0f; s.sp_prev = s7.sp_prev = 7042.0f;
      s.u = s7.u = g.ks_run + g.kv * 7042.0f;
      for (k = 0; k < 600; k++) {
        r = r * 1103515245u + 12345u; float n = ((float)((r >> 8) & 0xFFFF) / 65535.0f - 0.5f) * 0.3f * 7042.0f;
        sc_step(&s, &g, 7042.0f, 7042.0f + n, SC_TACH_OK, 0, 0);
        sc_step(&s7, &g7, 7042.0f, 7042.0f + n, SC_TACH_OK, 0, 0);
        if (k >= 300) { ia += s.integ; ib += s7.integ; } }
      printf("      mean I over 3 s with +-15 %% reading noise: slew-aware %.1f, 20007 rule %.1f duty\n", ia / 300, ib / 300);
      CHECK(fabs(ia / 300) < 0.5 * fabs(ib / 300) && ib / 300 < -2.0, "slew-aware integration: the 20007 rule winds I down on noise, 20008 does not"); }
    /* break-away blend (V_BREAK) */
    defaults(&g, 0); g.v_break = 400; g.ka = 0; g.kp = 0; g.ki = 0; g.u_slew = 0; g.accel = 0;
    sc_reset(&s, &g); s.meas = 0;
    u = sc_step(&s, &g, 563.0f, 0.0f, SC_TACH_NONE, 0, 0);
    CHECK(fabsf(u - (64.0f + 0.01843f * 563.0f)) < 0.05f, "V_BREAK: standstill uses the break-away kS");
    s.meas = 400; u = sc_step(&s, &g, 563.0f, 400.0f, SC_TACH_OK, 0, 0);
    CHECK(fabsf(u - (60.6f + 0.01843f * 563.0f)) < 0.05f, "V_BREAK: moving at V_BREAK uses the running kS");
    /* kV_hi */
    defaults(&g, 0); g.kv_hi = 0.0046f; g.ka = 0; g.kp = 0; g.ki = 0; g.u_slew = 0; g.accel = 0;
    sc_reset(&s, &g); s.meas = 30000;
    u = sc_step(&s, &g, 30000.0f, 30000.0f, SC_TACH_OK, 0, 0);
    CHECK(fabsf(u - (60.6f + 0.01843f * 30000.0f + 0.0046f * 16000.0f)) < 0.1f, "KV_HI adds above V_KNEE");
  }

  /* --- every 20008 parameter at 0 is the 20007 controller ---------------
   * (test_ctrl.c runs the whole 20007 suite on this tree with the new fields 0) */
  CHECK(fwp_meta[FWP_EST_EDGES].min == 0 && fwp_meta[FWP_KS_RUN_L].min == 0 && fwp_meta[FWP_KA].min == 0 &&
        fwp_meta[FWP_CL_FLAGS].min == 0 && fwp_meta[FWP_KV_HI].min == 0 && fwp_meta[FWP_KP_LO].min == 0 && fwp_meta[FWP_V_BREAK].min == 0,
        "every 20008 feature can be switched off by a parameter write");

  printf(fails ? "%d FAILURES\n" : "ALL PASS\n", fails);
  return fails ? 1 : 0;
}
