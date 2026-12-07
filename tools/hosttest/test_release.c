/* 2.0.9: hand-hold / blocked track and release.
 *
 * Bench-like plants, run through the
 * real IC1_ISR + IC_UpdatePeriods (extracted), sc_est, sc_plaus and sc_step, glue as
 * device_robot_motor_loop.c for the LEFT side (DIRO 0 = forward):
 *   FREE  : the jack track, dv/dt = (vss(u) - v) / tau, vss = (|u| - 60) / 0.0185, tau 0.05 s
 *           (on a jack: 296 duty -> 0.636 m/s reading, 146 -> 3200 ERPM, 78 -> 844)
 *   HAND  : compliant hand: x = x0 + C max(0, u - 70) + A sin(2 pi f t) (edges)
 *   BLOCK : rigid stop with hall chatter while |u| > 100
 *   ROCK  : rigid stop, rock pair (back, forward) every 30 ms while |u| > 100
 *   DEAD  : rigid stop, no edges
 * The track drives free first (PRE s, i_run learned unless PRE is short), is held for HOLD s,
 * then released (FREE).  Original bench target: after a release the peak <= 2 x sp and
 * below 1.2 x sp within 0.3 s; a blocked track falls back to FF within a bounded time.
 * The checks below say where 2.0.9 keeps pushing instead (no FF-only fallback while held).
 * Numbers in parentheses are for comparison only: "base rules" = an earlier development image of
 * 2.0.9 with the start cap and the no-reading guard but without the release and keep-pushing rules.
 */
#include <stdio.h>
#include <stdint.h>
#include <limits.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#undef UINT_MAX
#define UINT_MAX 65535u
#define MAX_NUM_IC_PINS 9
#define T4_TICKS_PER_MS 4
#define STALL_PROTECTION_CYCLES 5
#define __builtin_disi(x)
#define Nop()
#define NO 0
#define YES 1
static unsigned _IC1IF, IC1BUF, M1_DIRO;
#include "speed_ctrl.h"
#include "tach_extracted.c"

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } else printf("ok  : %s\n", m); } while (0)

static double T, t4acc;
static uint16_t t5(double t) { return (uint16_t)((uint64_t)floor(t * 62500.0) & 0xFFFFu); }
static void edge(double t, int fwd) { M1_DIRO = fwd ? 0u : 1u; IC1BUF = t5(t); IC1_ISR(); }

static sc_side_t S; static sc_gains_t G; static sc_plaus_t PL;
static uint8_t FL = 15;

static void init(uint8_t flags, float tfu)
{
  FL = flags;
  memset(&G, 0, sizeof G);
  G.kp = 250e-4f; G.ki = 60e-3f; G.ks = 64.0f; G.ks_rev = 72.0f; G.kv = 1843e-5f;
  G.i_max = 1000; G.u_max = 1000; G.alpha = 0; G.accel = 20000; G.decel = 28000;
  G.tach_fault_u = tfu; G.tach_fault_n = 50; G.ilim = 0; G.u_slew = 660;
  G.ks_run = 60.6f; G.ks_run_rev = 59.6f; G.v_knee = 14000; G.ka = 900e-6f; G.flags = flags;
  memset(&S, 0, sizeof S); sc_init_learned(&S); sc_reset(&S, &G);
  memset(&PL, 0, sizeof PL);
  timeouts[0] = 250; elapsed_times[0] = 0; periods[0] = UINT_MAX - 1; measuredMotorDirection[0] = 0;
  edge_ring[0].n = 0; ic_edge_age[0] = 0xFFFFFFFFu; ic_back[0] = 0; ic_sp_diro[0] = 0xFF; ic_skip[0] = 0;
  ic_dir_glitch_tol = (flags & SC_FL_DIRGLITCH) ? 1u : 0u;
  ic_pos[0] = 0; ic_prog_seen[0] = 0; ic_prog_age[0] = 0xFFFFFFFFu;
}

/* one controller sample, as handle_closed_loop_control (left side) */
static float ctl(float sp, float *rd)
{
  sc_edges_t e; uint8_t used, ts; float v;
  int8_t sign = measuredMotorDirection[0] > 0 ? -1 : 1;
  sc_ring_copy(&edge_ring[0], &e); e.now = t5(T);
  ts = sc_est(&e, periods[0], sign, 6, 2500, 150, &v, &used);
  if (FL & SC_FL_DIRGLITCH) {
    PL.open = sc_kick_window(&S, sp);   /* the command */
    v = sc_plaus(&PL, v, sp, ts);
    ic_sp_diro[0] = sp > 0 ? 0u : sp < 0 ? 1u : 0xFFu;
  } else { PL.run = 0; PL.last = v; }
  { uint32_t age = ic_edge_age[0]; S.since_edge = age > 39516u ? 10.0f : (float)age * (1.0f / 3951.6f); }
  S.pos = (int16_t)ic_pos[0]; S.pos_ok = 1;     /* left: DIRO 0 = forward = + */
  *rd = v;
  return sc_step(&S, &G, sp, v, ts, 0, 0);
}

enum { FREE, HAND, BLOCK, ROCK, DEAD };
static const char *mname[] = {"free", "hand", "block", "rock", "dead"};
typedef struct {
  double pk_true, pk_read;      /* x sp, within 3 s after the release */
  double t12_true, t12_read;    /* last time (s after the release) above 1.2 x sp, -1 = never */
  double u_rel;                 /* |u| at the release */
  double umax_hold;             /* highest |u| while held */
  double lat_t;                 /* first fallback (latch) after the hold began, s; -1 none */
  double u_end;                 /* |u| at the end of the hold */
  double np_t;                  /* first no-progress report after the hold began, s; -1 none */
  int np_cnt;                   /* report episodes over the whole run */
  double ex_true;               /* travel above 1.2 x sp within 3 s after the release (s x sp) */
} res_t;

static double SP = 845, HC = 0.01, HA = 0.3, HF = 6.0;   /* env HC HA HF */
static int verbose = 0;
static float TFU = 400;   /* env TFU: 150 with flags 3 = the 2.0.8 controller */

/* drive free for pre s, hold (mode) for hold s, then free for post s; sp2 from jump_t on */
static res_t run(int mode, double pre, double hold, double post, double jump_t, double sp2)
{
  res_t r; memset(&r, 0, sizeof r); r.lat_t = -1; r.t12_true = r.t12_read = -1; r.np_t = -1;
  double dt = 1e-4, x = 0.3, v = 0, xanch = 0, u = 0, ph0 = 0, next_rock = -1; long xk = 0; int k = 0;
  int sub = 0, ms = 0, prev = FREE, rocks = 0; float rd = 0;
  double rel = pre + hold, tend = pre + hold + post;
  T = 0; t4acc = 0;
  while (T < tend) {
    int m = (T >= pre && T < rel) ? mode : FREE;
    double sp = (jump_t > 0 && T >= jump_t) ? sp2 : SP;
    if (m != prev) { v = 0; ph0 = T; xanch = floor(x) + 0.85; next_rock = -1; prev = m; }
    double ua = fabs(u), sg = u >= 0 ? 1 : -1;
    if (m == FREE) {
      double vss = ua > 60 ? sg * (ua - 60) / 0.0185 : 0;
      v += (vss - v) * dt / 0.05;
      if (ua <= 60 && fabs(v) < 5) v = 0;
      x += v / 20.0 * dt;
    } else if (m == HAND) {
      x = xanch + HC * (ua > 70 ? ua - 70 : 0) + HA * sin(2 * M_PI * HF * (T - ph0));
    } else if (m == BLOCK) {
      x = xanch + (ua > 100 ? HA * sin(2 * M_PI * HF * (T - ph0)) : 0);
    } else if (m == ROCK) {   /* a back / forward pair, 15 ms apart */
      if (ua > 100) { if (next_rock < 0) next_rock = T + 0.015; } else next_rock = -1;
      if (next_rock >= 0 && T >= next_rock) { edge(T, (k++ & 1) ? 1 : 0); next_rock += 0.015; rocks++; }
    }
    if (m != ROCK) {
      long kk = (long)floor(x);
      while (kk > xk) { xk++; edge(T, 1); }
      while (kk < xk) { xk--; edge(T, 0); }
    }
    T += dt; sub++;
    t4acc += 3951.6 * dt; while (t4acc >= 1.0) { time++; t4acc -= 1.0; }
    if (sub % 10 == 0) {
      IC_UpdatePeriods(); ms++;
      if (ms % 10 == 0) {
        u = ctl((float)sp, &rd);
        double tr = T - rel, tv = (m == FREE ? v : 0);
        if (m != FREE) { if (fabs(u) > r.umax_hold) r.umax_hold = fabs(u); r.u_end = fabs(u); }
        if (T >= pre && r.lat_t < 0 && (S.faults & SC_F_TACH)) r.lat_t = T - pre;
        if (T >= pre && r.np_t < 0 && S.np) r.np_t = T - pre;
        r.np_cnt = S.np_cnt;
        if (fabs(tr) < 0.005) r.u_rel = fabs(r.u_end);
        if (tr > 0 && tr < 3.0 && hold > 0) {
          if (tv / sp > r.pk_true) r.pk_true = tv / sp;
          if (rd / sp > r.pk_read) r.pk_read = rd / sp;
          if (tv > 1.2 * sp) { r.t12_true = tr; r.ex_true += (tv - 1.2 * sp) / sp * 0.01; }
          if (rd > 1.2 * sp) r.t12_read = tr;
        }
        if (verbose && (verbose > 1 || (tr > -0.1 && tr < 0.5)))
          printf("   t %6.3f rel %+.2f %-5s true %7.0f read %7.0f u %6.1f I %6.1f stuck %u lat %u nofb %u\n",
                 T, tr, mname[m], tv, rd, u, S.integ, S.stuck, S.latched, S.nofb);
      }
    }
  }
  (void)rocks;
  return r;
}

static void row(const char *tag, res_t r)
{
  printf("     %-44s held max |u| %4.0f at release %4.0f fallback %5.2f s report %5.2f s | after release: true peak %5.2fx read peak %5.2fx, > 1.2x until %+.2f s (read %+.2f s)\n",
         tag, r.umax_hold, r.u_rel, r.lat_t, r.np_t, r.pk_true, r.pk_read, r.t12_true, r.t12_read);
}

int main(void)
{
  if (getenv("V")) verbose = atoi(getenv("V"));
  if (getenv("TFU")) TFU = (float)atof(getenv("TFU"));
  if (getenv("HC")) HC = atof(getenv("HC"));
  if (getenv("HA")) HA = atof(getenv("HA"));
  if (getenv("HF")) HF = atof(getenv("HF"));
  if (getenv("ONE")) {   /* debug: ONE=mode,flags,sp,pre,hold */
    int mo, fl; double sp, pre, hold;
    if (sscanf(getenv("ONE"), "%d,%d,%lf,%lf,%lf", &mo, &fl, &sp, &pre, &hold) == 5) {
      SP = sp; init((uint8_t)fl, 400); row("one", run(mo, pre, hold, 3.0, -1, 0));
    }
    return 0;
  }
  printf("== hand hold / blocked track and release (bench-like plants), left side, TACH_FAULT_U 400\n");
  /* -------- release after a hold -------- */
  const double sps[2] = {845, 2817};                 /* 0.06 / 0.2 m/s */
  const double holds[3] = {1.0, 2.0, 5.0};
  const int modes[3] = {HAND, BLOCK, ROCK};
  double worst_pk = 0, worst_t12 = -1, worst_pk_un = 0, worst_t12_un = -1, worst_short_t12 = -1;
  double f3_t12 = -1, f3_pk5 = 0, f3_pk12 = 0;   /* flags 3: duration, 5 s-hold peak, 1-2 s-hold peak */
  double f3_t12_rep = -1, f3_t12_norep = -1;     /* flags 3 duration after holds the report saw (>= 0.2 s) / did not */
  double worst_pk_all = 0;
  char tag[96];
  for (int f = 0; f < 2; f++) {
    uint8_t fl = f ? 15 : 3;
    for (int i = 0; i < 2; i++) for (int mi = 0; mi < 3; mi++) for (int h = 0; h < 3; h++) {
      for (int pre = 0; pre < 2; pre++) {      /* i_run learned (2 s free first) / not (0.3 s) */
        SP = sps[i]; init(fl, TFU);
        res_t r = run(modes[mi], pre ? 2.0 : 0.3, holds[h], 3.0, -1, 0);
        snprintf(tag, sizeof tag, "flags %2u %.2f m/s %-5s hold %.0f s %s", fl, sps[i] / 14085.0, mname[modes[mi]], holds[h], pre ? "" : "(i_run unlearned)");
        row(tag, r);
        if (fl == 3) {
          double tt = r.t12_true > r.t12_read ? r.t12_true : r.t12_read;
          double pp = r.pk_true > r.pk_read ? r.pk_true : r.pk_read;
          if (tt > f3_t12) f3_t12 = tt;
          if (holds[h] > 4 && pp > f3_pk5) f3_pk5 = pp;
          if (holds[h] < 4 && pp > f3_pk12) f3_pk12 = pp;
          if (r.lat_t < 0) {   /* released while still pushing (not after the no-reading guard) */
            if (r.np_t >= 0 && r.np_t <= holds[h] - 0.2) { if (tt > f3_t12_rep) f3_t12_rep = tt; }
            else if (tt > f3_t12_norep) f3_t12_norep = tt;
          }
        } else {
          double *pk = pre ? &worst_pk : &worst_pk_un, *t12 = pre ? &worst_t12 : &worst_t12_un;
          double tt = r.t12_true > r.t12_read ? r.t12_true : r.t12_read;
          double pp = r.pk_true > r.pk_read ? r.pk_true : r.pk_read;
          if (pp > *pk) *pk = pp;
          if (tt > *t12) *t12 = tt;
          if (pp > worst_pk_all) worst_pk_all = pp;
        }
      }
    }
  }
  printf("     worst flags 15, 0.06/0.2 m/s, hand/block/rock, 1/2/5 s holds: peak %.2fx, > 1.2x until %+.2f s (i_run unlearned: %.2fx, %+.2f s)\n",
         worst_pk, worst_t12, worst_pk_un, worst_t12_un);
  printf("     worst flags 3: > 1.2x until %+.2f s; peak after a 5 s hold %.2fx, after a 1..2 s hold %.2fx (the integral's effort at the release)\n",
         f3_t12, f3_pk5, f3_pk12);
  printf("     flags 3, released while still pushing: > 1.2x until %+.2f s after holds the report saw >= 0.2 s before the release, %+.2f s after the others\n",
         f3_t12_rep, f3_t12_norep);
  /* very short holds: released during the kick (the same as a ground break-away; info + duration bound) */
  double short_pk = 0;
#define NSH 6   /* + 0.4 / 0.6 / 0.7 s (peaks between coarser samples) */
#define NSHS 4   /* + 0.04 / 0.10 m/s */
  for (int f = 0; f < 2; f++) for (int i = 0; i < NSHS; i++) for (int h = 0; h < NSH; h++) {
    const double hs[6] = {0.2, 0.35, 0.5, 0.4, 0.6, 0.7}, shs[4] = {845, 2817, 563, 1408};
    SP = shs[i]; init(f ? 15 : 3, TFU);
    res_t r = run(HAND, 2.0, hs[h], 3.0, -1, 0);
    snprintf(tag, sizeof tag, "flags %2u %.2f m/s hand hold %.2f s (kick)", f ? 15 : 3, SP / 14085.0, hs[h]);
    row(tag, r);
    double tt = r.t12_true > r.t12_read ? r.t12_true : r.t12_read;
    if (f && tt > worst_short_t12) worst_short_t12 = tt;
    if (f && r.pk_true > short_pk) short_pk = r.pk_true;
  }
  /* below 0.04 m/s (the very-low-speed band) no overspeed rule acts: reported, held to "not worse
   * than the base rules".  An absolute threshold there (1000..1400 ERPM) re-stalled the low plants
   * of test_stickslip (stopped 16 -> 33 %), so it is not in the firmware */
  double lo_pk = 0, lo_t12 = -1;
  for (int f = 0; f < 2; f++) for (int i = 0; i < 2; i++) for (int mi = 0; mi < 3; mi++) for (int h = 0; h < 3; h++) {
    const double lsp[2] = {282, 423};
    SP = lsp[i]; init(f ? 15 : 3, TFU);
    res_t r = run(modes[mi], 2.0, holds[h], 3.0, -1, 0);
    double tt = r.t12_true > r.t12_read ? r.t12_true : r.t12_read, pp = r.pk_true > r.pk_read ? r.pk_true : r.pk_read;
    if (pp > lo_pk) lo_pk = pp;
    if (tt > lo_t12) lo_t12 = tt;
  }
  printf("     below 0.04 m/s (0.02/0.03 m/s, flags 3/15, hand/block/rock, 1/2/5 s holds): worst peak %.2fx, > 1.2x until %+.2f s (base rules: 46x, 3.0 s)\n", lo_pk, lo_t12);
  /* release during the kick below / at 0.04 m/s, flags 15 (the very-low-speed band) */
  double lk_pk = 0, lk_t12 = -1, lk_pk4 = 0, lk_t124 = -1;
  {
    const double lsp[3] = {282, 423, 563}, lh[5] = {0.3, 0.45, 0.6, 0.75, 0.9};
    for (int i = 0; i < 3; i++) for (int mi = 0; mi < 3; mi++) for (int h = 0; h < 5; h++) {
      SP = lsp[i]; init(15, TFU);
      res_t r = run(modes[mi], 2.0, lh[h], 3.0, -1, 0);
      double tt = r.t12_true > r.t12_read ? r.t12_true : r.t12_read, pp = r.pk_true > r.pk_read ? r.pk_true : r.pk_read;
      if (i < 2) { if (pp > lk_pk) lk_pk = pp; if (tt > lk_t12) lk_t12 = tt; }
      else { if (pp > lk_pk4) lk_pk4 = pp; if (tt > lk_t124) lk_t124 = tt; }
      if (verbose) { snprintf(tag, sizeof tag, "flags 15 %.3f m/s %-5s hold %.2f s (low band)", SP / 14085.0, mname[modes[mi]], lh[h]); row(tag, r); }
    }
    printf("     release during the kick, flags 15, hand/block/rock 0.3..0.9 s: 0.02/0.03 m/s worst peak %.2fx, > 1.2x until %+.2f s; 0.04 m/s %.2fx, %+.2f s (base rules: 16x / 2.5 s at 0.02, 11x / 2.2 s at 0.03)\n",
           lk_pk, lk_t12, lk_pk4, lk_t124);
  }
  /* held from the START of the command (the start cap counts OK
   * readings only, so a hold from the start kept it on and hid the release from P and the overspeed rule) */
  double fs_pk15 = 0, fs_t15 = -1, fs_pk3 = 0, fs_t3 = -1, fs_pkh = 0, fs_th = -1;   /* hands apart */
  {
    const double fsp[3] = {845, 1408, 2817}, fh[2] = {1.0, 2.0};
    for (int f = 0; f < 2; f++) for (int i = 0; i < 3; i++) for (int mi = 0; mi < 3; mi++) for (int h = 0; h < 2; h++) {
      SP = fsp[i]; init(f ? 15 : 3, TFU);
      res_t r = run(modes[mi], 0.0, fh[h], 3.0, -1, 0);
      double tt = r.t12_true > r.t12_read ? r.t12_true : r.t12_read, pp = r.pk_true > r.pk_read ? r.pk_true : r.pk_read;
      snprintf(tag, sizeof tag, "flags %2u %.2f m/s %-5s hold %.0f s FROM START", f ? 15 : 3, SP / 14085.0, mname[modes[mi]], fh[h]);
      row(tag, r);
      /* hands, and a 1 s rigid / chattering block at 0.06 m/s (the bound leg needs SC_ST_BND_N samples at
       * the bound; at 0.06 m/s a chattering block gets there after ~1 s), are bounded by the base rules' numbers only here */
      if (f && (modes[mi] == HAND || (i == 0 && h == 0 && modes[mi] == BLOCK))) { if (pp > fs_pkh) fs_pkh = pp; if (tt > fs_th) fs_th = tt; }
      else if (f) { if (pp > fs_pk15) fs_pk15 = pp; if (tt > fs_t15) fs_t15 = tt; }
      else { if (pp > fs_pk3) fs_pk3 = pp; if (tt > fs_t3) fs_t3 = tt; }
    }
    printf("     held from the command start: flags 15 block/rock worst peak %.2fx, > 1.2x until %+.2f s; hand (+ 1 s block at 0.06 m/s) %.2fx, %+.2f s; flags 3 %.2fx, %+.2f s\n",
           fs_pk15, fs_t15, fs_pkh, fs_th, fs_pk3, fs_t3);
  }
  /* -------- blocked track: fallback -------- */
  printf("== blocked track (no release): time to fall back to FF, effort\n");
  double fb15 = 0, fb3 = 0, u15 = 0, u3 = 0, ujump = 0, fbjump = 0; int dead_ok = 1;
  double u15_min = 1e9, u3_maxmin = 1e9, np_worst = 0, fb3_min = 99; int np_all = 1, fb15_any = 0, fbjump15 = 0;
  for (int f = 0; f < 2; f++) for (int i = 0; i < 2; i++) for (int mi = 0; mi < 3; mi++) {
    SP = sps[i]; init(f ? 15 : 3, TFU);
    res_t r = run(modes[mi], 2.0, 8.0, 0.0, -1, 0);
    snprintf(tag, sizeof tag, "flags %2u %.2f m/s %-5s 8 s", f ? 15 : 3, sps[i] / 14085.0, mname[modes[mi]]);
    printf("     %-34s fallback after %5.2f s, max |u| %4.0f, |u| at the end %4.0f, report after %5.2f s (episodes %d)\n", tag, r.lat_t, r.umax_hold, r.u_end, r.np_t, r.np_cnt);
    double lt = r.lat_t < 0 ? 99 : r.lat_t;
    if (f) { if (r.lat_t >= 0) fb15_any = 1; if (r.u_end < u15_min) u15_min = r.u_end; }
    else { if (r.umax_hold < u3_maxmin) u3_maxmin = r.umax_hold; if (lt < fb3_min) fb3_min = lt; }
    if (r.np_t < 0) np_all = 0; else if (r.np_t > np_worst) np_worst = r.np_t;
    if (f) { if (lt > fb15) fb15 = lt; if (r.u_end > u15) u15 = r.u_end; }
    else { if (lt > fb3) fb3 = lt; if (r.u_end > u3) u3 = r.u_end; }
  }
  for (int f = 0; f < 2; f++) {   /* command jump to 2 m/s while blocked */
    SP = 845; init(f ? 15 : 3, TFU);
    res_t r = run(BLOCK, 2.0, 6.0, 0.0, 3.5, 28000);
    printf("     flags %2u block, command 0.06 -> 2 m/s at +1.5 s: fallback after %.2f s, max |u| %4.0f, |u| at the end %4.0f\n",
           f ? 15 : 3, r.lat_t, r.umax_hold, r.u_end);
    if (f && r.umax_hold > ujump) ujump = r.umax_hold;
    if (f && r.lat_t >= 0) fbjump15 = 1;
    if ((r.lat_t < 0 ? 99 : r.lat_t) > fbjump) fbjump = r.lat_t < 0 ? 99 : r.lat_t;
  }
  {   /* dead sensor-like rigid stop, no edges at all: the no-reading guard with its retries */
    SP = 845; init(15, TFU);
    res_t r = run(DEAD, 2.0, 8.0, 0.0, -1, 0);
    printf("     flags 15 dead (no edges) 8 s: first fallback %.2f s, max |u| %.0f\n", r.lat_t, r.umax_hold);
    dead_ok = r.lat_t > 0 && r.lat_t < 1.5 && r.umax_hold <= 400.5;   /* the no-reading guard (no edge: no kick ceiling, the kick reaches 400) */
  }
  int np_free = 0;
  /* free running at 0.06 / 0.2 / 0.6 m/s with flags 3 and 15, no hold: the report never fires */
  {
    const double fsp[3] = {845, 2817, 8451};
    for (int f = 0; f < 2; f++) for (int i = 0; i < 3; i++) {
      SP = fsp[i]; init(f ? 15 : 3, TFU);
      res_t r = run(FREE, 1.0, 0.0, 6.0, -1, 0);
      np_free += r.np_cnt;
    }
    printf("     free running 7 s at 0.06/0.2/0.6 m/s, flags 3/15: report episodes %d\n", np_free);
  }
  /* the track keeps being pushed while held, so the effort at the release (and
   * with it the physical peak, which comes 20..30 ms before the first reading) is not bounded;
   * what is bounded is how long it lasts.  The checks of an earlier development image (peak <= 2x,
   * FF within 1.0 s) are gone on purpose: they were bought with an FF-only latch on healthy loaded
   * tracks, which 2.0.9 does not have. */
  CHECK(worst_t12 <= 0.3 && worst_t12_un <= 0.3,
        "flags 15: release after a 1/2/5 s hand or rigid hold (0.06 and 0.2 m/s, i_run learned or not): above 1.2x sp for <= 0.3 s (base rules: 2.7 s; an earlier development image: never above 1.2x, by falling back to FF)");
  CHECK(worst_pk_all <= 8.0, "flags 15: release peak <= 8x sp (base rules: 16x; the effort at the release is up to TACH_FAULT_U)");
  /* no kick ceiling above 0.04 m/s (it made heavy rocking stops 2..3x longer); the kick-window
   * release peak goes from 5.7x with the ceiling to 7.35x, base rules 16x */
  CHECK(worst_short_t12 <= 1.2 && short_pk <= 8.0,
        "flags 15: release during the kick (hold 0.2..0.7 s at 0.04/0.06/0.10/0.20 m/s, = a ground break-away): peak <= 8x, above 1.2x for <= 1.2 s (base rules: 16x / 24x at 0.04, 2.2 s; 5.7x at 0.06 with a kick ceiling)");
  /* the no-progress-armed overspeed rule is STICK only, so flags 3 keeps the base rules (9.3x, 2.51 s) */
  CHECK(f3_t12 <= 2.55 && f3_pk5 <= 9.35,
        "flags 3: release after a hold as the base rules (above 1.2x <= 2.55 s, peak after a 5 s hold <= 9.3x; a no-progress rule for flags 3 re-stalled heavy stick-slip)");
  CHECK(lk_pk <= 17.5 && lk_t12 <= 2.2 && lk_pk4 <= 12.0 && lk_t124 <= 0.3,
        "release during the kick, flags 15, 0.02/0.03 m/s: peak <= 17.5x, above 1.2x <= 2.2 s (base rules 46x, 3.0 s; an earlier development image 17x, 2.9 s); 0.04 m/s <= 12x, <= 0.3 s (base rules 24x, 2.5 s)");
  /* a hand hold from the command start is not classified by
   * time (heavy starts that rock while stopped look the same); rigid block / rock pairs stay HOLD (bound
   * leg).  Hands are held to the bound of the base rules here. */
  CHECK(fs_pk15 <= 8.5 && fs_t15 <= 0.3,
        "held from the command start by a rigid block / rock pairs (0.06/0.10/0.20 m/s, 1/2 s; not the 1 s block at 0.06 m/s), flags 15: peak <= 8.5x, above 1.2x <= 0.3 s (base rules 22x, 3.0 s)");
  CHECK(fs_pkh <= 22.3 && fs_th <= 3.0,
        "held from the command start by a hand (and the 1 s block at 0.06 m/s), flags 15: within the bound of the base rules (peak <= 22.3x, above 1.2x <= 3.0 s)");
  CHECK(fs_pk3 <= 5.2 && fs_t3 <= 1.95, "held from the command start, flags 3: as the base rules (peak <= 5.2x, above 1.2x <= 1.95 s)");
  CHECK(!fb15_any && u15_min >= 300, "blocked track (hand, rigid chatter, rock pairs), flags 15: keeps pushing for 8 s (no FF fallback, effort >= 300 at the end; an earlier development image: FF within 1.0 s)");
  CHECK(u3_maxmin >= 400 && fb3_min >= 2.0, "blocked track, flags 3: pushes to TACH_FAULT_U before the no-reading guard may act (>= 2 s; an earlier development image: FF at 150 duty)");
  CHECK(np_all && np_worst <= 2.5, "no-progress report (reg 161): every blocked track reported, within 2.5 s of the hold");
  CHECK(np_free == 0, "no-progress report: never on a freely running track (0.06..0.6 m/s, flags 3/15)");
  CHECK(!fbjump15, "blocked track, command jump to 2 m/s, flags 15: keeps pushing (no FF fallback)");
  CHECK(dead_ok, "no edges at all (dead sensor or rigid stop), flags 15: the no-reading guard, FF within 1.5 s, never above TACH_FAULT_U");
  CHECK(lo_pk <= 25.0 && lo_t12 <= 3.0, "below 0.04 m/s: release not worse than the base rules (peak <= 25x, above 1.2x <= 3.0 s; a known residual)");
  (void)lo_pk; (void)lo_t12;
  (void)fb15; (void)fb3; (void)u15; (void)u3; (void)ujump; (void)fbjump; (void)f3_t12; (void)f3_pk5; (void)f3_pk12; (void)worst_pk;
  /* -------- phantom reading on a stalled, rocking side (bit 3) -------- */
  printf("== phantom reading: 845 ERPM for 1 s, then rocking only (pairs 55..165 ms apart, no progress), flags 11\n");
  {
    init(11, 400); T = 0; t4acc = 0;
    srand(7);
    double next = 0.01, per = 20.0 / 845.0, last_prog = 0; int back = 0, n_ph = 0; float vmax = 0;
    for (int ms = 1; ms <= 5000; ms++) {
      T = ms * 0.001; t4acc += 3.9516; while (t4acc >= 1) { time++; t4acc -= 1; }
      while (next <= T) {
        if (next < 1.0) { edge(next, 1); last_prog = next; next += per; }
        else { edge(next, back ? 1 : 0); back = !back; next += 0.11 * (0.5 + (double)rand() / RAND_MAX); }
      }
      IC_UpdatePeriods();
      if (ms % 10 == 0) {
        sc_edges_t e; uint8_t used, ts; float v;
        sc_ring_copy(&edge_ring[0], &e); e.now = t5(T);
        ts = sc_est(&e, periods[0], measuredMotorDirection[0] > 0 ? -1 : 1, 6, 2500, 150, &v, &used);
        v = sc_plaus(&PL, v, 845, ts);
        if (T - last_prog > 0.3 && v > 400) { n_ph++; if (v > vmax) vmax = v; }
      }
    }
    printf("     readings > 400 ERPM more than 0.3 s after the last progress edge: %d (max %.0f)\n", n_ph, vmax);
    CHECK(n_ph == 0, "bit 3: a side that only rocks reads 0 after the stale timeout and stays there (base rules: the old reading came back every 1.05 s)");
  }
  /* -------- a back-step edge does not end a kick; the stick band -------- */
  printf("== slow-stall kick: a back-step edge, and a command above the stick band\n");
  {
    int ended = 0, band = 0;
    for (int part = 0; part < 2; part++) {
      init(15, 400);
      float u = 0; int k;
      S.since_edge = 0.01f;
      for (k = 0; k < 60; k++) u = sc_step(&S, &G, 845, 845, SC_TACH_OK, 0, 0);       /* running at sp */
      for (k = 0; k < 30 && S.stuck != 2; k++) u = sc_step(&S, &G, 845, 300, SC_TACH_OK, 0, 0);   /* slow: stall */
      S.since_edge = 0.10f;
      for (k = 0; k < 3; k++) u = sc_step(&S, &G, 845, 0, SC_TACH_NONE, 0, 0);       /* no reading, no edge */
      uint8_t st0 = S.stuck;
      if (part == 0) {
        S.since_edge = 0.002f;                                                       /* one back-step edge, no travel */
        S.pos_ok = 1;
        u = sc_step(&S, &G, 845, 0, SC_TACH_NONE, 0, 0);
        ended = !(st0 == 2 && S.stuck == 2);
        printf("     back-step edge during the kick: stuck %u -> %u\n", st0, S.stuck);
      } else {
        for (k = 0; k < 30; k++) u = sc_step(&S, &G, 7000, 0, SC_TACH_NONE, 0, 0);   /* command 0.5 m/s */
        band = S.stuck >= 2;
        printf("     command 0.06 -> 0.5 m/s during the kick: stuck %u -> %u\n", st0, S.stuck);
      }
      (void)u;
    }
    CHECK(!ended, "a back-step (rock) edge in a NONE stretch does not fake progress and end the kick (base rules: held reading = rise)");
    CHECK(!band, "a slow-stall kick ends when the command leaves the stick band (base rules: stuck 2 kept up to 2 m/s)");
  }
  {   /* plausibility: no hold during / right after a kick */
    sc_plaus_t q; memset(&q, 0, sizeof q); q.st_sg = 1; q.st_n = 255;
    sc_plaus(&q, 845, 845, SC_TACH_OK);
    q.open = 1;
    float w = sc_plaus(&q, 9000, 845, SC_TACH_OK);
    CHECK(w == 9000, "sc_plaus: a release lunge right after a kick is passed to P, not held (base rules: held at the last reading for 40 ms)");
  }
  if (fails) { printf("\n%d FAILURES\n", fails); return 1; }
  printf("\nALL PASS\n");
  return 0;
}
