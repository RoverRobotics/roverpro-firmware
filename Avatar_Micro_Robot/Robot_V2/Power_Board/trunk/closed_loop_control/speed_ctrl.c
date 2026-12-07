/*
 * speed_ctrl.c -- see speed_ctrl.h.
 *
 * Replaces the PID.c/Filters.c path of 1.0.9..20003, which
 *  - forced |target| < 50 au to 0 and clipped at 900 au,
 *  - forced +-500 au when turning in place,
 *  - computed the error from the previous sample,
 *  - used one feedforward for both sides and compiled-in gains.
 */
#include "speed_ctrl.h"

static float sc_absf(float x) { return x < 0.0f ? -x : x; }

/* 20009: net hall steps a - b in the commanded direction, modulo 2^16 in
 * unsigned arithmetic (16-bit int on the PIC24: no signed overflow near the wrap) */
static int16_t sc_pos_diff(int16_t a, int16_t b, float sgn)
{
  uint16_t d = (uint16_t)((uint16_t)a - (uint16_t)b);
  if (sgn < 0.0f) d = (uint16_t)(0u - d);
  return (int16_t)d;
}

void sc_reset(sc_side_t *s, const sc_gains_t *g)
{
  s->sp = 0.0f;
  s->integ = 0.0f;
  s->u = 0.0f;
  s->u_cap = g->u_max;
  s->nofb = 0;
  s->fb_ok = 0;
  s->faults = 0;
  s->latched = 0;
  s->sp_prev = 0.0f;
  s->noread = 0;
  s->base = 0.0f;
  /* 20009 SC_FL_STICK: transient state only; the learned u_brk / i_run and
   * the glue's since_edge input are kept */
  s->last_ok = 0.0f;
  s->ok_age = 0.0f;
  s->stuck = 0;
  s->slip_n = 0;
  s->steady_n = 0;
  s->retry_n = 0;
  s->retries = 0;
  s->held = 0;
  s->still_n = 0;
  s->moved = 0;     /* 20009 */
  s->slow_n = 0;
  s->i_pre = 0.0f;
  s->m_prev = 0.0f;
  s->m_win = 0.0f;  /* 20009 */
  s->post_n = 0;    /* 20009 (pos / pos_ok are glue inputs: kept) */
  s->pos_okat = s->pos;
  s->ovr = 0;
  s->ovr_n = 0;     /* 20009 */
  s->np_n = 0;      /* 20009: report state (np_cnt is kept) */
  s->np = 0;
  s->np_pos = s->pos;
  s->np_post = 0;
  s->i_np = 0.0f;
  s->st = SC_ST_START;  /* 20009: start phase */
  s->st_n = 0;
  s->st_b = 0;
  /* s->meas is kept: it tracks the real track speed in every mode */
}

/* 20009: learned values start unknown (call once at power-up, before sc_reset) */
void sc_init_learned(sc_side_t *s)
{
  s->u_brk[0] = s->u_brk[1] = 0.0f;
  s->i_run[0] = s->i_run[1] = 0.0f;
  s->brk_ok = 0;
  s->run_ok = 0;
  s->kicks = 0;
  s->stalls = 0;    /* 20009 */
  s->since_edge = -1.0f;
  s->pos = 0;       /* 20009 */
  s->pos_ok = 0;
  s->ovrs = 0;
  s->np_cnt = 0;    /* 20009 */
}

/* 20009: the start phase (speed_ctrl.h) applies: the base rules.  Without the pos input (no
 * progress can be seen) the phase never ends, so it is off then (all rules apply) */
static uint8_t sc_st_3i(const sc_side_t *s)
{
#if SC_START_PHASE
  return (uint8_t)(s->pos_ok && (s->st == SC_ST_START || s->st == SC_ST_WIN));
#else
  (void)s;
  return 0u;
#endif
}

uint8_t sc_kick_window(const sc_side_t *s, float sp_cmd)
{
  /* a command of the other sign is a reversal (this sample, or the samples of its
   * SP_DECEL ramp): the kick / np state below belongs to the old direction and sc_step clears it */
  if (sp_cmd * s->sp < 0.0f) return 0u;
  /* start phase: base rules (the low band keeps its kick window) */
  if (sc_st_3i(s) && sc_absf(s->sp) >= SC_STALL_LO_SP) return 0u;
  /* 2 = pushed without progress (np_post armed): sc_plaus then also ends the start cap */
  if (s->np_post) return 2u;
  return (uint8_t)(s->stuck != 0u || s->post_n != 0u);
}

/* Tach period -> signed ERPM.  While no new edge arrives the true speed is
 * at most one edge per "time since the last edge", so the estimate decays
 * as 1/t instead of holding the last period until the stale timeout. */
uint8_t sc_tach(uint16_t period, uint32_t since_edge_t4, int8_t sign, float *erpm)
{
  float v;
  float since_t5;
  if (period >= 65534u) {           /* 65534 stale, 65535 first edge / DIRO filter */
    *erpm = 0.0f;
    return SC_TACH_NONE;
  }
  if (period < SC_PERIOD_MIN) {
    *erpm = 0.0f;
    return SC_TACH_BAD;
  }
  /* 20007: the elapsed count is in 253 us Timer4 ticks and is reset when
   * the main loop notices an edge, so it can read one tick long; without
   * this slack a track above ~20 000 ERPM (period < 63 Timer5 ticks) read
   * as decaying on those samples */
  since_t5 = since_edge_t4 > 1u ? (float)(since_edge_t4 - 1u) * SC_T5_PER_T4 : 0.0f;
  if (since_t5 > (float)period) v = SC_ERPM_PER_INV_TICK / since_t5;
  else v = SC_ERPM_PER_INV_TICK / (float)period;
  *erpm = sign < 0 ? -v : v;
  return SC_TACH_OK;
}

/* 20008: edge ring (see speed_ctrl.h).  Called from the IC ISRs. */
void sc_ring_push(volatile sc_ring_t *r, uint16_t capture)
{
  uint8_t h = (uint8_t)((r->head + 1u) & (SC_RING_N - 1u));
  r->ts[h] = capture;
  r->head = h;
  if (r->n < SC_RING_N) r->n++;
}

void sc_ring_reset(volatile sc_ring_t *r)
{
  r->n = 0;
}

void sc_ring_copy(const volatile sc_ring_t *r, sc_edges_t *e)
{
  uint8_t i, h = r->head;
  e->n = r->n;
  for (i = 0; i < e->n; i++) e->ts[i] = r->ts[(uint8_t)(h - i) & (SC_RING_N - 1u)];
}

/* rc2: 32/16 unsigned division, quotient known to fit 16 bits (DIV.UD on
 * the PIC24, about 20 cycles; a float division is several hundred) */
#define SC_ERPM_NUM 1250000ul        /* = SC_ERPM_PER_INV_TICK */
#if defined(__XC16__)
#define sc_div_u32_u16(n, d) __builtin_divud((n), (d))
#else
#define sc_div_u32_u16(n, d) ((uint16_t)((uint32_t)(n) / (uint16_t)(d)))
#endif

/* 20008: speed from up to max_edges consecutive edge intervals that end at
 * the newest edge and span at most win ticks.
 * Averaging whole intervals removes the edge-to-edge spacing error of the
 * hall/tach pattern and the 16 us quantisation of a single short period;
 * the window limit keeps the lag bounded at low speed.  All differences
 * are modulo 2^16 (Timer5 wraps every 1.05 s; every span used is below
 * twice the 253 ms stale timeout).
 *
 * 20008 rc2:
 *  - Every reading comes from edge times in the ring.  The IC period is
 *    only used for the NONE / BAD states.  A ring with fewer than 2 edges
 *    gives no reading.  20008-cl fell back to the IC period there, without
 *    decay; after a reversal from rest that period was the stale interval
 *    of the ISR and was held until the stale timeout (jack: -39 000 ERPM
 *    for 0.21 s at a -1408 ERPM setpoint).
 *  - Two intervals (one full tach cycle) whenever the ring has them, even
 *    beyond the window, and an even count above that: rise/fall asymmetry
 *    and a single late edge cancel within a cycle.  At 0.04 m/s one
 *    interval is 35 ms, so the 40 ms window used to give single intervals
 *    there (right side on the jack: 25..29 % ripple, consecutive readings
 *    alternating high/low). */
uint8_t sc_est(const sc_edges_t *e, uint16_t period, int8_t sign, uint8_t max_edges,
               uint16_t win, uint16_t decay, float *erpm, uint8_t *used)
{
  uint8_t k, kmax;
  uint16_t span, age, q, qd;
  *used = 0;
  *erpm = 0.0f;
  if (period >= 65534u)             /* stale, first edge, direction filter: as 20007 */
    return SC_TACH_NONE;
  if (period < SC_PERIOD_MIN)
    return SC_TACH_BAD;
  if (e->n < 2u)                    /* no interval with both edge times known */
    return SC_TACH_NONE;
  kmax = (uint8_t)(e->n - 1u);
  if (max_edges < kmax) kmax = max_edges;
  if (kmax > SC_RING_N - 1u) kmax = SC_RING_N - 1u;
  k = kmax < 2u ? 1u : 2u;
  while ((uint8_t)(k + 2u) <= kmax && (uint16_t)(e->ts[0] - e->ts[k + 2u]) <= win) k += 2u;
  span = (uint16_t)(e->ts[0] - e->ts[k]);
  if (span < (uint16_t)(k * SC_PERIOD_MIN))
    return SC_TACH_BAD;
  age = (uint16_t)(e->now - e->ts[0]);
  /* rc2: integer ERPM, rounded (one 32/16 hardware division instead of a
   * float division; the quotient is at most 62 500 because span >= k * 20) */
  q = sc_div_u32_u16(SC_ERPM_NUM * k + (span >> 1), span);
  /* no edge for longer than decay/100 mean periods (span / k): the track
   * is slowing down; the speed is at most decay/100 edges per elapsed
   * time (integer test, one division only when it applies; then the
   * quotient is below q) */
  if (decay >= 100u && (uint32_t)age * 100u * k > (uint32_t)span * decay) {
    qd = sc_div_u32_u16((uint32_t)decay * (SC_ERPM_NUM / 100u) + (age >> 1), age);
    if (qd < q) q = qd;
  }
  *used = k;
  *erpm = (float)q;
  if (sign < 0) *erpm = -*erpm;
  return SC_TACH_OK;
}

/* 20009: overspeed threshold o1 = min(SC_OVR_K x |sp|, |sp| + SC_OVR_ABS) */
static float sc_ovr_o1(float spa)
{
  float o = SC_OVR_K * spa;
  if (spa + SC_OVR_ABS < o) o = spa + SC_OVR_ABS;
  return o;
}

/* 20009: see speed_ctrl.h.  Only an OK reading is judged; NONE/BAD pass
 * through (the controller handles them) and end a rejection run. */
static float sc_plaus_3d(sc_plaus_t *p, float v, float sp, uint8_t tach_state)
{
  float a, ref, lim;
  if (tach_state != SC_TACH_OK) { p->run = 0; p->last = v; return v; }
  a = v < 0.0f ? -v : v;
  ref = sp < 0.0f ? -sp : sp;
  if (p->last > ref) ref = p->last;
  else if (-p->last > ref) ref = -p->last;
  lim = SC_PLAUS_K * ref + SC_PLAUS_ABS;
  if (a > lim && p->run < SC_PLAUS_RUN && !p->open) {   /* not during / right after a kick */
    p->run++;
    p->rejects++;
    return p->last;
  }
  p->run = 0;
  p->last = v;
  return v;
}

/* 20009: the plausibility rule, then the start cap (speed_ctrl.h) */
float sc_plaus(sc_plaus_t *p, float v, float sp, uint8_t tach_state)
{
  float r = sc_plaus_3d(p, v, sp, tach_state), spa, cap, lim;
  int8_t sg = (int8_t)(sp > 0.0f ? 1 : (sp < 0.0f ? -1 : 0));
  if (sg != p->st_sg) { p->st_sg = sg; p->st_n = 0; }        /* a new command */
  /* a track pushed without progress (np_post) is held or blocked, not starting:
   * no start cap for the rest of this command (it hid the release lunge from P and the
   * overspeed rule: 7..12x after a hold from the command start) */
  if (p->open >= 2u) p->st_n = SC_PLAUS_START_NMAX;
  if (tach_state == SC_TACH_OK && sg != 0 && p->st_n < SC_PLAUS_START_NMAX) {
    /* counted at every speed, so a slow-down from 0.3 m/s or more into the band
     * (no new command) is not capped */
    spa = sp < 0.0f ? -sp : sp;
    cap = spa * (SC_PLAUS_START_K + (p->st_n > SC_PLAUS_START_N0 ? (float)(p->st_n - SC_PLAUS_START_N0) * SC_PLAUS_START_STEP : 0.0f));
    p->st_n++;
    /* during / right after a kick a reading above the overspeed threshold o1 is a lunge, not
     * the start artefact (<= 1.9x): passed uncapped (P and the overspeed rule see it) */
    /* never below SC_PLAUS_PASS_K x sp (o1 is below 1.9x above 0.22 m/s) */
    if (p->open) {
      lim = sc_ovr_o1(spa);
      if (lim < SC_PLAUS_PASS_K * spa) lim = SC_PLAUS_PASS_K * spa;
      if ((sg > 0 ? r : -r) > lim) cap = sg > 0 ? r : -r;
    }
    if (spa >= SC_STALL_LO_SP && spa < SC_PLAUS_START_SP) {
      if (sg > 0 && r > cap) r = cap;
      else if (sg < 0 && r < -cap) r = -cap;
    }
  }
  return r;
}

/* Rate-limit the setpoint.  A magnitude decrease uses decel, an increase
 * accel; a sign change first goes to 0.  A rate of 0 means unlimited. */
float sc_slew(float cur, float tgt, float accel, float decel, float dt)
{
  float lim, rate, step;
  if (cur > 0.0f && tgt < cur) { lim = tgt < 0.0f ? 0.0f : tgt; rate = decel; }
  else if (cur < 0.0f && tgt > cur) { lim = tgt > 0.0f ? 0.0f : tgt; rate = decel; }
  else { lim = tgt; rate = accel; }
  if (rate <= 0.0f) return lim;
  step = rate * dt;
  if (lim > cur) return (cur + step < lim) ? cur + step : lim;
  return (cur - step > lim) ? cur - step : lim;
}

float sc_step(sc_side_t *s, const sc_gains_t *g, float sp_cmd,
              float meas_raw, uint8_t tach_state, uint16_t current,
              uint8_t stop_now)
{
  float sgn, spa, m, e, ff, ni, cap, cap_hard, ua, p, ks, up, lim, kr, kp, acc;
  float edge_win = 0.0f, mh, floor_u, kc, iref, nn, unp, o1, o2, nwin;
  int16_t dp;
  uint8_t hold, kact, flr;
  uint8_t f = 0;
  uint8_t stick, dix, ts_eff, edges_now = 0, breakaway = 0, lo;

  /* measured speed: runs in every state so telemetry stays live */
  s->meas = g->alpha * s->meas + (1.0f - g->alpha) * meas_raw;
  if (tach_state == SC_TACH_BAD) f |= SC_F_MEAS_BAD;

  if (stop_now) {
    sc_reset(s, g);
    s->faults = f;
    return 0.0f;
  }

  /* 20007: a zero command stops at once, as open loop does; SP_DECEL only
   * shapes reductions to a non-zero setpoint and reversals */
  if (sp_cmd == 0.0f)
    s->sp = 0.0f;
  else if (g->accel > 0.0f || g->decel > 0.0f)
    s->sp = sc_slew(s->sp, sp_cmd, g->accel, g->decel, SC_DT_S);
  else
    s->sp = sp_cmd;

  if (s->sp == 0.0f) {              /* zero setpoint: stop now, forget the integral */
    sc_reset(s, g);
    s->faults = f;
    return 0.0f;
  }

  sgn = s->sp > 0.0f ? 1.0f : -1.0f;
  if (s->u * sgn < 0.0f) {                                   /* direction changed */
    s->integ = 0.0f; s->sp_prev = 0.0f; s->base = 0.0f;
    s->moved = 0; s->slow_n = 0;                              /* 20009 */
    if (s->stuck >= 2u) s->stuck = 0;
    s->post_n = 0; s->np_n = 0; s->np = 0; s->np_pos = s->pos;  /* 20009 */
    s->np_post = 0; s->i_np = 0.0f;
    s->st = SC_ST_START; s->st_n = 0; s->st_b = 0;   /* 20009: a new start */
  }
  spa = sc_absf(s->sp);
  /* 20009: very low setpoint (command and slewed setpoint below SC_STALL_LO_SP;
   * a ramp through it to a higher command keeps the normal slow-stall path) */
  lo = (uint8_t)(spa < SC_STALL_LO_SP && sc_absf(sp_cmd) < SC_STALL_LO_SP);
  /* 20008: setpoint acceleration (magnitude), for the ka term */
  acc = (spa - s->sp_prev) * (1.0f / SC_DT_S);
  if (acc > SC_ACC_MAX) acc = SC_ACC_MAX;
  else if (acc < -SC_ACC_MAX) acc = -SC_ACC_MAX;
  s->sp_prev = spa;
  m = sgn * s->meas;                         /* speed in the commanded direction */

  /* 20009 SC_FL_STICK (speed_ctrl.h).
   * 1. Reading hold.  The IC ISR blanks the period for 5 edges after every
   *    DIRO change (STALL_PROTECTION_CYCLES); on the ground a loaded side
   *    showed readings of exactly 0 for 0.15..0.45 s at 0.2 m/s with the
   *    effort nearly unchanged, i.e. blanks, not stops.  While edges still
   *    arrive (an edge within SC_STICK_EDGE_K expected intervals) the last
   *    OK reading is used for up to SC_STICK_HOLD_S, bounded by the 1/t rule
   *    (1.5 edges per elapsed time), and counts as a reading below.
   * 2. Stuck = no reading and no edge for longer than that window: the
   *    integral rises at SC_STICK_KICK_RATE (from just below the learned
   *    break-away effort) instead of ki * e, past the effort rise limit.
   * 3. Break-away (edges again after stuck): the integral drops to the
   *    learned running value and for SC_STICK_SLIP_N samples P may not cut
   *    the effort below ff + that value (the 20008 limit cycle: break away
   *    at ~135 duty, P cuts to ~116, stuck again).
   * 4. Learning: u_brk = effort at break-away, i_run = the integral during
   *    steady motion (|e| < 25 %, 0.3 s), per direction. */
  stick = (uint8_t)((g->flags & SC_FL_STICK) && s->since_edge >= 0.0f);
  dix = sgn > 0.0f ? 0u : 1u;
  ts_eff = tach_state;
  s->held = 0;
  if (stick) {
    /* a slow-stall kick (and its pause) belongs to the stick band only */
    if (s->stuck >= 2u && sc_absf(sp_cmd) > SC_STALL_SP_MAX) { s->stuck = 0; s->slow_n = 0; }
    edge_win = SC_STICK_EDGE_K * 20.0f / spa;          /* one edge every 20 s / ERPM */
    if (edge_win < SC_STICK_EDGE_MIN_S) edge_win = SC_STICK_EDGE_MIN_S;
    edges_now = (uint8_t)(s->since_edge <= edge_win);
    if (tach_state == SC_TACH_OK) {
      s->last_ok = m > 0.0f ? m : 0.0f;
      s->ok_age = 0.0f;
      s->pos_okat = s->pos;
    } else {
      s->ok_age += SC_DT_S;
      /* with the pos input, only while the side has travelled forward since the
       * last OK reading (a filtered progress edge does, a back-step / rock pair does not) */
      dp = sc_pos_diff(s->pos, s->pos_okat, sgn);
      if (edges_now && s->ok_age <= SC_STICK_HOLD_S && s->last_ok > 0.0f && (!s->pos_ok || dp > 0)) {
        mh = s->last_ok;
        lim = 30.0f / (s->since_edge > 0.001f ? s->since_edge : 0.001f);
        if (mh > lim) mh = lim;
        m = mh;
        s->meas = sgn * mh;
        ts_eff = SC_TACH_OK;
        s->held = 1;
      }
    }
    if (ts_eff == SC_TACH_OK) s->still_n = 0;
    else if (s->still_n < 0xFFFFu) s->still_n++;
    if (!s->stuck) {
      if (ts_eff != SC_TACH_OK && !edges_now && (float)s->still_n * SC_DT_S > edge_win) {
        s->stuck = 1;
        s->slip_n = 0;
        s->slow_n = 0;                                 /* 20009 */
        if ((s->brk_ok >> dix) & 1u) {               /* jump to just below the learned break-away */
          kr = sgn > 0.0f ? g->ks_run : g->ks_run_rev;
          ks = kr > 0.0f ? kr : (sgn > 0.0f ? g->ks : g->ks_rev);
          ff = ks + g->kv * spa;
          if (g->ff_scale > 0.0f) ff *= g->ff_scale;    /* 20009: as the ff below */
          mh = s->u_brk[dix] - SC_STICK_KICK_MARGIN - ff;
          if (s->integ < mh) s->integ = mh;
          if (s->integ > g->i_max) s->integ = g->i_max;
        }
      }
    } else if (s->stuck == 1u && edges_now) {
      s->stuck = 0;                                    /* break-away */
      breakaway = 1;
      mh = sc_absf(s->u);
      if ((s->brk_ok >> dix) & 1u) s->u_brk[dix] += 0.5f * (mh - s->u_brk[dix]);
      else { s->u_brk[dix] = mh; s->brk_ok |= (uint8_t)(1u << dix); }
      if (((s->run_ok >> dix) & 1u) && s->integ > s->i_run[dix]) s->integ = s->i_run[dix];
      s->slip_n = SC_STICK_SLIP_N;
      s->steady_n = 0;
      s->kicks++;
    }
    /* 20009: slow stall (speed_ctrl.h).  A stuck side that rocks
     * keeps edges arriving, so the reading decays instead of going to 0 and
     * the rule above never fires (ground, 2026-12-03: 0.2..3.8 s at 2..10 mm/s
     * while the effort rose at ki * e, ~40 duty/s, to break-away 117..226). */
    if (s->stuck != 1u) {
      /* a setpoint still slewing is a new command */
      if (s->sp != sp_cmd) { s->moved = 0; s->slow_n = 0; }
      else if (m >= SC_STALL_PCT * spa) s->moved = 1;
      if (s->stuck >= 2u) {
        /* a held reading counts only when it rests on travel (pos input) */
        if (s->stuck == 2u && (!s->held || s->pos_ok) && (m > s->m_prev + 1.0f || m >= SC_STALL_END_PCT * spa)) {
          /* progress (a rise): keep SC_STALL_KEEP of the kick's extra integral
           * at once (dropping to the running level re-stalled the track,
           * keeping all of it surged), and watch for SC_STALL_HOLD_N samples */
          if (s->integ > s->i_pre) s->integ = s->i_pre + SC_STALL_KEEP * (s->integ - s->i_pre);
          s->stuck = 3;
          s->slow_n = 0;
        }
        if (s->stuck == 3u) {
          if (m >= SC_STALL_PCT * spa) {
            s->stuck = 0;                              /* moving: done */
            /* below SC_STALL_LO_SP no running-level floor after the kick: the
             * track cannot run at the setpoint there, and the floor held the surge
             * after break-away for 0.15 s (P could not cut it) */
            s->slip_n = lo ? 0u : SC_STICK_SLIP_N;
            s->steady_n = 0;
            s->slow_n = 0;
          } else if (++s->slow_n >= SC_STALL_HOLD_N) {
            s->stuck = 2;                              /* still slow (a creep): kick on */
            s->slow_n = 0;
          }
        }
      } else if (spa <= SC_STALL_SP_MAX && s->sp == sp_cmd &&
                 m < SC_STALL_PCT * spa && m > -SC_STALL_PCT * spa) {
        /* low: a stall if the reading made no net progress over the window
         * (a stopped track decays, a creeping one stays flat; a slow start or
         * a track picking up again rises and restarts the window) */
        if (s->slow_n == 0u) s->m_win = m;
        if (s->slow_n < 255u) s->slow_n++;
        if (s->slow_n >= (s->moved ? SC_STALL_N : SC_STALL_START_N)) {
          if (m > s->m_win + SC_STALL_RISE * spa) {
            s->slow_n = 1;                             /* progressing: new window */
            s->m_win = m;
          } else {
            s->stuck = 2;
            s->i_pre = s->integ;
            s->slip_n = 0;
            s->slow_n = 0;
            s->kicks++;
            s->stalls++;
          }
        }
      } else {
        s->slow_n = 0;
      }
    }
    s->m_prev = m;
    if (s->stuck >= 2u) s->post_n = SC_POST_N;   /* window after a kick */
    else if (s->post_n) s->post_n--;
  }

  /* no tach while driving hard = broken sensor or stalled track.
   * 20009 SC_FL_STICK: counts only a real absence of edges (a blank of the
   * direction filter is not one), and a latch is retried (below). */
  if (stick) {
    if (!edges_now && ts_eff != SC_TACH_OK && sc_absf(s->u) >= g->tach_fault_u) {
      if (s->nofb < 0xFFFFu) s->nofb++;
    } else if (edges_now) {
      s->nofb = 0;
    }
  } else if (tach_state != SC_TACH_OK && sc_absf(s->u) >= g->tach_fault_u) {
    if (s->nofb < 0xFFFFu) s->nofb++;
  } else if (tach_state == SC_TACH_OK) {
    s->nofb = 0;
  }
  if (g->tach_fault_n && s->nofb >= g->tach_fault_n) s->latched |= SC_F_TACH;
  /* 20009 SC_FL_STICK: a latch with no edge for SC_TACH_RETRY_N samples is
   * released for another try, at most SC_TACH_RETRY_MAX times until a
   * reading arrives (a dead sensor then stays in FF-only after the last) */
  if (stick) {
    if (s->latched & SC_F_TACH) {
      if (!edges_now) {
        if (++s->retry_n >= SC_TACH_RETRY_N && s->retries < SC_TACH_RETRY_MAX) {
          s->latched &= (uint8_t)~SC_F_TACH;
          s->retries++;
          s->retry_n = 0;
          s->nofb = 0;
          s->fb_ok = 0;
          s->integ = 0.0f;
        }
      } else {
        s->retry_n = 0;
      }
    } else if (tach_state == SC_TACH_OK) {
      s->retries = 0;
    }
  }
  if (s->latched & SC_F_TACH) {
    if (tach_state == SC_TACH_OK) {
      if (++s->fb_ok >= SC_TACH_OK_TO_CLEAR) { s->latched &= ~SC_F_TACH; s->fb_ok = 0; s->nofb = 0; }
    } else {
      s->fb_ok = 0;
    }
  }

  /* current-limit foldback */
  if (g->ilim && current > g->ilim) {
    s->u_cap -= SC_ILIM_STEP_DOWN;
    f |= SC_F_ILIM;
  } else {
    s->u_cap += SC_ILIM_STEP_UP;
  }
  if (s->u_cap > g->u_max) s->u_cap = g->u_max;
  if (s->u_cap < 1.0f) s->u_cap = 1.0f;
  cap = s->u_cap;
  cap_hard = cap;

  ks = sgn > 0.0f ? g->ks : g->ks_rev;
  /* 20007: effort rise limit.  Up to kS at once (the break-away the open
   * loop also reaches in ~0.1 s), then at most u_slew duty/s; treated like
   * the cap, so the integrator does not wind up against it */
  if (g->u_slew > 0.0f) {
    up = s->u * sgn > 0.0f ? sc_absf(s->u) : 0.0f;
    /* 20008 (SC_FL_AW_SLEW): measured from the higher of the last effort
     * and the last ff + I, so one low reading (a negative p) does not pull
     * the limit below the noise-free effort for the next sample */
    if ((g->flags & SC_FL_AW_SLEW) && up < s->base) up = s->base;
    if (up < ks) up = ks;
    lim = up + g->u_slew * SC_DT_S;
    /* 20009 SC_FL_STICK: a stuck track is not accelerating; the kick may rise
     * faster than u_slew, but only up to the learned break-away (+ margin):
     * with a dead sensor "stuck" is a moving track, so above what has ever
     * broken it free the normal rise limit applies */
    if (lim < cap && !(stick && s->stuck == 1u && ((s->brk_ok >> dix) & 1u) &&
                       sc_absf(s->u) < s->u_brk[dix] + SC_STICK_KICK_MARGIN) &&
        !(stick && s->stuck >= 2u && sc_absf(s->u) < SC_STALL_U_MAX)) cap = lim;   /* slow-stall kick and its pause */
  }

  /* 20008: friction term.  The break-away kS is needed only to start;
   * a moving track needs the lower running friction (jack sweep: 4..13
   * duty less), so the term blends from ks at standstill to ks_run at
   * v_break.  kv_hi adds the extra effort per ERPM the motors need at
   * high speed; ka the effort that accelerates the track with the
   * setpoint ramp (tau * kV), so the PI does not have to lag to make it. */
  kr = sgn > 0.0f ? g->ks_run : g->ks_run_rev;
  if (kr > 0.0f) {
    if (g->v_break > 0.0f && m < g->v_break)
      ks = kr + (ks - kr) * (m > 0.0f ? 1.0f - m / g->v_break : 1.0f);
    else
      ks = kr;
  }
  ff = ks + g->kv * spa + g->ka * acc;
  if (g->kv_hi > 0.0f && spa > g->v_knee) ff += g->kv_hi * (spa - g->v_knee);
  /* 20009: voltage-compensated feedforward.  The duty a given speed
   * or friction torque needs scales with 1 / bus voltage; the glue sets
   * ff_scale = V_ref / V (CL_FLAGS bit 6, drive_aux.c), 0 = off (x 1) */
  if (g->ff_scale > 0.0f) ff *= g->ff_scale;
  if (ff < 0.0f) ff = 0.0f;
  /* 20008: proportional gain kp_lo up to v_sched, kp from 2 * v_sched */
  kp = g->kp;
  if (g->kp_lo > 0.0f && g->v_sched > 0.0f && spa < 2.0f * g->v_sched) {
    if (spa <= g->v_sched) kp = g->kp_lo;
    else kp = g->kp_lo + (g->kp - g->kp_lo) * (spa - g->v_sched) / g->v_sched;
  }
  if (s->latched & SC_F_TACH) {
    s->integ = 0.0f;
    s->ovr = 0;
    ua = ff;
  } else {
    e = spa - m;
    p = kp * e;
    /* 20008 (SC_FL_START): no speed reading yet (standing, or the first
     * edges after a start): the error is the whole setpoint and its P
     * share alone would drive a creep setpoint to 2..3 times its speed
     * before the first reading arrives; leave the start to FF + I */
    if ((g->flags & SC_FL_START) && ts_eff != SC_TACH_OK) {
      p = 0.0f;
      /* nor I while the first two edges at the setpoint speed (20 s / ERPM
       * each) plus 30 ms can still be on their way; after that the
       * integral raises the effort until the track breaks away */
      if (s->noread < 0xFFFFu) s->noread++;
      if ((float)s->noread * SC_DT_S < 40.0f / spa + 0.03f) e = 0.0f;
    } else {
      s->noread = 0;
    }
    /* 20009: kick ceiling (speed_ctrl.h), not TACH_FAULT_U */
    kc = SC_KICK_CEIL;
    if (((s->brk_ok >> dix) & 1u) && s->u_brk[dix] + SC_KICK_BRK_MARGIN < kc) kc = s->u_brk[dix] + SC_KICK_BRK_MARGIN;
    if (cap < kc) kc = cap;
    nn = s->integ + g->ki * e * SC_DT_S;                /* the normal PI integral */
    if (stick && (s->stuck == 1u || s->stuck == 2u)) {
      if (lo)                                           /* 20009: in proportion to the setpoint below 0.04 m/s */
        ni = s->integ + SC_STICK_KICK_RATE * SC_DT_S * (spa * (1.0f / SC_STALL_LO_SP));
      else
        ni = s->integ + SC_STICK_KICK_RATE * SC_DT_S;   /* 20009: break-away kick */
      /* while edges arrive (a rocking / creeping / held track: the release-lunge case)
       * what the kick adds stops at the kick ceiling kc; the normal PI integral goes on
       * rising past it (heavy loads must start).  With no edge at all (dead sensor or
       * an edge-free stop) the kick runs to TACH_FAULT_U, so the no-reading guard
       * judges a dead sensor within ~1 s (with kc everywhere: 2..3.8 s, at a moving track) */
      /* above SC_STALL_LO_SP the ceiling is off (SC_KICK_CEIL_ON 0): it made heavy
       * rocking break-aways (230..400) stop 2..3x longer than without it; the kick runs to
       * TACH_FAULT_U (the bound below).  Below SC_STALL_LO_SP (0.02..0.03 m/s turns) it stays: there it
       * keeps the release peak low (with the low-band overspeed rule) */
      if ((SC_KICK_CEIL_ON || lo) && edges_now && ff + ni > kc) ni = kc - ff;
      if (nn > ni) ni = nn;      /* never below what the PI alone would integrate */
      /* ff + I not above TACH_FAULT_U while kicking (the no-reading guard's level and
       * the bound on what a held / blocked track is pushed with; without it a hand-held track
       * went to u_max 1000 at 0.2 m/s in the model) */
      lim = cap < g->tach_fault_u ? cap : g->tach_fault_u;
      if (ff + ni > lim) ni = lim - ff;
      if (ni < s->integ) ni = s->integ;
    } else {
      ni = nn;
    }
    /* 20009: right after break-away the integral may not fall below the
     * learned running value (only below the setpoint) */
    if (stick && s->slip_n && ((s->run_ok >> dix) & 1u) && m < spa && ni < s->i_run[dix]) ni = s->i_run[dix];
    if (ni > g->i_max) ni = g->i_max;
    else if (ni < -g->i_max) ni = -g->i_max;
    ua = ff + p + ni;
    /* the unwind at the output floor needs the floor in the previous sample too:
     * one artefact reading (P far negative for one sample) freezes the integral as before */
    flr = (uint8_t)(sc_absf(s->u) <= 1.0f);
    /* conditional integration: no integrating further into a limit.
     * 20008 (SC_FL_AW_SLEW): the effort rise limit no longer freezes the
     * integral.  Freezing it whenever ff + p + i was above the limit let
     * the noise in p (a reading below the setpoint pushes p up past the
     * limit, one above never does) stop the integral on low readings only,
     * which biased the speed low at steady state (bench: -2..-6 % at
     * 0.2..0.5 m/s, -10 % at 2.5 m/s).  Instead the integral may rise only
     * as far as the limit leaves room for ff + i (never below its last
     * value), so a long rise still cannot wind it up. */
    if (g->flags & SC_FL_AW_SLEW) {
      hold = (e > 0.0f && ua > cap_hard) || (ua < 1.0f && e < 0.0f && (s->integ <= 0.0f || !flr));
      if (!hold && e > 0.0f && ff + ni > cap) {
        ni = cap - ff;
        if (ni < s->integ) ni = s->integ;
      }
    } else {
      hold = (ua > cap && e > 0.0f) || (ua < 1.0f && e < 0.0f && (s->integ <= 0.0f || !flr));
    }
    /* 20009: with the output at its floor (P far negative: a large overspeed) a
     * positive integral unwinds, down to 0 (20008 froze it there) */
    if (ua < 1.0f && e < 0.0f && s->integ > 0.0f && flr && ni < 0.0f) ni = 0.0f;
    if (stick && (s->stuck == 1u || s->stuck == 2u)) hold = 0;   /* 20009: the kick is bounded above already (not its pause) */
    if (!hold) s->integ = ni;
    /* 20009: overspeed after a slow-stall kick (speed_ctrl.h): the kept kick goes at
     * once, back to the integral before the kick */
    iref = s->i_pre;
    s->ovr = 0;
    kact = (uint8_t)(stick && !lo && (s->stuck >= 2u || s->post_n));
    if (sc_st_3i(s)) kact = 0;   /* start phase: base rules (no rule after a slow-stall kick above the low band) */
    /* thresholds also in absolute terms (sp + SC_OVR_ABS / ABS2), so a release at 0.2 m/s
     * (2.3x) is caught too; the ground surges at 0.2 m/s stay below 1.3x (test_stickslip) */
    o1 = sc_ovr_o1(spa); o2 = SC_OVR_KC2 * spa;
    if (spa + SC_OVR_ABS2 < o2) o2 = spa + SC_OVR_ABS2;
#if SC_OVR_LO
    /* below SC_STALL_LO_SP the same rule after a kick, from far higher multiples
     * (the model's low-speed plants surge up to ~6.5x for real; a release ran at 16x for 2.5 s) */
    if (lo && stick && (s->stuck >= 2u || s->post_n)) {
      kact = 1; o1 = SC_OVR_LO_K1 * spa; o2 = SC_OVR_LO_K2 * spa;
    }
#endif
#if SC_OVR_NP
    /* also after SC_NP_ARM_N samples at the report level without progress (any CL_FLAGS: a
     * held or blocked track that is let go), back to the integral at the last progress,
     * from the higher threshold o2 only (from o1 the flags 3 ground stalls re-stalled: model
     * mean stop 0.74 -> 0.90 s) */
    if (!kact && !lo && s->np_post) { kact = 1; iref = s->i_np; o1 = o2; }   /* np_post arms with STICK only */
    /* after a kick that followed a push without progress, back to the lower of the
     * pre-kick integral and the integral at the last progress (held from the command start the
     * pre-kick integral is the PI's own wind-up: 2x sp for 1.4 s after the release) */
    else if (kact && !lo && s->np_post && s->i_np < iref) iref = s->i_np;
#endif
    /* the integral drops only after SC_OVR_DROP_N readings in a row above o1 (one
     * artefact reading no longer throws the push away; the effort cap below stays per sample) */
    if (ts_eff == SC_TACH_OK && kact && m > o1) { if (s->ovr_n < 255u) s->ovr_n++; }
    else s->ovr_n = 0;
    if (s->ovr_n >= SC_OVR_DROP_N && s->integ > iref) {
      s->integ = iref;                                  /* at once, not at ki * e */
      s->ovr = 2;
    }
    /* 20009: after break-away, P may not cut the effort below the running
     * level (ff + the learned running integral, only below the setpoint) */
    if (stick && s->slip_n) {
      if (((s->run_ok >> dix) & 1u) && m < spa) {
        floor_u = ff + s->i_run[dix];
        if (ff + p + s->integ < floor_u) p = floor_u - ff - s->integ;
      }
      s->slip_n--;
    }
    /* 20009: learn the running integral during steady motion */
    if (stick && !s->stuck && !s->slip_n && ts_eff == SC_TACH_OK && e < 0.25f * spa && e > -0.25f * spa) {
      if (s->steady_n < 0xFFFFu) s->steady_n++;
      if (s->steady_n >= SC_STICK_RUN_N) {
        if ((s->run_ok >> dix) & 1u) s->i_run[dix] += SC_STICK_RUN_ALPHA * (s->integ - s->i_run[dix]);
        else { s->i_run[dix] = s->integ; s->run_ok |= (uint8_t)(1u << dix); }
      }
    } else if (stick && !s->slip_n) {
      s->steady_n = 0;
    }
    ua = ff + p + s->integ;
    s->base = ff + s->integ;
    /* 20009: the overspeed effort caps (P may still cut below).  No cap on P while
     * kicking (a development image clamped ff + P + I at kc) */
    if (ts_eff == SC_TACH_OK && kact) {
      if (m > o2) { if (ua > ff) { ua = ff; if (!s->ovr) s->ovr = 1; } }
      else if (m > o1) {
        floor_u = ff + (iref > 0.0f ? iref : 0.0f);
        if (ua > floor_u) { ua = floor_u; if (!s->ovr) s->ovr = 1; }
      }
    }
    if (s->ovr) s->ovrs++;
  }

  (void)breakaway;
  if (ua >= cap) { ua = cap; f |= SC_F_SAT; }   /* 20007: incl. the effort rise limit */
  /* never drive against the setpoint (the bridge would brake through
   * ProtectHB) and never 0, which the state machine reads as Stop */
  if (ua < 1.0f) ua = 1.0f;

  /* 20009: no-progress REPORT (speed_ctrl.h).  Telemetry only: nothing here
   * changes ua.  Net hall travel, so rocking and chatter do not count as motion; anchored,
   * re-anchored on progress or when pushed back; the count runs only while the effort stays
   * at the level (consecutive) */
  if (s->pos_ok) {
    dp = sc_pos_diff(s->pos, s->np_pos, sgn);
    unp = ff + (((s->run_ok >> dix) & 1u) ? s->i_run[dix] : 0.0f) + SC_NP_MARGIN;
    if (unp < SC_NP_U_MIN) unp = SC_NP_U_MIN;
#if SC_START_PHASE
    /* 20009: start phase (speed_ctrl.h) */
    if (s->st == SC_ST_START) {
      lim = cap_hard < g->tach_fault_u ? cap_hard : g->tach_fault_u;
      /* ff + I at the kick bound while a kick runs (after a break-away the progress steps come a few
       * samples later: those samples do not count) */
      if ((s->stuck == 1u || s->stuck == 2u) && !(s->latched & SC_F_TACH) && s->base >= lim - 1.0f && s->st_b < 255u) s->st_b++;
      if (s->st_b >= SC_ST_BND_N) s->st = SC_ST_HOLD;          /* the bound leg only */
    } else if (s->st == SC_ST_WIN) {
      if (s->st_n) s->st_n--;
      /* ends once running steadily, or on a hold (speed_ctrl.h) */
      if (!s->st_n && (s->steady_n >= SC_STICK_RUN_N || s->np_n >= SC_ST_WIN_NP)) s->st = SC_ST_RUN;
    }
#endif
    if (dp >= SC_NP_STEPS) {                                                /* progress */
      s->np_n = 0; s->np = 0; s->np_pos = s->pos;
      if (!s->np_post) s->i_np = s->integ;   /* not while armed: the release's own first steps */
      if (s->st == SC_ST_START) { s->st = SC_ST_WIN; s->st_n = SC_ST_WIN_N; }
      else if (s->st == SC_ST_HOLD) s->st = SC_ST_RUN;                                  /* a release: all rules */
    } else {
      if (dp <= -SC_NP_STEPS) s->np_pos = s->pos;                           /* pushed back: not progress */
      if (ua >= unp) {
        if (s->np_n < 0xFFFFu) s->np_n++;
        /* at least the time 2 x SC_NP_STEPS edges take at the setpoint (below ~0.02 m/s 4 steps
         * take longer than SC_NP_N: a track moving at 0.01 m/s was reported) */
        nwin = (float)(2 * SC_NP_STEPS) * 20.0f / (spa * SC_DT_S);
        if ((float)s->np_n >= nwin && s->np_n >= SC_NP_N && !s->np) {
          /* count first, then the flag: the reply ISR (reg 161) never sees bit 15
           * with a right count of 0 (= 0x8000, "unsupported") */
          if (s->np_cnt < SC_NP_CNT_MAX) s->np_cnt++;
          s->np = 1;
        }
      } else {
        s->np_n = 0;
        if (ua < unp - SC_NP_HYST) s->np = 0;                                /* effort clearly lower again */
      }
    }
    /* arms the overspeed rule (SC_OVR_NP) for SC_POST_N samples: SC_NP_ARM_N samples at the
     * report level without progress.  Only the overspeed rule reads it, and that acts only on a
     * track that already moves at o2 */
    /* STICK only (its only readers, the overspeed rule and sc_kick_window, act for STICK only:
     * flags 3 / 11 keep the base rules) */
    /* not in the start phase */
    if (s->np_n >= SC_NP_ARM_N && stick && !sc_st_3i(s)) s->np_post = SC_POST_N;
    else if (s->np_post) s->np_post--;
  }

  s->faults = f | s->latched;
  s->u = sgn * ua;
  return s->u;
}

/* 20007: battery-overcurrent back-off and latch (see speed_ctrl.h) */
void sc_oc_config(sc_oc_t *o, uint16_t holdoff_ms, float ramp, uint8_t latch_n, uint16_t window_ms)
{
  float n;
  o->holdoff_n = (uint16_t)(holdoff_ms / 10u);
  o->window_n = (uint16_t)(window_ms / 10u);
  o->latch_n = latch_n ? latch_n : 1u;
  o->ramp = ramp > 1.0f ? ramp : 1.0f;
  /* 20009: clamp before the conversion; a ramp below ~1.53 duty/s
   * (not reachable through OC_RAMP 50..2000) gave > 65535, undefined behaviour */
  n = 1000.0f / o->ramp / SC_DT_S + 0.5f;
  o->rampback_n = (uint16_t)(n < 65535.0f ? n : 65535.0f);
}

void sc_oc_init(sc_oc_t *o, uint16_t trips_now)
{
  sc_oc_config(o, SC_OC_HOLDOFF * 10u, SC_OC_RAMP, SC_OC_LATCH_N, SC_OC_WINDOW * 10u);
  sc_oc_reset(o, trips_now);
}

void sc_oc_reset(sc_oc_t *o, uint16_t trips_now)
{
  o->state = SC_OC_NORMAL;
  o->in_window = 0;
  o->hold = 0;
  o->window_age = 0;
  o->trips_seen = trips_now;
}

float sc_oc_u_slew(const sc_oc_t *o, float u_slew)
{
  if (o->state != SC_OC_RAMPBACK) return u_slew;
  if (u_slew <= 0.0f || o->ramp < u_slew) return o->ramp;
  return u_slew;
}

uint8_t sc_oc_step(sc_oc_t *o, uint8_t oc_active, uint16_t trips_now, uint8_t cmd_zero)
{
  uint16_t fresh = (uint16_t)(trips_now - o->trips_seen);
  o->trips_seen = trips_now;

  if (o->in_window) {
    if (o->window_age < 0xFFFFu) o->window_age++;
    if (o->window_age >= o->window_n) { o->in_window = 0; o->window_age = 0; }
  }
  while (fresh) {
    if (o->in_window == 0) o->window_age = 0;
    if (o->in_window < 255u) o->in_window++;
    fresh--;
  }
  if (o->in_window >= o->latch_n) o->state = SC_OC_LATCHED;

  switch (o->state) {
    case SC_OC_LATCHED:
      if (cmd_zero && !oc_active) { o->state = SC_OC_NORMAL; o->in_window = 0; o->window_age = 0; return 0; }
      return 1;
    case SC_OC_TRIPPED:
      if (!oc_active) { o->state = SC_OC_HOLD; o->hold = o->holdoff_n; }
      return 1;
    case SC_OC_HOLD:
      if (oc_active) { o->state = SC_OC_TRIPPED; return 1; }
      if (o->hold) o->hold--;
      if (o->hold == 0) { o->state = SC_OC_RAMPBACK; o->hold = o->rampback_n; return 0; }
      return 1;
    case SC_OC_RAMPBACK:
      if (oc_active) { o->state = SC_OC_TRIPPED; return 1; }
      if (o->hold) o->hold--;
      if (o->hold == 0 || cmd_zero) o->state = SC_OC_NORMAL;
      return 0;
    default:
      if (oc_active) { o->state = SC_OC_TRIPPED; return 1; }
      return 0;
  }
}

/* 20007: battery-overcurrent log (see speed_ctrl.h) */
void sc_oclog_current(volatile sc_oclog_t *l, uint16_t a, uint16_t b)
{
  uint16_t v[2];
  uint8_t i;
  v[0] = a > 0x7FFFu ? 0x7FFFu : a;
  v[1] = b > 0x7FFFu ? 0x7FFFu : b;
  for (i = 0; i < 2; i++) {
    if (l->peak_clear[i]) { l->peak_clear[i] = 0; l->peak[i] = v[i]; }
    else if (v[i] > l->peak[i]) l->peak[i] = v[i];
  }
}

void sc_oclog_trip(volatile sc_oclog_t *l, uint16_t a, uint16_t b, uint16_t level,
                   uint16_t loop_count, uint32_t sample, int16_t u_l, int16_t u_r, uint8_t mode)
{
  l->loop_at = loop_count;
  l->sample_at = sample;
  l->bat[0] = a > 0x7FFFu ? 0x7FFFu : a;
  l->bat[1] = b > 0x7FFFu ? 0x7FFFu : b;
  l->u[0] = u_l;
  l->u[1] = u_r;
  l->info = (uint16_t)mode | (a >= level ? 0x100u : 0u) | (b >= level ? 0x200u : 0u);
  l->trips = (uint16_t)((l->trips + 1u) & 0x7FFFu);
}

uint16_t sc_oclog_age(volatile sc_oclog_t *l, uint32_t sample_now)
{
  uint32_t d;
  if (l->trips == 0u) return 0x7FFFu;
  d = (sample_now - l->sample_at) / 10u;
  return d > 0x7FFFu ? 0x7FFFu : (uint16_t)d;
}

uint16_t sc_oclog_peak_read(volatile sc_oclog_t *l, uint8_t side)
{
  uint16_t v = l->peak[side & 1u];
  l->peak_clear[side & 1u] = 1;   /* the next 1 ms sample starts the new peak */
  return v;
}
