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
  /* s->meas is kept: it tracks the real track speed in every mode */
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
  uint8_t hold;
  uint8_t f = 0;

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
  if (s->u * sgn < 0.0f) { s->integ = 0.0f; s->sp_prev = 0.0f; s->base = 0.0f; }   /* direction changed */
  spa = sc_absf(s->sp);
  /* 20008: setpoint acceleration (magnitude), for the ka term */
  acc = (spa - s->sp_prev) * (1.0f / SC_DT_S);
  if (acc > SC_ACC_MAX) acc = SC_ACC_MAX;
  else if (acc < -SC_ACC_MAX) acc = -SC_ACC_MAX;
  s->sp_prev = spa;
  m = sgn * s->meas;                         /* speed in the commanded direction */

  /* no tach while driving hard = broken sensor or stalled track */
  if (tach_state != SC_TACH_OK && sc_absf(s->u) >= g->tach_fault_u) {
    if (s->nofb < 0xFFFFu) s->nofb++;
  } else if (tach_state == SC_TACH_OK) {
    s->nofb = 0;
  }
  if (g->tach_fault_n && s->nofb >= g->tach_fault_n) s->latched |= SC_F_TACH;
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
    if (lim < cap) cap = lim;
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
  if (ff < 0.0f) ff = 0.0f;
  /* 20008: proportional gain kp_lo up to v_sched, kp from 2 * v_sched */
  kp = g->kp;
  if (g->kp_lo > 0.0f && g->v_sched > 0.0f && spa < 2.0f * g->v_sched) {
    if (spa <= g->v_sched) kp = g->kp_lo;
    else kp = g->kp_lo + (g->kp - g->kp_lo) * (spa - g->v_sched) / g->v_sched;
  }
  if (s->latched & SC_F_TACH) {
    s->integ = 0.0f;
    ua = ff;
  } else {
    e = spa - m;
    p = kp * e;
    /* 20008 (SC_FL_START): no speed reading yet (standing, or the first
     * edges after a start): the error is the whole setpoint and its P
     * share alone would drive a creep setpoint to 2..3 times its speed
     * before the first reading arrives; leave the start to FF + I */
    if ((g->flags & SC_FL_START) && tach_state != SC_TACH_OK) {
      p = 0.0f;
      /* nor I while the first two edges at the setpoint speed (20 s / ERPM
       * each) plus 30 ms can still be on their way; after that the
       * integral raises the effort until the track breaks away */
      if (s->noread < 0xFFFFu) s->noread++;
      if ((float)s->noread * SC_DT_S < 40.0f / spa + 0.03f) e = 0.0f;
    } else {
      s->noread = 0;
    }
    ni = s->integ + g->ki * e * SC_DT_S;
    if (ni > g->i_max) ni = g->i_max;
    else if (ni < -g->i_max) ni = -g->i_max;
    ua = ff + p + ni;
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
      hold = (e > 0.0f && ua > cap_hard) || (ua < 1.0f && e < 0.0f);
      if (!hold && e > 0.0f && ff + ni > cap) {
        ni = cap - ff;
        if (ni < s->integ) ni = s->integ;
      }
    } else {
      hold = (ua > cap && e > 0.0f) || (ua < 1.0f && e < 0.0f);
    }
    if (!hold) s->integ = ni;
    ua = ff + p + s->integ;
    s->base = ff + s->integ;
  }

  if (ua >= cap) { ua = cap; f |= SC_F_SAT; }   /* 20007: incl. the effort rise limit */
  /* never drive against the setpoint (the bridge would brake through
   * ProtectHB) and never 0, which the state machine reads as Stop */
  if (ua < 1.0f) ua = 1.0f;

  s->faults = f | s->latched;
  s->u = sgn * ua;
  return s->u;
}

/* 20007: battery-overcurrent back-off and latch (see speed_ctrl.h) */
void sc_oc_config(sc_oc_t *o, uint16_t holdoff_ms, float ramp, uint8_t latch_n, uint16_t window_ms)
{
  o->holdoff_n = (uint16_t)(holdoff_ms / 10u);
  o->window_n = (uint16_t)(window_ms / 10u);
  o->latch_n = latch_n ? latch_n : 1u;
  o->ramp = ramp > 1.0f ? ramp : 1.0f;
  o->rampback_n = (uint16_t)(1000.0f / o->ramp / SC_DT_S + 0.5f);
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
