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
  float sgn, spa, m, e, ff, ni, cap, ua, p, ks, up, lim;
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
  if (s->u * sgn < 0.0f) s->integ = 0.0f;   /* direction changed */
  spa = sc_absf(s->sp);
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

  ks = sgn > 0.0f ? g->ks : g->ks_rev;
  /* 20007: effort rise limit.  Up to kS at once (the break-away the open
   * loop also reaches in ~0.1 s), then at most u_slew duty/s; treated like
   * the cap, so the integrator does not wind up against it */
  if (g->u_slew > 0.0f) {
    up = s->u * sgn > 0.0f ? sc_absf(s->u) : 0.0f;
    if (up < ks) up = ks;
    lim = up + g->u_slew * SC_DT_S;
    if (lim < cap) cap = lim;
  }

  ff = ks + g->kv * spa;
  if (s->latched & SC_F_TACH) {
    s->integ = 0.0f;
    ua = ff;
  } else {
    e = spa - m;
    p = g->kp * e;
    ni = s->integ + g->ki * e * SC_DT_S;
    if (ni > g->i_max) ni = g->i_max;
    else if (ni < -g->i_max) ni = -g->i_max;
    ua = ff + p + ni;
    /* conditional integration: no integrating further into a limit */
    if (!((ua > cap && e > 0.0f) || (ua < 1.0f && e < 0.0f))) s->integ = ni;
    ua = ff + p + s->integ;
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
