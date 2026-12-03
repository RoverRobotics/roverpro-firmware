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
  since_t5 = (float)since_edge_t4 * SC_T5_PER_T4;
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
  float sgn, spa, m, e, ff, ni, cap, ua, p;
  uint8_t f = 0;

  /* measured speed: runs in every state so telemetry stays live */
  s->meas = g->alpha * s->meas + (1.0f - g->alpha) * meas_raw;
  if (tach_state == SC_TACH_BAD) f |= SC_F_MEAS_BAD;

  if (stop_now) {
    sc_reset(s, g);
    s->faults = f;
    return 0.0f;
  }

  if (g->accel > 0.0f || g->decel > 0.0f)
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

  ff = (sgn > 0.0f ? g->ks : g->ks_rev) + g->kv * spa;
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

  if (ua >= cap) { ua = cap; f |= SC_F_SAT; }
  /* never drive against the setpoint (the bridge would brake through
   * ProtectHB) and never 0, which the state machine reads as Stop */
  if (ua < 1.0f) ua = 1.0f;

  s->faults = f | s->latched;
  s->u = sgn * ua;
  return s->u;
}
