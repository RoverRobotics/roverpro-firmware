/*
 * board_health.c -- see board_health.h (20009).  Integer only.
 */
#include "board_health.h"

void bh_thermal_init(bh_thermal_t *t)
{
  t->cap = BH_CAP_MAX;
  t->target = BH_CAP_MAX;
  t->t_eff = -128;
  t->hot = 0;
  t->enabled = 0;
  t->blind = 0;
  t->blind_ms = 0;
  t->slew_acc = 0;
}

/* 16-bit only: (1000 - 500) * 10 fits; no 32-bit library division (the
 * long-range ___divsi3 call that would need -mlarge-code) */
static uint16_t cap_for(int16_t t)
{
  uint16_t d;
  if (t < BH_TH_START_C) return BH_CAP_MAX;
  if (t >= BH_TH_FULL_C) return BH_TH_MIN_CAP;
  d = (uint16_t)((BH_CAP_MAX - BH_TH_MIN_CAP) * (uint16_t)(t - BH_TH_START_C)) / (uint16_t)(BH_TH_FULL_C - BH_TH_START_C);
  return (uint16_t)(BH_CAP_MAX - d);
}

uint16_t bh_thermal_step(bh_thermal_t *t, uint8_t enabled, uint8_t have, uint8_t hot, uint16_t dt_ms)
{
  uint16_t step;
  t->enabled = enabled;
  if (have) {
    t->hot = hot;
    t->blind_ms = 0;
    t->blind = 0;
    if (t->t_eff == -128 || hot > t->t_eff) t->t_eff = hot;
    else if ((int16_t)hot + BH_TH_HYST_C <= t->t_eff) t->t_eff = (int16_t)(hot + BH_TH_HYST_C);
  } else {
    if (t->blind_ms < 0xFFFFu - dt_ms) t->blind_ms = (uint16_t)(t->blind_ms + dt_ms);
    else t->blind_ms = 0xFFFFu;
    if (t->blind_ms >= BH_TH_BLIND_MS) t->blind = 1;
  }
  if (!enabled) {
    t->target = BH_CAP_MAX;
    t->cap = BH_CAP_MAX;
    t->slew_acc = 0;
    return t->cap;
  }
  t->target = t->t_eff == -128 ? BH_CAP_MAX : cap_for(t->t_eff);
  if (t->blind && t->target > BH_TH_BLIND_CAP) t->target = BH_TH_BLIND_CAP;
  /* slew: BH_TH_SLEW duty per 1000 ms, accumulated in 0.01 duty (16-bit: dt
   * is clamped to 100 ms per call, the glue calls every 10 ms) */
  if (dt_ms > 100u) dt_ms = 100u;
  t->slew_acc = (uint16_t)(t->slew_acc + (uint16_t)(BH_TH_SLEW * dt_ms) / 10u);
  step = (uint16_t)(t->slew_acc / 100u);
  t->slew_acc = (uint16_t)(t->slew_acc % 100u);
  if (t->cap > t->target) t->cap = (uint16_t)(t->cap - step > t->target && t->cap > step ? t->cap - step : t->target);
  else if (t->cap < t->target) t->cap = (uint16_t)(t->cap + step < t->target ? t->cap + step : t->target);
  return t->cap;
}

int bh_cap_effort(const bh_thermal_t *t, int effort)
{
  int c = (int)t->cap;
  if (effort > c) return c;
  if (effort < -c) return -c;
  return effort;
}

/* reg 133: bits 0..10 cap (duty), bit 11 enabled, bit 12 derating (cap < 1000),
 * bit 13 blind (no valid temperature for BH_TH_BLIND_MS), bit 14 effective
 * temperature at or above BH_TH_START_C */
uint16_t bh_thermal_register(const bh_thermal_t *t)
{
  uint16_t v = (uint16_t)(t->cap & 0x07FFu);
  if (t->enabled) v |= 0x0800u;
  if (t->cap < BH_CAP_MAX) v |= 0x1000u;
  if (t->blind) v |= 0x2000u;
  if (t->t_eff != -128 && t->t_eff >= BH_TH_START_C) v |= 0x4000u;
  return v;
}

/* reg 139: lo = effective temperature (0xFF none yet), hi = last valid hotter input */
uint16_t bh_thermal_temp_register(const bh_thermal_t *t)
{
  uint8_t e = t->t_eff == -128 ? 0xFFu : (t->t_eff < 0 ? 0u : (t->t_eff > 254 ? 254u : (uint8_t)t->t_eff));
  return (uint16_t)(e | ((uint16_t)t->hot << 8));
}

void bh_ff_init(bh_ff_t *f)
{
  f->live = f->first = f->ever = f->have_first = 0;
  f->changes = 0;
}

void bh_ff_step(bh_ff_t *f, uint8_t raw)
{
  raw &= 0x0Fu;
  if (!f->have_first) {
    f->first = raw;
    f->live = raw;
    f->have_first = 1;
    return;
  }
  if (raw != f->live) f->changes = (uint16_t)((f->changes + 1u) & 0x7FFFu);
  f->live = raw;
  f->ever = (uint8_t)(f->ever | (raw ^ f->first));
}

/* reg 135: bits 0..3 live pins (M1_FF1, M1_FF2, M2_FF1, M2_FF2; 1 = high),
 * bits 4..7 the pattern at the first sample, bits 8..11 pins that ever left
 * it (latched), bit 12 sampled; reg 137 (glue) = changes */
uint16_t bh_ff_register(const bh_ff_t *f)
{
  return (uint16_t)((f->live & 0x0Fu) | ((f->first & 0x0Fu) << 4) | ((uint16_t)(f->ever & 0x0Fu) << 8) |
                    (f->have_first ? 0x1000u : 0u));
}

uint8_t bh_fan_gate(uint8_t quiet, uint8_t have, uint8_t hot, uint8_t t_start)
{
  uint8_t on_at = t_start > BH_FAN_GATE_MARGIN_C ? (uint8_t)(t_start - BH_FAN_GATE_MARGIN_C) : 0u;
  if (!have) return 0;
  if (quiet) return (uint8_t)(hot >= on_at ? 0u : 1u);
  return (uint8_t)((uint16_t)hot + BH_FAN_GATE_HYST_C < on_at ? 1u : 0u);
}

/* ---- 20009: low-voltage derate ----------------------------------- */
void bh_lowv_init(bh_lowv_t *l)
{
  l->cap = BH_CAP_MAX;
  l->target = BH_CAP_MAX;
  l->v16 = 0;
  l->v_eff = 0;
  l->enabled = 0;
  l->novalid = 1;
  l->slew_acc = 0;
  l->engagements = 0;
  l->derating = 0;
}

static uint16_t lv_cap_for(uint16_t v)
{
  uint16_t d;
  if (v > BH_LV_START) return BH_CAP_MAX;
  if (v <= BH_LV_FLOOR) return BH_LV_MIN_CAP;
  /* (1000 - 400) * 47 = 28200 fits 16 bit */
  d = (uint16_t)((BH_CAP_MAX - BH_LV_MIN_CAP) * (uint16_t)(BH_LV_START - v)) / (uint16_t)(BH_LV_START - BH_LV_FLOOR);
  return (uint16_t)(BH_CAP_MAX - d);
}

uint16_t bh_lowv_step(bh_lowv_t *l, uint8_t enabled, uint16_t a, uint16_t b, uint16_t dt_ms)
{
  uint8_t ok_a = (uint8_t)(a >= BH_LV_VALID_MIN && a <= BH_LV_VALID_MAX);
  uint8_t ok_b = (uint8_t)(b >= BH_LV_VALID_MIN && b <= BH_LV_VALID_MAX);
  uint16_t x, vf, step;
  uint8_t was = l->derating;
  l->enabled = enabled;
  l->novalid = (uint8_t)!(ok_a || ok_b);
  if (!l->novalid) {
    if (ok_a && ok_b) x = a < b ? a : b;
    else x = ok_a ? a : b;
    if (l->v16 <= 0) l->v16 = (int16_t)(x * 16u);          /* first reading: no ramp from 0 */
    else {
      int16_t d = (int16_t)((int16_t)(x * 16u) - l->v16), st = (int16_t)(d / BH_LV_FILT_DIV);
      if (st == 0 && d != 0) st = d > 0 ? 1 : -1;            /* no dead band from the truncation */
      l->v16 = (int16_t)(l->v16 + st);
    }
    vf = (uint16_t)(l->v16 / 16);
    if (l->v_eff == 0u || vf < l->v_eff) l->v_eff = vf;
    else if (vf >= (uint16_t)(l->v_eff + BH_LV_HYST)) l->v_eff = (uint16_t)(vf - BH_LV_HYST);
  }
  if (!enabled) {
    l->target = BH_CAP_MAX;
    l->cap = BH_CAP_MAX;
    l->slew_acc = 0;
    l->derating = 0;
    return l->cap;
  }
  /* no valid section: no cap (the reading, not the pack, is missing) */
  l->target = (l->novalid || l->v_eff == 0u) ? BH_CAP_MAX : lv_cap_for(l->v_eff);
  if (dt_ms > 100u) dt_ms = 100u;
  l->slew_acc = (uint16_t)(l->slew_acc + (uint16_t)(BH_LV_SLEW * dt_ms) / 10u);
  step = (uint16_t)(l->slew_acc / 100u);
  l->slew_acc = (uint16_t)(l->slew_acc % 100u);
  if (l->cap > l->target) l->cap = (uint16_t)(l->cap - step > l->target && l->cap > step ? l->cap - step : l->target);
  else if (l->cap < l->target) l->cap = (uint16_t)(l->cap + step < l->target ? l->cap + step : l->target);
  l->derating = (uint8_t)(l->cap < BH_CAP_MAX);
  if (l->derating && !was) l->engagements = (uint16_t)((l->engagements + 1u) & 0x7FFFu);
  return l->cap;
}

uint16_t bh_lowv_register(const bh_lowv_t *l)
{
  uint16_t v = (uint16_t)(l->cap & 0x03FFu);
  if (l->enabled) v |= 0x0400u;
  if (l->cap < BH_CAP_MAX) v |= 0x0800u;
  if (l->novalid) v |= 0x1000u;
  if (l->v_eff != 0u && l->v_eff <= BH_LV_FLOOR) v |= 0x2000u;
  if (l->v_eff != 0u && l->v_eff <= BH_LV_START) v |= 0x4000u;
  return v;
}

/* ---- 20009: fan rotation from the tach ---------------------------- */
void bh_fan_init(bh_fan_t *f)
{
  f->tach = 0;
  f->have = 0;
  f->spinning = f->ever_spun = f->stalled = f->unavail = f->tach_zero = 0;
  f->boot_s = 15;
  f->stall_ms = 0;
  f->high_ms = 0;
}

void bh_fan_boot(bh_fan_t *f, uint8_t seen, uint8_t secs, uint8_t unavail)
{
  f->unavail = (uint8_t)(!seen && unavail);
  if (seen) {
    f->ever_spun = 1;
    f->boot_s = secs > 14u ? 14u : secs;
  } else {
    f->boot_s = 15;
  }
}

static uint16_t add_sat(uint16_t a, uint16_t b) { return (uint16_t)(a > 0xFFFFu - b ? 0xFFFFu : a + b); }

void bh_fan_step(bh_fan_t *f, uint8_t tach, uint8_t duty, uint8_t duty_valid, uint16_t dt_ms)
{
  uint8_t high = (uint8_t)(duty_valid && duty >= BH_FAN_DUTY_HIGH);
  f->tach = tach;
  f->have = 1;
  f->tach_zero = (uint8_t)(tach == 0u);
  f->spinning = (uint8_t)(tach >= 1u && tach <= BH_FAN_SPIN_MAX);
  if (f->spinning) {
    f->ever_spun = 1;
    f->unavail = 0;           /* a valid reading re-arms the tach checks */
    f->stall_ms = 0;
    f->high_ms = 0;
    f->stalled = 0;
    return;
  }
  /* stalled / overflow reading */
  if (tach == 0xFFu && high) {
    f->stall_ms = add_sat(f->stall_ms, dt_ms);
    if (!f->ever_spun) f->high_ms = add_sat(f->high_ms, dt_ms);
  } else {
    if (!high) f->stall_ms = 0;   /* a low duty may legitimately stop the fan */
    f->high_ms = 0;               /* unavailability needs consecutive 0xFF at high duty */
  }
  if (!f->ever_spun && f->high_ms >= BH_FAN_UNAVAIL_MS) f->unavail = 1;
  f->stalled = (uint8_t)(BH_FAN_STALL_ALARM && f->ever_spun && !f->unavail && f->stall_ms >= BH_FAN_STALL_MS);
}

uint16_t bh_fan_register(const bh_fan_t *f)
{
  uint16_t v = f->tach;
  v |= (uint16_t)((uint16_t)(f->boot_s & 0x0Fu) << 8);
  if (f->ever_spun) v |= 0x1000u;
  if (f->stalled) v |= 0x2000u;
  if (f->unavail) v |= 0x4000u;
  return v;
}
