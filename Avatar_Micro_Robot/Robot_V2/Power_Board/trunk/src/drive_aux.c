/*
 * drive_aux.c -- see drive_aux.h (20009).
 * No hardware access; tools/hosttest compiles this file natively.
 */
#include "drive_aux.h"

/* ---- battery soft limit -------------------------------------------------- */
void da_bil_init(da_bil_t *b)
{
  b->cap = DA_CAP_MAX;
  b->active = 0;
  b->over = 0;
  b->engagements = 0;
  b->lim = 0;
}

uint16_t da_bil_step(da_bil_t *b, uint8_t enabled, uint16_t trip, uint16_t pct, uint16_t peak, uint16_t u_now)
{
  uint16_t lim, rel;
  if (!enabled || trip == 0u) {
    b->cap = DA_CAP_MAX;
    b->active = 0;
    b->over = 0;
    b->lim = 0;
    return b->cap;
  }
  if (pct > 100u) pct = 100u;
  lim = (uint16_t)(((uint32_t)trip * pct + 50u) / 100u);   /* 512 x 80 % = 410 */
  rel = (uint16_t)(((uint32_t)lim * DA_BIL_REL_PCT) / 100u);
  b->lim = lim;
  if (peak >= lim) {
    if (!b->over) b->engagements = (uint16_t)((b->engagements + 1u) & 0x7FFFu);
    /* the first fold starts at the effort the drive has now, not at the
     * (possibly far higher) cap, so it bites in the first sample */
    if (u_now > DA_CAP_MAX) u_now = DA_CAP_MAX;
    if (!b->active && u_now < b->cap) b->cap = u_now;
    b->cap = b->cap > DA_BIL_CAP_MIN + DA_BIL_STEP_DOWN ? (uint16_t)(b->cap - DA_BIL_STEP_DOWN) : DA_BIL_CAP_MIN;
    b->active = 1;
    b->over = 1;
  } else {
    b->over = 0;
    if (peak < rel && b->active) {
      b->cap = (uint16_t)(b->cap + DA_BIL_STEP_UP);
      if (b->cap >= DA_CAP_MAX) { b->cap = DA_CAP_MAX; b->active = 0; }
    }
    /* between rel and lim: hold */
  }
  return b->cap;
}

uint16_t da_bil_register(const da_bil_t *b, uint8_t enabled)
{
  uint16_t c = b->cap > 0x7FFu ? 0x7FFu : b->cap;
  return (uint16_t)(c | (enabled ? 0x0800u : 0u) | (b->active ? 0x1000u : 0u) | (b->over ? 0x2000u : 0u));
}

/* ---- voltage-compensated feedforward ------------------------------------- */
void da_vc_init(da_vc_t *v)
{
  v->v_f = 0.0f;
  v->scale = 1.0f;
  v->clamped = 0;
  v->novalid = 1;
}

float da_vc_step(da_vc_t *v, uint8_t enabled, uint16_t a, uint16_t b)
{
  uint8_t ok_a = (uint8_t)(a >= DA_VC_MIN_COUNTS && a <= DA_VC_MAX_COUNTS);
  uint8_t ok_b = (uint8_t)(b >= DA_VC_MIN_COUNTS && b <= DA_VC_MAX_COUNTS);
  float x, s;
  v->novalid = (uint8_t)!(ok_a || ok_b);
  if (!v->novalid) {
    if (ok_a && ok_b) x = 0.5f * ((float)a + (float)b);
    else x = ok_a ? (float)a : (float)b;
    if (v->v_f <= 0.0f) v->v_f = x;               /* first reading: no ramp from 0 */
    else v->v_f += DA_VC_ALPHA * (x - v->v_f);
  }
  /* the filter runs while off too, so switching it on does not step */
  if (!enabled || v->v_f <= 0.0f) {
    v->scale = 1.0f;
    v->clamped = 0;
    return v->scale;
  }
  s = DA_VC_REF_COUNTS / v->v_f;
  v->clamped = 0;
  if (s < DA_VC_SCALE_MIN) { s = DA_VC_SCALE_MIN; v->clamped = 1; }
  else if (s > DA_VC_SCALE_MAX) { s = DA_VC_SCALE_MAX; v->clamped = 1; }
  v->scale = s;
  return s;
}

uint16_t da_vc_register(const da_vc_t *v, uint8_t enabled)
{
  float s = v->scale * 1000.0f + 0.5f;
  uint16_t r = s >= 4095.0f ? 4095u : (s <= 0.0f ? 0u : (uint16_t)s);
  return (uint16_t)(r | (enabled ? 0x1000u : 0u) | (v->clamped ? 0x2000u : 0u) | (v->novalid ? 0x4000u : 0u));
}

/* ---- battery-trip test hook ----------------------------------------------- */
void da_hook_init(da_hook_t *h)
{
  h->unlock_ms = 0;
  h->last_cmd = 0;
  h->last_val = 0;
  h->count = 0;
  h->pending = 0;
  h->injected = 0;
}

void da_hook_frame(da_hook_t *h, uint8_t cmd, uint8_t val, uint8_t motors_neutral)
{
  uint8_t unlock = (uint8_t)(cmd == DA_HOOK_UNLOCK_CMD && val == DA_HOOK_UNLOCK_VAL && motors_neutral);
  uint8_t inject = (uint8_t)(cmd == DA_HOOK_INJECT_CMD && val == DA_HOOK_INJECT_VAL && h->unlock_ms != 0u);
  if (!unlock && !inject) {             /* any other frame disarms (and re-allows a spent command) */
    h->count = 0;
    h->last_cmd = 0;
    return;
  }
  if (h->count == 0xFFu && cmd == h->last_cmd) return;   /* spent: needs a different frame first */
  if (cmd == h->last_cmd && val == h->last_val) {
    if (h->count < DA_HOOK_FRAMES) h->count++;
  } else {
    h->last_cmd = cmd;
    h->last_val = val;
    h->count = 1;
  }
  if (h->count == DA_HOOK_FRAMES) {
    h->count = 0xFFu;
    if (unlock) h->unlock_ms = DA_HOOK_UNLOCK_MS;
    else h->pending = 1;
  }
}

void da_hook_tick_ms(da_hook_t *h)
{
  if (h->unlock_ms) h->unlock_ms--;
  if (!h->unlock_ms) h->pending = 0;    /* an injection never outlives the unlock */
}

uint8_t da_hook_take(da_hook_t *h)
{
  if (!h->pending || !h->unlock_ms) return 0;
  h->pending = 0;
  h->injected = (uint16_t)((h->injected + 1u) & 0x7FFFu);
  return 1;
}

uint16_t da_hook_register(const da_hook_t *h)
{
  uint16_t s = (uint16_t)((h->unlock_ms + 999u) / 1000u);
  uint16_t n = h->injected > 63u ? 63u : h->injected;
  if (s > 127u) s = 127u;
  return (uint16_t)((h->unlock_ms ? 1u : 0u) | (h->pending ? 2u : 0u) | (n << 2) | (s << 8));
}

/* ---- OC trip-counter trace ------------------------------------------------- */
void da_occ_note(volatile da_occ_t *o, int counter)
{
  uint8_t c = counter < 0 ? 0u : (counter > 127 ? 127u : (uint8_t)counter);
  o->now = c;
  if (o->clear) { o->clear = 0; o->max = c; }
  else if (c > o->max) o->max = c;
}

uint16_t da_occ_read(volatile da_occ_t *o)
{
  uint16_t v = (uint16_t)(((uint16_t)o->now << 8) | o->max);
  o->clear = 1;
  return v;
}
