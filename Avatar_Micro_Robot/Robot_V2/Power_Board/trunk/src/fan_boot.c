/*
 * fan_boot.c -- see fan_boot.h (20009).  No SFR access here: everything goes
 * through the i2c2_hal_*() functions, so tools/hosttest compiles this file
 * against its I2C2 bus model.
 */
#include "fan_boot.h"
#include "i2c2_jobs.h"

static uint16_t fb_status = 0;
static uint8_t  fb_retries = 0;
static uint16_t fb_spin_units = 0xFFFFu;
static uint8_t  fb_tach_zero = 0;
static uint8_t  fb_tach_unavail = 0;   /* 20009 */
static uint8_t  fb_1c = 0, fb_1c_ok = 0;
uint8_t fan_boot_tach_zero(void) { return fb_tach_zero; }
uint8_t fan_boot_tach_unavail(void) { return fb_tach_unavail; }
uint8_t fan_boot_reg1c(uint8_t *v) { *v = fb_1c; return fb_1c_ok; }

/* 20009: real seconds from the burst start (fb_spin_units, block_ms
 * units) to the first confirmed rotation */

uint8_t fan_boot_spin_secs(void)
{
  uint16_t ms;
  if (fb_spin_units == 0xFFFFu) return 15u;
  ms = (uint16_t)((fb_spin_units / 100u) * FB_REAL_MS_X100);   /* <= 90 * 163, 16 bit */
  ms = (uint16_t)(ms / 1000u);
  return (uint8_t)(ms > 14u ? 14u : ms);
}

uint16_t fan_boot_status(void) { return fb_status; }

/* wait while busy() is true, at most FB_PHASE_POLLS polls */
static uint8_t fb_wait(const fb_ops_t *o, uint8_t (*busy)(void))
{
  uint16_t n;
  for (n = 0; n < FB_PHASE_POLLS; n++) {
    if (!busy()) return 1;
    o->poll();
  }
  return 0;
}

static uint8_t fb_not_idle(void) { return (uint8_t)!i2c2_hal_idle(); }

static uint8_t fb_abort(uint8_t why)
{
  i2c2_hal_recover();
  return why;
}

/* START, then a byte; FB_OK if it was ACKed */
static uint8_t fb_start_addr(const fb_ops_t *o, uint8_t addr_byte)
{
  if (!fb_wait(o, fb_not_idle)) return fb_abort(FB_TIMEOUT);
  i2c2_hal_start();
  if (!fb_wait(o, i2c2_hal_sen_busy)) return fb_abort(FB_TIMEOUT);
  if (i2c2_hal_collision()) return fb_abort(FB_COLL);
  i2c2_hal_tx(addr_byte);
  if (!fb_wait(o, i2c2_hal_tx_busy)) return fb_abort(FB_TIMEOUT);
  if (i2c2_hal_collision()) return fb_abort(FB_COLL);
  return i2c2_hal_nack() ? FB_NACK : FB_OK;
}

static uint8_t fb_byte(const fb_ops_t *o, uint8_t b)
{
  i2c2_hal_tx(b);
  if (!fb_wait(o, i2c2_hal_tx_busy)) return fb_abort(FB_TIMEOUT);
  if (i2c2_hal_collision()) return fb_abort(FB_COLL);
  return i2c2_hal_nack() ? FB_NACK : FB_OK;
}

static uint8_t fb_stop(const fb_ops_t *o, uint8_t r)
{
  i2c2_hal_stop();
  if (!fb_wait(o, i2c2_hal_pen_busy)) return fb_abort(FB_TIMEOUT);
  return r;
}

uint8_t fb_write(const fb_ops_t *o, uint8_t reg, uint8_t val)
{
  uint8_t r = fb_start_addr(o, (uint8_t)(FB_ADDR << 1));
  if (r == FB_TIMEOUT || r == FB_COLL) return r;
  if (r == FB_OK) r = fb_byte(o, reg);
  if (r == FB_TIMEOUT || r == FB_COLL) return r;
  if (r == FB_OK) r = fb_byte(o, val);
  if (r == FB_TIMEOUT || r == FB_COLL) return r;
  return fb_stop(o, r);
}

/* register pointer write, STOP, START, read one byte with NACK, STOP (as readI2C2_Reg) */
uint8_t fb_read(const fb_ops_t *o, uint8_t reg, uint8_t *val)
{
  uint8_t r = fb_start_addr(o, (uint8_t)(FB_ADDR << 1));
  if (r == FB_TIMEOUT || r == FB_COLL) return r;
  if (r == FB_OK) r = fb_byte(o, reg);
  if (r == FB_TIMEOUT || r == FB_COLL) return r;
  r = fb_stop(o, r);
  if (r != FB_OK) return r;
  r = fb_start_addr(o, (uint8_t)((FB_ADDR << 1) | 1u));
  if (r == FB_TIMEOUT || r == FB_COLL) return r;
  if (r != FB_OK) return fb_stop(o, r);
  i2c2_hal_rcen();
  if (!fb_wait(o, i2c2_hal_rcen_busy)) return fb_abort(FB_TIMEOUT);
  *val = i2c2_hal_rx();
  i2c2_hal_ack(1);
  if (!fb_wait(o, i2c2_hal_acken_busy)) return fb_abort(FB_TIMEOUT);
  return fb_stop(o, FB_OK);
}

static void fb_retry(const fb_ops_t *o)
{
  if (fb_retries < 7u) fb_retries++;   /* 3 bits (bit 11 = FB_ST_LATE) */
  i2c2_hal_recover();
  o->delay_ms(FB_RETRY_MS);
}

/* write until ACKed (FB_TRIES); then read back; returns 1 if ACKed, sets
 * FB_ST_MISMATCH if the read-back never matched */
static uint8_t fb_set(const fb_ops_t *o, uint8_t reg, uint8_t val, uint8_t verify)
{
  uint8_t t, rb, acked = 0;
  for (t = 0; t < FB_TRIES; t++) {
    if (fb_write(o, reg, val) == FB_OK) {
      acked = 1;
      if (!verify) return 1;
      if (fb_read(o, reg, &rb) == FB_OK && rb == val) return 1;
    }
    fb_retry(o);
  }
  if (acked) fb_status |= FB_ST_MISMATCH;
  return acked;
}

uint16_t fan_boot_run(const fb_ops_t *o)
{
  static const uint8_t prof[][2] = {
    {0x07, 120}, {0x08, 120}, {0x09, 240}, {0x0A, 240}, {0x0F, 40}, {0x10, 40},
    {0x12, 0x48}, {0x11, 0x3C}, {0x13, 0x66},
  };
  uint16_t waited = 0;
  uint8_t i, v, ok;

  fb_status = FB_ST_RAN;
  fb_retries = 0;
  fb_spin_units = 0xFFFFu;
  fb_tach_zero = 0;
  fb_tach_unavail = 0;
  fb_1c = 0;
  fb_1c_ok = 0;
  i2c2_hal_recover();                                  /* 1. bus clear */
  for (;;) {                                           /* 2. wait for the chip */
    if (fb_read(o, 0x11, &v) == FB_OK) { fb_status |= FB_ST_ANSWERED; break; }
    if (waited >= FB_WAIT_MS) break;
    i2c2_hal_recover();
    o->delay_ms(FB_POLL_MS);
    waited = (uint16_t)(waited + FB_POLL_MS);
  }
  fb_status |= (uint16_t)((waited / 100u > 7u ? 7u : waited / 100u) << 12);
  if (!(fb_status & FB_ST_ANSWERED)) {
    fb_status |= FB_ST_FAILED;
    return fb_status;
  }

  /* 3. reset (not read back: the bit may self-clear), manual mode, full duty */
  ok = fb_set(o, 0x02, 0x58, 0);
  o->delay_ms(20);
  ok = (uint8_t)(ok & fb_set(o, 0x11, 0x00, 1));
  ok = (uint8_t)(ok & fb_set(o, 0x12, 0x00, 1));
  ok = (uint8_t)(ok & fb_set(o, 0x0B, 240, 1));
  if (ok) {                                            /* 4. burst */
    uint16_t el, ff_from = 0xFFFFu;
    uint8_t spins = 0, t, duty_hi = 0;
    fb_status |= FB_ST_BURST;
    o->delay_ms(FB_BURST_MS / 3u);
    if (fb_read(o, 0x0D, &v) == FB_OK && v >= FB_DUTY_HI) { fb_status |= FB_ST_DUTY_SEEN; duty_hi = 1; }
    /* 20009: watch the tach through the rest of the burst (information
     * only, the burst is never extended on the tach) */
    el = (uint16_t)(FB_BURST_MS / 3u);
    for (;;) {
      if (fb_read(o, 0x18, &t) == FB_OK) {
        if (t == 0u) { fb_tach_zero = 1; spins = 0; ff_from = 0xFFFFu; }
        else if (t <= FB_SPIN_MAX) {
          ff_from = 0xFFFFu;
          fb_tach_unavail = 0;                       /* a real reading re-arms it */
          if (++spins >= FB_SPIN_CONFIRM && !(fb_status & FB_ST_SPIN_SEEN)) {
            fb_status |= FB_ST_SPIN_SEEN;
            fb_spin_units = el;
          }
        } else {
          spins = 0;
          /* 20009: 0xFF while the chip drives hard -> tach unavailable */
          if (el >= FB_BURST_MS / 3u + FB_TACH_POLL_MS && fb_read(o, 0x0D, &v) == FB_OK)
            duty_hi = (uint8_t)(v >= FB_DUTY_HI);
          if (!duty_hi) ff_from = 0xFFFFu;
          else if (ff_from == 0xFFFFu) ff_from = el;
          else if ((uint16_t)(el - ff_from) >= FB_TACH_UNAVAIL_MS && !(fb_status & FB_ST_SPIN_SEEN))
            fb_tach_unavail = 1;
        }
      }
      if (el >= FB_BURST_MS) break;                  /* FB_BURST_MS, whatever the tach reads */
      o->delay_ms(FB_TACH_POLL_MS);
      el = (uint16_t)(el + FB_TACH_POLL_MS);
    }
  } else {
    fb_status |= FB_ST_FAILED;
  }
  /* 20009: one bounded, ACK-checked read of 0x1C for visibility only */
  if (fb_read(o, FB_REG_1C, &v) == FB_OK) { fb_1c = v; fb_1c_ok = 1; }

  /* 5. duty 0, then the automatic profile */
  ok = fb_set(o, 0x0B, 0, 1);
  for (i = 0; i < sizeof prof / sizeof prof[0]; i++) ok = (uint8_t)(ok & fb_set(o, prof[i][0], prof[i][1], 1));
  if (ok && !(fb_status & FB_ST_MISMATCH)) fb_status |= FB_ST_PROFILE;
  if (!ok) fb_status |= FB_ST_FAILED;
  fb_status |= (uint16_t)((uint16_t)fb_retries << 8);
  return fb_status;
}

/* 20009: late burst (fan_boot.h) */
static uint8_t  fl_state = 0;      /* 0 waiting, 1 running, 2 done, 3 skipped */
static uint8_t  fl_started = 0;
static uint16_t fl_last = 0;
static uint16_t fl_el = 0;         /* ms since the first call, saturates */

uint8_t fan_late_state(void) { return fl_state; }
void fan_late_reset(void) { fl_state = 0; fl_started = 0; fl_last = 0; fl_el = 0; fb_status &= (uint16_t)~FB_ST_LATE; }

uint8_t fan_late_step(uint16_t now_ms, uint8_t cold)
{
  uint16_t d;
  if (!fl_started) {
    fl_started = 1;
    fl_last = now_ms;
    fl_state = cold ? 0u : 3u;
    return 0;
  }
  if (fl_state >= 2u) return 0;
  d = (uint16_t)(now_ms - fl_last);
  fl_last = now_ms;
  fl_el = (uint16_t)(0xFFFFu - fl_el < d ? 0xFFFFu : fl_el + d);
  if (fl_el < FB_LATE_DELAY_MS) return 0;
  if (fl_el < (uint16_t)(FB_LATE_DELAY_MS + FB_LATE_MS)) {
    if (fl_state == 0u) { fl_state = 1u; fb_status |= FB_ST_LATE; }
    return (uint8_t)FB_LATE_DUTY;
  }
  fl_state = 2u;
  return 0;
}
