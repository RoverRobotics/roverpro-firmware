/*
 * i2c2_jobs.c -- see i2c2_jobs.h (20007).
 */
#include "i2c2_jobs.h"

i2c2j_t i2c2j;

/* transaction kinds */
#define K_WR8   0u
#define K_RD8   1u
#define K_RD16  2u

/* steps (reg 210 lo byte) */
#define S_IDLE      0u
#define S_WAIT_BUS  1u   /* bus idle -> START */
#define S_START     2u   /* START done -> address + W */
#define S_ADDR_W    3u   /* address sent -> register */
#define S_REG       4u   /* register sent -> data (write) or STOP (read) */
#define S_DATA      5u   /* data sent -> STOP */
#define S_PTR_STOP  6u   /* STOP after the pointer write -> START */
#define S_START_R   7u   /* START done -> address + R */
#define S_ADDR_R    8u   /* address sent -> receive */
#define S_RX1       9u   /* first byte in -> ACK (word) / NACK */
#define S_ACK1     10u   /* ACK sent -> receive */
#define S_RX2      11u   /* second byte in -> NACK */
#define S_NACK     12u   /* NACK sent -> STOP */
#define S_STOP     13u   /* final STOP done -> job complete */
#define S_ABORT    14u   /* STOP after a NACK/collision done -> job failed */

static uint8_t sat_inc8(uint8_t v) { return v < 255u ? (uint8_t)(v + 1u) : v; }
static uint8_t sat_inc7(uint8_t v) { return v < 127u ? (uint8_t)(v + 1u) : v; }
static uint16_t inc15(uint16_t v) { return (uint16_t)((v + 1u) & 0x7FFFu); }

/* 20009: set by a collision at START; the bus is cleared once the
 * aborting STOP is done (job_finish) */
static uint8_t clear_after_abort;

/* bus clear (9 clocks + STOP, module re-initialised).  The chip may have
 * missed a write: re-assert the fan mode next time (the profile registers
 * stay: a missed write there is retried because prog[] is only updated on
 * success). */
static void bus_clear(void)
{
  i2c2j.last_rec = i2c2_hal_recover();
  i2c2j.recoveries = inc15(i2c2j.recoveries);
  i2c2j.chip_mode = I2C2J_CHIP_UNKNOWN;
  i2c2j.manual_preloaded = 0;
  i2c2j.consec_fail = 0;
}

void i2c2j_init(void)
{
  uint8_t i;
  uint8_t *p = (uint8_t *)&i2c2j;
  for (i = 0; i < sizeof(i2c2j); i++) p[i] = 0;
  i2c2j.chip_mode = I2C2J_CHIP_UNKNOWN;
  i2c2j.bat_method = I2C2J_BAT_RS;     /* 20009: SMBus repeated START first */
  i2c2j.lines = I2C2J_LINE_SDA | I2C2J_LINE_SCL;
  clear_after_abort = 0;
  /* what FANCtrlIni programmed */
  i2c2j_set_profile(I2C2J_FAN_T_START, I2C2J_FAN_T_FULL);
  i2c2j.prog[0] = i2c2j.prog[1] = i2c2j.t_start;
  i2c2j.prog[2] = (uint8_t)((i2c2j.pstep << 4) | i2c2j.pstep);
}

void i2c2j_set_profile(uint8_t t_start, uint8_t t_full)
{
  uint8_t span;
  if (t_full < t_start + I2C2J_FAN_MIN_SPAN) t_full = (uint8_t)(t_start + I2C2J_FAN_MIN_SPAN);
  span = (uint8_t)(t_full - t_start);
  i2c2j.t_start = t_start;
  i2c2j.pstep = (uint8_t)((I2C2J_FAN_MAX_DUTY / 2u + 2u * span - 1u) / (2u * span));
  if (i2c2j.pstep > 15u) i2c2j.pstep = 15u;
  if (i2c2j.pstep < 1u) i2c2j.pstep = 1u;
}

void i2c2j_tick_ms(void)
{
  i2c2j.ms++;
  if (i2c2j.fan_age_ms < 0xFFFFu) i2c2j.fan_age_ms++;   /* 20009 */
}

static uint8_t temp_ok(uint8_t k)
{
  /* both temperature jobs must have succeeded at least once since the last failure */
  return i2c2j.cnt[k == 0 ? I2C2J_JOB_TEMP1 : I2C2J_JOB_TEMP2].valid &&
         i2c2j.temp[k] <= I2C2J_FAN_T_VALID_MAX;
}

uint8_t i2c2j_profile_duty(uint8_t t)
{
  uint16_t d;
  if (t < i2c2j.t_start) return 0;
  d = I2C2J_FAN_MAX_DUTY / 2u + (uint16_t)(t - i2c2j.t_start) * 2u * i2c2j.pstep;
  return d > I2C2J_FAN_MAX_DUTY ? I2C2J_FAN_MAX_DUTY : (uint8_t)d;
}

/* a profile register that differs from the wanted profile, if any */
static uint8_t fan_profile_plan(uint8_t *reg, uint8_t *val)
{
  const uint8_t want[3] = { i2c2j.t_start, i2c2j.t_start, (uint8_t)((i2c2j.pstep << 4) | i2c2j.pstep) };
  const uint8_t regs[3] = { I2C2J_FAN_REG_START1, I2C2J_FAN_REG_START2, I2C2J_FAN_REG_STEP };
  uint8_t k;
  for (k = 0; k < 3; k++)
    if (i2c2j.prog[k] != want[k]) { *reg = regs[k]; *val = want[k]; return 1; }
  return 0;
}

/* duty for manual mode: never below the floor, the chip's last automatic
 * duty or the profile; full duty when no valid temperature is known */
uint8_t i2c2j_fan_target(void)
{
  uint8_t d = i2c2j.fan_floor;
  uint8_t p;
  if (!temp_ok(0) && !temp_ok(1)) return I2C2J_FAN_MAX_DUTY;
  if (temp_ok(0)) { p = i2c2j_profile_duty(i2c2j.temp[0]); if (p > d) d = p; }
  if (temp_ok(1)) { p = i2c2j_profile_duty(i2c2j.temp[1]); if (p > d) d = p; }
  if (i2c2j.duty_auto > d) d = i2c2j.duty_auto;
  if (d > I2C2J_FAN_MAX_DUTY) d = I2C2J_FAN_MAX_DUTY;
  return d;
}

void i2c2j_set_fan_floor(uint8_t duty)
{
  i2c2j.fan_floor = duty > I2C2J_FAN_MAX_DUTY ? I2C2J_FAN_MAX_DUTY : duty;
}

/* the fan-control job: one register write per run, or nothing to do */
static uint8_t fan_ctrl_plan(uint8_t *reg, uint8_t *val)
{
  uint16_t age = (uint16_t)(i2c2j.ms - i2c2j.fan_write_ms);
  uint8_t d;
  if (i2c2j.fan_floor == 0u) {
    if (fan_profile_plan(reg, val)) return 1;   /* before going (back) to automatic */
    if (i2c2j.chip_mode != I2C2J_CHIP_AUTO || age >= I2C2J_FAN_AUTO_REFRESH_MS) {
      *reg = I2C2J_FAN_REG_CONFIG; *val = I2C2J_FAN_AUTO_CONFIG; return 1;
    }
    return 0;
  }
  d = i2c2j_fan_target();
  if (i2c2j.chip_mode != I2C2J_CHIP_MANUAL) {
    /* duty first, so manual mode starts at this duty and not at whatever
     * 0x0B held (FANCtrlIni left 0 there) */
    if (!i2c2j.manual_preloaded) { *reg = I2C2J_FAN_REG_DUTY_SET; *val = d; return 1; }
    *reg = I2C2J_FAN_REG_CONFIG; *val = I2C2J_FAN_MANUAL_CONFIG; return 1;
  }
  if (d != i2c2j.manual_duty || age >= I2C2J_FAN_REFRESH_MS) {
    *reg = I2C2J_FAN_REG_DUTY_SET; *val = d; return 1;
  }
  return fan_profile_plan(reg, val);
}

static void fan_ctrl_done(void)
{
  if (i2c2j.reg == I2C2J_FAN_REG_START1) { i2c2j.prog[0] = i2c2j.wdata; return; }
  if (i2c2j.reg == I2C2J_FAN_REG_START2) { i2c2j.prog[1] = i2c2j.wdata; return; }
  if (i2c2j.reg == I2C2J_FAN_REG_STEP)   { i2c2j.prog[2] = i2c2j.wdata; return; }
  i2c2j.fan_write_ms = i2c2j.ms;
  if (i2c2j.reg == I2C2J_FAN_REG_CONFIG) {
    if (i2c2j.wdata == I2C2J_FAN_AUTO_CONFIG) {
      i2c2j.chip_mode = I2C2J_CHIP_AUTO;
      i2c2j.manual_preloaded = 0;
    } else {
      /* if the chip ignored the preload (0x0B written in automatic mode),
       * manual mode now runs at the old 0x0B: write the duty as the very
       * next transaction, without waiting for the round robin */
      i2c2j.chip_mode = I2C2J_CHIP_MANUAL;
      i2c2j.manual_duty = 0;
      i2c2j.fan_urgent = 1;
    }
  } else {                                   /* duty write */
    i2c2j.fan_urgent = 0;
    i2c2j.manual_duty = i2c2j.wdata;
    if (i2c2j.chip_mode != I2C2J_CHIP_MANUAL) i2c2j.manual_preloaded = 1;
  }
}

static void job_finish(uint8_t ok)
{
  i2c2j_count_t *c = &i2c2j.cnt[i2c2j.job];
  c->valid = ok;
  i2c2j.step = S_IDLE;
  i2c2j.running = 0;
  if (!ok) {
    if (i2c2j.job == I2C2J_JOB_FAN_CTRL) i2c2j.fan_urgent = 0;   /* retried in its normal slot */
    /* 20009 */
    if (i2c2j.job == I2C2J_JOB_BAT_A && ++i2c2j.bat_fail_run >= I2C2J_BAT_SWITCH) {
      i2c2j.bat_method = i2c2j.bat_method == I2C2J_BAT_RS ? I2C2J_BAT_STOPSTART : I2C2J_BAT_RS;
      i2c2j.bat_fail_run = 0;
      i2c2j.bat_switches = sat_inc8(i2c2j.bat_switches);
    }
    if (clear_after_abort) {
      clear_after_abort = 0;
      i2c2j.clears_coll = inc15(i2c2j.clears_coll);
      bus_clear();
    } else if (++i2c2j.consec_fail >= I2C2J_CONSEC_CLEAR) {
      i2c2j.clears_consec = inc15(i2c2j.clears_consec);
      bus_clear();
    }
    return;
  }
  i2c2j.consec_fail = 0;
  if (i2c2j.addr == I2C2J_FAN_ADDR) i2c2j.fan_age_ms = 0;
  if (i2c2j.job == I2C2J_JOB_BAT_A) i2c2j.bat_fail_run = 0;
  i2c2j.done = (uint16_t)((i2c2j.done + 1u) & 0x7FFFu);
  switch (i2c2j.job) {
    case I2C2J_JOB_TEMP1: i2c2j.temp[0] = i2c2j.b0; break;
    case I2C2J_JOB_TEMP2: i2c2j.temp[1] = i2c2j.b0; break;
    case I2C2J_JOB_FAN_DUTY:
      if (i2c2j.reg == I2C2J_FAN_REG_TACH1) {   /* 20009 */
        i2c2j.tach = i2c2j.b0;
        i2c2j.tach_new = 1;
      } else {
        i2c2j.duty_now = i2c2j.b0;
        if (i2c2j.chip_mode == I2C2J_CHIP_AUTO) i2c2j.duty_auto = i2c2j.b0;
      }
      break;
    case I2C2J_JOB_BAT_A:
      i2c2j.bat_a_soc = (uint16_t)i2c2j.b0 | ((uint16_t)i2c2j.b1 << 8);
      i2c2j.bat_a_new = 1;
      break;
    case I2C2J_JOB_FAN_CTRL: fan_ctrl_done(); break;
  }
}

static void job_error(void)        /* NACK or collision: release the bus, then fail */
{
  i2c2j_count_t *c = &i2c2j.cnt[i2c2j.job];
  c->errors = sat_inc8(c->errors);
  i2c2j.err_total = inc15(i2c2j.err_total);   /* 20009 */
  c->valid = 0;
  i2c2_hal_stop();
  i2c2j.step = S_ABORT;
  i2c2j.step_ms = i2c2j.ms;
}

static void job_timeout(void)
{
  i2c2j_count_t *c = &i2c2j.cnt[i2c2j.job];
  c->timeouts = sat_inc7(c->timeouts);   /* reg hi byte stays < 0x80 */
  i2c2j.to_total = inc15(i2c2j.to_total);   /* 20009 */
  clear_after_abort = 0;
  bus_clear();
  job_finish(0);
  i2c2j.consec_fail = 0;     /* the clear above already answered this failure */
}

static void go(uint8_t s)
{
  i2c2j.step = s;
  i2c2j.step_ms = i2c2j.ms;
}

/* pick and start the next job; 0 if there is nothing to do this slot */
static uint8_t job_start(void)
{
  uint8_t n, j, reg = 0, val = 0;
  for (n = 0; n < I2C2J_JOBS; n++) {
    if (i2c2j.fan_urgent) {
      j = I2C2J_JOB_FAN_CTRL;                /* out of turn, round robin unchanged */
    } else {
      j = i2c2j.next;
      i2c2j.next = (uint8_t)((j + 1u) % I2C2J_JOBS);
    }
    if (j == I2C2J_JOB_FAN_CTRL) {
      if (!fan_ctrl_plan(&reg, &val)) continue;
      i2c2j.addr = I2C2J_FAN_ADDR; i2c2j.reg = reg; i2c2j.wdata = val; i2c2j.kind = K_WR8;
    } else if (j == I2C2J_JOB_BAT_A) {
      i2c2j.addr = I2C2J_BAT_ADDR; i2c2j.reg = I2C2J_SBS_REL_SOC; i2c2j.kind = K_RD16;
    } else {
      i2c2j.addr = I2C2J_FAN_ADDR;
      i2c2j.reg = j == I2C2J_JOB_TEMP1 ? I2C2J_FAN_REG_TEMP1 :
                  j == I2C2J_JOB_TEMP2 ? I2C2J_FAN_REG_TEMP2 : I2C2J_FAN_REG_DUTY_NOW;
      /* 20009: every other FAN_DUTY slot reads the fan tach instead */
      if (j == I2C2J_JOB_FAN_DUTY) {
        if (i2c2j.fan_alt) i2c2j.reg = I2C2J_FAN_REG_TACH1;
        i2c2j.fan_alt = (uint8_t)!i2c2j.fan_alt;
      }
      i2c2j.kind = K_RD8;
    }
    i2c2j.job = j;
    i2c2j.b0 = i2c2j.b1 = 0;
    (void)i2c2_hal_collision();             /* drop a stale flag from before this job */
    i2c2j.running = 1;
    go(S_WAIT_BUS);
    return 1;
  }
  return 0;
}

void i2c2j_poll(void)
{
  if (!i2c2j.running) {
    if (!i2c2j.fan_urgent && (uint16_t)(i2c2j.ms - i2c2j.start_ms) < I2C2J_PERIOD_MS) return;
    i2c2j.start_ms = i2c2j.ms;
    if (!job_start()) return;
  }

  if (i2c2j.step != S_WAIT_BUS && i2c2j.step != S_ABORT && i2c2_hal_collision()) {
    /* 20009: lost arbitration / bus busy at a (repeated) START: clear the bus after the abort */
    if (i2c2j.step == S_START || i2c2j.step == S_START_R) clear_after_abort = 1;
    job_error();
    return;
  }
  if ((uint16_t)(i2c2j.ms - i2c2j.step_ms) > I2C2J_STEP_TIMEOUT_MS) {
    job_timeout();
    return;
  }

  switch (i2c2j.step) {
    case S_WAIT_BUS:
      if (i2c2_hal_idle()) {
        /* 20009: START only with both lines high; a held line ends in the step timeout (bus clear) */
        i2c2j.lines = i2c2_hal_lines();
        if (i2c2j.lines == (I2C2J_LINE_SDA | I2C2J_LINE_SCL)) { i2c2_hal_start(); go(S_START); }
        else i2c2j.lines_low_seen = 1;
      }
      break;
    case S_START:
      if (!i2c2_hal_sen_busy()) { i2c2_hal_tx((uint8_t)(i2c2j.addr << 1)); go(S_ADDR_W); }
      break;
    case S_ADDR_W:
      if (i2c2_hal_tx_busy()) break;
      if (i2c2_hal_nack()) { job_error(); break; }
      i2c2_hal_tx(i2c2j.reg);
      go(S_REG);
      break;
    case S_REG:
      if (i2c2_hal_tx_busy()) break;
      if (i2c2_hal_nack()) { job_error(); break; }
      if (i2c2j.kind == K_WR8) { i2c2_hal_tx(i2c2j.wdata); go(S_DATA); }
      else if (i2c2j.job == I2C2J_JOB_BAT_A && i2c2j.bat_method == I2C2J_BAT_RS) {
        i2c2_hal_restart(); go(S_START_R);     /* 20009: SMBus Read Word, repeated START */
      }
      else { i2c2_hal_stop(); go(S_PTR_STOP); }  /* STOP + START (the fan chip; battery A fallback) */
      break;
    case S_DATA:
      if (i2c2_hal_tx_busy()) break;
      if (i2c2_hal_nack()) { job_error(); break; }
      i2c2_hal_stop();
      go(S_STOP);
      break;
    case S_PTR_STOP:
      if (!i2c2_hal_pen_busy() && i2c2_hal_idle()) { i2c2_hal_start(); go(S_START_R); }
      break;
    case S_START_R:
      if (!i2c2_hal_sen_busy() && !i2c2_hal_rsen_busy()) { i2c2_hal_tx((uint8_t)((i2c2j.addr << 1) | 1u)); go(S_ADDR_R); }
      break;
    case S_ADDR_R:
      if (i2c2_hal_tx_busy()) break;
      if (i2c2_hal_nack()) { job_error(); break; }
      i2c2_hal_rcen();
      go(S_RX1);
      break;
    case S_RX1:
      if (i2c2_hal_rcen_busy()) break;
      i2c2j.b0 = i2c2_hal_rx();
      if (i2c2j.kind == K_RD16) { i2c2_hal_ack(0); go(S_ACK1); }
      else { i2c2_hal_ack(1); go(S_NACK); }
      break;
    case S_ACK1:
      if (!i2c2_hal_acken_busy()) { i2c2_hal_rcen(); go(S_RX2); }
      break;
    case S_RX2:
      if (i2c2_hal_rcen_busy()) break;
      i2c2j.b1 = i2c2_hal_rx();
      i2c2_hal_ack(1);
      go(S_NACK);
      break;
    case S_NACK:
      if (!i2c2_hal_acken_busy()) { i2c2_hal_stop(); go(S_STOP); }
      break;
    case S_STOP:
      if (!i2c2_hal_pen_busy()) job_finish(1);
      break;
    case S_ABORT:
      if (!i2c2_hal_pen_busy()) job_finish(0);
      break;
    default:
      job_finish(0);
      break;
  }
}

uint16_t i2c2j_job_counts(uint8_t job)
{
  if (job >= I2C2J_JOBS) return 0x8000u;
  return (uint16_t)(((uint16_t)i2c2j.cnt[job].timeouts << 8) | i2c2j.cnt[job].errors);
}

uint16_t i2c2j_status(void)
{
  if (!i2c2j.running) return 0;
  return (uint16_t)((((uint16_t)i2c2j.job + 1u) << 8) | i2c2j.step);
}

/* reg 221 bits 0..4; the glue adds the request source bits */
uint16_t i2c2j_fan_status(void)
{
  uint16_t s = 0;
  if (i2c2j.chip_mode == I2C2J_CHIP_AUTO)   s |= 0x01u;
  if (i2c2j.chip_mode == I2C2J_CHIP_MANUAL) s |= 0x02u;
  if (temp_ok(0)) s |= 0x04u;
  if (temp_ok(1)) s |= 0x08u;
  if (i2c2j.cnt[I2C2J_JOB_FAN_DUTY].valid) s |= 0x10u;
  return s;
}

/* 20009: reg 103.  bit 0 SDA high, bit 1 SCL high (at the last START
 * attempt); bit 2 SDA still low after the last bus clear, bit 3 SCL held low
 * at the last bus clear; bits 4..7 failed jobs in a row (sat 15); bit 8
 * battery A uses repeated START; bit 9 fan chip lost (no success for
 * I2C2J_FAN_LOST_MS); bit 10 a START was ever held off by a low line;
 * bits 11..14 battery A method switches (sat 15). */
uint16_t i2c2j_bus_status(void)
{
  uint16_t v = (uint16_t)(i2c2j.lines & 0x03u);
  v |= (uint16_t)(i2c2j.last_rec & 0x03u) << 2;
  v |= (uint16_t)(i2c2j.consec_fail > 15u ? 15u : i2c2j.consec_fail) << 4;
  if (i2c2j.bat_method == I2C2J_BAT_RS) v |= 0x0100u;
  if (i2c2j_fan_lost()) v |= 0x0200u;
  if (i2c2j.lines_low_seen) v |= 0x0400u;
  v |= (uint16_t)(i2c2j.bat_switches > 15u ? 15u : i2c2j.bat_switches) << 11;
  return v;
}

uint8_t i2c2j_fan_lost(void)
{
  /* starts at 0 at init: "lost" also covers a chip never reached since boot (after 5 s) */
  return i2c2j.fan_age_ms >= I2C2J_FAN_LOST_MS;
}
