/*
 * i2c2_jobs.h -- 20007: I2C2 bus (fan controller MAX6615 @0x18, battery A
 * SMBus gauge @0x0B) as independent single-transaction jobs.
 *
 * Replaces the I2C2Update() step machine (steps 1..52), which never left
 * step 12 (its StepNumber++ was commented out), so the battery-A read and
 * the fan write (step 49, itself inside a comment block) never ran, and
 * re_init_i2c2() drove SDA2/SCL2 low every 25 ms.
 *
 * Every job is one bounded transaction (write byte / read byte / read word):
 *   - every wait has a deadline (I2C2J_STEP_TIMEOUT_MS); on expiry the job is
 *     abandoned, the bus is cleared and the module re-initialised
 *     (i2c2_hal_recover), the timeout counter of that job counts, and the
 *     next job runs;
 *   - a NACK or a bus collision ends the job with a STOP and counts as an
 *     error for that job;
 *   - jobs start round-robin, one every I2C2J_PERIOD_MS.
 * So one failing device can only cost its own slot.
 *
 * Fan policy (the chip's own temperature profile from FANCtrlIni stays the
 * primary cooling): with no floor requested the chip is kept in automatic
 * mode (reg 0x11 = FAN_AUTO_CONFIG) and only read.  A floor > 0 (host cmd 20
 * test override, or tracks moving) switches the chip to manual mode and
 * writes duty = max(floor, the chip's last automatic duty, the profile duty
 * for the hotter input), or full duty if no valid temperature is known.  So a
 * runtime write can only raise the fan, never stop a fan the profile wants.
 * Releasing the floor writes automatic mode back.
 *
 * No hardware access here: i2c2_hal_*() are provided by
 * device_robot_motor_i2c.c on the robot and by tools/hosttest on the host.
 */
#ifndef I2C2_JOBS_H
#define I2C2_JOBS_H

#include <stdint.h>

#define I2C2J_PERIOD_MS        25u   /* one job started every 25 ms (as the old I2C2Timer) */
#define I2C2J_STEP_TIMEOUT_MS  25u   /* SMBus tTIMEOUT is 25..35 ms; a byte at 62 kHz is ~0.15 ms */

#define I2C2J_FAN_ADDR         0x18u
#define I2C2J_BAT_ADDR         0x0Bu

/* MAX6615 registers used at run time */
#define I2C2J_FAN_REG_TEMP1    0x00u
#define I2C2J_FAN_REG_TEMP2    0x01u
#define I2C2J_FAN_REG_DUTY_SET 0x0Bu  /* PWM1 target duty (manual mode) */
#define I2C2J_FAN_REG_DUTY_NOW 0x0Du  /* PWM1 instantaneous duty */
#define I2C2J_FAN_REG_TACH1    0x18u  /* 20009: fan 1 tach count (1.95 kHz cycles between pulses; 0xFF stalled) */
#define I2C2J_FAN_REG_CONFIG   0x11u  /* fan configuration: automatic / manual */
#define I2C2J_FAN_AUTO_CONFIG  0x3Cu  /* as FANCtrlIni: both temperature inputs, higher wins */
#define I2C2J_FAN_MANUAL_CONFIG 0x00u /* as FANCtrlIni boot burst */
#define I2C2J_SBS_REL_SOC      0x0Du  /* RelativeStateOfCharge */

/* 20009 (docs/fan-and-i2c2.md): bus health.
 * - I2C2J_CONSEC_CLEAR failed jobs in a row (any job, NACK, collision or
 *   timeout; reset by any success) clear the bus (9 clocks + STOP), not only a
 *   timeout.  One absent device (battery A NACKing) cannot reach it alone
 *   while the fan chip answers, because every fan-chip success resets it.
 * - a collision at START (lost arbitration / bus busy) clears the bus at once.
 * - START is only issued with both lines high (i2c2_hal_lines()); a line held
 *   low ends in the step timeout, which clears the bus.
 * - battery A Read Word: repeated START (SMBus spec, as the I2C3 battery-B
 *   read and the upstream rewrite) first; after I2C2J_BAT_SWITCH consecutive
 *   failures the engine switches to STOP + START (the 20007 method) and back,
 *   so whichever the gauge accepts wins; reg 103 bit 8 shows the method. */
#define I2C2J_CONSEC_CLEAR     4u
#define I2C2J_BAT_SWITCH       8u
#define I2C2J_FAN_LOST_MS      5000u  /* no fan-chip transaction succeeded for this long: reg 103 bit 9 */
#define I2C2J_BAT_RS           1u     /* bat_method: repeated START */
#define I2C2J_BAT_STOPSTART    0u     /* bat_method: STOP + START (20007) */
/* i2c2_hal_recover() result bits */
#define I2C2J_REC_SDA_LOW      0x01u  /* SDA still low after 9 clocks */
#define I2C2J_REC_SCL_LOW      0x02u  /* SCL held low (clock stretched or shorted) */
/* i2c2_hal_lines() bits */
#define I2C2J_LINE_SDA         0x01u
#define I2C2J_LINE_SCL         0x02u

/* the chip's profile: 50 % (start duty 120) at the start temperature, then
 * 2 * step duty per degC up to 240, step = ceil(120 / (full - start) / 2)
 * (FANCtrlIni's formula; 40 -> 50 degC gives step 6 = reg 0x13 0x66).
 * 20007: start/full are parameters (ids 29/30); the engine re-programs regs
 * 0x0F/0x10/0x13 when they differ, and uses the same profile so a manual
 * duty is never below what the chip would run. */
#define I2C2J_FAN_MAX_DUTY     240u
#define I2C2J_FAN_T_START      40     /* as programmed by FANCtrlIni */
#define I2C2J_FAN_T_FULL       50
#define I2C2J_FAN_MIN_SPAN     4      /* full >= start + 4 keeps step <= 15 (4-bit field) */
#define I2C2J_FAN_REG_START1   0x0Fu
#define I2C2J_FAN_REG_START2   0x10u
#define I2C2J_FAN_REG_STEP     0x13u
#define I2C2J_FAN_T_VALID_MAX  125    /* above: not a plausible reading */
#define I2C2J_FAN_REFRESH_MS   1000u  /* manual duty re-written at least this often */
#define I2C2J_FAN_AUTO_REFRESH_MS 2000u /* automatic mode re-asserted this often */

/* jobs (reg 201 hi byte = job + 1 while running, 0 idle) */
#define I2C2J_JOB_TEMP1     0u
#define I2C2J_JOB_TEMP2     1u
#define I2C2J_JOB_FAN_DUTY  2u
#define I2C2J_JOB_BAT_A     3u
#define I2C2J_JOB_FAN_CTRL  4u
#define I2C2J_JOBS          5u

/* fan chip mode as last written successfully */
#define I2C2J_CHIP_UNKNOWN  0u
#define I2C2J_CHIP_AUTO     1u
#define I2C2J_CHIP_MANUAL   2u

typedef struct {
  uint8_t timeouts;   /* saturating at 127 */
  uint8_t errors;     /* NACK or bus collision, saturating at 255 */
  uint8_t valid;      /* last attempt succeeded */
} i2c2j_count_t;

typedef struct {
  /* results (valid flags in cnt[job].valid) */
  uint8_t  temp[2];          /* raw MAX6615 temperature bytes (1 degC/LSB) */
  uint8_t  duty_now;         /* MAX6615 reg 0x0D */
  uint8_t  duty_auto;        /* last 0x0D read while the chip was in automatic mode */
  uint8_t  tach;             /* 20009: last 0x18 read (the FAN_DUTY job alternates 0x0D / 0x18) */
  uint8_t  tach_new;         /* set on each good tach read; the glue clears it */
  uint8_t  fan_alt;          /* FAN_DUTY job: 0 = next read is 0x0D, 1 = 0x18 */
  uint16_t bat_a_soc;        /* SBS word 0x0D, low byte first (as before) */
  uint8_t  bat_a_new;        /* set on each good read; the glue clears it */
  i2c2j_count_t cnt[I2C2J_JOBS];
  uint16_t done;             /* completed transactions (15 bit) */
  uint16_t recoveries;       /* bus clears, every cause (15 bit) */
  /* 20009: 15-bit totals and bus health (regs 101..107) */
  uint16_t err_total;        /* NACKs + collisions, all jobs */
  uint16_t to_total;         /* step timeouts, all jobs */
  uint16_t clears_consec;    /* bus clears for I2C2J_CONSEC_CLEAR failures in a row */
  uint16_t clears_coll;      /* bus clears for a collision at START */
  uint8_t  consec_fail;      /* failed jobs in a row (sat 255) */
  uint8_t  last_rec;         /* I2C2J_REC_* of the last bus clear */
  uint8_t  lines;            /* I2C2J_LINE_* sampled at the last START attempt */
  uint8_t  lines_low_seen;   /* a START was held off by a low line since boot */
  uint8_t  bat_method;       /* I2C2J_BAT_RS or I2C2J_BAT_STOPSTART */
  uint8_t  bat_fail_run;     /* battery A failures in a row with this method */
  uint8_t  bat_switches;     /* method switches (sat 255) */
  uint16_t fan_age_ms;       /* ms since the last successful fan-chip transaction (saturates) */
  /* fan control */
  uint8_t  fan_floor;        /* requested floor, 0 = automatic */
  uint8_t  chip_mode;        /* I2C2J_CHIP_* */
  uint8_t  manual_duty;      /* last duty written in manual mode */
  uint8_t  manual_preloaded; /* 0x0B written before switching to manual */
  uint16_t fan_write_ms;     /* time of the last fan-control write */
  uint8_t  fan_urgent;       /* duty write due right after the switch to manual */
  uint8_t  t_start, pstep;   /* wanted profile (pstep = the 0x13 nibble) */
  uint8_t  prog[3];          /* chip regs 0x0F, 0x10, 0x13 as last written (0xFF = unknown) */
  /* engine */
  uint8_t  job;              /* job running (or last run) */
  uint8_t  step;             /* 0 = idle */
  uint8_t  running;
  uint8_t  next;             /* next job to try */
  uint16_t ms;               /* 1 kHz time base */
  uint16_t step_ms;          /* entry time of the current step */
  uint16_t start_ms;         /* time of the last job start */
  uint8_t  addr, reg, wdata, kind, b0, b1;
} i2c2j_t;

extern i2c2j_t i2c2j;

void    i2c2j_init(void);
void    i2c2j_tick_ms(void);          /* 1 kHz */
void    i2c2j_poll(void);             /* every main-loop pass */
void    i2c2j_set_fan_floor(uint8_t duty); /* 0 = automatic; clamped to 240 */
void    i2c2j_set_profile(uint8_t t_start, uint8_t t_full);   /* degC */
uint8_t i2c2j_fan_target(void);       /* manual duty that would be written now */
uint8_t i2c2j_profile_duty(uint8_t t_raw);
uint16_t i2c2j_job_counts(uint8_t job);   /* hi timeouts, lo errors (regs 205..213) */
uint16_t i2c2j_status(void);          /* hi job+1 (0 idle), lo step (reg 201) */
uint16_t i2c2j_fan_status(void);      /* reg 221 bits 0..4 */
uint16_t i2c2j_bus_status(void);      /* 20009: reg 103 */
uint8_t  i2c2j_fan_lost(void);        /* 20009: no fan-chip success for I2C2J_FAN_LOST_MS */

/* hardware access, provided by the platform */
uint8_t i2c2_hal_idle(void);          /* no SEN/RSEN/PEN/RCEN/ACKEN/TRSTAT pending */
uint8_t i2c2_hal_sen_busy(void);
uint8_t i2c2_hal_pen_busy(void);
uint8_t i2c2_hal_rcen_busy(void);
uint8_t i2c2_hal_acken_busy(void);
uint8_t i2c2_hal_tx_busy(void);       /* TRSTAT */
uint8_t i2c2_hal_nack(void);          /* ACKSTAT of the last byte sent */
uint8_t i2c2_hal_collision(void);     /* BCL or IWCOL; clears them */
void    i2c2_hal_start(void);
void    i2c2_hal_restart(void);       /* 20009: RSEN = 1 */
uint8_t i2c2_hal_rsen_busy(void);     /* 20009 */
uint8_t i2c2_hal_lines(void);         /* 20009: I2C2J_LINE_* (1 = line high) */
void    i2c2_hal_stop(void);
void    i2c2_hal_tx(uint8_t b);
void    i2c2_hal_rcen(void);
uint8_t i2c2_hal_rx(void);
void    i2c2_hal_ack(uint8_t nack);   /* ACKDT = nack, ACKEN = 1 */
uint8_t i2c2_hal_recover(void);       /* module off, 9-clock bus clear + STOP, module on;
                                         20009: returns I2C2J_REC_* (0 = both lines released) */

#endif
