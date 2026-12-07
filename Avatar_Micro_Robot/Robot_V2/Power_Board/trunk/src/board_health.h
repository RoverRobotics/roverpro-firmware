/*
 * board_health.h -- 20009 (docs/effort-limits.md): thermal derate and the A3930 fault-flag monitor.
 * Pure logic, no hardware access: the glue (device_robot_motor_loop.c) feeds
 * the temperatures and the pin states every 10 ms and applies the cap.
 *
 * Thermal derate (enabled by CL_FLAGS bit 4, BH_FL_THERMAL; OFF by default
 * because the thresholds are not from component ratings):
 *   - input: the hotter valid MAX6615 input (regs 217/219, degC);
 *   - effective temperature follows a rise at once and a fall only once it is
 *     BH_TH_HYST_C below (hysteresis);
 *   - cap = 1000 below BH_TH_START_C, linear to BH_TH_MIN_CAP at BH_TH_FULL_C,
 *     BH_TH_MIN_CAP above;
 *   - no valid temperature for BH_TH_BLIND_MS (fan chip / I2C2 lost): cap at
 *     most BH_TH_BLIND_CAP (no cooling control and no reading);
 *   - the cap moves at most BH_TH_SLEW duty/s either way (no jerk);
 *   - disabled: cap 1000 at once.
 * The cap limits the drive efforts (both tracks, open and closed loop); the
 * flipper is not derated.
 *
 * A3930 fault flags: M1_FF1 RC14, M1_FF2 RC13, M2_FF1 RG6, M2_FF2 RG7
 * (device_robot_motor.h).  The flipper driver's flags are not routed (the
 * header's M3_Fault on RB2 is commented out; RB2 is AN2 = M1 temperature).
 * The decoding of FF1/FF2 is not confirmed on this board, so the monitor
 * records the raw pins, the pattern seen at the first sample after the power
 * bus is on, which pins ever left that pattern (latched), and the number of
 * changes.  It does not stop a motor.
 */
#ifndef BOARD_HEALTH_H
#define BOARD_HEALTH_H
#include <stdint.h>

#define BH_FL_THERMAL    0x10u   /* CL_FLAGS bit 4 */

#define BH_TH_START_C    60
#define BH_TH_FULL_C     70
#define BH_TH_MIN_CAP    500u
#define BH_TH_HYST_C     3
#define BH_TH_BLIND_MS   10000u
#define BH_TH_BLIND_CAP  750u
#define BH_TH_SLEW       100u    /* duty per second */
#define BH_CAP_MAX       1000u

typedef struct {
  uint16_t cap;        /* duty limit applied now, 0..1000 */
  uint16_t target;     /* cap the temperature asks for */
  int16_t  t_eff;      /* degC with hysteresis; -128 = none yet */
  uint8_t  hot;        /* last valid hotter input */
  uint8_t  enabled;
  uint8_t  blind;
  uint16_t blind_ms;
  uint16_t slew_acc;   /* duty * ms accumulator for the slew */
} bh_thermal_t;

void     bh_thermal_init(bh_thermal_t *t);
/* have: a valid temperature this sample; hot: hotter valid input (degC) */
uint16_t bh_thermal_step(bh_thermal_t *t, uint8_t enabled, uint8_t have, uint8_t hot, uint16_t dt_ms);
uint16_t bh_thermal_register(const bh_thermal_t *t);   /* reg 133 */
uint16_t bh_thermal_temp_register(const bh_thermal_t *t); /* reg 139 */
/* limit a signed effort (duty, +-1000) to the cap */
int      bh_cap_effort(const bh_thermal_t *t, int effort);

/* fan motion-floor gate (device_robot_motor_i2c.c I2C2Update): the floor
 * applies from t_start - BH_FAN_GATE_MARGIN_C on the hotter valid input and
 * is held off again BH_FAN_GATE_HYST_C below that; with no valid reading it
 * always applies.  Returns the new "quiet" state (1 = floor held off). */
#define BH_FAN_GATE_MARGIN_C 5
#define BH_FAN_GATE_HYST_C   2
uint8_t bh_fan_gate(uint8_t quiet, uint8_t have, uint8_t hot, uint8_t t_start);

/* fault-flag pins, raw: bit 0 M1_FF1, 1 M1_FF2, 2 M2_FF1, 3 M2_FF2 (1 = pin high) */
typedef struct {
  uint8_t  live;
  uint8_t  first;      /* pattern at the first sample */
  uint8_t  ever;       /* pins that ever differed from first (latched) */
  uint8_t  have_first;
  uint16_t changes;    /* pattern changes, 15 bit */
} bh_ff_t;

void     bh_ff_init(bh_ff_t *f);
void     bh_ff_step(bh_ff_t *f, uint8_t raw);
uint16_t bh_ff_register(const bh_ff_t *f);   /* reg 135 */

/* ---- 20009 (docs/effort-limits.md): low-voltage
 * derate, enabled by CL_FLAGS bit 8 (BH_FL_LOWV; OFF by default).
 * Battery: Bren-Tronics BB-2590/U (BT-70791), two 4S Li-ion sections run in
 * PARALLEL on one ~16 V bus (power-board schematics).  Input: the
 * LOWER of the valid section voltages (regs 24/26, 17.08 mV/count:
 * 430k/100k divider, 3.3 V 10-bit ADC); a reading outside
 * BH_LV_VALID_MIN..MAX counts is "section absent".  Filter: first-order,
 * ~1 s (so the sag of a current spike does not trigger it).  The effective
 * voltage follows a fall at once (filtered) and a rise only once it is
 * BH_LV_HYST counts above.  cap = 1000 above BH_LV_START, linear to
 * BH_LV_MIN_CAP at BH_LV_FLOOR, BH_LV_MIN_CAP below; slews at
 * BH_LV_SLEW duty/s; disabled or no valid reading: 1000.
 * THRESHOLDS ARE PLACEHOLDERS (3.3 V/cell start, 3.1 V/cell floor): confirm
 * with the battery supplier (Bren-Tronics) before enabling by default. */
#define BH_FL_LOWV        0x100u  /* CL_FLAGS bit 8 */
#define BH_LV_VALID_MIN   500u    /* ~8.5 V: below = section absent */
#define BH_LV_VALID_MAX   1100u   /* ~18.8 V */
#define BH_LV_START       773u    /* 13.2 V per section (placeholder) */
#define BH_LV_FLOOR       726u    /* 12.4 V per section (placeholder) */
#define BH_LV_HYST        18u     /* ~0.3 V */
#define BH_LV_MIN_CAP     400u
#define BH_LV_SLEW        100u    /* duty per second */
#define BH_LV_FILT_DIV    100     /* per 10 ms call: time constant ~1 s */

typedef struct {
  uint16_t cap;        /* duty limit now */
  uint16_t target;
  int16_t  v16;        /* filtered lower valid section, counts x 16; 0 = none yet */
  uint16_t v_eff;      /* effective counts with hysteresis; 0 = none yet */
  uint8_t  enabled;
  uint8_t  novalid;    /* no valid section this sample */
  uint16_t slew_acc;
  uint16_t engagements;/* rising edges of "derating" (15 bit) */
  uint8_t  derating;
} bh_lowv_t;

void     bh_lowv_init(bh_lowv_t *l);
/* a, b: regs 24 / 26 (counts); dt_ms: call period (10) */
uint16_t bh_lowv_step(bh_lowv_t *l, uint8_t enabled, uint16_t a, uint16_t b, uint16_t dt_ms);
/* reg 131 (bit 15 always clear): bits 0..9 cap (duty), 10 enabled, 11
 * derating (cap < 1000), 12 no valid section voltage, 13 effective voltage at
 * or below BH_LV_FLOOR, 14 effective voltage at or below BH_LV_START */
uint16_t bh_lowv_register(const bh_lowv_t *l);

/* ---- 20009: fan rotation from the MAX6615 tach (reg 0x18).
 * Tach value = 1.95 kHz clock cycles between two tach pulses: higher =
 * slower, 0xFF = overflow / stalled (also the power-on value); 0x00 is not a
 * defined speed reading (taken as "tach not measuring").  The fan (P14) runs
 * on the carrier board's +12 V while the chip runs on the always-on 3.3 V, so
 * a stalled reading at a cold start can mean "no 12 V yet".
 * Run time (bh_fan_step, every tach sample, ~250 ms): spinning = 1..BH_FAN_SPIN_MAX;
 * "not spinning" = duty >= BH_FAN_DUTY_HIGH and tach 0xFF for BH_FAN_STALL_MS,
 * reported only once the tach has shown rotation since boot (the tach path is
 * then proven); "never spun" = duty high for BH_FAN_STALL_MS in total and no
 * rotation ever seen (covers a fan with no 12 V or no tach wire).
 * 20009 (test robot: the tach read 0xFF at full duty while the
 * fan was heard): "never spun" is replaced by "tach unavailable" -- tach 0xFF
 * for BH_FAN_UNAVAIL_MS at high duty with no rotation ever seen (or the boot
 * burst already decided so). While unavailable no fan alarm is raised (a dead
 * fan and a missing tach wire look the same); a valid reading re-arms it. */
#define BH_FAN_UNAVAIL_MS 3000u
/* 20009: the "fan NOT spinning" alarm (reg 159 bit 13) is off by default.  On
 * a test robot the tach read 0xFF (stalled) and then a constant 0x0B while the
 * fan was heard following PWM 0..100 %: the reading does not tell a turning fan from a
 * stopped one on this hardware.  Bits 0..7 (raw tach), 12 and 14 stay as information.
 * Build with -DBH_FAN_STALL_ALARM=1 to raise bit 13 (as earlier development images did). */
#ifndef BH_FAN_STALL_ALARM
#define BH_FAN_STALL_ALARM 0
#endif
#define BH_FAN_SPIN_MAX   0xF0u   /* 1.95 kHz / 240 = 8 Hz pulses: ~240 rpm (2 pulses/rev) */
#define BH_FAN_DUTY_HIGH  120u    /* 50 % */
#define BH_FAN_STALL_MS   10000u

typedef struct {
  uint8_t  tach;       /* last sample */
  uint8_t  have;       /* at least one sample */
  uint8_t  spinning;   /* last sample in 1..BH_FAN_SPIN_MAX */
  uint8_t  ever_spun;
  uint8_t  stalled;    /* "fan not spinning" (latched while it lasts) */
  uint8_t  unavail;    /* 20009: tach unavailable (stuck 0xFF at high duty, no rotation ever) */
  uint8_t  tach_zero;  /* last sample 0x00 */
  uint8_t  boot_s;     /* boot: seconds to the first rotation (15 = never / saturated) */
  uint16_t stall_ms;
  uint16_t high_ms;    /* ms at high duty with 0xFF and no rotation ever (consecutive) */
} bh_fan_t;

void     bh_fan_init(bh_fan_t *f);
void     bh_fan_boot(bh_fan_t *f, uint8_t seen, uint8_t secs, uint8_t unavail);
void     bh_fan_step(bh_fan_t *f, uint8_t tach, uint8_t duty, uint8_t duty_valid, uint16_t dt_ms);
/* reg 159 (bit 15 always clear: 0x8000 means "unsupported"): bits 0..7 last
 * tach (0 = none yet or not measuring, 0xFF = stalled), 8..11 boot seconds
 * to rotation (15 = never), 12 rotation seen since boot, 13 fan NOT spinning
 * (duty high, stalled >= 10 s, after rotation was once seen; only with
 * BH_FAN_STALL_ALARM, off by default), 14 tach
 * unavailable (was "never spun" in earlier development images) */
uint16_t bh_fan_register(const bh_fan_t *f);

#endif
