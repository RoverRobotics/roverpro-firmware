/*
 * drive_aux.h -- 20009 (docs/effort-limits.md)
 *
 * Pure helpers (no hardware access; compiled natively by tools/hosttest):
 *   - battery soft limit (CL_FLAGS bit 5): folds the drive effort cap down
 *     while the battery-side current is at or above BAT_ILIM_PCT % of the
 *     CURRENT BAT_OC_TRIP; it only ever lowers the effort, the board trip and
 *     BAT_OC_TRIP are unchanged
 *   - voltage-compensated feedforward (CL_FLAGS bit 6): scale for the
 *     controller's feedforward (kS, kV, kV_hi, ka) = V_ref / V_bus
 *   - battery-trip test hook (cmds 236 unlock / 235 inject, RAM only)
 *   - OC trip-counter trace (reg 145)
 */
#ifndef DRIVE_AUX_H
#define DRIVE_AUX_H

#include <stdint.h>

/* CL_FLAGS bits used by the glue (device_robot_motor_loop.c); bits 0..4 are speed_ctrl.h / board_health.h */
#define DA_FL_BAT_ILIM   0x0020u   /* bit 5: battery soft limit */
#define DA_FL_VCOMP      0x0040u   /* bit 6: voltage-compensated feedforward */
#define DA_FL_T4SCHED    0x0080u   /* bit 7: run the closed loop on Timer4 time (true 100 Hz, no lost Timer1 ticks) */

#define DA_CAP_MAX       1000u

/* ---- battery soft limit -------------------------------------------------- */
#define DA_BIL_STEP_DOWN  40u   /* duty per 10 ms sample while the peak is at/over the limit */
#define DA_BIL_STEP_UP    6u    /* duty per sample below the release level: 600 duty/s, under the 660 duty/s
                                 * open-loop ramp and U_SLEW, so a release never steps the PWM up faster */
#define DA_BIL_REL_PCT    90u   /* release level, % of the limit (hysteresis) */
#define DA_BIL_CAP_MIN    150u  /* never folds below this: the robot can still creep away */

typedef struct {
  uint16_t cap;          /* duty 0..1000 */
  uint8_t  active;       /* 1 while the cap is below DA_CAP_MAX because of the limit */
  uint8_t  over;         /* the last sample was at/over the limit */
  uint16_t engagements;  /* rising edges of "over", 15 bit, wraps */
  uint16_t lim;          /* the limit used in the last sample, counts */
} da_bil_t;

void     da_bil_init(da_bil_t *b);
/* once per 10 ms controller sample.  trip = BAT_OC_TRIP (counts), pct = BAT_ILIM_PCT,
 * peak = the highest battery-side 4-sample mean (A or B) since the last sample,
 * u_now = the highest drive-effort magnitude now (the first fold starts there,
 * not at 1000).  Returns the cap (DA_CAP_MAX when off). */
uint16_t da_bil_step(da_bil_t *b, uint8_t enabled, uint16_t trip, uint16_t pct, uint16_t peak, uint16_t u_now);
/* reg 141: bits 0..10 cap, 11 enabled, 12 limiting now, 13 over the limit in the last sample */
uint16_t da_bil_register(const da_bil_t *b, uint8_t enabled);

/* ---- voltage-compensated feedforward ------------------------------------- */
/* Reference: 931 counts = 16.05 V per section (meter on a test robot, ADC 930.6 / 934.0,
 * 17.2 mV/count, bench 2026-11-23).  KV 1843 (B8, 20003) was measured at
 * full charge (16.05 V); at 14.1 V the jack kV was 2233..2242 (15 % low battery). */
#define DA_VC_REF_COUNTS   931.0f
#define DA_VC_MIN_COUNTS   500u    /* ~8.6 V/section: below = not a valid reading (pack absent) */
#define DA_VC_MAX_COUNTS   1100u   /* ~18.9 V/section */
#define DA_VC_ALPHA        0.01f   /* per 10 ms sample: time constant ~1 s, so sag under a
                                    * current spike does not feed back into the effort */
#define DA_VC_SCALE_MIN    0.90f   /* ~17.8 V/section */
#define DA_VC_SCALE_MAX    1.25f   /* ~12.8 V/section */

typedef struct {
  float    v_f;          /* filtered counts, 0 = none yet */
  float    scale;        /* 1.0 when off / no valid reading */
  uint8_t  clamped;      /* last scale hit a bound */
  uint8_t  novalid;      /* no valid voltage reading in the last sample */
} da_vc_t;

void     da_vc_init(da_vc_t *v);
/* once per sample; a, b = regs 24 / 26 (cell A / B ADC counts).  Returns the scale
 * (1.0 when off).  Valid inputs are averaged; one missing pack is ignored. */
float    da_vc_step(da_vc_t *v, uint8_t enabled, uint16_t a, uint16_t b);
/* reg 149: bits 0..11 scale x 1000 (saturates 4095), 12 enabled, 13 clamped, 14 no valid voltage */
uint16_t da_vc_register(const da_vc_t *v, uint8_t enabled);

/* ---- battery-trip test hook ----------------------------------------------- */
#define DA_HOOK_UNLOCK_CMD   236u
#define DA_HOOK_UNLOCK_VAL   0x3Cu
#define DA_HOOK_INJECT_CMD   235u
#define DA_HOOK_INJECT_VAL   0xC3u
#define DA_HOOK_FRAMES       3u      /* identical consecutive frames, as 230/244/245 */
#define DA_HOOK_UNLOCK_MS    60000u  /* the unlock expires after 60 s */

typedef struct {
  uint16_t unlock_ms;    /* ms left, 0 = locked */
  uint8_t  last_cmd, last_val, count;  /* frame arming */
  uint8_t  pending;      /* an injection waits for the 1 kHz battery check */
  uint16_t injected;     /* injections since boot, 15 bit */
} da_hook_t;

void    da_hook_init(da_hook_t *h);
/* every valid frame (UART RX ISR).  Unlock: DA_HOOK_FRAMES x (236, 0x3C) with all motor
 * bytes neutral.  Inject: DA_HOOK_FRAMES x (235, 0xC3) while unlocked (motors may run: the
 * point is to trip while driving); each injection needs a different frame in between. */
void    da_hook_frame(da_hook_t *h, uint8_t cmd, uint8_t val, uint8_t motors_neutral);
void    da_hook_tick_ms(da_hook_t *h);      /* main loop, 1 kHz */
uint8_t da_hook_take(da_hook_t *h);         /* 1 kHz battery check: 1 = trip now (once) */
/* reg 147: bit 0 unlocked, bit 1 injection pending, bits 2..7 injections (sat 63), bits 8..14 s of unlock left */
uint16_t da_hook_register(const da_hook_t *h);

/* ---- OC trip-counter trace (reg 145) --------------------------------------- */
typedef struct {
  uint8_t now;           /* the firmware's overcurrent_counter after the last check (sat 127) */
  uint8_t max;           /* highest since the last read of reg 145 */
  uint8_t clear;         /* read happened: the next note starts a new max */
} da_occ_t;

void     da_occ_note(volatile da_occ_t *o, int counter);
/* reg 145: lo = highest count since the last read (read clears), hi = count now; >10 trips */
uint16_t da_occ_read(volatile da_occ_t *o);

#endif
