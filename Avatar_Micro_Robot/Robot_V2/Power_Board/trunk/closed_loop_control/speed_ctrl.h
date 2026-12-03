/*
 * speed_ctrl.h -- per-side drive speed controller (closed-loop mode v2, 20004)
 *
 *   u = kS(dir)*sign(v_sp) + kV*v_sp + Kp*e + I,   e = v_sp - v_meas (same sample)
 *
 * Units:
 *   speed  ERPM  = 1250000 / tach period [16 us ticks], i.e. 2 x regs 2/4.
 *                  1 m/s of track = 14085 ERPM (driver: 192 ERPM per wheel
 *                  RPM, 0.8179 m per wheel turn).
 *   effort duty  = PWMxDuty() argument, 0..1000 = 0..100 % (sign = direction)
 *
 * No hardware access here: the same file is compiled natively by
 * tools/hosttest.  The loop runs at a fixed SC_DT_S.
 */
#ifndef SPEED_CTRL_H
#define SPEED_CTRL_H

#include <stdint.h>

#define SC_DT_S              0.010f   /* 100 Hz: 10 x 1 ms Timer1 ticks */
#define SC_ERPM_PER_INV_TICK 1250000.0f
/* Timer4 (3951.6 Hz) ticks -> Timer5 (62.5 kHz) ticks */
#define SC_T5_PER_T4         15.8164f
#define SC_PERIOD_MIN        20u      /* < 20 ticks = > 62500 ERPM: not physical */
#define SC_TACH_OK_TO_CLEAR  10u      /* good samples needed to leave FF-only */
#define SC_ILIM_STEP_DOWN    20.0f    /* duty per sample while over the limit */
#define SC_ILIM_STEP_UP      10.0f    /* duty per sample while under it */

/* sc_tach() results */
#define SC_TACH_NONE  0   /* no edge pair within the stale timeout (speed 0) */
#define SC_TACH_OK    1
#define SC_TACH_BAD   2   /* implausible period */

/* per-side fault bits (sc_side_t.faults) */
#define SC_F_TACH     0x01  /* driving without tach edges: feedforward only */
#define SC_F_ILIM     0x02  /* motor current above limit: effort folded back */
#define SC_F_SAT      0x04  /* effort at its cap */
#define SC_F_MEAS_BAD 0x08  /* implausible tach period this sample */

typedef struct {
  float kp;            /* duty per ERPM */
  float ki;            /* duty per ERPM*s */
  float ks;            /* duty, forward (v_sp > 0) */
  float ks_rev;        /* duty, reverse (v_sp < 0) */
  float kv;            /* duty per ERPM */
  float i_max;         /* duty, |I| <= i_max */
  float u_max;         /* duty, |u| <= u_max */
  float alpha;         /* measured-speed IIR, 0 = raw .. 0.95 */
  float accel;         /* setpoint slew, ERPM/s, 0 = off */
  float decel;         /* ERPM/s, 0 = off */
  float tach_fault_u;  /* |u| at or above which missing edges count as a fault */
  uint16_t tach_fault_n;  /* samples */
  uint16_t ilim;       /* motor current limit, ADC counts, 0 = off */
} sc_gains_t;

typedef struct {
  float sp;        /* setpoint after slew, ERPM */
  float meas;      /* filtered measured speed, ERPM */
  float integ;     /* integral term, duty (in the direction of sp) */
  float u;         /* last output, duty, signed */
  float u_cap;     /* current-limit foldback cap, duty */
  uint16_t nofb;   /* samples driven hard without tach */
  uint16_t fb_ok;  /* consecutive samples with tach while in FF-only */
  uint8_t faults;  /* SC_F_* of the last sample */
  uint8_t latched; /* SC_F_TACH persists across samples */
} sc_side_t;

void  sc_reset(sc_side_t *s, const sc_gains_t *g);
uint8_t sc_tach(uint16_t period, uint32_t since_edge_t4, int8_t sign, float *erpm);
float sc_slew(float cur, float tgt, float accel, float decel, float dt);
float sc_step(sc_side_t *s, const sc_gains_t *g, float sp_cmd,
              float meas_raw, uint8_t tach_state, uint16_t current,
              uint8_t stop_now);

#endif
