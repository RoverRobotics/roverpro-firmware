/*
 * speed_ctrl.h -- per-side drive speed controller (closed-loop mode v2, 20004)
 *
 *   u = kS(dir)*sign(v_sp) + kV*v_sp + Kp*e + I,   e = v_sp - v_meas (same sample)
 *   20008: kS blends from the break-away value (standstill) to the running
 *   value; + kV_hi above v_knee; + ka * d|v_sp|/dt; Kp scheduled at creep.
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
#define SC_ACC_MAX           32000.0f /* 20008: |d sp/dt| used by the ka term, ERPM/s (the slew maximum) */

/* sc_tach() results */
#define SC_TACH_NONE  0   /* no edge pair within the stale timeout (speed 0) */
#define SC_TACH_OK    1
#define SC_TACH_BAD   2   /* implausible period */

/* per-side fault bits (sc_side_t.faults) */
#define SC_F_TACH     0x01  /* driving without tach edges: feedforward only */
#define SC_F_ILIM     0x02  /* motor current above limit: effort folded back */
#define SC_F_SAT      0x04  /* effort at its cap */
#define SC_F_MEAS_BAD 0x08  /* implausible tach period this sample */

/* 20007: battery-overcurrent back-off (closed loop).  After the board's
 * battery trip (OverCurrent, ~100 ms) the controllers stay reset for the
 * hold-off, then ramp back: the setpoint at SP_ACCEL and the effort at most
 * at the ramp-back rate (instead of U_SLEW) for as long as a full-scale ramp
 * at that rate takes.  latch_n trips within the window latch effort 0 until
 * both drive commands return to 0.  All four are parameters (ids 25..28);
 * the SC_OC_* values are the defaults, used until sc_oc_config(). */
#define SC_OC_HOLDOFF   50u     /* samples: 0.5 s */
#define SC_OC_WINDOW    1000u   /* samples: 10 s */
#define SC_OC_LATCH_N   3u
#define SC_OC_RAMP      330.0f  /* duty/s */

#define SC_OC_NORMAL    0u
#define SC_OC_TRIPPED   1u      /* board trip active */
#define SC_OC_HOLD      2u      /* hold-off after the trip */
#define SC_OC_LATCHED   3u      /* repeated trips: effort 0 until the command is 0 */
#define SC_OC_RAMPBACK  4u      /* driving again, effort rise limited to the ramp-back rate */

typedef struct {
  uint8_t  state;
  uint8_t  in_window;          /* trips counted in the current window */
  uint16_t hold;               /* samples left in SC_OC_HOLD / SC_OC_RAMPBACK */
  uint16_t window_age;         /* samples since the first trip of the window */
  uint16_t trips_seen;         /* last trip count seen (counted by the 1 kHz check) */
  /* configuration */
  uint16_t holdoff_n;          /* samples */
  uint16_t window_n;           /* samples */
  uint8_t  latch_n;
  float    ramp;               /* duty/s */
  uint16_t rampback_n;         /* samples: 1000 duty at "ramp" */
} sc_oc_t;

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
  float u_slew;        /* 20007: |effort| rise limit, duty/s above kS, 0 = off */
  /* 20008 (all 0 = the 20007 controller) */
  float ks_run;        /* duty, running friction forward (0 = use ks) */
  float ks_run_rev;    /* duty, running friction reverse (0 = use ks_rev) */
  float v_break;       /* ERPM: below it the friction term blends from ks_run to ks */
  float kv_hi;         /* duty per ERPM added above v_knee */
  float v_knee;        /* ERPM */
  float ka;            /* duty per ERPM/s of setpoint change */
  float kp_lo;         /* duty per ERPM at v_sched and below (0 = kp at every speed) */
  float v_sched;       /* ERPM: kp_lo at and below it, kp from 2 * v_sched up */
  uint8_t flags;       /* SC_FL_* */
} sc_gains_t;

/* 20008 sc_gains_t.flags (parameter CL_FLAGS) */
#define SC_FL_AW_SLEW  0x01  /* integrate against the rise limit unless ff + I alone reaches it */
#define SC_FL_START    0x02  /* no P while the tach has no reading; no I until two edges are overdue */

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
  float sp_prev;   /* 20008: |sp| of the previous sample, for the ka term */
  uint16_t noread; /* 20008: samples driven without a speed reading (SC_FL_START) */
  float base;      /* 20008: ff + I of the last sample (SC_FL_AW_SLEW) */
} sc_side_t;

/* 20008: tach edge ring for the multi-edge speed estimate.  The IC ISR
 * pushes the capture time (Timer5, 16 us ticks) of every edge it accepts
 * as a period and restarts the ring with the current edge whenever it
 * reports no period (first edge after stale, direction change and its
 * 5-edge filter; rc2: the filtered edges too, so the first accepted edge
 * measures from the edge before it).  The main loop takes a copy
 * (IC_edges) with interrupts held off. */
#define SC_RING_N      8u
#define SC_EST_RC2     1    /* 20008 rc2 estimate rules (see sc_est) */
typedef struct {
  uint16_t ts[SC_RING_N];   /* capture times, ts[head] newest */
  uint8_t  head;
  uint8_t  n;               /* valid entries, 0..SC_RING_N */
} sc_ring_t;

typedef struct {
  uint16_t ts[SC_RING_N];   /* newest first */
  uint8_t  n;
  uint16_t now;             /* Timer5 when the copy was taken */
} sc_edges_t;

void    sc_ring_push(volatile sc_ring_t *r, uint16_t capture);
void    sc_ring_reset(volatile sc_ring_t *r);
void    sc_ring_copy(const volatile sc_ring_t *r, sc_edges_t *e);   /* caller holds interrupts off */
/* period as IC_period() (NONE / BAD only); max_edges 1..SC_RING_N-1; win
 * in Timer5 ticks; decay in 1/100: the estimate is bounded by decay/100
 * edges per "time since the newest edge" once that time exceeds decay/100
 * mean periods.  rc2: needs 2 edges in the ring; averages 1 interval only
 * while the ring holds 2 edges, else 2 (beyond win if need be) or an even
 * count up to max_edges within win.  Returns SC_TACH_*; *used = intervals
 * averaged. */
uint8_t sc_est(const sc_edges_t *e, uint16_t period, int8_t sign, uint8_t max_edges,
               uint16_t win, uint16_t decay, float *erpm, uint8_t *used);

void  sc_reset(sc_side_t *s, const sc_gains_t *g);
uint8_t sc_tach(uint16_t period, uint32_t since_edge_t4, int8_t sign, float *erpm);
float sc_slew(float cur, float tgt, float accel, float decel, float dt);
float sc_step(sc_side_t *s, const sc_gains_t *g, float sp_cmd,
              float meas_raw, uint8_t tach_state, uint16_t current,
              uint8_t stop_now);
/* 20007: battery-overcurrent log (regs 223..241).  Written by the main
 * loop, read by the reply ISR (16-bit fields, atomic on the PIC24). */
typedef struct {
  uint16_t trips;        /* since boot, 15 bit */
  uint16_t loop_at;      /* reg 132 value at the last trip */
  uint32_t sample_at;    /* controller sample count at the last trip */
  uint16_t bat[2];       /* battery-side A/B counts at the trip */
  int16_t  u[2];         /* drive efforts (duty) at the trip */
  uint16_t info;         /* lo: drive mode, bit 8/9: side A/B at or over the trip level */
  uint16_t peak[2];      /* peak A/B counts since the last read */
  uint8_t  peak_clear[2];
} sc_oclog_t;

void     sc_oclog_current(volatile sc_oclog_t *l, uint16_t a, uint16_t b);
void     sc_oclog_trip(volatile sc_oclog_t *l, uint16_t a, uint16_t b, uint16_t level,
                       uint16_t loop_count, uint32_t sample, int16_t u_l, int16_t u_r, uint8_t mode);
uint16_t sc_oclog_age(volatile sc_oclog_t *l, uint32_t sample_now);   /* 0.1 s units, 0x7FFF = none / saturated */
uint16_t sc_oclog_peak_read(volatile sc_oclog_t *l, uint8_t side);   /* read clears */

/* 20007: once per controller sample; returns 1 while both sides must stop */
void    sc_oc_init(sc_oc_t *o, uint16_t trips_now);   /* defaults + reset */
void    sc_oc_config(sc_oc_t *o, uint16_t holdoff_ms, float ramp, uint8_t latch_n, uint16_t window_ms);
void    sc_oc_reset(sc_oc_t *o, uint16_t trips_now);   /* state only, keeps the configuration */
float   sc_oc_u_slew(const sc_oc_t *o, float u_slew);  /* effort rise limit to use this sample */
uint8_t sc_oc_step(sc_oc_t *o, uint8_t oc_active, uint16_t trips_now, uint8_t cmd_zero);

#endif
