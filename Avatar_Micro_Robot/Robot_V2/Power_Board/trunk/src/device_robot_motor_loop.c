/*
 * device_robot_motor_loop.c -- closed-loop mode v2 glue (20004)
 *
 * handle_closed_loop_control() runs every 10 Timer1 ticks (100 Hz) from
 * Device_MotorController_Process(), in every drive mode:
 *   - open loop (HIGH_SPEED): only measures; telemetry shows the open-loop
 *     effort, the controllers are held reset and their output is unused
 *   - LOW_SPEED / DECEL_AFTER_LOW_SPEED: speed_ctrl.c per drive side
 * The flipper stays open loop in every mode.
 * 20005: every parameter is read through fwp_get() (never out of bounds);
 * regs 148/150/152 boot diagnostics.
 * 20007: battery-overcurrent back-off/latch (sc_oc_step), trip context and
 * counter (regs 223..237), peak battery currents (239/241), back-off state
 * (243), effort rise limit U_SLEW, speed telemetry 116..122 in ERPM >> 2
 * (reg 245), I2C2/fan registers 201..221 (device_robot_motor_i2c.c).  The
 * 20007 telemetry uses odd registers so it can never meet a parameter
 * register (160 + 2 * id).
 * 20008: multi-edge speed estimate (sc_est, EST_* ids 32..34), running
 * friction, ka, kV_hi, Kp schedule and CL_FLAGS (ids 35..45); reg 247 =
 * edge intervals averaged in the last sample (lo L, hi R).
 *
 * Host byte -> setpoint (closed loop only):
 *   d = byte - 125 (-125..125),  v_sp [ERPM] = d * SP_SCALE / 10
 * The default SP_SCALE 2817 matches the open-loop driver scale (50 steps per
 * m/s, byte 250 = 35212 ERPM = 2.5 m/s); SP_SCALE 250 is the 20003 creep
 * mapping (25 ERPM per step, byte 250 = 0.22 m/s).
 */
#include "device_robot_motor_loop.h"
#include "p24FJ256GB106.h"
#include "stdhdr.h"
#include "device_robot_motor.h"
#include <stdbool.h>
#include "../closed_loop_control/core/InputCapture.h"
#include "../closed_loop_control/speed_ctrl.h"
#include "fw_params.h"
#include "fw_version.h"
#include "i2c2_jobs.h"     /* 20009: temperatures for the thermal derate */
#include "i2c_boot.h"      /* 20009: regs 109, 111..129 */
#include "board_health.h"  /* 20009 */
#include "drive_aux.h"     /* 20009 */
#include "fan_boot.h"      /* 20009: boot rotation result */

#define M1_TACHO_RPN        12                // RP12
#define M2_TACHO_RPN        16

#define CL_LEFT   0
#define CL_RIGHT  1

/* 15 ms between controller runs (60 Timer4 ticks) counts as an overrun */
#define CL_OVERRUN_T4       60u

extern int16_t Robot_Motor_TargetSpeedUSB[3];
extern long ControlCurrent[3];

static sc_gains_t cl_gains[2];
static sc_side_t  cl_side[2];

static int desired_velocity_left = 0;     /* host units: 8 per byte step */
static int desired_velocity_right = 0;
static int desired_velocity_flipper = 0;
static int closed_loop_effort[3] = {0,0,0};

static uint8_t cl_mode = 0;               /* USBInput state 0..3 */
static uint8_t cl_active = 0;
static uint8_t cl_fresh = 0;
static uint8_t cl_stop_now = 0;
static uint8_t cl_comms_lost = 0;
static uint8_t cl_lowv = 0;
static uint8_t cl_overrun = 0;
static uint16_t cl_last_tick = 0;
static uint8_t cl_have_tick = 0;

/* 20007: battery overcurrent bookkeeping (trip edge recorded by the 1 kHz
 * check in Device_MotorController_Process) */
static sc_oc_t  cl_oc;
static float    cl_u_slew = 0.0f;             /* U_SLEW (duty/s); the back-off may lower it */
static volatile sc_oclog_t oc_log;            /* trip count, last-trip context, peaks */
static uint32_t cl_samples = 0;               /* 10 ms samples since boot */
static volatile uint16_t tel_oc_age = 0x7FFFu; /* reg 227, computed here: the ISR never reads a 32-bit count */
/* 20008: speed estimate settings and reg 247 */
static uint8_t  cl_est_edges = 0;
static uint16_t cl_est_win = 0;               /* Timer5 ticks */
static uint16_t cl_est_decay = 150;
static volatile uint16_t tel_est_used = 0;
static sc_plaus_t cl_plaus[2];          /* 20009: speed plausibility per side */

/* telemetry, 16-bit so the reply ISR reads each value atomically */
static volatile int16_t  tel_sp[2], tel_meas[2], tel_u[2], tel_i[2], tel_flip;
/* 20009: thermal derate (CL_FLAGS bit 4) and A3930 fault flags */
static bh_thermal_t cl_th = { BH_CAP_MAX, BH_CAP_MAX, -128, 0, 0, 0, 0, 0 };   /* full cap before init */
static bh_ff_t      cl_ff;
static volatile uint16_t tel_faults, tel_sticky, tel_count, tel_dt_max;
/* 20009: battery soft limit, voltage-compensated FF, trip test
 * hook, OC counter trace, Timer4 scheduling, controller rate, tach interval probe */
static da_bil_t cl_bil = { DA_CAP_MAX, 0, 0, 0, 0 };          /* full cap before init */
static da_vc_t  cl_vc;
static volatile da_hook_t cl_hook;
static volatile da_occ_t  cl_occ;
static uint16_t cl_bat_peak = 0;              /* highest battery-side mean since the last sample (main loop only) */
static uint16_t cl_vbat[2] = {0, 0};          /* regs 24 / 26, from closed_loop_note_voltage */
/* 20009: low-voltage derate (CL_FLAGS bit 8) and fan rotation (tach) */
static bh_lowv_t cl_lv = { BH_CAP_MAX, BH_CAP_MAX, 0, 0, 0, 1, 0, 0, 0 };   /* full cap before init */
static bh_fan_t  cl_fan;
static uint8_t   cl_fan_boot_done = 0;
static uint16_t  cl_fan_dt = 0;               /* ms since the last tach sample */
static uint8_t  cl_sched_init = 0;            /* Timer4 scheduling (CL_FLAGS bit 7) */
static uint16_t cl_sched_next = 0;
static uint16_t cl_sched_acc = 0;
static uint16_t cl_rate_t0 = 0, cl_rate_n = 0;
static volatile uint16_t tel_rate = 0;        /* reg 157: controller samples in the last ~1 s */
#define CL_T4_PER_SAMPLE_X1000 39516u         /* 10 ms of Timer4 (3951.6 Hz) in 1/1000 ticks */
#define CL_T4_PER_S            3952u
/* tach interval probe (regs 151 / 153): a snapshot of up to 7 edge intervals
 * (Timer5 ticks, 16 us) per side, served one per read */
#define CL_PROBE_N 7u
static volatile uint16_t cl_probe[2][CL_PROBE_N];
static volatile uint8_t  cl_probe_n[2] = {0, 0}, cl_probe_i[2] = {0, 0}, cl_probe_req[2] = {1, 1};
extern uint16_t ol_flip_zero_first;           /* reg 155: device_robot_motor.c */

static int16_t sat16(float x)
{
  if (x > 32767.0f) return 32767;
  if (x < -32767.0f) return -32767;
  return (int16_t)(x < 0.0f ? x - 0.5f : x + 0.5f);
}

void closed_loop_apply_params(void)
{
  uint8_t i;
  for (i = 0; i < 2; i++) {
    sc_gains_t *g = &cl_gains[i];
    g->kp = fwp_get(FWP_KP) * 1.0e-4f;
    g->ki = fwp_get(FWP_KI) * 1.0e-3f;
    g->ks = fwp_get(i == CL_LEFT ? FWP_KS_L : FWP_KS_R) * 0.1f;
    g->ks_rev = fwp_get(i == CL_LEFT ? FWP_KS_L_REV : FWP_KS_R_REV) * 0.1f;
    g->kv = fwp_get(i == CL_LEFT ? FWP_KV_L : FWP_KV_R) * 1.0e-5f;
    g->i_max = (float)fwp_get(FWP_I_MAX);
    g->u_max = (float)fwp_get(FWP_U_MAX);
    g->alpha = fwp_get(FWP_MEAS_ALPHA) * 1.0e-3f;
    g->accel = (float)fwp_get(FWP_SP_ACCEL);
    g->decel = (float)fwp_get(FWP_SP_DECEL);
    g->tach_fault_u = (float)fwp_get(FWP_TACH_FAULT_U);
    g->tach_fault_n = fwp_get(FWP_TACH_FAULT_MS) / 10u;
    g->ilim = fwp_get(i == CL_LEFT ? FWP_ILIM_L : FWP_ILIM_R);
    g->u_slew = (float)fwp_get(FWP_U_SLEW);   /* 20007 */
    /* 20008 */
    g->ks_run = fwp_get(i == CL_LEFT ? FWP_KS_RUN_L : FWP_KS_RUN_R) * 0.1f;
    g->ks_run_rev = fwp_get(i == CL_LEFT ? FWP_KS_RUN_L_REV : FWP_KS_RUN_R_REV) * 0.1f;
    g->v_break = (float)fwp_get(FWP_V_BREAK);
    g->ka = fwp_get(FWP_KA) * 1.0e-6f;
    g->kv_hi = fwp_get(FWP_KV_HI) * 1.0e-5f;
    g->v_knee = (float)fwp_get(FWP_V_KNEE);
    g->kp_lo = fwp_get(FWP_KP_LO) * 1.0e-4f;
    g->v_sched = (float)fwp_get(FWP_V_SCHED);
    g->flags = (uint8_t)fwp_get(FWP_CL_FLAGS);
  }
  cl_est_edges = (uint8_t)fwp_get(FWP_EST_EDGES);
  cl_est_win = (uint16_t)((uint32_t)fwp_get(FWP_EST_WIN_MS) * 125u / 2u);   /* 62.5 ticks per ms */
  cl_est_decay = fwp_get(FWP_EST_DECAY);
  /* 20007: U_SLEW and the battery-trip back-off (protection ids 25..28) */
  cl_u_slew = (float)fwp_get(FWP_U_SLEW);
  sc_oc_config(&cl_oc, fwp_get(FWP_OC_HOLDOFF_MS), (float)fwp_get(FWP_OC_RAMP),
               (uint8_t)fwp_get(FWP_OC_LATCH_N), fwp_get(FWP_OC_WINDOW_MS));
  IC_SetTimeout(kIC01, fwp_get(FWP_TACH_STALE_MS));
  IC_SetTimeout(kIC02, fwp_get(FWP_TACH_STALE_MS));
  IC_set_dir_glitch_tol((uint8_t)(fwp_get(FWP_CL_FLAGS) & SC_FL_DIRGLITCH));   /* 20009 */
}

void closed_loop_control_init(void)
{
  sc_oc_init(&cl_oc, 0);   /* 20007: before closed_loop_apply_params() configures it */
  // F4: stale-tach timeout, now FWP_TACH_STALE_MS (default 250 -> 1000
  // Timer4 ticks @3.95 kHz = ~253 ms, as 20003).
  IC_Init(kIC01, M1_TACHO_RPN, fwp_get(FWP_TACH_STALE_MS));
  IC_Init(kIC02, M2_TACHO_RPN, fwp_get(FWP_TACH_STALE_MS));
  closed_loop_apply_params();
  bh_thermal_init(&cl_th);                /* 20009 */
  bh_ff_init(&cl_ff);
  da_bil_init(&cl_bil);                   /* 20009 */
  da_vc_init(&cl_vc);
  bh_lowv_init(&cl_lv);                   /* 20009 */
  bh_fan_init(&cl_fan);
  da_hook_init((da_hook_t *)&cl_hook);
  sc_init_learned(&cl_side[CL_LEFT]);     /* 20009 */
  sc_init_learned(&cl_side[CL_RIGHT]);
  sc_reset(&cl_side[CL_LEFT], &cl_gains[CL_LEFT]);
  sc_reset(&cl_side[CL_RIGHT], &cl_gains[CL_RIGHT]);
  cl_side[CL_LEFT].meas = 0.0f;
  cl_side[CL_RIGHT].meas = 0.0f;
}

static uint16_t side_bits(uint8_t f, uint8_t side)
{
  uint16_t b = 0;
  if (f & SC_F_TACH)     b |= CL_FAULT_TACH_L << side;
  if (f & SC_F_ILIM)     b |= CL_FAULT_ILIM_L << side;
  if (f & SC_F_SAT)      b |= CL_FAULT_SAT_L << side;
  if (f & SC_F_MEAS_BAD) b |= CL_FAULT_MEAS_L << side;
  return b;
}

//this runs every 10ms
void handle_closed_loop_control(unsigned int OverCurrent)
{
  uint8_t i;
  uint8_t ts;
  int8_t sign;
  float v, sp_cmd, u;
  long cur;
  uint16_t now, dt, faults;
  uint8_t stop;
  uint8_t oc_hold;
  sc_edges_t edges;             /* 20008 */
  uint8_t used[2];

  now = IC_ticks16();
  if (cl_have_tick) {
    dt = (uint16_t)(now - cl_last_tick);
    if (dt > tel_dt_max) tel_dt_max = dt;
    cl_overrun = dt > CL_OVERRUN_T4;
  }
  cl_last_tick = now;
  cl_have_tick = 1;

  /* 20007: after a battery trip hold, then ramp in; repeated trips latch */
  cl_samples++;
  tel_oc_age = sc_oclog_age(&oc_log, cl_samples);
  if (cl_active)
    oc_hold = sc_oc_step(&cl_oc, OverCurrent != 0, oc_log.trips,
                         desired_velocity_left / 8 == 0 && desired_velocity_right / 8 == 0);
  else {
    sc_oc_reset(&cl_oc, oc_log.trips);
    oc_hold = 0;
  }
  stop = !cl_active || OverCurrent || cl_stop_now || oc_hold;

  /* 20009: thermal derate from the hotter valid fan-chip input; the
   * cap limits the closed loop here (u_max, so the integrator sees it) and
   * every drive PWM write (closed_loop_thermal_limit, open loop too) */
  {
    uint8_t have = 0, hot = 0;
    uint16_t cap, umax;
    if (i2c2j.cnt[I2C2J_JOB_TEMP1].valid && i2c2j.temp[0] <= I2C2J_FAN_T_VALID_MAX) { hot = i2c2j.temp[0]; have = 1; }
    if (i2c2j.cnt[I2C2J_JOB_TEMP2].valid && i2c2j.temp[1] <= I2C2J_FAN_T_VALID_MAX) {
      if (!have || i2c2j.temp[1] > hot) hot = i2c2j.temp[1];
      have = 1;
    }
    cap = bh_thermal_step(&cl_th, (uint8_t)((fwp_get(FWP_CL_FLAGS) & BH_FL_THERMAL) != 0u), have, hot, 10u);
    umax = fwp_get(FWP_U_MAX);
    /* 20009: battery soft limit (CL_FLAGS bit 5) and voltage-compensated
     * feedforward (bit 6).  The soft limit only lowers the effort cap; the
     * board trip, BAT_OC_TRIP and the back-off are unchanged. */
    {
      uint16_t fl = fwp_get(FWP_CL_FLAGS), bcap;
      int16_t ul = Robot_Motor_TargetSpeedUSB[0], ur = Robot_Motor_TargetSpeedUSB[1];
      uint16_t un;
      float vs;
      if (ul < 0) ul = (int16_t)-ul;
      if (ur < 0) ur = (int16_t)-ur;
      un = (uint16_t)(ul > ur ? ul : ur);
      bcap = da_bil_step(&cl_bil, (uint8_t)((fl & DA_FL_BAT_ILIM) != 0u), fwp_get(FWP_BAT_OC_TRIP),
                         fwp_get(FWP_BAT_ILIM_PCT), cl_bat_peak, un);
      cl_bat_peak = 0;
      if (bcap < cap) cap = bcap;
      /* 20009: low-voltage derate (CL_FLAGS bit 8), lower valid section */
      bcap = bh_lowv_step(&cl_lv, (uint8_t)((fl & BH_FL_LOWV) != 0u), cl_vbat[0], cl_vbat[1], 10u);
      if (bcap < cap) cap = bcap;
      vs = da_vc_step(&cl_vc, (uint8_t)((fl & DA_FL_VCOMP) != 0u), cl_vbat[0], cl_vbat[1]);
      cl_gains[CL_LEFT].ff_scale = cl_gains[CL_RIGHT].ff_scale = (fl & DA_FL_VCOMP) ? vs : 0.0f;
    }
    cl_gains[CL_LEFT].u_max = cl_gains[CL_RIGHT].u_max = (float)(umax < cap ? umax : cap);
    /* 20009: fan rotation from the tach (sampled ~every 250 ms by the
     * FAN_DUTY job); the boot burst's result is taken once, after FANCtrlIni */
    if (!cl_fan_boot_done) {
      bh_fan_boot(&cl_fan, (uint8_t)((fan_boot_status() & FB_ST_SPIN_SEEN) != 0u), fan_boot_spin_secs(),
                  fan_boot_tach_unavail());
      cl_fan_boot_done = 1;
    }
    if (cl_fan_dt < 60000u) cl_fan_dt = (uint16_t)(cl_fan_dt + 10u);
    if (i2c2j.tach_new) {
      i2c2j.tach_new = 0;
      bh_fan_step(&cl_fan, i2c2j.tach, i2c2j.duty_now, i2c2j.cnt[I2C2J_JOB_FAN_DUTY].valid, cl_fan_dt);
      cl_fan_dt = 0;
    }
    /* A3931 fault flags (raw; decoding unconfirmed, monitor only) */
    bh_ff_step(&cl_ff, (uint8_t)((M1_FF1 ? 1u : 0u) | (M1_FF2 ? 2u : 0u) | (M2_FF1 ? 4u : 0u) | (M2_FF2 ? 8u : 0u)));
  }
  cl_gains[CL_LEFT].u_slew = cl_gains[CL_RIGHT].u_slew = sc_oc_u_slew(&cl_oc, cl_u_slew);
  cl_stop_now = 0;
  faults = 0;

  for (i = 0; i < 2; i++) {
    /* sign convention of GetRPM()/regs 2,4: positive = forward = byte > 125 */
    if (i == CL_LEFT) sign = MotorDirection(0) > 0 ? -1 : 1;
    else sign = MotorDirection(1) > 0 ? 1 : -1;
    used[i] = 0;
    if (cl_est_edges) {          /* 20008 */
      IC_edges(i == CL_LEFT ? kIC01 : kIC02, &edges);
      ts = sc_est(&edges, IC_period(i == CL_LEFT ? kIC01 : kIC02), sign, cl_est_edges, cl_est_win,
                  cl_est_decay, &v, &used[i]);
    } else {
      ts = sc_tach(IC_period(i == CL_LEFT ? kIC01 : kIC02), IC_since_edge_t4(i == CL_LEFT ? kIC01 : kIC02), sign, &v);
    }
    cur = ControlCurrent[i];
    if (cur < 0) cur = 0;
    if (cur > 0xFFFF) cur = 0xFFFF;
    sp_cmd = (float)((i == CL_LEFT ? desired_velocity_left : desired_velocity_right) / 8)
             * (float)fwp_get(FWP_SP_SCALE) * 0.1f;
    /* 20009: with CL_FLAGS bit 3, readings far above the setpoint and
     * the last accepted reading are held (sc_plaus), and the ISR's net-step rule
     * is told which DIRO level the setpoint asks for (left: DIRO 1 = reverse,
     * right: DIRO 1 = forward; see the sign convention above) */
    if (fwp_get(FWP_CL_FLAGS) & SC_FL_DIRGLITCH) {
      cl_plaus[i].open = sc_kick_window(&cl_side[i], sp_cmd);   /* no hold during / right after a kick (sp_cmd: a reversal clears it) */
      v = sc_plaus(&cl_plaus[i], v, sp_cmd, ts);
      if (sp_cmd > 0.0f) IC_set_sp_diro(i == CL_LEFT ? kIC01 : kIC02, (uint8_t)(i == CL_LEFT ? 0u : 1u));
      else if (sp_cmd < 0.0f) IC_set_sp_diro(i == CL_LEFT ? kIC01 : kIC02, (uint8_t)(i == CL_LEFT ? 1u : 0u));
      else IC_set_sp_diro(i == CL_LEFT ? kIC01 : kIC02, 0xFFu);
    } else {
      cl_plaus[i].run = 0;
      cl_plaus[i].last = v;
    }
    /* 20009 SC_FL_STICK input: seconds since any tach edge (Timer4 3951.6 Hz) */
    {
      uint32_t age = IC_edge_age_t4(i == CL_LEFT ? kIC01 : kIC02);
      cl_side[i].since_edge = age > 39516u ? 10.0f : (float)age * (1.0f / 3951.6f);
    }
    /* 20009: net hall position, robot-forward positive (left: DIRO 0 = forward,
     * right: DIRO 1 = forward; IC_pos counts DIRO 0 edges up), for the reading-hold travel
     * test and the no-progress report (reg 161) */
    {
      uint16_t pos = IC_pos(i == CL_LEFT ? kIC01 : kIC02);
      cl_side[i].pos = (int16_t)(i == CL_LEFT ? pos : (uint16_t)(0u - pos));
      cl_side[i].pos_ok = 1;
    }
    u = sc_step(&cl_side[i], &cl_gains[i], sp_cmd, v, ts, (uint16_t)cur, stop);
    closed_loop_effort[i] = sat16(u);

    tel_meas[i] = sat16(cl_side[i].meas * CL_SPEED_TEL_K);     /* 20007: ERPM >> 2 */
    if (cl_active) {
      tel_sp[i] = sat16(cl_side[i].sp * CL_SPEED_TEL_K);
      tel_u[i]  = (int16_t)closed_loop_effort[i];
      tel_i[i]  = sat16(cl_side[i].sp < 0.0f ? -cl_side[i].integ : cl_side[i].integ);
    } else {
      tel_sp[i] = 0;
      tel_u[i]  = Robot_Motor_TargetSpeedUSB[i];   /* open-loop ramp output */
      tel_i[i]  = 0;
    }
    faults |= side_bits(cl_side[i].faults, i);
  }

  // flipper: open loop, same formula as 1.0.9..20003 closed-loop mode
  closed_loop_effort[2] = (int)((desired_velocity_flipper / 1200.0) * 1000.0);
  tel_flip = (int16_t)(cl_active ? closed_loop_effort[2] : Robot_Motor_TargetSpeedUSB[2]);

  if (OverCurrent) faults |= CL_FAULT_BAT_OC;
  if (cl_lowv || cl_lv.derating) faults |= CL_FAULT_LOWV;   /* 20009: also while derating */
  if (cl_overrun) faults |= CL_FAULT_OVERRUN;
  if (fwp_status & FWP_S_FALLBACK) faults |= CL_FAULT_PARAM_FALLBACK;   /* 20005: incl. EE_FAIL, GUARD */
  if (cl_comms_lost) faults |= CL_FAULT_COMMS;
  if (cl_active) faults |= CL_FAULT_CL_ACTIVE;
  if (cl_oc.state == SC_OC_LATCHED) faults |= CL_FAULT_OC_LATCH;   /* 20007 */
  tel_faults = faults;
  tel_sticky |= faults;
  /* 20008: intervals averaged, lo L, hi R (0..7, bits 0..2 of each byte);
   * 20009: bits 3..7 of each byte = plausibility rejections since boot (5 bit, wraps) */
  tel_est_used = (uint16_t)((((uint16_t)(((cl_plaus[CL_RIGHT].rejects & 0x1Fu) << 3) | (used[CL_RIGHT] & 7u))) << 8)
                            | (uint16_t)(((cl_plaus[CL_LEFT].rejects & 0x1Fu) << 3) | (used[CL_LEFT] & 7u)));
  tel_count = (tel_count + 1u) & 0x7FFFu;
  /* 20009: controller samples per ~1 s (reg 157; 100 = no lost ticks) */
  cl_rate_n++;
  if ((uint16_t)(now - cl_rate_t0) >= CL_T4_PER_S) { tel_rate = cl_rate_n; cl_rate_n = 0; cl_rate_t0 = now; }
  /* 20009: tach interval probe snapshot (regs 151 / 153), when the
   * reply ISR has served the last one */
  for (i = 0; i < 2; i++) {
    if (cl_probe_req[i]) {
      uint8_t k, n;
      IC_edges(i == CL_LEFT ? kIC01 : kIC02, &edges);
      n = edges.n > 1u ? (uint8_t)(edges.n - 1u) : 0u;
      if (n > CL_PROBE_N) n = CL_PROBE_N;
      for (k = 0; k < n; k++) cl_probe[i][k] = (uint16_t)(edges.ts[k] - edges.ts[k + 1u]);
      cl_probe_n[i] = n;
      cl_probe_i[i] = 0;
      cl_probe_req[i] = 0;
    }
  }
  cl_fresh = 1;
}

/* 20009: reply-ISR side of the probe.  Bits 12..14 = index (0 = newest
 * interval), 0..11 = interval in Timer5 ticks (16 us, saturates 4095 = 65 ms);
 * 0x7FFF = no snapshot (fewer than 2 edges).  After the last one a new
 * snapshot is requested; until it is taken the old one is served again. */
static uint16_t cl_probe_read(uint8_t i)
{
  uint8_t k = cl_probe_i[i], n = cl_probe_n[i];
  uint16_t v;
  if (n == 0u) { cl_probe_req[i] = 1; return 0x7FFFu; }
  if (k >= n) k = 0;
  v = cl_probe[i][k];
  if (v > 4095u) v = 4095u;
  v = (uint16_t)(v | ((uint16_t)k << 12));
  if (++k >= n) { k = 0; cl_probe_req[i] = 1; }
  cl_probe_i[i] = k;
  return v;
}

/* 20009: run the controller on Timer1 ticks (20008: a pass longer than
 * 1 ms loses a tick, so the loop runs at 87..91 Hz with the tracks moving) or,
 * with CL_FLAGS bit 7, every 10.0 ms of Timer4 time (lost Timer1 ticks do not
 * slow it down; SC_DT_S then holds on average).  Called every main-loop pass. */
uint8_t closed_loop_schedule(uint8_t tick_due)
{
  uint16_t now, step;
  if (!(fwp_get(FWP_CL_FLAGS) & DA_FL_T4SCHED)) { cl_sched_init = 0; return tick_due; }
  now = IC_ticks16();
  if (!cl_sched_init) { cl_sched_init = 1; cl_sched_next = now; cl_sched_acc = 0; }
  if ((int16_t)(now - cl_sched_next) < 0) return 0;
  cl_sched_acc = (uint16_t)(cl_sched_acc + CL_T4_PER_SAMPLE_X1000);
  step = (uint16_t)(cl_sched_acc / 1000u);
  cl_sched_acc = (uint16_t)(cl_sched_acc % 1000u);
  cl_sched_next = (uint16_t)(cl_sched_next + step);
  /* more than two samples behind (a long block): resynchronise, no burst */
  if ((int16_t)(now - cl_sched_next) > 80) cl_sched_next = (uint16_t)(now + 40u);
  return 1;
}

/* 20009: battery-trip test hook (drive_aux.h) */
void closed_loop_hook_frame(uint8_t cmd, uint8_t val, int motors_neutral)
{
  da_hook_frame((da_hook_t *)&cl_hook, cmd, val, (uint8_t)(motors_neutral != 0));
}
void closed_loop_hook_tick_ms(void) { da_hook_tick_ms((da_hook_t *)&cl_hook); }
uint8_t closed_loop_hook_take(void) { return da_hook_take((da_hook_t *)&cl_hook); }
void closed_loop_note_oc_counter(int counter) { da_occ_note(&cl_occ, counter); }

/* 20009: drive PWM duty (0..1000 magnitude) limited by the thermal
 * cap; the cap is 1000 unless CL_FLAGS bit 4 is set and the board is hot */
int closed_loop_thermal_limit(int duty)
{
  int c = (int)cl_th.cap;
  if ((int)cl_bil.cap < c) c = (int)cl_bil.cap;   /* 20009: battery soft limit (1000 when off) */
  if ((int)cl_lv.cap < c) c = (int)cl_lv.cap;     /* 20009: low-voltage derate (1000 when off) */
  return duty > c ? c : duty;
}

int return_closed_loop_control_effort(unsigned char motor)
{
  return closed_loop_effort[motor];
}

void set_desired_velocities(int left, int right, int flipper)
{
  desired_velocity_left = left;
  desired_velocity_right = right;
  desired_velocity_flipper = flipper;
}

/* called by USBInput() every pass with its state (0..3) */
void closed_loop_set_mode(uint8_t state)
{
  uint8_t active = (state == CL_MODE_CLOSED_LOOP) || (state == CL_MODE_DECEL_AFTER_CL);
  if (active && !cl_active) {
    sc_reset(&cl_side[CL_LEFT], &cl_gains[CL_LEFT]);
    sc_reset(&cl_side[CL_RIGHT], &cl_gains[CL_RIGHT]);
    tel_sticky = 0;
    tel_dt_max = 0;
  }
  cl_active = active;
  cl_mode = state;
}

/* a controller output newer than the last one latched into TargetParameter */
uint8_t closed_loop_take_fresh(void)
{
  uint8_t f = cl_fresh;
  cl_fresh = 0;
  return f;
}

/* comms watchdog fired: stop without the setpoint decel ramp */
void closed_loop_comms_lost(void)
{
  cl_comms_lost = 1;
  cl_stop_now = 1;
}

void closed_loop_comms_ok(void)
{
  cl_comms_lost = 0;
}

int flipper_apply_min_effort(int effort)
{
  int m = (int)fwp_get(FWP_FLIPPER_MIN);
  if (m == 0 || effort == 0) return effort;
  if (effort > 0 && effort < m) return m;
  if (effort < 0 && effort > -m) return -m;
  return effort;
}

void closed_loop_note_voltage(unsigned int a, unsigned int b)
{
  uint16_t t = fwp_get(FWP_LOWV_WARN);
  cl_lowv = t != 0 && (a < t || b < t);
  cl_vbat[0] = (uint16_t)a;   /* 20009: voltage-compensated FF */
  cl_vbat[1] = (uint16_t)b;
}

uint16_t fw_capabilities(void)
{
  uint16_t c = FW_CAPABILITIES | CAP_EXT_CAPS;
  if (fwp_get(FWP_TACH_STALE_MS) != 250u) c &= ~CAP_TACH_TIMEOUT_250MS;
  return c;
}

/* 20005: device_robot_motor.c */
extern uint16_t boot_abnormal_resets;
extern uint16_t boot_last_trap;
extern volatile uint8_t boot_stage;                    /* 20006 */
uint16_t boot_rcon_register(void);

/* 20007: battery-side currents once per ms (same 4-sample means as the
 * BAT_OC_TRIP check): peaks for regs 239/241 */
void closed_loop_note_bat_current(unsigned int a, unsigned int b)
{
  sc_oclog_current(&oc_log, (uint16_t)(a > 0xFFFFu ? 0xFFFFu : a), (uint16_t)(b > 0xFFFFu ? 0xFFFFu : b));
  if (a > cl_bat_peak) cl_bat_peak = (uint16_t)a;   /* 20009: soft limit input */
  if (b > cl_bat_peak) cl_bat_peak = (uint16_t)b;
}

/* 20007: called once at the rising edge of the board's battery trip */
void closed_loop_note_bat_oc(unsigned int a, unsigned int b, uint16_t trip_level)
{
  sc_oclog_trip(&oc_log, (uint16_t)a, (uint16_t)b, trip_level, tel_count, cl_samples,
                Robot_Motor_TargetSpeedUSB[0], Robot_Motor_TargetSpeedUSB[1], cl_mode);
}

uint16_t i2c2_register(uint8_t reg, uint8_t *handled);   /* device_robot_motor_i2c.c */
uint16_t fan_boot_register(void);                         /* 20009: device_robot_motor.c */

/* reply builder for registers >= 100 (ADC ISR); 0x8000 = unsupported */
uint16_t closed_loop_register(uint8_t reg)
{
  uint8_t handled;
  uint16_t v;
  switch (reg) {
    case 100: return FW_CAPABILITIES2;
    case 148: return boot_rcon_register();             /* 20005 */
    case 150: return boot_abnormal_resets & 0x7FFFu;   /* 20005 */
    case 152: return boot_last_trap;                   /* 20005 */
    case 154: return boot_stage;                       /* 20006 */
    case 110: return cl_mode;
    case 112: return tel_faults;
    case 114: return tel_sticky;
    case 116: return (uint16_t)tel_sp[0];
    case 118: return (uint16_t)tel_sp[1];
    case 120: return (uint16_t)tel_meas[0];
    case 122: return (uint16_t)tel_meas[1];
    case 124: return (uint16_t)tel_u[0];
    case 126: return (uint16_t)tel_u[1];
    case 128: return (uint16_t)tel_i[0];
    case 130: return (uint16_t)tel_i[1];
    case 132: return tel_count;
    case 134: return tel_dt_max;
    case 136: return (uint16_t)tel_flip;
    /* 20007 */
    case 225: return oc_log.trips;
    case 227: return tel_oc_age;
    case 229: return oc_log.loop_at;
    case 231: return oc_log.bat[0];
    case 233: return oc_log.bat[1];
    case 235: return (uint16_t)oc_log.u[0];
    case 237: return (uint16_t)oc_log.u[1];
    case 239: return sc_oclog_peak_read(&oc_log, 0);
    case 241: return sc_oclog_peak_read(&oc_log, 1);
    case 243: return (uint16_t)(((uint16_t)(cl_oc.in_window > 127u ? 127u : cl_oc.in_window) << 8) | cl_oc.state);
    case 223: return oc_log.info;
    case 245: return CL_SPEED_TEL_SHIFT;
    case 247: return tel_est_used;                     /* 20008 */
    /* 20009: direction-filter and stick-slip diagnostics, all wrap.
     * 249/251 L/R: lo = DIRO changes (each blanks 5 edges), hi = one-edge
     * glitches forgiven (SC_FL_DIRGLITCH), 7 bit.  253: lo = break-away
     * kicks L, hi = kicks R (7 bit).  255: fan boot status (fan_boot_register). */
    case 249: return (uint16_t)(((IC_dir_glitches(kIC01) & 0x7Fu) << 8) | (IC_dir_changes(kIC01) & 0xFFu));
    case 251: return (uint16_t)(((IC_dir_glitches(kIC02) & 0x7Fu) << 8) | (IC_dir_changes(kIC02) & 0xFFu));
    case 253: return (uint16_t)(((cl_side[CL_RIGHT].kicks & 0x7Fu) << 8) | (cl_side[CL_LEFT].kicks & 0xFFu));
    /* 20009: no-progress REPORT, telemetry only (the controller keeps pushing).
     * bits 0..6 = left episodes since boot (saturate at 127), bit 7 = left not progressing under
     * high effort now; bits 8..14 / 15 = the same for the right side.  Never 0x8000 (bit 15
     * implies a right count >= 1).  Built from main-loop bytes in one expression; the reply
     * ISR may see a value one sample old. */
    case 161: return (uint16_t)(((uint16_t)(cl_side[CL_RIGHT].np ? 0x80u : 0u) | (cl_side[CL_RIGHT].np_cnt & 0x7Fu)) << 8)
                     | (uint16_t)((cl_side[CL_LEFT].np ? 0x80u : 0u) | (cl_side[CL_LEFT].np_cnt & 0x7Fu));
    case 255: return fan_boot_register();
    /* 20009: thermal derate, A3930 fault flags */
    case 133: return bh_thermal_register(&cl_th);
    case 135: return bh_ff_register(&cl_ff);
    case 137: return cl_ff.changes;
    case 139: return bh_thermal_temp_register(&cl_th);
    /* 20009 */
    case 141: return da_bil_register(&cl_bil, (uint8_t)((fwp_get(FWP_CL_FLAGS) & DA_FL_BAT_ILIM) != 0u));
    case 143: return cl_bil.engagements;
    case 145: return da_occ_read(&cl_occ);
    case 147: return da_hook_register((const da_hook_t *)&cl_hook);
    case 149: return da_vc_register(&cl_vc, (uint8_t)((fwp_get(FWP_CL_FLAGS) & DA_FL_VCOMP) != 0u));
    case 151: return cl_probe_read(0);
    case 153: return cl_probe_read(1);
    case 155: return ol_flip_zero_first & 0x7FFFu;
    case 157: {   /* 20009: hi byte = MAX6615 reg 0x1C (bits 8..13 = 0x1C D0..D5, 14 = read OK) */
      uint8_t r1c, ok1c = fan_boot_reg1c(&r1c);
      return (uint16_t)((tel_rate & 0x00FFu) | ((uint16_t)(r1c & 0x3Fu) << 8) | (ok1c ? 0x4000u : 0u));
    }
    /* 20009 */
    case 131: return bh_lowv_register(&cl_lv);
    case 159: return bh_fan_register(&cl_fan);
  }
  v = pb_diag_register(reg, &handled);   /* 20009: regs 109, 111..129 */
  if (handled) return v;
  v = i2c2_register(reg, &handled);
  if (handled) return v;
  v = fwp_register(reg, &handled);
  return handled ? v : 0x8000u;
}
