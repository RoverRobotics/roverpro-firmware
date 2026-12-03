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

/* telemetry, 16-bit so the reply ISR reads each value atomically */
static volatile int16_t  tel_sp[2], tel_meas[2], tel_u[2], tel_i[2], tel_flip;
static volatile uint16_t tel_faults, tel_sticky, tel_count, tel_dt_max;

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
}

void closed_loop_control_init(void)
{
  sc_oc_init(&cl_oc, 0);   /* 20007: before closed_loop_apply_params() configures it */
  // F4: stale-tach timeout, now FWP_TACH_STALE_MS (default 250 -> 1000
  // Timer4 ticks @3.95 kHz = ~253 ms, as 20003).
  IC_Init(kIC01, M1_TACHO_RPN, fwp_get(FWP_TACH_STALE_MS));
  IC_Init(kIC02, M2_TACHO_RPN, fwp_get(FWP_TACH_STALE_MS));
  closed_loop_apply_params();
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
  if (cl_lowv) faults |= CL_FAULT_LOWV;
  if (cl_overrun) faults |= CL_FAULT_OVERRUN;
  if (fwp_status & FWP_S_FALLBACK) faults |= CL_FAULT_PARAM_FALLBACK;   /* 20005: incl. EE_FAIL, GUARD */
  if (cl_comms_lost) faults |= CL_FAULT_COMMS;
  if (cl_active) faults |= CL_FAULT_CL_ACTIVE;
  if (cl_oc.state == SC_OC_LATCHED) faults |= CL_FAULT_OC_LATCH;   /* 20007 */
  tel_faults = faults;
  tel_sticky |= faults;
  tel_est_used = (uint16_t)(((uint16_t)used[CL_RIGHT] << 8) | used[CL_LEFT]);   /* 20008 */
  tel_count = (tel_count + 1u) & 0x7FFFu;
  cl_fresh = 1;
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
}

/* 20007: called once at the rising edge of the board's battery trip */
void closed_loop_note_bat_oc(unsigned int a, unsigned int b, uint16_t trip_level)
{
  sc_oclog_trip(&oc_log, (uint16_t)a, (uint16_t)b, trip_level, tel_count, cl_samples,
                Robot_Motor_TargetSpeedUSB[0], Robot_Motor_TargetSpeedUSB[1], cl_mode);
}

uint16_t i2c2_register(uint8_t reg, uint8_t *handled);   /* device_robot_motor_i2c.c */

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
  }
  v = i2c2_register(reg, &handled);
  if (handled) return v;
  v = fwp_register(reg, &handled);
  return handled ? v : 0x8000u;
}
