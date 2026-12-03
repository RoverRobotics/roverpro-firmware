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
  }
  IC_SetTimeout(kIC01, fwp_get(FWP_TACH_STALE_MS));
  IC_SetTimeout(kIC02, fwp_get(FWP_TACH_STALE_MS));
}

void closed_loop_control_init(void)
{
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

  now = IC_ticks16();
  if (cl_have_tick) {
    dt = (uint16_t)(now - cl_last_tick);
    if (dt > tel_dt_max) tel_dt_max = dt;
    cl_overrun = dt > CL_OVERRUN_T4;
  }
  cl_last_tick = now;
  cl_have_tick = 1;

  stop = !cl_active || OverCurrent || cl_stop_now;
  cl_stop_now = 0;
  faults = 0;

  for (i = 0; i < 2; i++) {
    /* sign convention of GetRPM()/regs 2,4: positive = forward = byte > 125 */
    if (i == CL_LEFT) {
      sign = MotorDirection(0) > 0 ? -1 : 1;
      ts = sc_tach(IC_period(kIC01), IC_since_edge_t4(kIC01), sign, &v);
    } else {
      sign = MotorDirection(1) > 0 ? 1 : -1;
      ts = sc_tach(IC_period(kIC02), IC_since_edge_t4(kIC02), sign, &v);
    }
    cur = ControlCurrent[i];
    if (cur < 0) cur = 0;
    if (cur > 0xFFFF) cur = 0xFFFF;
    sp_cmd = (float)((i == CL_LEFT ? desired_velocity_left : desired_velocity_right) / 8)
             * (float)fwp_get(FWP_SP_SCALE) * 0.1f;
    u = sc_step(&cl_side[i], &cl_gains[i], sp_cmd, v, ts, (uint16_t)cur, stop);
    closed_loop_effort[i] = sat16(u);

    tel_meas[i] = sat16(cl_side[i].meas);
    if (cl_active) {
      tel_sp[i] = sat16(cl_side[i].sp);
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
  tel_faults = faults;
  tel_sticky |= faults;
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
  }
  v = fwp_register(reg, &handled);
  return handled ? v : 0x8000u;
}
