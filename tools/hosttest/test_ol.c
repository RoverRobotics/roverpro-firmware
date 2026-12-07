/* 20007: native test of the motor-current registers (regs 10/12 =
 * ControlCurrent) and of the time-based open-loop ramp, on code extracted
 * from device_robot_motor.c (extract_ol.py).
 *   -DTREE_20006: the 20006 source, to show the stale-current bug
 *   -DTREE_20007: the 20007 source */
#include <stdio.h>
#include <math.h>
#include "ol_stubs.h"

static int fails = 0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

long MotorCurrentAD[3][SampleLength], RealTimeCurrent[3], Current4Control[3][8], ControlCurrent[3], TotalCurrent;
int Current4ControlPointer[3], CurrentFBTimerExpired, CurrentFBTimerEnabled = 1, OverCurrent;
uint8_t control_current_div;
int16_t Xbee_MOTOR_VELOCITY[3], Robot_Motor_TargetSpeedUSB[3];
volatile uint16_t ol_ramp_ms;
int state, REG_MOTOR_SLOW_SPEED, Xbee_Low_Speed_mode;
static uint16_t ramp_param = 660;
static uint16_t flip_param = 248;
uint16_t ol_flip_zero_first;
uint16_t fwp_get(uint8_t id) { return id == FWP_OL_RAMP ? ramp_param : id == FWP_FLIP_RAMP ? flip_param : 0; }
int flipper_apply_min_effort(int e) { return e; }

/* one ms of the main loop's current path: ADC ISR fills the 4-sample ring
 * (it runs at ~6 kHz), the 1 kHz CurrentFB block runs, and while a motor is
 * driven UpdateSpeed() also calls GetControlCurrent every 5 ms */
static void current_ms(int ms_index, long adc, int running)
{
  int c, k;
  for (c = 0; c < 3; c++) for (k = 0; k < SampleLength; k++) MotorCurrentAD[c][k] = adc;
  CurrentFBTimerExpired = 1;
  current_fb_block();
  if (running && ms_index % 5 == 0) for (c = 0; c < 3; c++) GetControlCurrent(c);
}

#ifdef TREE_20007
/* pass_us: main-loop pass time; jitter: alternate short/long passes */
static double ramp_time_to(int target, double pass_us, int jitter, int channel)
{
  double t_us = 0, next_tick = 1000;
  int passes = 0;
  state = HIGH_SPEED; OverCurrent = 0;
  Xbee_MOTOR_VELOCITY[0] = Xbee_MOTOR_VELOCITY[1] = Xbee_MOTOR_VELOCITY[2] = 0;
  high_speed_case();                                /* output 0, ramp state reset */
  Xbee_MOTOR_VELOCITY[channel] = (int16_t)target;
  while (t_us < 10e6) {
    double p = jitter ? ((passes & 1) ? pass_us * 1.8 : pass_us * 0.2) : pass_us;
    t_us += p; passes++;
    while (t_us >= next_tick) { ol_ramp_ms++; next_tick += 1000; }
    high_speed_case();
    if (Robot_Motor_TargetSpeedUSB[channel] >= target) return t_us / 1e6;
  }
  return -1;
}
#endif

int main(void)
{
  int ms;

  /* --- motor current registers after a stop ------------------------------ */
  for (ms = 0; ms < 500; ms++) current_ms(ms, 154, 1);      /* driving: 154 raw (bench +125 stop value) */
  CHECK(ControlCurrent[0] == 154, "driving: ControlCurrent follows the ADC (154)");
  { int t_settle = -1;
    for (ms = 0; ms < 300; ms++) { current_ms(ms, 14, 0); if (t_settle < 0 && ControlCurrent[0] == 14) t_settle = ms + 1; }
    printf("     after the stop (ADC 154 -> 14 raw, the standstill offset): ControlCurrent %ld, settled after %d ms\n", ControlCurrent[0], t_settle);
#ifdef TREE_20006
    CHECK(ControlCurrent[0] == 154 && t_settle < 0, "20006 reproduced: regs 10/12 hold the last driving value after a stop");
#else
    CHECK(t_settle > 0 && t_settle <= 12, "20007: regs 10/12 follow the ADC within 12 ms after a stop (8 ms mean, refreshed every 4 ms)");
    /* consistent rate: a step while driving shows the same 8 ms response */
    for (ms = 0; ms < 100; ms++) current_ms(ms, 14, 1);
    { int t2 = -1; for (ms = 0; ms < 50; ms++) { current_ms(ms, 300, 1); if (t2 < 0 && ControlCurrent[0] == 300) t2 = ms + 1; }
      CHECK(t2 > 0 && t2 <= 12, "20007: same <= 12 ms response while driving"); }
#endif
  }

#ifdef TREE_20007
  /* --- time-based open-loop ramp ----------------------------------------- */
  { double pts[4] = {100, 250, 600, 1000}; int i;
    double t_ref = 1000.0 / 660.0;
    for (i = 0; i < 4; i++) {
      double t = ramp_time_to(1000, pts[i], 0, 0);
      double t_old = 1000.0 * 6 * pts[i] / 1e6;        /* 20006: 1 duty per 6 passes */
      printf("     0 -> 1000 duty, pass %4.0f us: %.3f s (20006 pass-counted: %.3f s)\n", pts[i], t, t_old);
      CHECK(fabs(t - t_ref) < 0.01, "ramp time independent of the main-loop pass time (1000/660 s)");
    }
    CHECK(fabs(ramp_time_to(1000, 250, 1, 0) - t_ref) < 0.01, "jittery passes (0.05 / 0.45 ms): same ramp time");
    CHECK(fabs(1000.0 * 6 * 250 / 1e6 - t_ref) < 0.03, "default 660 duty/s = the 20006 ramp at 0.25 ms per pass (bench: 0 -> 981 in 1.49 s)");
    { double tf = ramp_time_to(1000, 250, 0, 2);
      printf("     flipper 0 -> 1000: %.2f s (20006 at 0.25 ms/pass: %.2f s)\n", tf, 1000.0 * 16 * 250 / 1e6);
      CHECK(fabs(tf - 1000.0 / 248.0) < 0.02, "flipper ramp 248 duty/s (the old 6/16 ratio)"); }
    ramp_param = 2000;
    CHECK(fabs(ramp_time_to(1000, 250, 0, 0) - 0.5) < 0.01, "OL_RAMP 2000 duty/s: 0.5 s");
    ramp_param = 660;
    ramp_time_to(500, 250, 0, 0);
    Xbee_MOTOR_VELOCITY[0] = 0; high_speed_case();
    CHECK(Robot_Motor_TargetSpeedUSB[0] == 0, "zero command: output 0 on the same pass (as before)");
    ramp_time_to(500, 250, 0, 0);
    OverCurrent = 1; high_speed_case(); OverCurrent = 0;
    CHECK(Robot_Motor_TargetSpeedUSB[0] == 0, "battery overcurrent: ramp output 0 (as before)");
    /* a stalled loop (e.g. a DEE save) does not turn into one big step */
    ramp_time_to(100, 250, 0, 0); Xbee_MOTOR_VELOCITY[0] = 1000;
    ol_ramp_ms += 400; high_speed_case();
    printf("     after a 400 ms stall: output %d (max one 50 ms step: %d)\n", Robot_Motor_TargetSpeedUSB[0], 100 + 33);
    CHECK(Robot_Motor_TargetSpeedUSB[0] <= 100 + 33, "stall: at most 50 ms worth of ramp in one pass");
  }
  /* --- 2.0.9: flipper reversal goes to 0 first; FLIP_RAMP parameter --- */
  { int k, during_old = 0;
    uint16_t z0;
    ramp_time_to(500, 250, 0, 2);                         /* flipper at +500 */
    z0 = ol_flip_zero_first;
    Xbee_MOTOR_VELOCITY[2] = -500;
    for (k = 0; k < 40; k++) {                            /* 40 ms of 1 ms ticks */
      ol_ramp_ms++; high_speed_case();
      if (Robot_Motor_TargetSpeedUSB[2] > 0) during_old++;
    }
    if (ol_flip_zero_first != z0) {                       /* the tree has the 2.0.9 change */
      CHECK(during_old == 0 && Robot_Motor_TargetSpeedUSB[2] < 0 && Robot_Motor_TargetSpeedUSB[2] >= -12 && ol_flip_zero_first == z0 + 1,
            "2.0.9: flipper +500 -> -500: no pass pushes the old way, output at 0 then ramping (-10 after 40 ms at 248/s), counted (reg 155)");
      flip_param = 1000;
      { double tf = ramp_time_to(1000, 250, 0, 2);
        CHECK(fabs(tf - 1.0) < 0.02, "2.0.9: FLIP_RAMP 1000 duty/s: flipper 0 -> 1000 in 1.0 s"); }
      flip_param = 248;
      ramp_time_to(500, 250, 0, 0);                       /* the drive keeps ramping through 0 (unchanged) */
      Xbee_MOTOR_VELOCITY[0] = -500; ol_ramp_ms++; high_speed_case();
      CHECK(Robot_Motor_TargetSpeedUSB[0] > 0, "2.0.9: drive sides unchanged (reversal still ramps down through 0)");
    } else {
      printf("     (tree without the 2.0.9 flipper change: %d passes pushed the old way)\n", during_old);
    }
  }
#endif

  printf(fails ? "\n%d FAILURES\n" : "\nALL PASS\n", fails);
  return fails != 0;
}
