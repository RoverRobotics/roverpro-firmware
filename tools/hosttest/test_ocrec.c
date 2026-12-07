/* 20007: battery-overcurrent trip counter, last-trip context and peak
 * registers: the firmware's 1 kHz battery check (extracted from
 * device_robot_motor.c by extract_bat.py) feeding the real sc_oclog_*()
 * functions of speed_ctrl.c, as device_robot_motor_loop.c wires them. */
#include <stdio.h>
#include "bat_stubs.h"
#include "speed_ctrl.h"

static int fails = 0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

int Cell_A_Current[SampleLength], Cell_B_Current[SampleLength];
int REG_PWR_A_CURRENT, REG_PWR_B_CURRENT, OverCurrent;
int BATVolCheckingTimerExpired, BATRecoveryTimerExpired, BATRecoveryTimerCount, BATRecoveryTimerEnabled;
static uint16_t trip_level = 512;
static int pwm_zero, protect;
uint16_t fwp_get(uint8_t id) { return id == FWP_BAT_OC_TRIP ? trip_level : 0; }
void PWM1Duty(int d) { if (d == 0) pwm_zero++; }
void PWM2Duty(int d) { (void)d; }
void PWM3Duty(int d) { (void)d; }
void ProtectHB(int ch) { (void)ch; protect++; }
void Cell_Ctrl(int ch, int st) { (void)ch; (void)st; }

/* as device_robot_motor_loop.c */
static volatile sc_oclog_t oc_log;
static uint16_t tel_count;     /* reg 132 */
static uint32_t cl_samples;
static int16_t effort[2] = {640, -320};
static uint8_t cl_mode = 2;
void closed_loop_note_bat_current(unsigned int a, unsigned int b) { sc_oclog_current(&oc_log, (uint16_t)a, (uint16_t)b); }
void closed_loop_note_bat_oc(unsigned int a, unsigned int b, uint16_t lvl)
{ sc_oclog_trip(&oc_log, (uint16_t)a, (uint16_t)b, lvl, tel_count, cl_samples, effort[0], effort[1], cl_mode); }

/* 2.0.9: the test-hook injection and the counter trace (trees without
 * them never call these, and the checks below are skipped) */
static int hook_calls, inject_now, occ_last = -1, occ_max;
uint8_t closed_loop_hook_take(void) { hook_calls++; if (inject_now) { inject_now = 0; return 1; } return 0; }
void closed_loop_note_oc_counter(int counter) { occ_last = counter; if (counter > occ_max) occ_max = counter; }

static int ms_now, trip_ms;
/* one ms: ADC ring at the given levels, the 1 kHz check, Timer1 timers */
static void ms(int a, int b)
{
  int k;
  for (k = 0; k < SampleLength; k++) { Cell_A_Current[k] = a; Cell_B_Current[k] = b; }
  if (BATRecoveryTimerEnabled && ++BATRecoveryTimerCount >= 100) { BATRecoveryTimerExpired = True; BATRecoveryTimerCount = 0; }
  BATVolCheckingTimerExpired = True;
  bat_check_block();
  ms_now++;
  if (ms_now % 10 == 0) { tel_count = (uint16_t)((tel_count + 1) & 0x7FFF); cl_samples++; }
}
static void run(int n, int a, int b) { while (n-- > 0) ms(a, b); }

int main(void)
{
  run(200, 60, 40);
  CHECK(oc_log.trips == 0 && !OverCurrent && sc_oclog_age(&oc_log, cl_samples) == 0x7FFF, "normal load: no trip, age reads 0x7FFF (none)");
  CHECK(sc_oclog_peak_read(&oc_log, 0) == 60 && sc_oclog_peak_read(&oc_log, 1) == 40, "peaks A/B = the 4-sample means (60 / 40)");
  run(10, 600, 100);                     /* 10 ms over: the firmware needs > 10 */
  CHECK(oc_log.trips == 0 && !OverCurrent, "10 ms over the trip level: no trip (firmware needs > 10 consecutive ms)");
  CHECK(sc_oclog_peak_read(&oc_log, 0) == 600, "but the peak register shows the 600 (a sub-trip spike is visible)");
  run(1, 60, 40);
  { int k; for (k = 0; k < 30; k++) { ms(600, 100); if (OverCurrent && !trip_ms) trip_ms = ms_now; } }
  CHECK(oc_log.trips == 1 && OverCurrent && pwm_zero > 0, "> 10 ms over: one trip, bridge off");
  CHECK(oc_log.bat[0] == 600 && oc_log.bat[1] == 100 && (oc_log.info & 0x300) == 0x100 && (oc_log.info & 0xFF) == 2 &&
        oc_log.u[0] == 640 && oc_log.u[1] == -320, "trip context: A 600 / B 100, side A flagged, drive mode 2, efforts 640 / -320");
  { uint16_t at = oc_log.loop_at; run(200, 600, 100);
    CHECK(oc_log.trips == 1 && oc_log.loop_at == at, "staying over the level: still one trip (edge counted, context kept)"); }
  run(150, 30, 30);
  CHECK(!OverCurrent, "below 2/3 for 100 ms: recovered (as before)");
  run(1000, 30, 30);
  { uint16_t age = sc_oclog_age(&oc_log, cl_samples);
    int want = (ms_now - trip_ms) / 100;
    printf("     %d ms after the trip edge reg 236 reads %u (0.1 s units)\n", ms_now - trip_ms, age);
    CHECK(age >= want - 1 && age <= want, "reg 236: time since the last trip in 0.1 s (10 ms resolution)"); }
  run(20, 100, 700);
  CHECK(oc_log.trips == 2 && (oc_log.info & 0x300) == 0x200 && oc_log.bat[1] == 700, "second trip on side B: count 2, side B flagged");
  CHECK(sc_oclog_peak_read(&oc_log, 1) == 700 && sc_oclog_peak_read(&oc_log, 1) == 700, "peak B 700 (two reads in the same ms: the clear acts on the next sample)");
  run(1, 30, 30);
  CHECK(sc_oclog_peak_read(&oc_log, 1) == 30, "next sample after a read starts the new peak");
  trip_level = 300; run(200, 30, 30); run(15, 350, 30);
  CHECK(oc_log.trips == 3, "lowered BAT_OC_TRIP (300): trips at 350 (protection only ever lowered)");
  { int k; for (k = 0; k < 40000; k++) { oc_log.trips = (uint16_t)(0x7FFE); }
    sc_oclog_trip(&oc_log, 1, 1, 512, 0, 0, 0, 0, 0); sc_oclog_trip(&oc_log, 1, 1, 512, 0, 0, 0, 0, 0);
    CHECK(oc_log.trips < 0x8000u, "trip counter is 15 bit (never reads as 0x8000 unsupported)"); }
  if (hook_calls) {   /* 2.0.9 */
    int k, trips0;
    trip_level = 512; OverCurrent = 0; run(300, 30, 30);
    CHECK(!OverCurrent && occ_last == 0, "2.0.9: counter trace reads 0 at normal load");
    /* the existing rule, documented: both packs above 2/3 (341) -> separate spikes add up */
    trips0 = oc_log.trips; occ_max = 0;
    for (k = 0; k < 5; k++) { run(2, 600, 400); run(5, 450, 400); }
    CHECK(oc_log.trips == trips0 && !OverCurrent && occ_last == 10 && occ_max == 10,
          "2.0.9: 5 separate 2 ms spikes with both packs > 341: no trip yet, reg 145 traces count 10 (spikes add up; the rule is unchanged)");
    run(1, 600, 400);
    CHECK(oc_log.trips == trips0 + 1 && OverCurrent,
          "2.0.9: the 11th ms over the level (not consecutive) trips -- 20008 behaviour kept: a consecutive rule would loosen the protection");
    run(150, 30, 30);
    { int prev = oc_log.trips; run(1, 600, 400);
      CHECK(oc_log.trips == prev && occ_last == 1, "2.0.9: after a ms below 2/3 the count restarts (1 ms over: count 1, no trip)"); }
    run(300, 30, 30);
    trips0 = oc_log.trips;
    inject_now = 1; run(1, 60, 40);
    CHECK(oc_log.trips == trips0 + 1 && OverCurrent && (oc_log.info & 0x300) == 0 && oc_log.bat[0] == 60,
          "2.0.9: an armed injection trips in the same ms through the normal path (context: currents 60 / 40, no side flagged = injected)");
    run(150, 30, 30);
    CHECK(!OverCurrent, "2.0.9: an injected trip recovers like a real one");
  }
  printf(fails ? "\n%d FAILURES\n" : "\nALL PASS\n", fails);
  return fails != 0;
}
