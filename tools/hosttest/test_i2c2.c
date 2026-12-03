/* 20007: native test of src/i2c2_jobs.c on a model of the PIC24 I2C2 master
 * with the MAX6615 fan controller (0x18) and the battery-A gauge (0x0B), and
 * the same model driven by the extracted 20006 I2C2Update() to show why it
 * stuck.  Model: i2c2_sim.c (operations complete at the next peripheral
 * step unless a device holds SCL; NACK; arbitration loss). */
#include <stdio.h>
#include <string.h>
#include "i2c2_jobs.h"
#include "i2c2_sim.h"
#include "old_i2c2_stubs.h"

static int fails = 0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

/* old-code globals */
TMP_3EL_16BI REG_MOTOR_TEMP, REG_MOTOR_TEMP_STATUS;
int16_t REG_ROBOT_REL_SOC_A;
int I2C2XmitReset, I2C2TimerExpired;
uint8_t Xbee_SIDE_FAN_SPEED, Xbee_SIDE_FAN_NEW;
int16_t Xbee_MOTOR_VELOCITY[3];

/* invariants checked every ms by run() */
static int below_profile_ms, t_change_ms, now_ms, max_poll_steps_seen;
static int last_temp_ok_ms[2], max_temp_gap[2];
static uint16_t last_done;

static void run(int ms, int passes_per_ms)
{
  int k, p;
  for (k = 0; k < ms; k++) {
    i2c2j_tick_ms(); now_ms++;
    for (p = 0; p < passes_per_ms; p++) { sim_step(); i2c2j_poll(); }
    /* the fan never below what the chip's own profile asks for (after the
     * firmware had 0.5 s to see a temperature change) */
    if (now_ms - t_change_ms > 500) {
      uint8_t want = sim_profile(sim_fan.t1) > sim_profile(sim_fan.t2) ? sim_profile(sim_fan.t1) : sim_profile(sim_fan.t2);
      if (sim_fan_applied() < want) below_profile_ms++;
    }
    /* a completed transaction of a temperature job: gap since the previous one */
    if (i2c2j.done != last_done) {
      last_done = i2c2j.done;
      if (i2c2j.job < 2 && i2c2j.cnt[i2c2j.job].valid) {
        p = i2c2j.job;
        if (now_ms - last_temp_ok_ms[p] > max_temp_gap[p]) max_temp_gap[p] = now_ms - last_temp_ok_ms[p];
        last_temp_ok_ms[p] = now_ms;
      }
    }
  }
}

static void fresh(void)
{
  sim_reset(); i2c2j_init(); sim_mark_boot_done();
  below_profile_ms = 0; t_change_ms = -1000; now_ms = 0; max_poll_steps_seen = 0;
  memset(last_temp_ok_ms, 0, sizeof last_temp_ok_ms); memset(max_temp_gap, 0, sizeof max_temp_gap); last_done = 0;
}
static void set_temps(int t1, int t2) { sim_fan.t1 = t1; sim_fan.t2 = t2; t_change_ms = now_ms; }

static int bit15_anywhere(void)
{
  uint8_t j;
  if (i2c2j_status() & 0x8000u) return 1;
  for (j = 0; j < I2C2J_JOBS; j++) if (i2c2j_job_counts(j) & 0x8000u) return 1;
  return (i2c2j_fan_status() & 0x8000u) || (i2c2j.done & 0x8000u);
}

int main(void)
{
  int k;

  /* --- 0. the 20006 routine on the same bus ------------------------------ */
  sim_reset(); sim_mark_boot_done();
  REG_MOTOR_TEMP.left = REG_MOTOR_TEMP.right = 255; REG_ROBOT_REL_SOC_A = 255;
  sim_fan.t1 = 45;   /* the chip would like 180 */
  I2C2TimerExpired = 0;
  for (k = 0; k < 5000; k++) {          /* 5 s, 4 passes per ms, 25 ms re-init as in the 20006 main loop */
    int p;
    if (k % 25 == 24) {
      if (I2C2TimerExpired) { memset(&I2C2CONbits, 0, sizeof I2C2CONbits); I2C2CONbits.I2CEN = 1; }   /* re_init_i2c2 */
      I2C2TimerExpired = 1; I2C2XmitReset = 1;
    }
    for (p = 0; p < 4; p++) { sim_step(); if (I2C2TimerExpired) I2C2Update(); }
  }
  printf("     20006 I2C2Update, 5 s: address bytes to 0x18 %d, to battery 0x0B %d; reads of 0x18 without a pointer %d; reg 20 %d, reg 22 %d, reg 34 %d\n",
         sim_txn_to[0x18], sim_txn_to[0x0B], sim_reads_ptrless, REG_MOTOR_TEMP.left, REG_MOTOR_TEMP.right, REG_ROBOT_REL_SOC_A);
  CHECK(sim_txn_to[0x0B] == 0 && REG_ROBOT_REL_SOC_A == 255 && REG_MOTOR_TEMP.right == 255,
        "20006 reproduced: battery A never addressed, reg 34 and reg 22 stay 255 (stuck at step 12)");
  CHECK(REG_MOTOR_TEMP.left == 0x66 && sim_reads_ptrless > 0,
        "20006 reproduced: reg 20 = 102 = 0x66, a pointer-less read of the chip (last pointer 0x13 = duty step)");
  CHECK(sim_fan.reg[0x11] == 0x3C && sim_fan.reg[0x0B] == 0, "20006 reproduced: no fan write ever reaches the chip (cmd 20 has no effect)");

  /* --- 1. healthy bus ------------------------------------------------------ */
  fresh(); set_temps(33, 31); sim_bat.soc = 87;
  run(2000, 4);
  printf("     healthy 2 s: done %u, temps %u/%u, duty %u, SOC A %u, chip mode %u\n", i2c2j.done, i2c2j.temp[0], i2c2j.temp[1], i2c2j.duty_now, i2c2j.bat_a_soc, i2c2j.chip_mode);
  CHECK(i2c2j.temp[0] == 33 && i2c2j.temp[1] == 31 && i2c2j.cnt[0].valid && i2c2j.cnt[1].valid, "both temperatures read with the register pointer set (0x00 / 0x01)");
  CHECK(i2c2j.bat_a_soc == 87 && i2c2j.bat_a_new, "battery A SOC read (SBS word 0x0D)");
  CHECK(i2c2j.cnt[I2C2J_JOB_FAN_DUTY].valid && i2c2j.duty_now == 0, "fan duty read (0x0D): 0 below 40 degC");
  { int t = 0, e = 0; for (k = 0; k < (int)I2C2J_JOBS; k++) { t += i2c2j.cnt[k].timeouts; e += i2c2j.cnt[k].errors; }
    CHECK(t == 0 && e == 0 && sim_recoveries == 0 && sim_reads_ptrless == 0, "no timeouts, errors, bus clears or pointer-less reads"); }
  CHECK(i2c2j.chip_mode == I2C2J_CHIP_AUTO && sim_fan_auto() && sim_fan.reg[0x0B] == 0, "no floor: chip kept in automatic mode, 0x0B never written");
  CHECK(max_temp_gap[0] <= 150 && max_temp_gap[1] <= 150, "each temperature refreshed at least every 150 ms");

  /* --- 2. battery A holds SCL low whenever it is addressed ---------------- */
  fresh(); sim_bat.stuck_when_addressed = 1;
  run(1000, 4); set_temps(44, 30); run(4000, 4);
  printf("     battery stuck: timeouts T1 %u T2 %u duty %u bat %u fan %u, bus clears %d, done %u, temp gap %d/%d ms\n",
         i2c2j.cnt[0].timeouts, i2c2j.cnt[1].timeouts, i2c2j.cnt[2].timeouts, i2c2j.cnt[3].timeouts, i2c2j.cnt[4].timeouts,
         sim_recoveries, i2c2j.done, max_temp_gap[0], max_temp_gap[1]);
  CHECK(i2c2j.cnt[I2C2J_JOB_BAT_A].timeouts >= 30 && i2c2j.cnt[0].timeouts == 0 && i2c2j.cnt[1].timeouts == 0 && i2c2j.cnt[2].timeouts == 0,
        "stuck battery: only its own job times out (counted), bus cleared each time");
  CHECK(i2c2j.temp[0] == 44 && max_temp_gap[0] <= 200 && max_temp_gap[1] <= 200, "stuck battery: temperatures keep updating (<= 200 ms apart)");
  CHECK(!i2c2j.cnt[I2C2J_JOB_BAT_A].valid && i2c2j.bat_a_soc == 0, "stuck battery: no SOC value invented");
  { uint16_t st = i2c2j_job_counts(I2C2J_JOB_BAT_A); CHECK((st >> 8) == i2c2j.cnt[I2C2J_JOB_BAT_A].timeouts, "reg 220 hi byte = battery timeouts"); }
  sim_bat.stuck_when_addressed = 0; run(500, 4);
  CHECK(i2c2j.cnt[I2C2J_JOB_BAT_A].valid && i2c2j.bat_a_soc == 92, "battery released: next read succeeds");

  /* --- 3. fan chip missing (NACK) ----------------------------------------- */
  fresh(); sim_fan.present = 0; run(2000, 4);
  printf("     fan chip NACKs: errors T1 %u T2 %u duty %u fan %u, SOC %u\n", i2c2j.cnt[0].errors, i2c2j.cnt[1].errors, i2c2j.cnt[2].errors, i2c2j.cnt[4].errors, i2c2j.bat_a_soc);
  CHECK(i2c2j.cnt[0].errors > 5 && i2c2j.cnt[2].errors > 5 && i2c2j.cnt[0].timeouts == 0 && i2c2j.bat_a_soc == 92,
        "fan chip absent: NACK counted per job, no timeout, battery still read");
  CHECK(!i2c2j.cnt[0].valid && !i2c2j.cnt[1].valid, "fan chip absent: temperatures marked invalid (regs 20/22/226/228 -> 255)");

  /* --- 4. whole bus stuck for good ---------------------------------------- */
  fresh(); sim_bus_stuck = 1; sim_bus_stuck_permanent = 1;
  run(20000, 4);
  { int t = 0; for (k = 0; k < (int)I2C2J_JOBS; k++) t += i2c2j.cnt[k].timeouts;
    printf("     bus stuck 20 s: timeouts %d (per job saturating at 127), bus clears %d\n", t, sim_recoveries);
    CHECK(t >= 4 * 127 && i2c2j.cnt[0].timeouts == 127, "bus stuck: every job times out and moves on; counters saturate at 127"); }
  CHECK(!bit15_anywhere(), "no diagnostic register ever sets bit 15 (0x8000 = unsupported)");
  sim_bus_stuck_permanent = 0; sim_bus_stuck = 0; run(1000, 4);
  CHECK(i2c2j.cnt[0].valid && i2c2j.cnt[3].valid, "bus back: jobs succeed again without a reset");

  /* --- 5. arbitration loss (battery acting as SMBus master) --------------- */
  fresh(); for (k = 0; k < 20; k++) { sim_collision_once = 1; run(60, 4); }
  run(500, 4);
  { int e = 0; for (k = 0; k < (int)I2C2J_JOBS; k++) e += i2c2j.cnt[k].errors;
    CHECK(e >= 15 && i2c2j.cnt[0].valid && i2c2j.cnt[3].valid, "bus collisions: counted as errors, next jobs succeed"); }

  /* --- 6. fan floor: only ever raises ------------------------------------- */
  for (k = 0; k < 2; k++) {
    fresh(); sim_fan.auto_ignores_0b = k;   /* both possible chip behaviours for 0x0B writes in automatic mode */
    set_temps(45, 30); run(1000, 4);
    CHECK(sim_fan_auto() && i2c2j.duty_auto == 180, "45 degC, no floor: chip automatic at 180 (75 %)");
    i2c2j_set_fan_floor(60); run(1000, 4);
    printf("     floor 60 at 45 degC (0x0B in auto %s): chip %s, duty %u\n", k ? "ignored" : "stored", sim_fan_auto() ? "auto" : "manual", sim_fan_applied());
    CHECK(!sim_fan_auto() && sim_fan_applied() == 180, "floor 60 below the profile's 180: manual at 180, not 60");
    i2c2j_set_fan_floor(240); run(500, 4);
    CHECK(sim_fan_applied() == 240, "floor 240 (cmd 20 test override): fan at 240");
    i2c2j_set_fan_floor(100); set_temps(46, 52); run(1000, 4);
    CHECK(sim_fan_applied() == 240, "floor 100, second input heats to 52 degC: duty follows the profile to 240 (higher input wins)");
    set_temps(30, 30); run(1500, 4);
    CHECK(sim_fan_applied() >= 180, "cooled while floored: never below the last automatic duty seen (180)");
    i2c2j_set_fan_floor(0); run(500, 4);
    CHECK(sim_fan_auto() && sim_fan.reg[0x11] == 0x3C && sim_fan_applied() == 0, "floor released: automatic mode back (0x11 = 0x3C), profile in charge");
    printf("     ms below the profile: %d (0x0B in auto %s)\n", below_profile_ms, k ? "ignored" : "stored");
    if (k == 0) CHECK(below_profile_ms == 0, "never below the chip's profile");
    else CHECK(below_profile_ms <= 4, "chip ignoring 0x0B in auto: below the profile only for the one transaction after the mode switch (model: <= 4 ms at 4 polls/ms; hardware ~0.5 ms)");
    CHECK(sim_fan.writes_0b_zero == 0, "0 never written to 0x0B at run time");
  }
  /* 20007: profile parameters (ids 29/30) re-program the chip */
  fresh(); set_temps(38, 30); run(1000, 4);
  CHECK(sim_fan_applied() == 0 && sim_fan.reg[0x0F] == 40, "default profile: 38 degC is below the 40 degC start, fan off");
  i2c2j_set_profile(35, 45); run(1000, 4);
  printf("     profile 35 -> 45 degC: chip 0x0F %u 0x10 %u 0x13 0x%02X, duty at 38 degC %u\n", sim_fan.reg[0x0F], sim_fan.reg[0x10], sim_fan.reg[0x13], sim_fan_applied());
  CHECK(sim_fan.reg[0x0F] == 35 && sim_fan.reg[0x10] == 35 && sim_fan.reg[0x13] == 0x66 && sim_fan_auto() && sim_fan_applied() == 156,
        "profile 35 -> 45: start regs 35, step 6, automatic duty at 38 degC = 156");
  i2c2j_set_fan_floor(130); run(1000, 4);
  CHECK(!sim_fan_auto() && sim_fan_applied() == 156, "floor 130 with the new profile: manual at the profile's 156");
  i2c2j_set_fan_floor(0); i2c2j_set_profile(40, 41); run(1000, 4);
  CHECK(sim_fan.reg[0x0F] == 40 && sim_fan.reg[0x13] == 0xFF && i2c2j_profile_duty(44) == 240 && i2c2j_profile_duty(42) == 180,
        "full < start + 4 is widened to start + 4 (step 15 fits the 4-bit field)");
  CHECK(below_profile_ms == 0 && sim_fan.writes_0b_zero == 0, "profile changes: never below the chip's profile, no 0 written");

  /* temperatures unreadable while a floor is wanted: full duty */
  fresh(); set_temps(30, 30); run(500, 4);
  sim_fan.t1 = 200; sim_fan.t2 = 200;  /* implausible readings */
  i2c2j_set_fan_floor(50); run(1000, 4);
  CHECK(sim_fan_applied() == 240, "floor wanted, no plausible temperature: full duty (fail high)");
  /* bus loss during an override: the mode is re-asserted after recovery */
  fresh(); set_temps(42, 30); run(500, 4); i2c2j_set_fan_floor(200); run(500, 4);
  sim_bus_stuck = 1; run(300, 4); sim_bus_stuck = 0; run(1000, 4);
  CHECK(!sim_fan_auto() && sim_fan_applied() == 200, "override survives a bus clear: manual mode and duty written again");
  i2c2j_set_fan_floor(0); run(1000, 4);
  CHECK(sim_fan_auto(), "and automatic mode comes back after release");

  /* --- 7. cost: pass count does not matter --------------------------------- */
  fresh(); set_temps(41, 30); run(2000, 1);
  CHECK(i2c2j.temp[0] == 41 && i2c2j.cnt[3].valid, "one poll per ms (slow main loop) still completes every job");
  fresh(); set_temps(41, 30); run(2000, 40);
  CHECK(i2c2j.temp[0] == 41 && i2c2j.cnt[3].valid, "40 polls per ms (fast main loop) as well");

  printf(fails ? "\n%d FAILURES\n" : "\nALL PASS\n", fails);
  return fails != 0;
}
