/* 2.0.9: native tests of
 *   - src/i2c2_jobs.c bus health: bus clear after N failures in a row or a
 *     collision at START, START only with both lines high, battery A Read
 *     Word with repeated START and the automatic fall-back to STOP + START,
 *     15-bit totals, fan-chip-lost flag (reg 103);
 *   - src/i2c_boot.c bounded boot-time block reads (handle_power_bus battery
 *     name) on the same bus model, incl. a stuck bus, a held SDA, a
 *     collision, a not-ready gauge, and the reg 109 / 111..129 layout;
 *   - src/board_health.c thermal derate, fan motion-floor gate, A3930
 *     fault-flag monitor.
 * Model: i2c2_sim.c. */
#include <stdio.h>
#include <string.h>
#include "i2c2_jobs.h"
#include "i2c2_sim.h"
#include "i2c_boot.h"
#include "board_health.h"

static int fails = 0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

/* ---------------- job engine ---------------- */
static void run(int ms)
{
  int k, p;
  for (k = 0; k < ms; k++) {
    i2c2j_tick_ms();
    for (p = 0; p < 4; p++) { sim_step(); i2c2j_poll(); }
  }
}
static void fresh(void) { sim_reset(); i2c2j_init(); sim_mark_boot_done(); }

static void engine_tests(void)
{
  uint16_t e0, r0;

  printf("== I2C2 job engine bus health\n");
  fresh(); run(2000);
  CHECK(i2c2j.cnt[I2C2J_JOB_BAT_A].valid && i2c2j.bat_a_soc == 92 && sim_restarts > 0 &&
        i2c2j.bat_method == I2C2J_BAT_RS && (i2c2j_bus_status() & 0x0100u),
        "battery A Read Word with a repeated START by default (SMBus), SOC read, reg 103 bit 8");
  CHECK(i2c2j.err_total == 0 && i2c2j.to_total == 0 && i2c2j.recoveries == 0 && (i2c2j_bus_status() & 0x03u) == 0x03u,
        "healthy bus: no errors, no clears, both lines high in reg 103");

  fresh(); sim_bat.needs_rs = 1; run(3000);
  CHECK(i2c2j.cnt[I2C2J_JOB_BAT_A].valid && i2c2j.cnt[I2C2J_JOB_BAT_A].errors == 0,
        "gauge that loses its command on a STOP: reads fine with the repeated START");

  fresh(); sim_bat.refuses_rs = 1; run(8000);
  CHECK(i2c2j.bat_method == I2C2J_BAT_STOPSTART && i2c2j.bat_switches == 1 && i2c2j.cnt[I2C2J_JOB_BAT_A].valid &&
        !(i2c2j_bus_status() & 0x0100u) && ((i2c2j_bus_status() >> 11) & 0x0Fu) == 1u,
        "gauge that refuses a repeated START: after 8 failures in a row the engine switches to STOP + START and reads it");
  CHECK(i2c2j.cnt[I2C2J_JOB_TEMP1].valid && i2c2j.cnt[I2C2J_JOB_TEMP2].valid && i2c2j.clears_consec == 0,
        "  the fan chip kept answering meanwhile; battery A alone never triggered a bus clear");

  fresh(); sim_bat.present = 0; run(5000);
  CHECK(i2c2j.clears_consec == 0 && i2c2j.cnt[I2C2J_JOB_BAT_A].errors > 0 && i2c2j.cnt[I2C2J_JOB_TEMP1].valid,
        "battery A absent (NACK) while the fan chip answers: counted, no bus clear");

  fresh(); sim_bat.present = 0; sim_fan.present = 0; run(3000);
  CHECK(i2c2j.clears_consec >= 20 && i2c2j.recoveries == i2c2j.clears_consec && i2c2j.err_total > 80,
        "nothing answers: a bus clear after every 4 failed jobs in a row; 15-bit error total counts");
  sim_fan.present = 1; sim_bat.present = 1; r0 = i2c2j.clears_consec; run(1000);
  CHECK(i2c2j.cnt[I2C2J_JOB_TEMP1].valid && i2c2j.cnt[I2C2J_JOB_BAT_A].valid && i2c2j.clears_consec == r0 && i2c2j.consec_fail == 0,
        "  devices back: jobs succeed, no more clears, the run counter resets");

  fresh(); run(500); sim_collision_once = 1; r0 = i2c2j.recoveries; run(500);
  CHECK(i2c2j.clears_coll == 1 && i2c2j.recoveries == r0 + 1u && i2c2j.cnt[I2C2J_JOB_TEMP1].valid,
        "collision at START: the bus is cleared once after the abort, jobs carry on");

  fresh(); run(500); sim_sda_low = 1; r0 = i2c2j.recoveries; run(200);
  CHECK(i2c2j.recoveries > r0 && sim_sda_low == 0 && (i2c2j.clears_coll + i2c2j.to_total) > 0,
        "SDA held low mid-run: the next START collides (or times out) and the bus is cleared (9 clocks free it)");
  run(500);
  CHECK(i2c2j.cnt[I2C2J_JOB_TEMP1].valid && i2c2j.cnt[I2C2J_JOB_FAN_DUTY].valid, "  and the jobs run again");
  /* START hold-off: SDA goes low while the engine is idle between jobs */
  fresh(); run(500);
  while (i2c2j.running) { sim_step(); i2c2j_poll(); }
  sim_sda_low = 1; e0 = i2c2j.to_total; r0 = (uint16_t)sim_txn_to[0x18] + (uint16_t)sim_txn_to[0x0B]; run(60);
  CHECK(i2c2j.lines_low_seen && (i2c2j_bus_status() & 0x0400u) && i2c2j.to_total == e0 + 1u && sim_sda_low == 0 &&
        i2c2j.clears_coll == 0, "SDA low while idle: no START issued, the 25 ms step timeout clears the bus, reg 103 bit 10");
  run(500);
  CHECK(i2c2j.cnt[I2C2J_JOB_TEMP1].valid && (uint16_t)(sim_txn_to[0x18] + sim_txn_to[0x0B]) > r0, "  and the jobs run again");

  fresh(); run(500); sim_sda_low = 1; sim_sda_low_permanent = 1; run(3000);
  CHECK((i2c2j_bus_status() & 0x0004u) && !(i2c2j_bus_status() & 0x0001u) && i2c2j.recoveries > 50,
        "SDA stuck for good: every clear reports SDA still low (reg 103 bit 2), the engine keeps going (bounded)");
  run(3000);
  CHECK(i2c2j_fan_lost() && (i2c2j_bus_status() & 0x0200u), "  no fan-chip success for 5 s: fan-lost flag (reg 103 bit 9)");
  sim_sda_low_permanent = 0; sim_sda_low = 0; run(500);
  CHECK(!i2c2j_fan_lost() && i2c2j.cnt[I2C2J_JOB_TEMP1].valid, "  bus free again: fan chip reached, flag clears");

  fresh(); sim_fan.present = 0; run(4900);
  CHECK(!i2c2j_fan_lost(), "fan-lost flag not before 5 s");
  run(200);
  CHECK(i2c2j_fan_lost(), "fan chip absent since boot: fan-lost after 5 s");
  fresh(); sim_fan.present = 0; run(70000);
  CHECK(i2c2j_fan_lost(), "fan-lost holds past the 16-bit ms wrap (70 s)");

  fresh(); i2c2j.err_total = 0x7FFF; sim_bat.present = 0; run(200);
  CHECK(i2c2j.err_total < 0x7FFF && !(i2c2j.err_total & 0x8000u), "15-bit totals wrap without bit 15 (never reads as 0x8000)");
}

/* ---------------- bounded boot reads ---------------- */
static long polls;
static void sim_poll(void) { polls++; sim_step(); }
static const ib_bus_t simbus = {
  i2c2_hal_idle, i2c2_hal_sen_busy, i2c2_hal_rsen_busy, i2c2_hal_pen_busy, i2c2_hal_rcen_busy,
  i2c2_hal_acken_busy, i2c2_hal_tx_busy, i2c2_hal_nack, i2c2_hal_collision, i2c2_hal_start,
  i2c2_hal_restart, i2c2_hal_stop, i2c2_hal_tx, i2c2_hal_rcen, i2c2_hal_rx, i2c2_hal_ack,
  i2c2_hal_recover, i2c2_hal_lines, sim_poll
};
/* old layout: characters from out[0] */
static int name_is(const uint8_t *raw, const char *n) { return memcmp(raw + 1, n, strlen(n)) == 0; }

static void boot_read_tests(void)
{
  uint8_t raw[10];
  uint8_t r, k, ok_round;
  long max_polls;
  printf("== bounded boot-time battery name read\n");

  sim_reset(); polls = 0;
  r = ib_read_block(&simbus, 0x0B, 0x21, 10, raw);
  CHECK(r == IB_OK && raw[0] == 10 && name_is(raw, "BT-70791C") && sim_restarts == 1 && polls < 200,
        "healthy gauge: length byte + 'BT-70791C' (what handle_power_bus compares), repeated START, quick");

  sim_reset(); sim_bat.present = 0; polls = 0;
  r = ib_read_block(&simbus, 0x0B, 0x21, 10, raw);
  CHECK(r == IB_NACK && raw[1] == 'e' && polls < 200, "gauge absent: NACK reported, filler 'e' (as readI2Cx_Block), bus released");

  sim_reset(); sim_bat.stuck_when_addressed = 1; polls = 0;
  r = ib_read_block(&simbus, 0x0B, 0x21, 10, raw);
  max_polls = polls;
  CHECK(r == IB_TIMEOUT && sim_recoveries == 1 && sim_bus_stuck == 0 && max_polls <= (long)IB_PHASE_POLLS + 100,
        "gauge holds SCL after its address: one phase times out (bounded), bus cleared");
  sim_bat.stuck_when_addressed = 0; polls = 0;
  r = ib_read_block(&simbus, 0x0B, 0x21, 10, raw);
  CHECK(r == IB_OK && name_is(raw, "BT-70791C"), "  next read after the clear succeeds");

  sim_reset(); sim_bus_stuck = 1; sim_bus_stuck_permanent = 1; polls = 0;
  r = ib_read_block(&simbus, 0x0B, 0x21, 10, raw);
  CHECK(r == IB_LINES && polls <= (long)IB_PHASE_POLLS + 10, "SCL stuck for good before START: IB_LINES after one bounded wait, no hang");

  sim_reset(); sim_sda_low = 1; polls = 0;
  r = ib_read_block(&simbus, 0x0B, 0x21, 10, raw);
  CHECK(r == IB_LINES && sim_sda_low == 0, "SDA held low: no START issued, bus cleared (9 clocks)");
  r = ib_read_block(&simbus, 0x0B, 0x21, 10, raw);
  CHECK(r == IB_OK, "  next read succeeds");

  sim_reset(); sim_collision_once = 1;
  r = ib_read_block(&simbus, 0x0B, 0x21, 10, raw);
  CHECK(r == IB_COLL && sim_recoveries == 1, "collision at START: IB_COLL, bus cleared");

  /* handle_power_bus: 3 rounds, a failed bus cleared before the next */
  sim_reset(); sim_bat.nack_next = 2; ok_round = 0;
  for (k = 1; k <= 3 && !ok_round; k++) {
    r = ib_read_block(&simbus, 0x0B, 0x21, 10, raw);
    if (r == IB_OK && name_is(raw, "BT-70791C")) ok_round = k; else (void)i2c2_hal_recover();
  }
  CHECK(ok_round == 3, "gauge not ready for 2 rounds: recognised in round 3 (the 3-round loop, no unknown-battery path)");

  /* reg layout */
  memset(&pb_diag, 0, sizeof pb_diag);
  pb_diag.path = PB_PATH_BT70791C; pb_diag.matched = 1; pb_diag.tries = 2; pb_diag.st[0] = IB_OK; pb_diag.st[1] = IB_NACK;
  { const char *n = "\x0A" "BT-70791CK"; memcpy(pb_diag.raw[0], n, 10); }
  { uint8_t h; uint16_t v109 = pb_diag_register(109, &h), v111 = pb_diag_register(111, &h), v119 = pb_diag_register(119, &h), v121;
    v121 = pb_diag_register(121, &h);
    CHECK(v109 == (uint16_t)(5u | (1u << 4) | (2u << 6) | (0u << 8) | (1u << 12)) && v111 == (uint16_t)(0x0Au | ('B' << 8)) &&
          v119 == (uint16_t)('1' | ('C' << 8)) && v121 == 0 && h,
          "reg 109 = path 5 (BT-70791C) | matched A | 2 rounds | status A OK, B NACK; regs 111..119 = raw bytes A, 121.. = B");
    (void)pb_diag_register(131, &h);
    CHECK(!h && pb_diag_register(110, &h) == 0x8000u && !h, "regs outside 109, odd 111..129 not handled here");
  }
}

/* ---------------- board health ---------------- */
static uint16_t th_run(bh_thermal_t *t, int ms, uint8_t en, uint8_t have, uint8_t hot)
{
  int k; uint16_t c = t->cap;
  for (k = 0; k < ms; k += 10) c = bh_thermal_step(t, en, have, hot, 10);
  return c;
}

static void health_tests(void)
{
  bh_thermal_t t; bh_ff_t f; uint8_t q;
  printf("== thermal derate\n");
  bh_thermal_init(&t);
  CHECK(th_run(&t, 2000, 0, 1, 90) == 1000 && !(bh_thermal_register(&t) & 0x0800u), "disabled (CL_FLAGS bit 4 clear, the default): cap 1000 even at 90 degC");
  bh_thermal_init(&t);
  CHECK(th_run(&t, 2000, 1, 1, 59) == 1000, "enabled, 59 degC: no derate");
  th_run(&t, 10, 1, 1, 65);
  CHECK(t.target == 750 && t.cap == 999, "65 degC: target 750 (linear 60..70 -> 1000..500), the cap starts moving");
  th_run(&t, 990, 1, 1, 65);
  CHECK(t.cap == 900, "  slews at 100 duty/s: 900 after 1 s");
  th_run(&t, 2000, 1, 1, 65);
  CHECK(t.cap == 750 && (bh_thermal_register(&t) & 0x1000u) && (bh_thermal_register(&t) & 0x07FFu) == 750, "  750 after 2.5 s, reg 133 shows cap + derating");
  th_run(&t, 6000, 1, 1, 80);
  CHECK(t.cap == 500, "80 degC: floor at 500");
  th_run(&t, 3000, 1, 1, 68);
  CHECK(t.t_eff == 71 && t.target == 500, "falls to 68: effective temperature lags by the 3 degC hysteresis (71), still 500");
  th_run(&t, 100, 1, 1, 50);
  CHECK(t.t_eff == 53 && t.target == 1000, "falls to 50: effective 53, target back to 1000");
  th_run(&t, 6000, 1, 1, 50);
  CHECK(t.cap == 1000 && !(bh_thermal_register(&t) & 0x1000u), "  cap back to 1000 at 100 duty/s");
  CHECK(bh_cap_effort(&t, 1000) == 1000 && bh_cap_effort(&t, -1000) == -1000, "full cap leaves efforts alone");
  t.cap = 600;
  CHECK(bh_cap_effort(&t, 900) == 600 && bh_cap_effort(&t, -900) == -600 && bh_cap_effort(&t, 300) == 300, "cap limits both signs");
  bh_thermal_init(&t);
  th_run(&t, 9990, 1, 0, 0);
  CHECK(!t.blind && t.cap == 1000, "no valid temperature: nothing before 10 s");
  th_run(&t, 4000, 1, 0, 0);
  CHECK(t.blind && t.cap == 750 && (bh_thermal_register(&t) & 0x2000u), "no valid temperature for 10 s (fan chip / I2C2 lost): cap 750, reg 133 bit 13");
  th_run(&t, 4000, 1, 1, 40);
  CHECK(!t.blind && t.cap == 1000, "  reading back (40 degC): cap returns to 1000");
  CHECK((bh_thermal_temp_register(&t) & 0xFFu) == 40 && (bh_thermal_temp_register(&t) >> 8) == 40, "reg 139: effective / last hotter input");

  printf("== fan motion-floor gate\n");
  q = 0;
  q = bh_fan_gate(q, 1, 30, 40);
  CHECK(q == 1, "robot cool (30 degC, chip profile from 40): motion floor held off");
  q = bh_fan_gate(q, 1, 34, 40);
  CHECK(q == 1, "  34 degC: still off");
  q = bh_fan_gate(q, 1, 35, 40);
  CHECK(q == 0, "  35 degC (start - 5): floor applies");
  q = bh_fan_gate(q, 1, 33, 40);
  CHECK(q == 0, "  33 degC: still on (2 degC hysteresis)");
  q = bh_fan_gate(q, 1, 32, 40);
  CHECK(q == 1, "  32 degC: off again");
  q = bh_fan_gate(q, 0, 0, 40);
  CHECK(q == 0, "no valid temperature: floor applies (fail safe)");
  CHECK(bh_fan_gate(1, 1, 26, 30) == 0 && bh_fan_gate(0, 1, 22, 30) == 1, "follows FAN_T_START (id 29): start 30 -> on at 25");

  printf("== A3930 fault-flag monitor\n");
  bh_ff_init(&f);
  CHECK(bh_ff_register(&f) == 0, "nothing sampled: reg 135 = 0");
  bh_ff_step(&f, 0x0F);
  CHECK(bh_ff_register(&f) == (uint16_t)(0x0F | 0xF0 | 0x1000) && f.changes == 0, "first sample stored as the reference (all high)");
  bh_ff_step(&f, 0x0F); bh_ff_step(&f, 0x0E); bh_ff_step(&f, 0x0F);
  CHECK(f.changes == 2 && f.ever == 0x01 && (bh_ff_register(&f) & 0x0F00u) == 0x0100u && (bh_ff_register(&f) & 0x0Fu) == 0x0F,
        "M1_FF1 dips once: 2 changes, latched in bits 8..11, live back to the reference");
  bh_ff_step(&f, 0x30);
  CHECK((f.live & 0x0F) == 0 && f.ever == 0x0F, "only bits 0..3 used; every pin that left the reference latches");
}

int main(void)
{
  engine_tests();
  boot_read_tests();
  health_tests();
  if (fails) { printf("%d FAILED\n", fails); return 1; }
  printf("\nALL PASS\n");
  return 0;
}
