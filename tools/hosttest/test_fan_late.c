/* 2.0.9: the
 * late fan burst in src/fan_boot.c (fan_late_step), driven the way
 * I2C2Update() drives it -- floor = max(host cmd 20, late) -- on the I2C2 job
 * engine and bus model of test_i2c2 (i2c2_sim.c, src/i2c2_jobs.c). */
#include <stdio.h>
#include <string.h>
#include "i2c2_sim.h"
#include "i2c2_jobs.h"
#include "fan_boot.h"

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s (line %d)\n", m, __LINE__); fails++; } else printf("ok  : %s\n", m); } while (0)

static uint8_t host;        /* host cmd-20 floor (0 = none) */
static uint8_t cold;        /* reset was POR/BOR */
static long    t_ms;
static long    late_first = -1, late_last = -1, late_ms = 0;
static long    manual_after_ms = 0;   /* ms the chip stayed manual after the burst ended (no host) */

/* one main-loop pass per ms, as I2C2Update(): floor = max(host, late) */
static void run(long ms)
{
  long i;
  int p;
  for (i = 0; i < ms; i++) {
    uint8_t late, floor;
    i2c2j_tick_ms(); t_ms++;
    late = fan_late_step(i2c2j.ms, cold);
    if (late) { if (late_first < 0) late_first = t_ms; late_last = t_ms; late_ms++; }
    floor = host > late ? host : late;
    i2c2j_set_fan_floor(floor);
    for (p = 0; p < 4; p++) { sim_step(); i2c2j_poll(); }
    if (!late && !host && late_last > 0 && t_ms > late_last && !sim_fan_auto()) manual_after_ms++;
  }
}

static void fresh(uint8_t is_cold)
{
  sim_reset(); i2c2j_init(); sim_mark_boot_done();
  sim_fan.present = 1; sim_fan.t1 = sim_fan.t2 = 25;   /* cool: the profile keeps the fan off */
  fan_late_reset();
  host = 0; cold = is_cold; t_ms = 0; late_first = late_last = -1; late_ms = 0; manual_after_ms = 0;
}

int main(void)
{
  printf("== late fan burst\n");

  /* 1. cold start: fires once, at the delay, for the duration, then automatic */
  fresh(1);
  run(FB_LATE_DELAY_MS - 1000);
  CHECK(late_first < 0 && sim_fan_auto() && sim_fan_applied() == 0 && fan_late_state() == 0,
        "cold start: nothing before the delay (chip automatic, fan off at 25 degC)");
  run(2000);
  printf("     burst started at %ld ms (delay %u)\n", late_first, FB_LATE_DELAY_MS);
  CHECK(late_first >= FB_LATE_DELAY_MS && late_first <= FB_LATE_DELAY_MS + 2 && fan_late_state() == 1,
        "cold start: late burst starts at FB_LATE_DELAY_MS after the first main-loop pass");
  CHECK(!sim_fan_auto() && sim_fan_applied() == FB_LATE_DUTY, "during the late burst: chip manual at 240");
  CHECK((fan_boot_status() & FB_ST_LATE) != 0u && fan_boot_status() < 0x8000u, "reg 255 bit 11 (FB_ST_LATE) set, bit 15 clear");
  run(FB_LATE_MS + 2000);
  printf("     burst lasted %ld ms (expect %u)\n", late_ms, FB_LATE_MS);
  CHECK(late_ms >= FB_LATE_MS - 2 && late_ms <= FB_LATE_MS + 2 && fan_late_state() == 2, "late burst lasts FB_LATE_MS, then done");
  CHECK(sim_fan_auto() && sim_fan.reg[0x11] == 0x3C && sim_fan_applied() == 0 && sim_fan.writes_0b_zero == 0,
        "after the burst: automatic profile back (0x11 = 0x3C), fan off at 25 degC, 0 never written to 0x0B");
  printf("     chip still manual %ld ms after the burst\n", manual_after_ms);
  CHECK(manual_after_ms <= 100, "hand-back to automatic within 100 ms (the job engine's release pace, same as a cmd-20 release)");
  run(60000L);
  CHECK(late_ms >= FB_LATE_MS - 2 && late_ms <= FB_LATE_MS + 2, "fires only once (another 60 s: no second burst)");

  /* 2. warm reset (cmd 230 / WDT / MCLR): skipped */
  fresh(0);
  run(FB_LATE_DELAY_MS + FB_LATE_MS + 5000);
  CHECK(late_first < 0 && fan_late_state() == 3 && !(fan_boot_status() & FB_ST_LATE) && sim_fan_auto(),
        "warm reset: no late burst, reg 255 bit 11 clear, chip automatic");

  /* 3. host cmd 20 during the burst: max(), not a fight; host wins after the burst */
  fresh(1);
  run(FB_LATE_DELAY_MS + 1000);
  host = 60;   /* lower than the burst */
  run(1000);
  CHECK(sim_fan_applied() == FB_LATE_DUTY, "host cmd 20 val 60 during the burst: fan stays at 240 (max of the two)");
  run(FB_LATE_MS);
  CHECK(!sim_fan_auto() && sim_fan_applied() == 60, "burst over, host floor 60 still held: manual at 60 (host floor kept)");
  host = 0; run(500);
  CHECK(sim_fan_auto() && sim_fan_applied() == 0, "host releases (val 0): automatic again");
  fresh(1);
  host = 240; run(FB_LATE_DELAY_MS + FB_LATE_MS + 1000);
  CHECK(sim_fan_applied() == 240 && fan_late_state() == 2, "host 240 held through the whole window: fan 240 throughout, late burst still completes");
  host = 0; run(500);
  CHECK(sim_fan_auto(), "host released afterwards: automatic");

  /* 4. warm board: the burst never pulls the fan below the profile */
  fresh(1);
  sim_fan.t1 = 52;
  run(FB_LATE_DELAY_MS + FB_LATE_MS + 2000);
  CHECK(sim_fan_auto() && sim_fan_applied() == 240, "hot (52 degC): profile 240 before, during and after the burst; automatic at the end");

  /* 5. i2c2j.ms wraps (65.5 s) before the delay ends: still fires once */
  fresh(1);
  i2c2j.ms = 0xFFFFu - 3000u;
  run(FB_LATE_DELAY_MS + 100);
  CHECK(late_first >= FB_LATE_DELAY_MS && fan_late_state() == 1, "1 kHz time base wrapping during the delay: burst still at FB_LATE_DELAY_MS");

  if (fails) { printf("\n%d FAILURES\n", fails); return 1; }
  printf("\nALL PASS\n");
  return 0;
}
