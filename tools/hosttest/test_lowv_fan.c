/* 2.0.9: native tests of
 * the low-voltage derate and the fan-rotation (tach) monitor in
 * src/board_health.c, and of the I2C2 FAN_DUTY job alternating 0x0D / 0x18
 * (src/i2c2_jobs.c) on the bus model of test_i2c2 (i2c2_sim.c). */
#include <stdio.h>
#include <string.h>
#include "i2c2_sim.h"
#include "i2c2_jobs.h"
#include "board_health.h"

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s (line %d)\n", m, __LINE__); fails++; } else printf("ok  : %s\n", m); } while (0)

/* volts per section -> ADC counts (17.08 mV/count) */
static uint16_t cnt(float v) { return (uint16_t)(v / 0.01708f + 0.5f); }

/* run n 10 ms steps at voltages a/b; returns the last cap */
static uint16_t lv_run(bh_lowv_t *l, uint8_t en, float a, float b, int n)
{
  uint16_t c = 0;
  int i;
  for (i = 0; i < n; i++) c = bh_lowv_step(l, en, a <= 0 ? 0 : cnt(a), b <= 0 ? 0 : cnt(b), 10);
  return c;
}

static void lowv_tests(void)
{
  bh_lowv_t l;
  uint16_t c, r;
  int i, min_c;
  printf("== low-voltage derate\n");

  bh_lowv_init(&l);
  c = lv_run(&l, 0, 11.0f, 11.0f, 500);
  r = bh_lowv_register(&l);
  CHECK(c == 1000 && !(r & 0x0400u) && !(r & 0x0800u) && (r & 0x2000u) && r < 0x8000u,
        "disabled (default): cap 1000 even at 11 V; reg 131 shows the voltage state, bit 15 clear");

  bh_lowv_init(&l);
  c = lv_run(&l, 1, 16.4f, 16.3f, 300);
  CHECK(c == 1000 && !(bh_lowv_register(&l) & 0x0800u), "enabled, full pack (16.4 V): no derate");

  bh_lowv_init(&l);
  (void)lv_run(&l, 1, 16.0f, 16.0f, 100);
  c = lv_run(&l, 1, 12.8f, 16.0f, 1000);      /* section A sags (the lower valid one counts) */
  CHECK(c > 400 && c < 1000 && (bh_lowv_register(&l) & 0x0800u) && (bh_lowv_register(&l) & 0x4000u),
        "lower section 12.8 V (between 13.2 start and 12.4 floor): partial cap, derating, below start");
  printf("     12.8 V: cap %u (expect ~700)\n", c);
  CHECK(c >= 650 && c <= 750, "cap linear between start and floor (12.8 V -> ~700)");

  bh_lowv_init(&l);
  (void)lv_run(&l, 1, 16.0f, 0.0f, 100);      /* section B absent: A alone counts */
  c = lv_run(&l, 1, 12.0f, 0.0f, 1500);
  CHECK(c == BH_LV_MIN_CAP && (bh_lowv_register(&l) & 0x2000u),
        "one section absent, the other at 12.0 V (below the floor): cap at the minimum, at/below floor");

  bh_lowv_init(&l);
  (void)lv_run(&l, 1, 0.0f, 0.0f, 100);
  CHECK(l.cap == 1000 && (bh_lowv_register(&l) & 0x1000u), "no valid section (reading missing): no cap, bit 12 set");

  /* a 0.3 s current-spike sag to 12.0 V on a 15.5 V pack must not derate */
  bh_lowv_init(&l);
  (void)lv_run(&l, 1, 15.5f, 15.5f, 200);
  min_c = 1000;
  for (i = 0; i < 30; i++) { c = bh_lowv_step(&l, 1, cnt(12.0f), cnt(12.0f), 10); if (c < min_c) min_c = c; }
  for (i = 0; i < 200; i++) { c = bh_lowv_step(&l, 1, cnt(15.5f), cnt(15.5f), 10); if (c < min_c) min_c = c; }
  CHECK(min_c == 1000, "0.3 s sag to 12.0 V on a 15.5 V pack (current spike): filtered, no derate");

  /* hysteresis: once derating, a small recovery does not lift the cap */
  bh_lowv_init(&l);
  (void)lv_run(&l, 1, 12.6f, 12.6f, 1500);
  c = lv_run(&l, 1, 12.75f, 12.75f, 1500);    /* +0.15 V < 0.3 V hysteresis */
  {
    uint16_t c2 = lv_run(&l, 1, 14.0f, 14.0f, 2000);
    CHECK(c < 1000 && c2 == 1000, "hysteresis: +0.15 V keeps the cap, back to 14 V releases it (slewed)");
  }

  /* slew: the cap never moves more than ~1 duty per 10 ms */
  bh_lowv_init(&l);
  (void)lv_run(&l, 1, 16.0f, 16.0f, 50);
  {
    uint16_t prev = 1000, worst = 0;
    for (i = 0; i < 1500; i++) {
      c = bh_lowv_step(&l, 1, cnt(11.5f), cnt(11.5f), 10);
      if (prev - c > worst) worst = (uint16_t)(prev - c);
      prev = c;
    }
    CHECK(worst <= 2 && c == BH_LV_MIN_CAP, "cap slews (<= 2 duty per 10 ms = 100 duty/s), reaches the minimum");
  }
  CHECK(l.engagements == 1, "engagements counted once per derate episode");
}

static void fan_tests(void)
{
  bh_fan_t f;
  int i;
  printf("== fan rotation (tach)\n");
#if BH_FAN_STALL_ALARM
  bh_fan_init(&f);
  bh_fan_boot(&f, 1, 3, 0);
  bh_fan_step(&f, 20, 240, 1, 250);
  CHECK(f.spinning && f.ever_spun && !f.stalled && (bh_fan_register(&f) & 0x1000u) && ((bh_fan_register(&f) >> 8) & 15) == 3,
        "spinning at full duty: seen, boot time 3 s in reg 159");
  for (i = 0; i < 50; i++) bh_fan_step(&f, 0xFF, 240, 1, 250);   /* 12.5 s stalled at full duty */
  CHECK(f.stalled && (bh_fan_register(&f) & 0x2000u), "after rotation was seen: stalled 12.5 s at duty 240 -> fan NOT spinning");
  bh_fan_step(&f, 30, 240, 1, 250);
  CHECK(!f.stalled, "rotation again clears it");
  for (i = 0; i < 60; i++) bh_fan_step(&f, 0xFF, 0, 1, 250);
  CHECK(!f.stalled, "stopped at duty 0 (automatic, cool): not a fault");

  /* a robot's case (tach 0xFF at full duty, fan heard) */
  bh_fan_init(&f);
  bh_fan_boot(&f, 0, 15, 0);
  for (i = 0; i < 11; i++) bh_fan_step(&f, 0xFF, 240, 1, 250);   /* 2.75 s */
  CHECK(!f.unavail, "0xFF at duty 240 for 2.75 s: not yet unavailable");
  bh_fan_step(&f, 0xFF, 240, 1, 250);                              /* 3.0 s */
  CHECK(f.unavail && (bh_fan_register(&f) & 0x4000u) && !f.stalled && ((bh_fan_register(&f) >> 8) & 15) == 15,
        "0xFF at duty 240 for 3 s, never seen spinning: tach unavailable (reg 159 bit 14), no alarm");
  for (i = 0; i < 200; i++) bh_fan_step(&f, 0xFF, 240, 1, 250);  /* 50 s more */
  CHECK(f.unavail && !f.stalled && !(bh_fan_register(&f) & 0x2000u),
        "tach unavailable: 50 s more at duty 240 raise no 'NOT spinning'");
  bh_fan_step(&f, 40, 240, 1, 250);
  CHECK(!f.unavail && f.ever_spun && !(bh_fan_register(&f) & 0x4000u), "a valid reading re-arms the tach checks");
  for (i = 0; i < 50; i++) bh_fan_step(&f, 0xFF, 240, 1, 250);
  CHECK(f.stalled && (bh_fan_register(&f) & 0x2000u), "after re-arming, a real stall is reported again");
  bh_fan_init(&f);
  bh_fan_boot(&f, 0, 15, 1);
  CHECK(f.unavail && (bh_fan_register(&f) & 0x4000u), "the boot burst's 'unavailable' is carried into reg 159");
  bh_fan_init(&f);
  bh_fan_boot(&f, 0, 15, 0);
  for (i = 0; i < 40; i++) bh_fan_step(&f, 0xFF, 0, 1, 250);
  CHECK(!f.unavail && !f.stalled, "0xFF at duty 0 (automatic, cool): neither unavailable nor a fault");
  for (i = 0; i < 20; i++) { bh_fan_step(&f, 0xFF, 240, 1, 250); bh_fan_step(&f, 0xFF, 0, 1, 250); }
  CHECK(!f.unavail, "unavailability needs 3 s of consecutive high duty");
  bh_fan_init(&f);
  for (i = 0; i < 60; i++) bh_fan_step(&f, 0x00, 240, 1, 250);
  CHECK(!f.stalled && !f.unavail && f.tach_zero && bh_fan_register(&f) < 0x8000u,
        "tach reads 0x00 (not measuring): no fan alarms, reg 159 below 0x8000");
#else
  /* default: no "fan NOT spinning" from the tach (on a robot the fan followed
   * PWM 0..100 % while the tach read 0xFF, then a constant 0x0B); the raw tach stays in bits 0..7 */
  bh_fan_init(&f);
  bh_fan_boot(&f, 1, 3, 0);
  bh_fan_step(&f, 0x0B, 240, 1, 250);
  CHECK(f.spinning && (bh_fan_register(&f) & 0x1000u) && (bh_fan_register(&f) & 0xFFu) == 0x0B,
        "tach 0x0B at full duty: raw tach in reg 159 bits 0..7, rotation seen (info)");
  for (i = 0; i < 200; i++) bh_fan_step(&f, 0xFF, 240, 1, 250);   /* 50 s 0xFF at full duty */
  CHECK(!f.stalled && !(bh_fan_register(&f) & 0x2000u) && (bh_fan_register(&f) & 0xFFu) == 0xFF,
        "50 s of 0xFF at full duty after rotation was seen: no 'fan NOT spinning' (bit 13 off by default; an earlier development image: raised after 10 s)");
  bh_fan_init(&f);
  bh_fan_boot(&f, 0, 15, 0);
  for (i = 0; i < 20; i++) bh_fan_step(&f, 0xFF, 240, 1, 250);
  CHECK(f.unavail && (bh_fan_register(&f) & 0x4000u) && !(bh_fan_register(&f) & 0x2000u),
        "never a valid reading: 'tach unavailable' (bit 14, info), still no bit 13");
#endif
}

static void run(int ms)
{
  int i, p;
  for (i = 0; i < ms; i++) {
    i2c2j_tick_ms();
    for (p = 0; p < 4; p++) { sim_step(); i2c2j_poll(); }
  }
}

static void job_tests(void)
{
  int duty_reads0;
  printf("== FAN_DUTY job alternates 0x0D / 0x18\n");
  sim_reset(); i2c2j_init(); sim_mark_boot_done();
  sim_fan.present = 1; sim_fan.t1 = sim_fan.t2 = 25;
  i2c2j_set_fan_floor(240);                                /* manual, full: fan spins */
  i2c2j.tach_new = 0;
  run(2000);
  duty_reads0 = i2c2j.cnt[I2C2J_JOB_FAN_DUTY].valid;
  CHECK(i2c2j.tach_new && i2c2j.tach >= 1 && i2c2j.tach <= 0xF0, "tach read through the job engine (spinning value)");
  CHECK(duty_reads0 && i2c2j.cnt[I2C2J_JOB_FAN_DUTY].errors == 0 && i2c2j.cnt[I2C2J_JOB_FAN_DUTY].timeouts == 0,
        "duty and tach reads share the FAN_DUTY slot without errors");
  sim_fan.v12 = 0;
  run(1000);
  CHECK(i2c2j.tach == 0xFF, "fan without +12 V: tach reads 0xFF (stalled)");
}

int main(void)
{
  lowv_tests();
  fan_tests();
  job_tests();
  if (fails) { printf("\n%d FAILURES\n", fails); return 1; }
  printf("\nALL PASS\n");
  return 0;
}
