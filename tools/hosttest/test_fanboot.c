/* 2.0.9: boot-time fan set-up (src/fan_boot.c) on the I2C2 bus model of
 * test_i2c2 (i2c2_sim.c, a MAX6615 at 0x18).  Cold start: the chip NACKs, or
 * ACKs and drops writes, for a while after the power bus comes on; bus stuck;
 * chip absent; read-back semantics different from the model. */
#include <stdio.h>
#include <string.h>
#include "i2c2_sim.h"
#include "fan_boot.h"

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } else printf("ok  : %s\n", m); } while (0)

static long clk_ms, polls, absent_until, drop_until, bursts_ms, v12_at = 0;
static int tach_alt;   /* the tach alternates between 0xFF and a valid value (unreliable tach) */
static int duty_at_mid = -1;
static void upd(void) {
  sim_fan.present = clk_ms >= absent_until;
  sim_fan.drop_writes = clk_ms < drop_until;
  sim_fan.v12 = v12_at >= 0 && clk_ms >= v12_at;     /* carrier +12 V */
  if (tach_alt) sim_fan.v12 = (int)((clk_ms / FB_TACH_POLL_MS) & 1);   /* 0xFF / valid every other poll */
}
static void h_poll(void) { polls++; sim_step(); }
static void h_delay(uint16_t ms) { clk_ms += ms; if (ms >= FB_TACH_POLL_MS) { bursts_ms += ms; if (duty_at_mid < 0) duty_at_mid = sim_fan_applied(); } upd(); }
static const fb_ops_t ops = { h_poll, h_delay };

static uint16_t boot(long absent, long drop, int stuck, int stuck_perm, int read_const) {
  sim_reset();
  memset(sim_fan.reg, 0xAA, sizeof sim_fan.reg);      /* power-up junk: not the 20008 state */
  sim_fan.reg[0x11] = 0x3C;                           /* (MAX6615 power-up default is automatic) */
  clk_ms = 0; polls = 0; bursts_ms = 0; duty_at_mid = -1;
  absent_until = absent; drop_until = drop; sim_bus_stuck = stuck; sim_bus_stuck_permanent = stuck_perm;
  sim_fan.read_const = read_const;
  upd();
  return fan_boot_run(&ops);
}
static int profile_ok(void) {
  return sim_fan.reg[0x07] == 120 && sim_fan.reg[0x08] == 120 && sim_fan.reg[0x09] == 240 && sim_fan.reg[0x0A] == 240 &&
         sim_fan.reg[0x0F] == 40 && sim_fan.reg[0x10] == 40 && sim_fan.reg[0x12] == 0x48 && sim_fan.reg[0x11] == 0x3C &&
         sim_fan.reg[0x13] == 0x66 && sim_fan.reg[0x0B] == 0;
}

int main(void) {
  uint16_t st;
  printf("== boot fan set-up (fan_boot.c)\n");
  st = boot(0, 0, 0, 0, -1);
  printf("     healthy: status 0x%04X, burst %ld ms, duty during it %d, polls %ld\n", st, bursts_ms, duty_at_mid, polls);
  CHECK((st & 0xFF) == (FB_ST_RAN | FB_ST_ANSWERED | FB_ST_BURST | FB_ST_PROFILE | FB_ST_DUTY_SEEN | FB_ST_SPIN_SEEN) && (st >> 8) == 0,
        "healthy chip: answered, burst, profile written and read back, duty 240 seen, no retries");
  CHECK(bursts_ms == FB_BURST_MS && duty_at_mid == 240 && profile_ok() && sim_fan_auto(),
        "healthy chip: full duty for FB_BURST_MS, then the 20008 automatic profile exactly");

  st = boot(300, 0, 0, 0, -1);
  printf("     chip answers 300 ms after the bus: status 0x%04X, waited %ld ms\n", st, clk_ms - bursts_ms);
  CHECK((st & FB_ST_BURST) && (st & FB_ST_PROFILE) && !(st & FB_ST_FAILED) && ((st >> 12) & 7) == 3 && profile_ok(),
        "cold start, chip NACKs for 300 ms: waits for it, then burst and profile (reg 255 shows 3 x 100 ms)");

  st = boot(0, 50, 0, 0, -1);
  printf("     chip drops writes for 50 ms: status 0x%04X, retries %u\n", st, (st >> 8) & 15);
  CHECK((st & FB_ST_BURST) && (st & FB_ST_PROFILE) && ((st >> 8) & 15) > 0 && !(st & FB_ST_MISMATCH) && profile_ok(),
        "cold start, writes ACKed but dropped for 50 ms: read-back catches it, retried, then burst and profile");

  st = boot(1000000, 0, 0, 0, -1);
  printf("     chip never answers: status 0x%04X, time %ld ms, polls %ld\n", st, clk_ms, polls);
  CHECK((st & FB_ST_FAILED) && !(st & FB_ST_BURST) && clk_ms <= FB_WAIT_MS + 50 && bursts_ms == 0,
        "chip absent: FAILED after FB_WAIT_MS, no burst wait");

  st = boot(0, 0, 1, 0, -1);
  printf("     bus stuck at boot (clears): status 0x%04X, polls %ld\n", st, polls);
  CHECK((st & FB_ST_BURST) && (st & FB_ST_PROFILE), "bus stuck at boot, cleared by the bus clear: burst and profile");

  st = boot(0, 0, 1, 1, -1);
  printf("     bus stuck for good: status 0x%04X, time %ld ms, polls %ld\n", st, clk_ms, polls);
  CHECK((st & FB_ST_FAILED) && polls < 200000 && clk_ms <= FB_WAIT_MS + 50, "bus stuck for good: bounded (no hang), FAILED");

  st = boot(0, 0, 0, 0, 0x5A);
  printf("     read-back differs from what was written: status 0x%04X\n", st);
  CHECK((st & FB_ST_BURST) && (st & FB_ST_MISMATCH) && !(st & FB_ST_PROFILE) && sim_fan.reg[0x11] == 0x3C && sim_fan.reg[0x13] == 0x66,
        "read-back never matches (datasheet semantics differ): still writes everything and bursts, MISMATCH reported");

  CHECK(fan_boot_status() == st && st < 0x8000u, "status kept for reg 255, below 0x8000");

  /* tach check during the burst */
  printf("== tach check / burst extension\n");
  v12_at = 0;
  st = boot(0, 0, 0, 0, -1);
  CHECK((st & FB_ST_SPIN_SEEN) && bursts_ms == FB_BURST_MS && fan_boot_spin_secs() <= 3 && !fan_boot_tach_zero(),
        "fan powered: rotation seen during the minimum burst, burst not extended");
  v12_at = 6000;                                         /* carrier +12 V after 6 s */
  st = boot(0, 0, 0, 0, -1);
  printf("     +12 V after 6 s: status 0x%04X, burst %ld ms, spin after %u s\n", st, bursts_ms, fan_boot_spin_secs());
  /* 0xFF for >= FB_TACH_UNAVAIL_MS at duty 240 -> "tach unavailable", the burst ends at the minimum
   * (on a robot, a fan without a working tach path cost 10 s of every boot). A late +12 V
   * looks the same during the burst, so it is no longer extended; the run-time monitor re-arms later. */
  CHECK(!(st & FB_ST_SPIN_SEEN) && fan_boot_tach_unavail() && bursts_ms == FB_BURST_MS &&
        fan_boot_spin_secs() == 15 && (st & FB_ST_PROFILE) && profile_ok(),
        "no +12 V for 6 s: tach unavailable after ~3 s at duty 240, burst ends at the minimum, profile written");
  v12_at = -1;                                           /* never: the robot's case (no tach signal at all) */
  st = boot(0, 0, 0, 0, -1);
  printf("     never +12 V / no tach: status 0x%04X, burst %ld ms (minimum %u)\n", st, bursts_ms, FB_BURST_MS);
  CHECK(!(st & FB_ST_SPIN_SEEN) && fan_boot_tach_unavail() && bursts_ms == FB_BURST_MS && fan_boot_spin_secs() == 15 &&
        (st & FB_ST_PROFILE) && profile_ok() && st < 0x8000u,
        "tach stuck 0xFF at duty 240 (robot): unavailable, no extension (boot back to the minimum), profile written");
  {
    uint8_t r1c = 0;
    CHECK(fan_boot_reg1c(&r1c) == 1 && r1c == 0xAA && sim_fan.reg[0x1C] == 0xAA,
          "reg 0x1C read once after the burst (raw value kept), never written");
  }
  v12_at = 0;
  st = boot(0, 0, 0, 0, -1);
  CHECK((st & FB_ST_SPIN_SEEN) && !fan_boot_tach_unavail() && bursts_ms == FB_BURST_MS,
        "valid tach: rotation seen, not unavailable, burst unchanged");
  v12_at = 0;
  sim_reset(); memset(sim_fan.reg, 0xAA, sizeof sim_fan.reg); sim_fan.reg[0x11] = 0x3C;
  clk_ms = 0; polls = 0; bursts_ms = 0; duty_at_mid = -1; absent_until = 0; drop_until = 0;
  sim_bus_stuck = sim_bus_stuck_permanent = 0; sim_fan.read_const = -1; upd(); sim_fan.tach_zero = 1;
  st = fan_boot_run(&ops);
  CHECK(!(st & FB_ST_SPIN_SEEN) && fan_boot_tach_zero() && bursts_ms == FB_BURST_MS && st < 0x8000u,
        "tach reads 0x00 (not measuring): no extension (no boot time lost), reg 255 bit 15 clear");
  /* no boot path waits on the tach.  A tach that alternates between 0xFF and a valid
   * reading confirms neither rotation (2 in a row) nor "unavailable" (3 s of 0xFF): earlier development
   * images extended such a boot by the full ~9.8 s */
  printf("== the burst never waits on the tach\n");
  v12_at = 0; tach_alt = 1;
  st = boot(0, 0, 0, 0, -1);
  tach_alt = 0;
  printf("     tach alternating 0xFF / valid: status 0x%04X, burst %ld ms (minimum %u)\n", st, bursts_ms, FB_BURST_MS);
  CHECK(bursts_ms == FB_BURST_MS && (st & FB_ST_PROFILE) && profile_ok(),
        "an unreliable tach (alternating 0xFF / valid) does not extend the boot burst (an earlier development image: + ~9.8 s)");
  if (fails) { printf("\n%d FAILURES\n", fails); return 1; }
  printf("\nALL PASS\n");
  return 0;
}
