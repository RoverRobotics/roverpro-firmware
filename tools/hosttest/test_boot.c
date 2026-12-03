/* 20005: boot paths and parameter guard (fw_params.c + boot_diag.h, fake DEE).
 * Reset causes POR / BOR / EXTR (MCLR) / SWR (cmd 230) / WDT / trap, with and
 * without a stored table, RAM random (cold) or still holding the broken
 * all-zero state (warm); DEE init/read failures; out-of-range RAM values. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fw_params.h"
#include "boot_diag.h"
#include "fwp_host_ee.h"

static int fails = 0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

static int in_range(void){ int i; for (i = 0; i < FWP_COUNT; i++) if (fwp_val[i] < fwp_meta[i].min || fwp_val[i] > fwp_meta[i].max) return 0; return 1; }
static int is_defaults(void){ int i; for (i = 0; i < FWP_COUNT; i++) if (fwp_val[i] != fwp_meta[i].def) return 0; return 1; }
static uint16_t J4[FWP_COUNT];

/* persistent RAM of device_robot_motor.c */
static uint16_t p_count = 0x1234, p_trap = 0x5678, last_trap;

static void ram(int warm){ int i; for (i = 0; i < FWP_COUNT; i++) fwp_val[i] = warm ? 0 : (uint16_t)rand(); fwp_status = warm ? 0 : (uint16_t)rand(); }
static void store_j4(void){ int i; ee_erase(); fwp_defaults(); for (i = 0; i < FWP_COUNT; i++) fwp_set((uint8_t)i, J4[i]); fwp_save(); }

int main(void){
  static const struct { const char *name; uint16_t rcon; int warm; } rc[] = {
    { "POR",          BD_RCON_POR | BD_RCON_BOR, 0 },
    { "BOR",          BD_RCON_BOR,               1 },
    { "EXTR (MCLR)",  BD_RCON_EXTR,              1 },
    { "SWR (cmd 230)",BD_RCON_SWR,               1 },
    { "WDT",          BD_RCON_WDTO,              1 },
    { "trap",         BD_RCON_TRAPR,             1 },
  };
  int r, t, i, ok, k;
  uint16_t crc;

  srand(5);
  for (i = 0; i < FWP_COUNT; i++) J4[i] = fwp_meta[i].def;
  J4[FWP_KV_L] = 1868; J4[FWP_KV_R] = 1879;

  /* --- reset cause bookkeeping (regs 148/150/152) ------------------------ */
  boot_diag_record(BD_RCON_POR | BD_RCON_BOR, &p_count, &p_trap, &last_trap);
  CHECK(p_count == 0 && last_trap == 0, "POR: persistent garbage cleared, count 0, no trap");
  boot_diag_record(BD_RCON_WDTO, &p_count, &p_trap, &last_trap);
  boot_diag_record(BD_RCON_WDTO, &p_count, &p_trap, &last_trap);
  CHECK(p_count == 2, "two WDT resets counted (reg 150 = 2)");
  boot_diag_record(BD_RCON_SWR, &p_count, &p_trap, &last_trap);
  CHECK(p_count == 2, "software reset (cmd 230) is not counted as abnormal");
  p_trap = BOOT_TRAP_ADDR;                     /* _AddressError ran, then RESET */
  boot_diag_record(BD_RCON_TRAPR | BD_RCON_SWR, &p_count, &p_trap, &last_trap);
  CHECK(p_count == 3 && last_trap == BOOT_TRAP_ADDR && p_trap == 0, "trap reset: counted, reg 152 = address error, cleared for next boot");
  boot_diag_record(BD_RCON_EXTR, &p_count, &p_trap, &last_trap);
  CHECK(p_count == 0 && last_trap == 0, "MCLR (programmer) restarts the count");
  p_count = 0x9000; p_trap = 77;
  boot_diag_record(BD_RCON_SWR, &p_count, &p_trap, &last_trap);
  CHECK(p_count == 0 && last_trap == 0, "implausible persistent values are dropped");
  CHECK(boot_diag_rcon_reg(BD_RCON_TRAPR | BD_RCON_IOPUWR | BD_RCON_WDTO) == (0x2000u | 0x4000u | 0x0010u) &&
        boot_diag_rcon_reg(0xFFFFu) < 0x8000u, "reg 148: TRAPR -> bit 13, never >= 0x8000");

  /* --- fwp_load for every reset cause, with and without a table ----------- */
  for (r = 0; r < (int)(sizeof rc / sizeof rc[0]); r++) {
    char m[160];
    for (t = 0; t < 2; t++) {
      if (t) store_j4(); else ee_erase();
      ram(rc[r].warm);
      boot_diag_record(rc[r].rcon, &p_count, &p_trap, &last_trap);
      fwp_load();
      if (t) ok = fwp_status == FWP_S_LOADED && memcmp(fwp_val, J4, sizeof J4) == 0;
      else   ok = (fwp_status & ~FWP_S_DIRTY) == FWP_S_NO_TABLE && is_defaults();
      snprintf(m, sizeof m, "boot after %s, %s: %s", rc[r].name, t ? "table stored" : "no table",
               t ? "LOADED 0x0001, KV 1868/1879" : "NO_TABLE, defaults");
      CHECK(ok, m);
    }
  }

  /* --- DEE failures at boot (table stored) ------------------------------- */
  store_j4(); ee_init_fail = 1; ram(1); fwp_load();
  CHECK(fwp_status == FWP_S_LOADED, "DataEEInit fails once: retried, table loaded");
  store_j4(); ee_init_fail = 2; ram(1); fwp_load();
  CHECK((fwp_status & FWP_S_EE_FAIL) && (fwp_status & FWP_S_FALLBACK) && is_defaults(), "DataEEInit fails twice: defaults, EE_FAIL (fault bit 11)");
  store_j4(); ee_flag_reads = 200; ram(1); fwp_load();
  CHECK((fwp_status & FWP_S_EE_FAIL) && is_defaults(), "every read flags a DEE error (page corrupt): defaults, EE_FAIL");
  store_j4(); ee_reads = 0; ee_flip_reads = 2; ram(1); fwp_load();
  CHECK(fwp_status == FWP_S_LOADED && memcmp(fwp_val, J4, sizeof J4) == 0, "a few unstable reads: second attempt agrees, table loaded");
  store_j4(); ee_reads = 0; ee_flip_reads = 1000; ram(1); fwp_load();
  CHECK((fwp_status & FWP_S_EE_FAIL) && is_defaults(), "reads never stable: defaults, EE_FAIL");
  store_j4(); ee_zero_reads = 1000; ram(1); fwp_load();
  CHECK((fwp_status & FWP_S_LAYOUT_FAIL) && is_defaults() && in_range(), "every read returns 0 with no error flag: LAYOUT_FAIL, defaults (zeros never go live)");

  /* an all-zero table with a valid layout and CRC: range check refuses it */
  ee_erase();
  crc = fwp_crc16(0xFFFFu, FWP_LAYOUT_WORD);
  for (i = 0; i < FWP_COUNT; i++) { fwp_ee_write(0, FWP_EE_BASE + 1u + i); crc = fwp_crc16(crc, 0); }
  fwp_ee_write(FWP_LAYOUT_WORD, FWP_EE_BASE); fwp_ee_write(crc, FWP_EE_BASE + 1u + FWP_COUNT);
  ram(1); fwp_load();
  CHECK((fwp_status & FWP_S_RANGE_FAIL) && is_defaults(), "stored all-zero table with valid CRC: RANGE_FAIL, defaults");

  /* random DEE contents: whatever is stored, the result is a valid live table */
  ok = 1;
  for (k = 0; k < 20000; k++) {
    ee_erase();
    for (i = 0; i < 1 + rand() % 30; i++) {
      uint16_t a = (uint16_t)(FWP_EE_BASE + rand() % (FWP_COUNT + 2));
      uint16_t v = (rand() & 1) ? (uint16_t)rand() : (uint16_t)(rand() % 3 == 0 ? 0 : fwp_meta[(a - FWP_EE_BASE) % FWP_COUNT].def);
      if (a == FWP_EE_BASE && (rand() & 1)) v = FWP_LAYOUT_WORD;
      fwp_ee_write(v, a);
    }
    if (rand() & 1) {                              /* sometimes a matching CRC */
      crc = fwp_crc16(0xFFFFu, fwp_ee_read(FWP_EE_BASE));
      for (i = 0; i < FWP_COUNT; i++) crc = fwp_crc16(crc, fwp_ee_read(FWP_EE_BASE + 1u + i));
      fwp_ee_write(crc, FWP_EE_BASE + 1u + FWP_COUNT);
    }
    ram(k & 1); fwp_load();
    if (fwp_status == 0 || !in_range() ||
        (!(fwp_status & FWP_S_LOADED) && !is_defaults())) { ok = 0; break; }
  }
  CHECK(ok, "20000 random DEE images: never status 0, never out of range, defaults unless LOADED");

  /* --- runtime guard ----------------------------------------------------- */
  store_j4(); fwp_load();
  fwp_val[FWP_WATCHDOG_MS] = 0; fwp_val[FWP_TACH_STALE_MS] = 0; fwp_val[FWP_BAT_OC_TRIP] = 0; fwp_val[FWP_SP_SCALE] = 60000;
  CHECK(fwp_get(FWP_WATCHDOG_MS) == 333 && fwp_get(FWP_TACH_STALE_MS) == 250 && fwp_get(FWP_BAT_OC_TRIP) == 512 &&
        fwp_get(FWP_SP_SCALE) == 2817, "fwp_get: out-of-range RAM reads as the default before the guard runs");
  CHECK(fwp_get(FWP_KV_L) == 1868, "fwp_get: in-range value unchanged");
  CHECK(fwp_guard() == 1 && fwp_val[FWP_WATCHDOG_MS] == 333 && fwp_val[FWP_TACH_STALE_MS] == 250 && fwp_val[FWP_KV_L] == 1868 && in_range(),
        "fwp_guard: bad values back to default, good ones kept");
  CHECK((fwp_status & FWP_S_GUARD) && (fwp_status & FWP_S_FALLBACK) && (fwp_status & FWP_S_LOADED), "reg 104 bit 8 GUARD set (part of the fault-bit-11 mask), LOADED kept");
  CHECK(fwp_guard() == 0 && (fwp_status & FWP_S_GUARD), "guard idle when all values are valid; bit stays until reboot");
  for (i = 0; i < FWP_COUNT; i++) fwp_val[i] = 0;
  fwp_save();
  ram(1); fwp_load();
  CHECK(in_range() && fwp_status == FWP_S_LOADED, "save after RAM corruption stores guarded values, next boot loads a valid table");

  /* --- reset during save (fake DEE, every cut point, first save and re-save) */
  ok = 1;
  for (t = 0; t < 2; t++) for (k = 0; k <= FWP_COUNT + 2; k++) {
    if (t) store_j4(); else ee_erase();
    fwp_defaults(); fwp_set(FWP_KP, 200); fwp_set(FWP_KV_L, 1900); fwp_set(FWP_WATCHDOG_MS, 500);
    ee_fail_after = ee_writes + k; fwp_save(); ee_fail_after = -1;
    ram(1); fwp_load();
    if (!in_range() || fwp_status == 0) ok = 0;
    if (fwp_status & FWP_S_LOADED) {
      if (!(memcmp(fwp_val, J4, sizeof J4) == 0 || (fwp_val[FWP_KP] == 200 && fwp_val[FWP_KV_L] == 1900 && fwp_val[FWP_WATCHDOG_MS] == 500))) ok = 0;
    } else if (!is_defaults()) ok = 0;
  }
  CHECK(ok, "reset after any number of written words, first save and re-save: old, new or defaults; never mixed");

  /* --- 20006: init gate (reg 154) -------------------------------------- */
  ok = 1;
  for (k = 0; k < 256; k++) {
    int ident = k == 40 || (k >= 72 && k <= 92) || k == 100 || k == 154;
    if (boot_diag_reg_available(BOOT_STAGE_FAN, (uint8_t)k) != ident) ok = 0;
    if (!boot_diag_reg_available(BOOT_STAGE_READY, (uint8_t)k)) ok = 0;
  }
  CHECK(ok, "before READY only 40, 72..92, 100, 154 answer (params, 104, 132 read 0x8000); after READY all");
  CHECK(!boot_diag_reg_available(BOOT_STAGE_PARAMS, 104) && !boot_diag_reg_available(0, 160), "params loaded but loop not started: reg 104 / params still gated");

  /* --- 20006: flipper offset as parameter id 64 ---------------------------- */
  { uint8_t h; uint16_t before_crc;
    store_j4(); fwp_load(); fo_stored = 0; fo_writes = 0;
    CHECK(fwp_register(156, &h) == 0x8000u && h, "reg 156 = 0x8000 when never calibrated");
    fwp_link_frame(FWP_CMD_SELECT, FWP_ID_FLIPPER_OFFSET, 1);
    CHECK(fwp_register(142, &h) == 0 && fwp_register(144, &h) == 359 && fwp_register(146, &h) == 0x8000u, "regs 142/144/146 for id 64: 0 / 359 / no default");
    fwp_link_frame(FWP_CMD_HI, 0x01, 1); fwp_link_frame(FWP_CMD_LO, 0x2C, 1);   /* 300 */
    before_crc = ee_mem[FWP_EE_BASE + 1 + FWP_COUNT];
    CHECK(fwp_service() == 0 && fo_writes == 1 && fwp_register(156, &h) == 300 && (fwp_register(106, &h) & 0xFF) == FWP_W_OK &&
          (fwp_register(106, &h) >> 8) == FWP_ID_FLIPPER_OFFSET, "write 300 via 241 64 / 242 / 243: stored once, reg 156 = 300, reg 106 = 64/OK");
    CHECK(memcmp(fwp_val, J4, sizeof J4) == 0 && !(fwp_status & FWP_S_DIRTY) && ee_mem[FWP_EE_BASE + 1 + FWP_COUNT] == before_crc,
          "table untouched: not DIRTY, no table write");
    fwp_link_frame(FWP_CMD_SELECT, FWP_ID_FLIPPER_OFFSET, 1); fwp_link_frame(FWP_CMD_HI, 0x01, 1); fwp_link_frame(FWP_CMD_LO, 0x68, 1); /* 360 */
    fwp_service();
    CHECK(fo_writes == 1 && fwp_register(156, &h) == 300 && (fwp_register(106, &h) & 0xFF) == FWP_W_RANGE, "360 rejected (RANGE), offset kept, nothing written");
    fo_fail = 1;
    fwp_link_frame(FWP_CMD_SELECT, FWP_ID_FLIPPER_OFFSET, 1); fwp_link_frame(FWP_CMD_HI, 0, 1); fwp_link_frame(FWP_CMD_LO, 5, 1);
    fwp_service(); fo_fail = 0;
    CHECK((fwp_register(106, &h) & 0xFF) == FWP_W_STORE_ERR, "DEE error: reg 106 = STORE_ERR (7)");
    fwp_link_frame(FWP_CMD_SELECT, FWP_ID_FLIPPER_OFFSET, 0);
    fwp_service();
    CHECK((fwp_register(106, &h) & 0xFF) == FWP_W_NOT_NEUTRAL && fo_writes == 1, "motors not neutral: refused");
    fwp_request_defaults(); fwp_service();
    CHECK(fwp_register(156, &h) == 300, "245 factory defaults leave the flipper offset alone");
  }

  printf(fails ? "\n%d FAILED\n" : "\nALL PASS\n", fails);
  return fails != 0;
}
