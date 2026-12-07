/* Native test of src/fw_params.c (20004): bounds, write sequencing, save /
 * load / CRC fallback, readback registers.  Storage = fwp_host_ee.c. */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "fw_params.h"
#include "fwp_host_ee.h"

static int fails = 0;
#define CRC_REF_12345678 0xA12Bu
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

static uint16_t reg(uint8_t r){ uint8_t h; uint16_t v = fwp_register(r, &h); return h ? v : 0x8000u; }
static void wr(uint8_t id, uint16_t v){       /* a complete, neutral 3-frame write */
  fwp_link_frame(FWP_CMD_SELECT, id, 1); fwp_link_frame(FWP_CMD_HI, v >> 8, 1); fwp_link_frame(FWP_CMD_LO, v & 0xFF, 1);
}
static uint8_t last_result(void){ return reg(106) & 0xFF; }

int main(void){
  int i, ok;
  uint16_t before, wc;

  /* --- table sanity ----------------------------------------------------- */
  ok = 1; for (i = 0; i < FWP_COUNT; i++) if (fwp_meta[i].def < fwp_meta[i].min || fwp_meta[i].def > fwp_meta[i].max || fwp_meta[i].max >= 0x8000u) ok = 0;
  CHECK(ok, "every default within [min,max]; every max < 0x8000");
  CHECK(fwp_meta[FWP_WATCHDOG_MS].def == 333 && fwp_meta[FWP_WATCHDOG_MS].min == 100 && fwp_meta[FWP_WATCHDOG_MS].max == 1000, "watchdog 333 ms, bounds 100..1000");
  CHECK(fwp_meta[FWP_TACH_STALE_MS].def == 250 && fwp_meta[FWP_BAT_OC_TRIP].def == 512 && fwp_meta[FWP_BAT_OC_TRIP].max == 512, "20003 values: tach 250 ms, battery trip 512 (can only be lowered)");
  /* 20007: ids 23..31 appended, layout 0x0120 */
#ifdef FWP_CL_FLAGS_20008_BITS   /* 2.0.9 release: CL_FLAGS default 15 (bits 0..3), 3 before */
#define EXP_CL_DEF 15
#else
#define EXP_CL_DEF 3
#endif
#if defined(FWP_HAS_BATCH3)    /* 2.0.9: ids 46..47 appended, layout 0x0130 */
#define EXP_COUNT 48
#define EXP_LAYOUT 0x0130u
#define KP_OLD_MIGRATED 250
#elif defined(FWP_HAS_CL_PRECISION)   /* 20008-cl tree: ids 32..45 appended, layout 0x012E */
#define EXP_COUNT 46
#define EXP_LAYOUT 0x012Eu
#define KP_OLD_MIGRATED 250   /* a stored KP 150 (the old default) becomes the 20008 default */
#else
#define EXP_COUNT 32
#define EXP_LAYOUT 0x0120u
#define KP_OLD_MIGRATED 150
#endif
  CHECK(FWP_COUNT == EXP_COUNT && FWP_LAYOUT_WORD == EXP_LAYOUT && FWP_LAYOUT_WORD_20004 == 0x0117u && fwp_meta[FWP_KS_L_REV].def == 720 &&
        FWP_OL_RAMP == 23 && FWP_U_SLEW == 24 && FWP_OC_HOLDOFF_MS == 25 && FWP_OC_RAMP == 26 && FWP_OC_LATCH_N == 27 &&
        FWP_OC_WINDOW_MS == 28 && FWP_FAN_T_START == 29 && FWP_FAN_T_FULL == 30 && FWP_FAN_MOTION_MIN == 31,
        "20007: 32 parameters (ids 23..31 appended, 0..22 unchanged), layout 0x0120");
  CHECK(fwp_meta[FWP_OC_HOLDOFF_MS].def == 500 && fwp_meta[FWP_OC_HOLDOFF_MS].min >= 100 && fwp_meta[FWP_OC_RAMP].def == 330 &&
        fwp_meta[FWP_OC_RAMP].min > 0 && fwp_meta[FWP_OC_LATCH_N].def == 3 && fwp_meta[FWP_OC_LATCH_N].min == 1 &&
        fwp_meta[FWP_OC_WINDOW_MS].def == 10000 && fwp_meta[FWP_FAN_T_START].def == 40 && fwp_meta[FWP_FAN_T_FULL].def == 50 &&
        fwp_meta[FWP_FAN_MOTION_MIN].def == 120 && fwp_meta[FWP_FAN_MOTION_MIN].max == 240 && fwp_meta[FWP_FAN_T_START].max <= 50,
        "20007 protection defaults: hold-off 500 ms, ramp-back 330 duty/s, 3 trips / 10 s, fan 40 -> 50 degC, motion floor 120; none can be switched off but the motion floor");
  CHECK(fwp_set(FWP_OC_HOLDOFF_MS, 0) == FWP_W_RANGE && fwp_set(FWP_OC_LATCH_N, 0) == FWP_W_RANGE && fwp_set(FWP_OC_RAMP, 0) == FWP_W_RANGE &&
        fwp_set(FWP_FAN_T_START, 60) == FWP_W_RANGE && fwp_set(FWP_FAN_MOTION_MIN, 241) == FWP_W_RANGE && fwp_set(FWP_FAN_MOTION_MIN, 0) == FWP_W_OK,
        "protection bounds enforced: hold-off / latch count / ramp-back not 0, fan start <= 50 degC, motion floor <= 240 (0 allowed)");
  fwp_defaults();
  CHECK(fwp_meta[FWP_ILIM_L].def == 0 && fwp_meta[FWP_FLIPPER_MIN].def == 0 && fwp_meta[FWP_LOWV_WARN].def == 0, "ILIM / flipper min / low-V default off (20003 behaviour)");
  CHECK(fwp_meta[FWP_SP_ACCEL].def == 20000 && fwp_meta[FWP_SP_ACCEL].min == 2000 && fwp_meta[FWP_SP_DECEL].def == 28000 &&
        fwp_meta[FWP_OL_RAMP].def == 660 && fwp_meta[FWP_U_SLEW].def == 660 && fwp_meta[FWP_U_SLEW].min > 0 && fwp_meta[FWP_SP_SCALE].max == 5000,
        "20007 defaults: SP_ACCEL 20000 (min 2000, no 0), SP_DECEL 28000, OL_RAMP 660, U_SLEW 660 (no 0), SP_SCALE max 5000");
  CHECK(fwp_set(FWP_SP_ACCEL, 0) == FWP_W_RANGE && fwp_set(FWP_U_SLEW, 0) == FWP_W_RANGE && fwp_set(FWP_SP_DECEL, 0) == FWP_W_OK &&
        fwp_set(FWP_SP_SCALE, 3521) == FWP_W_OK, "SP_ACCEL 0 and U_SLEW 0 refused; SP_DECEL 0 allowed; SP_SCALE 3521 (40 steps per m/s) accepted");
  fwp_defaults();

  /* --- boot with nothing stored ----------------------------------------- */
  ee_erase(); fwp_load();
  ok = 1; for (i = 0; i < FWP_COUNT; i++) if (fwp_val[i] != fwp_meta[i].def) ok = 0;
  CHECK(ok && (fwp_status & FWP_S_NO_TABLE) && !(fwp_status & FWP_S_FALLBACK), "empty DEE: defaults, NO_TABLE, no fault bit");

  /* --- bounds ------------------------------------------------------------ */
  CHECK(fwp_set(FWP_WATCHDOG_MS, 99) == FWP_W_RANGE && fwp_val[FWP_WATCHDOG_MS] == 333, "below min rejected, value kept");
  CHECK(fwp_set(FWP_WATCHDOG_MS, 1001) == FWP_W_RANGE && fwp_val[FWP_WATCHDOG_MS] == 333, "above max rejected, value kept");
  CHECK(fwp_set(FWP_BAT_OC_TRIP, 600) == FWP_W_RANGE, "battery trip cannot be raised above 512");
  CHECK(fwp_set(FWP_COUNT, 1) == FWP_W_BAD_ID, "unknown id rejected");
  CHECK(fwp_set(FWP_WATCHDOG_MS, 100) == FWP_W_OK && fwp_set(FWP_WATCHDOG_MS, 1000) == FWP_W_OK, "min and max accepted");
  fwp_defaults();

  /* --- 3-frame write: applied only when complete, by the main loop ------- */
  wr(FWP_KS_L, 700);
  CHECK(fwp_val[FWP_KS_L] == 640, "complete sequence not applied before fwp_service (ISR only posts)");
  CHECK(fwp_service() == 1 && fwp_val[FWP_KS_L] == 700 && last_result() == FWP_W_OK && (reg(106) >> 8) == FWP_KS_L, "applied by fwp_service, reg 106 = id/OK");
  CHECK(reg(160 + 2 * FWP_KS_L) == 700, "readback reg 160+2*id");
  CHECK(fwp_status & FWP_S_DIRTY, "RAM differs from DEE: DIRTY");
  wc = reg(108);
  wr(FWP_WATCHDOG_MS, 50); fwp_service();
  CHECK(fwp_val[FWP_WATCHDOG_MS] == 333 && last_result() == FWP_W_RANGE && reg(108) == wc + 1, "out-of-range write via frames: RANGE, value kept, counter +1");
  wr(77, 1); fwp_service(); CHECK(last_result() == FWP_W_BAD_ID, "bad id via frames: BAD_ID");

  /* partial / broken sequences */
  before = fwp_val[FWP_KP]; wc = reg(108);
  fwp_link_frame(FWP_CMD_SELECT, FWP_KP, 1); fwp_link_frame(10, 40, 1); fwp_link_frame(FWP_CMD_HI, 0, 1); fwp_link_frame(FWP_CMD_LO, 9, 1);
  CHECK(fwp_service() == 0 && fwp_val[FWP_KP] == before && reg(108) == wc, "select, read, hi, lo: nothing written, silent");
  fwp_link_frame(FWP_CMD_SELECT, FWP_KP, 1); fwp_link_frame(FWP_CMD_HI, 0, 1); fwp_link_frame(10, 40, 1); fwp_link_frame(FWP_CMD_LO, 9, 1);
  fwp_service(); CHECK(fwp_val[FWP_KP] == before && last_result() == FWP_W_ABORTED, "select, hi, other frame, lo: ABORTED, nothing written");
  fwp_link_frame(FWP_CMD_SELECT, FWP_KP, 1); fwp_link_frame(FWP_CMD_HI, 0, 1); fwp_link_abort(); fwp_link_frame(FWP_CMD_LO, 9, 1);
  fwp_service(); CHECK(fwp_val[FWP_KP] == before && last_result() == FWP_W_ABORTED, "bad frame between hi and lo: ABORTED");
  fwp_link_frame(FWP_CMD_HI, 0, 1); fwp_link_frame(FWP_CMD_LO, 9, 1); fwp_service();
  CHECK(fwp_val[FWP_KP] == before, "hi/lo without select: nothing");
  fwp_link_frame(FWP_CMD_SELECT, FWP_KP, 1); fwp_link_frame(FWP_CMD_LO, 9, 1); fwp_service();
  CHECK(fwp_val[FWP_KP] == before, "select then lo (hi missing): nothing");
  fwp_link_frame(FWP_CMD_SELECT, FWP_KP, 1); fwp_link_frame(FWP_CMD_HI, 0, 0); fwp_link_frame(FWP_CMD_LO, 9, 1);
  fwp_service(); CHECK(fwp_val[FWP_KP] == before && last_result() == FWP_W_NOT_NEUTRAL, "motor byte not 125 during the sequence: NOT_NEUTRAL");
  fwp_link_frame(FWP_CMD_SELECT, FWP_KP, 1); fwp_link_frame(FWP_CMD_SELECT, FWP_KI, 1); fwp_link_frame(FWP_CMD_HI, 0, 1); fwp_link_frame(FWP_CMD_LO, 99, 1);
  fwp_service(); CHECK(fwp_val[FWP_KP] == before && fwp_val[FWP_KI] == 99, "re-select: the last selected id is written");
  fwp_defaults();

  /* metadata via select */
  fwp_link_frame(FWP_CMD_SELECT, FWP_WATCHDOG_MS, 1); fwp_link_frame(10, 142, 1);
  CHECK(reg(140) == FWP_WATCHDOG_MS && reg(142) == 100 && reg(144) == 1000 && reg(146) == 333, "regs 140..146: selected id, min, max, default");
  fwp_link_frame(FWP_CMD_SELECT, 200, 1);
  CHECK(reg(142) == 0x8000u, "metadata of an unknown id = 0x8000");
  CHECK(reg(161) == 0x8000u && (160 + 2 * FWP_COUNT > 255 || reg((uint8_t)(160 + 2 * FWP_COUNT)) == 0x8000u) && reg(1) == 0x8000u && reg(64) == 0x8000u, "odd / out-of-table / legacy-unused regs not handled");
  CHECK(reg(102) == FWP_LAYOUT_WORD, "reg 102 = layout word");

  /* --- save / load -------------------------------------------------------- */
  ee_erase(); fwp_load(); fwp_set(FWP_KS_L, 650); fwp_set(FWP_KV_R, 2000);
  CHECK(fwp_save() == FWP_SAVE_OK && (reg(138) & 0xFF) == FWP_SAVE_OK && !(fwp_status & FWP_S_DIRTY), "save OK, not dirty");
  CHECK(ee_writes == FWP_COUNT + 2 && fwp_ee_read(FWP_EE_BASE) == FWP_LAYOUT_WORD, "first save: N values + layout + CRC in bank 1");
  CHECK(!ee_set[0] && !ee_set[1] && !ee_set[2], "flipper offset words (bank 0, 0..2) untouched");
  fwp_defaults(); fwp_load();
  CHECK((fwp_status & FWP_S_LOADED) && fwp_val[FWP_KS_L] == 650 && fwp_val[FWP_KV_R] == 2000 && !(fwp_status & FWP_S_DIRTY), "reboot: table loaded");
  ee_writes = 0; fwp_set(FWP_KP, 123); fwp_save();
  CHECK(ee_writes == 2, "second save writes only the changed value and the CRC (DEE wear)");
  /* CRC fallback */
  ee_mem[FWP_EE_BASE + 1 + FWP_KI] ^= 0x0001;
  fwp_load();
  CHECK((fwp_status & FWP_S_CRC_FAIL) && fwp_val[FWP_KP] == fwp_meta[FWP_KP].def && fwp_val[FWP_KS_L] == fwp_meta[FWP_KS_L].def, "one flipped bit: CRC_FAIL, all defaults");
  /* layout mismatch */
  ee_erase(); fwp_load(); fwp_set(FWP_KP, 200); fwp_save(); ee_mem[FWP_EE_BASE] = (2u << 8) | FWP_COUNT; fwp_load();
  CHECK((fwp_status & FWP_S_LAYOUT_FAIL) && fwp_val[FWP_KP] == fwp_meta[FWP_KP].def, "other layout version: LAYOUT_FAIL, defaults");
  /* stored value out of bounds with a valid CRC */
  ee_erase(); fwp_load(); fwp_save();
  { uint16_t crc = 0xFFFF; ee_mem[FWP_EE_BASE + 1 + FWP_WATCHDOG_MS] = 5000;
    crc = fwp_crc16(crc, FWP_LAYOUT_WORD); for (i = 0; i < FWP_COUNT; i++) crc = fwp_crc16(crc, ee_mem[FWP_EE_BASE + 1 + i]);
    ee_mem[FWP_EE_BASE + 1 + FWP_COUNT] = crc; }
  fwp_load();
  CHECK((fwp_status & FWP_S_RANGE_FAIL) && fwp_val[FWP_WATCHDOG_MS] == 333, "stored value out of range (CRC valid): RANGE_FAIL, defaults");
  /* power lost in the middle of a save */
  ee_erase(); fwp_load(); fwp_set(FWP_KP, 200); fwp_save();
  ee_writes = 0; ee_fail_after = 1; fwp_set(FWP_KP, 300); fwp_set(FWP_KI, 300); fwp_save();
  ee_fail_after = -1; fwp_load();
  CHECK((fwp_status & FWP_S_CRC_FAIL) && fwp_val[FWP_KP] == fwp_meta[FWP_KP].def, "save interrupted after 1 of 3 words: CRC fail at boot, defaults (never a mixed table)");
  /* write error */
  ee_erase(); fwp_load(); fwp_set(FWP_KP, 222); ee_write_error = 1;
  CHECK(fwp_save() == FWP_SAVE_WRITE_ERR && (fwp_status & FWP_S_SAVE_FAIL) && (fwp_status & FWP_S_DIRTY), "DEE write error: SAVE_FAIL, still dirty");
  ee_write_error = 0;
  /* CRC-16/CCITT-FALSE reference: words 0x3132 0x3334 0x3536 0x3738 ("12345678") */
  { uint16_t c = 0xFFFF; c = fwp_crc16(c, 0x3132); c = fwp_crc16(c, 0x3334); c = fwp_crc16(c, 0x3536); c = fwp_crc16(c, 0x3738);
    CHECK(c == CRC_REF_12345678, "CRC-16/CCITT-FALSE matches an independent implementation"); }

  /* --- 20007: a table saved by 20004..20006 (layout 0x0117, 23 values) --- */
  { uint16_t old[23], crc = 0xFFFF; int k;
    ee_erase();
    for (k = 0; k < 23; k++) old[k] = fwp_meta[k].def;
    old[FWP_KV_L] = 1868; old[FWP_KV_R] = 1879; old[FWP_SP_ACCEL] = 0; old[FWP_SP_DECEL] = 0;   /* the 20006 "off" */
    crc = fwp_crc16(crc, 0x0117u);
    for (k = 0; k < 23; k++) { ee_mem[FWP_EE_BASE + 1 + k] = old[k]; ee_set[FWP_EE_BASE + 1 + k] = 1; crc = fwp_crc16(crc, old[k]); }
    ee_mem[FWP_EE_BASE] = 0x0117u; ee_set[FWP_EE_BASE] = 1;
    ee_mem[FWP_EE_BASE + 24] = crc; ee_set[FWP_EE_BASE + 24] = 1;
    fwp_load();
    CHECK((fwp_status & FWP_S_LOADED) && (fwp_status & FWP_S_MIGRATED) && (fwp_status & FWP_S_DIRTY) && !(fwp_status & FWP_S_FALLBACK),
          "20007: 0x0117 table loads: LOADED | MIGRATED | DIRTY, no fault bit");
    CHECK(fwp_val[FWP_KV_L] == 1868 && fwp_val[FWP_KV_R] == 1879 && fwp_val[FWP_OL_RAMP] == 660 && fwp_val[FWP_U_SLEW] == 660,
          "20007: stored values keep their ids, new ids at defaults");
    CHECK(fwp_val[FWP_OC_LATCH_N] == 3 && fwp_val[FWP_FAN_T_START] == 40 && fwp_val[FWP_FAN_MOTION_MIN] == 120, "20007: protection ids at defaults after migration");
    CHECK(fwp_val[FWP_SP_ACCEL] == 20000 && fwp_val[FWP_SP_DECEL] == 28000, "20007: an old table's slew 0 (= old default) becomes the 20007 default");
    CHECK(reg(102) == EXP_LAYOUT, "reg 102 reports the running layout 0x0120 (20008-cl: 0x012E)");
    CHECK(fwp_save() == FWP_SAVE_OK && fwp_ee_read(FWP_EE_BASE) == EXP_LAYOUT, "save after migration writes the running layout");
    fwp_load();
    CHECK((fwp_status & FWP_S_LOADED) && !(fwp_status & FWP_S_MIGRATED) && !(fwp_status & FWP_S_DIRTY) && fwp_val[FWP_KV_R] == 1879,
          "next boot: 0x0120 table LOADED, not migrated, not dirty");
    /* an old table with a bad CRC still falls back to defaults */
    ee_erase();
    for (k = 0; k < 23; k++) { ee_mem[FWP_EE_BASE + 1 + k] = old[k]; ee_set[FWP_EE_BASE + 1 + k] = 1; }
    ee_mem[FWP_EE_BASE] = 0x0117u; ee_set[FWP_EE_BASE] = 1; ee_mem[FWP_EE_BASE + 24] = (uint16_t)(crc ^ 1u); ee_set[FWP_EE_BASE + 24] = 1;
    fwp_load();
    CHECK((fwp_status & FWP_S_CRC_FAIL) && fwp_val[FWP_KV_L] == fwp_meta[FWP_KV_L].def, "0x0117 table with a bad CRC: CRC_FAIL, defaults");
    /* save to 0x0120 interrupted at any word over an old table: the old CRC slot (279) is overwritten by id 23 */
    ee_erase();
    for (k = 0; k < 23; k++) { ee_mem[FWP_EE_BASE + 1 + k] = old[k]; ee_set[FWP_EE_BASE + 1 + k] = 1; }
    ee_mem[FWP_EE_BASE] = 0x0117u; ee_set[FWP_EE_BASE] = 1; ee_mem[FWP_EE_BASE + 24] = crc; ee_set[FWP_EE_BASE + 24] = 1;
    fwp_load(); fwp_set(FWP_KP, 151);
    { int cut; int bad = 0;
      for (cut = 0; cut <= FWP_COUNT + 2; cut++) {
        int kk; uint16_t mem[60]; uint8_t set[60];
        for (kk = 0; kk < 60; kk++) { mem[kk] = ee_mem[FWP_EE_BASE + kk]; set[kk] = ee_set[FWP_EE_BASE + kk]; }
        ee_writes = 0; ee_fail_after = cut; fwp_save(); ee_fail_after = -1;
        fwp_load();
        if (!((fwp_status & FWP_S_LOADED) && (fwp_val[FWP_KP] == 151 || fwp_val[FWP_KP] == KP_OLD_MIGRATED) && fwp_val[FWP_KV_L] == 1868) &&
            !((fwp_status & FWP_S_CRC_FAIL) && fwp_val[FWP_KP] == fwp_meta[FWP_KP].def && fwp_val[FWP_KV_L] == fwp_meta[FWP_KV_L].def)) bad++;
        for (kk = 0; kk < 60; kk++) { ee_mem[FWP_EE_BASE + kk] = mem[kk]; ee_set[FWP_EE_BASE + kk] = set[kk]; }
        fwp_load(); fwp_set(FWP_KP, 151);
      }
      CHECK(bad == 0, "20007: first 0x0120 save over a 0x0117 table cut after any word: old, new or defaults + CRC_FAIL, never mixed"); }
  }

#ifdef FWP_HAS_CL_PRECISION
  /* --- 20008-cl: ids 32..45, migration from the 20007 table (0x0120, 32 values) --- */
  CHECK(FWP_EST_EDGES == 32 && FWP_CL_FLAGS == 45 && 160 + 2 * FWP_CL_FLAGS <= 254,
        "20008: ids 32..45 appended; the last readback register 250 fits the 8-bit register number");
  CHECK(fwp_meta[FWP_KP].def == 250 && fwp_meta[FWP_EST_EDGES].def == 6 && fwp_meta[FWP_EST_WIN_MS].def == 40 &&
        fwp_meta[FWP_EST_DECAY].def == 150 && fwp_meta[FWP_KS_RUN_L].def == 606 && fwp_meta[FWP_KS_RUN_R].def == 621 &&
        fwp_meta[FWP_KS_RUN_L_REV].def == 596 && fwp_meta[FWP_KS_RUN_R_REV].def == 625 && fwp_meta[FWP_KA].def == 900 &&
        fwp_meta[FWP_V_BREAK].def == 0 && fwp_meta[FWP_KV_HI].def == 0 && fwp_meta[FWP_KP_LO].def == 0 && fwp_meta[FWP_CL_FLAGS].def == EXP_CL_DEF,
        "20008 defaults: KP 250, estimate 6 edges / 40 ms / 1.5 periods, running kS 60.6/62.1/59.6/62.5, KA 900, CL_FLAGS 3 (2.0.9: 15), the rest off");
  CHECK(fwp_set(FWP_EST_EDGES, 8) == FWP_W_RANGE && fwp_set(FWP_EST_DECAY, 99) == FWP_W_RANGE && fwp_set(FWP_CL_FLAGS, (uint16_t)(fwp_meta[FWP_CL_FLAGS].max + 1u)) == FWP_W_RANGE &&
        fwp_set(FWP_EST_WIN_MS, 4) == FWP_W_RANGE && fwp_set(FWP_EST_EDGES, 0) == FWP_W_OK && fwp_set(FWP_CL_FLAGS, 0) == FWP_W_OK,
        "20008 bounds: EST_EDGES <= 7, EST_DECAY >= 100, EST_WIN_MS >= 5, CL_FLAGS above its max refused (2.0.8: 3; 2.0.9: 511); 0 (= 20007 behaviour) accepted");
  /* 2.0.9 */
#ifdef FWP_IS_20009
#ifdef FWP_HAS_BATCH3
  CHECK(fwp_meta[FWP_TACH_FAULT_U].def == 400 && fwp_meta[FWP_CL_FLAGS].max == 511 && fwp_meta[FWP_CL_FLAGS].def == EXP_CL_DEF &&
        FWP_LAYOUT_WORD == 0x0130u && FWP_FLIP_RAMP == 46 && FWP_BAT_ILIM_PCT == 47 && 160 + 2 * FWP_BAT_ILIM_PCT == 254 &&
        fwp_set(FWP_CL_FLAGS, 511) == FWP_W_OK && fwp_set(FWP_CL_FLAGS, 512) == FWP_W_RANGE && fwp_set(FWP_CL_FLAGS, 3) == FWP_W_OK,
        "2.0.9: CL_FLAGS 0..511 (bit 4 thermal derate, bits 5..7, bit 8 low-voltage derate), default 15 (3 in development images); ids 46/47 = FLIP_RAMP / BAT_ILIM_PCT, readback regs 252 / 254 (the last two), layout 0x0130");
  CHECK(fwp_meta[FWP_FLIP_RAMP].def == 248 && fwp_meta[FWP_FLIP_RAMP].min == 50 && fwp_meta[FWP_FLIP_RAMP].max == 2000 &&
        fwp_meta[FWP_BAT_ILIM_PCT].def == 80 && fwp_meta[FWP_BAT_ILIM_PCT].min == 50 && fwp_meta[FWP_BAT_ILIM_PCT].max == 95 &&
        fwp_meta[FWP_BAT_OC_TRIP].def == 512 && fwp_meta[FWP_BAT_OC_TRIP].max == 512 &&
        fwp_set(FWP_BAT_ILIM_PCT, 96) == FWP_W_RANGE && fwp_set(FWP_BAT_ILIM_PCT, 49) == FWP_W_RANGE && fwp_set(FWP_FLIP_RAMP, 49) == FWP_W_RANGE,
        "2.0.9: FLIP_RAMP 248 (50..2000), BAT_ILIM_PCT 80 (50..95, never >= the trip), BAT_OC_TRIP still 512 max");
  fwp_defaults();
  CHECK(reg(252) == 248 && reg(254) == 80 && 160 + 2 * FWP_COUNT == 256, "2.0.9: regs 252 / 254 read ids 46 / 47; the table now ends at the last 8-bit register");
  /* a stored 20008 table (0x012E, 46 values): values kept, KP 150 kept (it is a 20008 choice), ids 46..47 default */
  { uint16_t old[46], crc = 0xFFFF; int k;
    ee_erase();
    for (k = 0; k < 46; k++) old[k] = fwp_meta[k].def;
    old[FWP_KP] = 150; old[FWP_TACH_FAULT_U] = 150; old[FWP_KV_L] = 1868; old[FWP_CL_FLAGS] = 15;
    crc = fwp_crc16(crc, 0x012Eu);
    for (k = 0; k < 46; k++) { ee_mem[FWP_EE_BASE + 1 + k] = old[k]; ee_set[FWP_EE_BASE + 1 + k] = 1; crc = fwp_crc16(crc, old[k]); }
    ee_mem[FWP_EE_BASE] = 0x012Eu; ee_set[FWP_EE_BASE] = 1;
    ee_mem[FWP_EE_BASE + 47] = crc; ee_set[FWP_EE_BASE + 47] = 1;
    fwp_load();
    CHECK((fwp_status & FWP_S_LOADED) && (fwp_status & FWP_S_MIGRATED) && (fwp_status & FWP_S_DIRTY) && !(fwp_status & FWP_S_FALLBACK),
          "2.0.9: 0x012E table loads: LOADED | MIGRATED | DIRTY, no fault bit");
    CHECK(fwp_val[FWP_KP] == 150 && fwp_val[FWP_TACH_FAULT_U] == 150 && fwp_val[FWP_KV_L] == 1868 && fwp_val[FWP_CL_FLAGS] == 15 &&
          fwp_val[FWP_FLIP_RAMP] == 248 && fwp_val[FWP_BAT_ILIM_PCT] == 80,
          "2.0.9: 20008 values kept (KP 150 NOT migrated to 250, TACH_FAULT_U 150 kept), ids 46..47 at defaults");
    CHECK(fwp_save() == FWP_SAVE_OK && fwp_ee_read(FWP_EE_BASE) == 0x0130u, "2.0.9: save after migration writes 0x0130");
    fwp_load();
    CHECK((fwp_status & FWP_S_LOADED) && !(fwp_status & FWP_S_MIGRATED) && fwp_val[FWP_KP] == 150, "2.0.9: next boot: 0x0130 table, not migrated");
    ee_erase();
    for (k = 0; k < 46; k++) { ee_mem[FWP_EE_BASE + 1 + k] = old[k]; ee_set[FWP_EE_BASE + 1 + k] = 1; }
    ee_mem[FWP_EE_BASE] = 0x012Eu; ee_set[FWP_EE_BASE] = 1; ee_mem[FWP_EE_BASE + 47] = (uint16_t)(crc ^ 4u); ee_set[FWP_EE_BASE + 47] = 1;
    fwp_load();
    CHECK((fwp_status & FWP_S_CRC_FAIL) && fwp_val[FWP_KV_L] == fwp_meta[FWP_KV_L].def, "2.0.9: 0x012E table with a bad CRC: CRC_FAIL, defaults");
    ee_mem[FWP_EE_BASE + 47] = crc;
    fwp_load(); fwp_set(FWP_KI, 61);
    { int cut, bad = 0;
      for (cut = 0; cut <= FWP_COUNT + 2; cut++) {
        int kk; uint16_t mem[60]; uint8_t set[60];
        for (kk = 0; kk < 60; kk++) { mem[kk] = ee_mem[FWP_EE_BASE + kk]; set[kk] = ee_set[FWP_EE_BASE + kk]; }
        ee_writes = 0; ee_fail_after = cut; fwp_save(); ee_fail_after = -1;
        fwp_load();
        if (!((fwp_status & FWP_S_LOADED) && (fwp_val[FWP_KI] == 61 || fwp_val[FWP_KI] == 60) && fwp_val[FWP_KV_L] == 1868) &&
            !((fwp_status & FWP_S_CRC_FAIL) && fwp_val[FWP_KV_L] == fwp_meta[FWP_KV_L].def)) bad++;
        for (kk = 0; kk < 60; kk++) { ee_mem[FWP_EE_BASE + kk] = mem[kk]; ee_set[FWP_EE_BASE + kk] = set[kk]; }
        fwp_load(); fwp_set(FWP_KI, 61);
      }
      CHECK(bad == 0, "2.0.9: first 0x0130 save over a 0x012E table cut after any word: old, new or defaults + CRC_FAIL, never mixed"); }
  }
#ifdef FWP_CL_FLAGS_20008_BITS
  /* 2.0.9 release: CL_FLAGS default 15.  Upgrade rule: a 0x012E (2.0.8) table could only hold bits 0/1, so on
   * migration bits 2/3 take the new default and the stored bits 0/1 are kept (3 -> 15, 0 -> 12, 1 -> 13, 2 -> 14);
   * a value stored in a 0x0130 table is kept as it is, 3 included. */
  fwp_defaults();
  CHECK(fwp_val[FWP_CL_FLAGS] == 15 && fwp_meta[FWP_CL_FLAGS].def == 15 && FWP_CL_FLAGS_20008_BITS == 3u,
        "release: CL_FLAGS default 15 (fwp_defaults / cmd defaults)");
  { uint8_t h; fwp_link_frame(FWP_CMD_SELECT, FWP_CL_FLAGS, 1); fwp_link_abort();
    CHECK(fwp_register(146, &h) == 15 && h, "release: reg 146 reports the CL_FLAGS default 15"); }
  { static const uint16_t in[4] = { 3, 0, 1, 2 }, want[4] = { 15, 12, 13, 14 };
    uint16_t old[46], crc; int k, c, good = 1;
    for (c = 0; c < 4; c++) {
      ee_erase(); crc = 0xFFFF;
      for (k = 0; k < 46; k++) old[k] = fwp_meta[k].def;
      old[FWP_CL_FLAGS] = in[c]; old[FWP_KV_L] = 1868;
      crc = fwp_crc16(crc, 0x012Eu);
      for (k = 0; k < 46; k++) { ee_mem[FWP_EE_BASE + 1 + k] = old[k]; ee_set[FWP_EE_BASE + 1 + k] = 1; crc = fwp_crc16(crc, old[k]); }
      ee_mem[FWP_EE_BASE] = 0x012Eu; ee_set[FWP_EE_BASE] = 1;
      ee_mem[FWP_EE_BASE + 47] = crc; ee_set[FWP_EE_BASE + 47] = 1;
      fwp_load();
      if (!((fwp_status & FWP_S_LOADED) && (fwp_status & FWP_S_MIGRATED) && (fwp_status & FWP_S_DIRTY) &&
            !(fwp_status & FWP_S_FALLBACK) && fwp_val[FWP_CL_FLAGS] == want[c] && fwp_val[FWP_KV_L] == 1868)) good = 0;
      fwp_load();   /* not saved yet: the next boot migrates the same way */
      if (fwp_val[FWP_CL_FLAGS] != want[c] || !(fwp_status & FWP_S_MIGRATED)) good = 0;
      if (fwp_save() != FWP_SAVE_OK || fwp_ee_read(FWP_EE_BASE) != 0x0130u || fwp_ee_read(FWP_EE_BASE + 1 + FWP_CL_FLAGS) != want[c]) good = 0;
      fwp_load();
      if (!((fwp_status & FWP_S_LOADED) && !(fwp_status & FWP_S_MIGRATED) && !(fwp_status & FWP_S_DIRTY) && fwp_val[FWP_CL_FLAGS] == want[c])) good = 0;
    }
    CHECK(good, "release: 0x012E table CL_FLAGS 3/0/1/2 -> 15/12/13/14 (bits 2/3 on, stored bits 0/1 kept), MIGRATED | DIRTY; same on a reboot before saving; saved as 0x0130 and kept");
  }
  { static const uint16_t in[5] = { 3, 0, 1, 7, 511 };
    uint16_t v[48], crc; int k, c, good = 1;
    for (c = 0; c < 5; c++) {
      ee_erase(); crc = 0xFFFF;
      for (k = 0; k < 48; k++) v[k] = fwp_meta[k].def;
      v[FWP_CL_FLAGS] = in[c];
      crc = fwp_crc16(crc, 0x0130u);
      for (k = 0; k < 48; k++) { ee_mem[FWP_EE_BASE + 1 + k] = v[k]; ee_set[FWP_EE_BASE + 1 + k] = 1; crc = fwp_crc16(crc, v[k]); }
      ee_mem[FWP_EE_BASE] = 0x0130u; ee_set[FWP_EE_BASE] = 1;
      ee_mem[FWP_EE_BASE + 49] = crc; ee_set[FWP_EE_BASE + 49] = 1;
      fwp_load();
      if (!((fwp_status & FWP_S_LOADED) && !(fwp_status & FWP_S_MIGRATED) && !(fwp_status & FWP_S_DIRTY) &&
            fwp_val[FWP_CL_FLAGS] == in[c])) good = 0;
    }
    CHECK(good, "release: a CL_FLAGS value stored in a 0x0130 table (3, 0, 1, 7, 511) is kept, not migrated, not dirty");
  }
  {   /* an explicit write of 3 on 2.0.9, saved, survives a reboot */
    ee_erase(); fwp_defaults();
    CHECK(fwp_set(FWP_CL_FLAGS, 3) == FWP_W_OK && fwp_save() == FWP_SAVE_OK, "release: CL_FLAGS 3 written and saved on 2.0.9");
    fwp_val[FWP_CL_FLAGS] = 15; fwp_load();
    CHECK((fwp_status & FWP_S_LOADED) && !(fwp_status & FWP_S_MIGRATED) && fwp_val[FWP_CL_FLAGS] == 3, "release: ... and is 3 after the next boot");
  }
  { uint16_t old[32], crc = 0xFFFF; int k;   /* a 2.0.7 table (no CL_FLAGS id): the default, 15 */
    ee_erase();
    for (k = 0; k < 32; k++) old[k] = fwp_meta[k].def;
    crc = fwp_crc16(crc, 0x0120u);
    for (k = 0; k < 32; k++) { ee_mem[FWP_EE_BASE + 1 + k] = old[k]; ee_set[FWP_EE_BASE + 1 + k] = 1; crc = fwp_crc16(crc, old[k]); }
    ee_mem[FWP_EE_BASE] = 0x0120u; ee_set[FWP_EE_BASE] = 1; ee_mem[FWP_EE_BASE + 33] = crc; ee_set[FWP_EE_BASE + 33] = 1;
    fwp_load();
    CHECK((fwp_status & FWP_S_MIGRATED) && fwp_val[FWP_CL_FLAGS] == 15, "release: a 0x0120 table (no CL_FLAGS) migrates with CL_FLAGS 15");
    ee_erase(); fwp_load();
    CHECK((fwp_status & FWP_S_NO_TABLE) && fwp_val[FWP_CL_FLAGS] == 15, "release: no stored table (erased by a PICkit): CL_FLAGS 15");
  }
#endif
#endif
#endif
  fwp_defaults();
  { uint16_t old[32], crc = 0xFFFF; int k;
    ee_erase();
    for (k = 0; k < 32; k++) old[k] = fwp_meta[k].def;
    old[FWP_KP] = 150; old[FWP_KV_L] = 1868; old[FWP_MEAS_ALPHA] = 800; old[FWP_U_SLEW] = 2000;
    crc = fwp_crc16(crc, 0x0120u);
    for (k = 0; k < 32; k++) { ee_mem[FWP_EE_BASE + 1 + k] = old[k]; ee_set[FWP_EE_BASE + 1 + k] = 1; crc = fwp_crc16(crc, old[k]); }
    ee_mem[FWP_EE_BASE] = 0x0120u; ee_set[FWP_EE_BASE] = 1;
    ee_mem[FWP_EE_BASE + 33] = crc; ee_set[FWP_EE_BASE + 33] = 1;
    fwp_load();
    CHECK((fwp_status & FWP_S_LOADED) && (fwp_status & FWP_S_MIGRATED) && (fwp_status & FWP_S_DIRTY) && !(fwp_status & FWP_S_FALLBACK),
          "20008: 0x0120 table loads: LOADED | MIGRATED | DIRTY, no fault bit");
    CHECK(fwp_val[FWP_KV_L] == 1868 && fwp_val[FWP_MEAS_ALPHA] == 800 && fwp_val[FWP_U_SLEW] == 2000 && fwp_val[FWP_KP] == 250 &&
          fwp_val[FWP_EST_EDGES] == 6 && fwp_val[FWP_CL_FLAGS] == EXP_CL_DEF && fwp_val[FWP_SP_ACCEL] == 20000,
          "20008: 20007 values kept (KP 150 = old default -> 250), ids 32..45 at defaults");
    ee_mem[FWP_EE_BASE + 33] = (uint16_t)(crc ^ 0x0100u);
    fwp_load();
    CHECK((fwp_status & FWP_S_CRC_FAIL) && fwp_val[FWP_KV_L] == fwp_meta[FWP_KV_L].def, "20008: 0x0120 table with a bad CRC: CRC_FAIL, defaults");
    ee_mem[FWP_EE_BASE + 33] = crc;
    fwp_load(); fwp_set(FWP_KI, 61);
    { int cut, bad = 0;
      for (cut = 0; cut <= FWP_COUNT + 2; cut++) {
        int kk; uint16_t mem[60]; uint8_t set[60];
        for (kk = 0; kk < 60; kk++) { mem[kk] = ee_mem[FWP_EE_BASE + kk]; set[kk] = ee_set[FWP_EE_BASE + kk]; }
        ee_writes = 0; ee_fail_after = cut; fwp_save(); ee_fail_after = -1;
        fwp_load();
        if (!((fwp_status & FWP_S_LOADED) && (fwp_val[FWP_KI] == 61 || fwp_val[FWP_KI] == 60) && fwp_val[FWP_KV_L] == 1868) &&
            !((fwp_status & FWP_S_CRC_FAIL) && fwp_val[FWP_KV_L] == fwp_meta[FWP_KV_L].def)) bad++;
        for (kk = 0; kk < 60; kk++) { ee_mem[FWP_EE_BASE + kk] = mem[kk]; ee_set[FWP_EE_BASE + kk] = set[kk]; }
        fwp_load(); fwp_set(FWP_KI, 61);
      }
      CHECK(bad == 0, "20008: first 0x012E save over a 0x0120 table cut after any word: old, new or defaults + CRC_FAIL, never mixed"); }
  }
#endif

  /* --- save / defaults requests (arming is tested through the parser in test_link_v2) */
  ee_erase(); fwp_load(); fwp_set(FWP_KP, 321);
  fwp_request_save(); fwp_service();
  CHECK(fwp_ee_read(FWP_EE_BASE + 1 + FWP_KP) == 321 && (reg(138) >> 8) >= 1, "save request executed by fwp_service");
  fwp_request_defaults(); CHECK(fwp_service() == 1 && fwp_val[FWP_KP] == fwp_meta[FWP_KP].def && (fwp_status & FWP_S_DIRTY), "defaults request: RAM defaults, dirty (not saved)");
  fwp_load(); CHECK(fwp_val[FWP_KP] == 321, "defaults were RAM-only: reboot restores the saved table");

  printf(fails ? "\n%d FAILURES\n" : "\nALL PASS\n", fails);
  return fails != 0;
}
