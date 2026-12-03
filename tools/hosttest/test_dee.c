/* 20005: fw_params.c on top of the REAL "DEE Emulation 16-bit.c", with a
 * program-memory model (dee_flash_sim.c) that can cut the power after any
 * flash operation.  Boots are cold (RAM random) or warm (RAM keeps the
 * previous contents, e.g. the all-zero table the bench saw).
 * Checks: a boot never leaves status 0, zeros or out-of-range values live;
 * an interrupted save gives the old table, the new table or defaults with a
 * fault bit, never a mix; the DEE accepts and loads a new save afterwards. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fw_params.h"
#include "DEE Emulation 16-bit.h"
#include "dee_flash_sim.h"

unsigned char DataEEInit(void);
unsigned int DataEERead(unsigned int addr);
unsigned char DataEEWrite(unsigned int data, unsigned int addr);

uint16_t fwp_ee_read(uint16_t a){ return (uint16_t)DataEERead(a); }
uint8_t  fwp_ee_write(uint16_t v, uint16_t a){ return DataEEWrite(v, a); }
uint8_t  fwp_ee_init(void){ return DataEEInit(); }
uint8_t  fwp_ee_error(void){
  uint8_t e = dataEEFlags.expiredPage || dataEEFlags.packBeforeInit || dataEEFlags.packSkipped ||
              dataEEFlags.IllegalAddress || dataEEFlags.pageCorrupt || dataEEFlags.writeError;
  dataEEFlags.val = 0; return e;
}

/* flipper offset id 64 lives in bank 0 on the robot; not exercised here */
uint8_t  fwp_flipper_offset_write(uint16_t v){ return v < 360u ? FWP_W_OK : FWP_W_RANGE; }
uint16_t fwp_flipper_offset_read(void){ return 0x8000u; }

static int fails = 0;
#define CHECK(c,m) do{ if(!(c)){printf("FAIL: %s (line %d)\n",m,__LINE__);fails++;} else printf("ok  : %s\n",m);}while(0)

static int in_range(void){ int i; for (i = 0; i < FWP_COUNT; i++) if (fwp_val[i] < fwp_meta[i].min || fwp_val[i] > fwp_meta[i].max) return 0; return 1; }
static int equals(const uint16_t *t){ return memcmp(fwp_val, t, sizeof fwp_val) == 0; }
static int is_defaults(void){ int i; for (i = 0; i < FWP_COUNT; i++) if (fwp_val[i] != fwp_meta[i].def) return 0; return 1; }

/* the firmware boot order: read_stored_angle_offset() (DataEEInit + 3 reads
 * of bank 0) then fwp_load().  warm = RAM still holds the broken state. */
static void boot(int warm){
  int i;
  memset(&dataEEFlags, 0, sizeof dataEEFlags);   /* .bss */
  for (i = 0; i < FWP_COUNT; i++) fwp_val[i] = warm ? 0 : (uint16_t)rand();
  fwp_status = warm ? 0 : (uint16_t)rand();
  DataEEInit();
  for (i = 0; i < 3; i++) (void)DataEERead(i);
  fwp_load();
}
static int boot_ok(void){
  return fwp_status != 0 && in_range() &&
         ((fwp_status & FWP_S_LOADED) || ((fwp_status & (FWP_S_NO_TABLE | FWP_S_FALLBACK)) && is_defaults()));
}
static void set_table(const uint16_t *t){ int i; for (i = 0; i < FWP_COUNT; i++) fwp_set((uint8_t)i, t[i]); }

static uint32_t snap[DEE_FLASH_WORDS];

int main(void){
  uint16_t A[FWP_COUNT], B[FWP_COUNT], J4[FWP_COUNT];
  int i, s, c, tear;
  long ops0, n;
  int got_old = 0, got_new = 0, got_def = 0, bad = 0, bricked = 0, cases = 0, packs_cut = 0;

  srand(20005);
  for (i = 0; i < FWP_COUNT; i++) {
    J4[i] = fwp_meta[i].def;
    A[i] = fwp_meta[i].def;
    B[i] = (uint16_t)(fwp_meta[i].min + (fwp_meta[i].max - fwp_meta[i].min) / 3u);
  }
  J4[FWP_KV_L] = 1868; J4[FWP_KV_R] = 1879;
  A[FWP_KP] = 151;

  /* --- the J4 sequence on the real DEE ------------------------------------ */
  dee_flash_erase_all();
  boot(0);
  CHECK((fwp_status & FWP_S_NO_TABLE) && is_defaults(), "erased chip: NO_TABLE, defaults (J0)");
  boot(1);
  CHECK((fwp_status & ~FWP_S_DIRTY) == FWP_S_NO_TABLE && is_defaults(), "warm boot, nothing stored, RAM all zero before: defaults");
  set_table(J4);
  CHECK(fwp_save() == FWP_SAVE_OK && !(fwp_status & FWP_S_DIRTY), "save KV_L 1868 / KV_R 1879: OK, DIRTY clear (J4)");
  fwp_set(FWP_KS_R, 700);
  for (i = 0; i < 5; i++) { boot(i & 1); if (!(fwp_status == FWP_S_LOADED && equals(J4))) break; }
  CHECK(i == 5, "5 boots (cold/warm, RAM zero or random before): LOADED 0x0001, KV 1868/1879, unsaved KS_R 700 gone");

  /* --- power cut at every flash operation of 70 saves (crosses >= 3 packs) -- */
  for (tear = 0; tear < 2; tear++) {
    dee_flash_erase_all(); dee_cut_at = -1; boot(0);
    set_table(A); fwp_save(); boot(0);
    for (s = 0; s < 70; s++) {
      const uint16_t *oldt = (s & 1) ? B : A, *newt = (s & 1) ? A : B;
      memcpy(snap, dee_flash, sizeof snap);
      boot(0);
      set_table(newt); ops0 = dee_ops; dee_cut_at = -1; fwp_save(); n = dee_ops - ops0;
      if (n > 24) packs_cut++;
      if (getenv("DEE_DEBUG")) printf("     save %d tear %d: %ld flash ops\n", s, tear, n);
      for (c = 0; c <= n; c++) {
        memcpy(dee_flash, snap, sizeof snap);
        boot(0); set_table(newt);
        dee_cut_at = dee_ops + c; dee_cut_tear = tear;
        if (setjmp(dee_cut_jmp) == 0) fwp_save();
        dee_cut_at = -1;
        boot(c & 1);
        cases++;
        if (!boot_ok()) bad++;
        else if ((fwp_status & FWP_S_LOADED) && equals(oldt)) got_old++;
        else if ((fwp_status & FWP_S_LOADED) && equals(newt)) got_new++;
        else if (!(fwp_status & FWP_S_LOADED)) got_def++;
        else bad++;                                     /* LOADED but a mixed table */
        set_table(A);
        if (fwp_save() != FWP_SAVE_OK) { bricked++; if (getenv("DEE_DEBUG")) printf("     bricked: save %d cut %d/%ld tear %d (save failed)\n", s, c, n, tear); continue; }
        boot(0);
        if (!(fwp_status & FWP_S_LOADED) || !equals(A)) { bricked++; if (getenv("DEE_DEBUG")) printf("     bricked: save %d cut %d/%ld tear %d (reg104 0x%04X)\n", s, c, n, tear, fwp_status); }
      }
      memcpy(dee_flash, snap, sizeof snap); boot(0); set_table(newt); fwp_save();
    }
  }
  printf("     %d cut points (%d saves incl. a pack): old %d, new %d, defaults+fault %d, bad %d, DEE unusable after %d\n",
         cases, packs_cut, got_old, got_new, got_def, bad, bricked);
  CHECK(packs_cut >= 6, "the sweep includes saves that pack a page (both cut modes)");
  CHECK(bad == 0, "power cut at any flash operation (incl. torn row program): old table, new table or defaults+fault bit; never mixed / zero / out of range");
#ifndef DEE_REFERENCE_20004
  CHECK(bricked == 0, "after every cut the next save succeeds and loads (20005 pack erases its target page)");
#endif

  /* --- DEE wear: ERASE_WRITE_CYCLE_MAX ------------------------------------ */
  dee_flash_erase_all(); dee_cut_at = -1; boot(0);
  for (s = 0; s < 5000; s++) {
    set_table((s & 1) ? A : B);
    if (fwp_save() != FWP_SAVE_OK) break;
  }
  printf("     full-table saves until the DEE reports a failure: %d (ERASE_WRITE_CYCLE_MAX %d)\n", s, ERASE_WRITE_CYCLE_MAX);
  boot(1);
  CHECK(boot_ok(), "worn-out DEE: boot still gives LOADED or defaults+fault bit, never zeros");
  printf("     after wear-out: reg 104 = 0x%04X\n", fwp_status);

  printf(fails ? "\n%d FAILED\n" : "\nALL PASS\n", fails);
  return fails != 0;
}
