/* Program-memory model for the real DEE emulation on the host: TBLPAG,
 * table reads/writes, write latches, NVMCON page erase / word / row
 * program (programming only clears bits), and a power cut after N flash
 * operations (longjmp), optionally tearing a row program in half. */
#include <string.h>
#include "dee_flash_sim.h"
unsigned int TBLPAG, NVMCON;
uint32_t dee_flash[DEE_FLASH_WORDS];
long dee_ops = 0, dee_cut_at = -1;
int dee_cut_tear = 0;
jmp_buf dee_cut_jmp;
static uint32_t lat_lo[DEE_FLASH_WORDS], lat_hi[DEE_FLASH_WORDS];
static uint8_t lat_set[DEE_FLASH_WORDS];
static long last_idx = -1;

void dee_flash_erase_all(void){ unsigned i; for (i = 0; i < DEE_FLASH_WORDS; i++) dee_flash[i] = 0xFFFFFFu; memset(lat_set,0,sizeof lat_set); }
static long idx(int off){
  uint32_t a = ((uint32_t)TBLPAG << 16) | ((unsigned)off & 0xFFFEu);
  if (a < DEE_FLASH_BASE || a >= DEE_FLASH_BASE + 2u * DEE_FLASH_WORDS) return -1;
  return (long)((a - DEE_FLASH_BASE) / 2u);
}
int ReadPMHigh(int off){ long i = idx(off); return i < 0 ? 0 : (int)((dee_flash[i] >> 16) & 0xFF); }
int ReadPMLow(int off){ long i = idx(off); return i < 0 ? 0 : (int)(dee_flash[i] & 0xFFFF); }
int WritePMLow(int v, int off){ long i = idx(off); if (i >= 0) { if (!lat_set[i]) lat_hi[i] = 0xFF; lat_lo[i] = (unsigned)v & 0xFFFF; lat_set[i] = 1; last_idx = i; } return 0; }
int WritePMHigh(int v, int off){ long i = idx(off); if (i >= 0) { if (!lat_set[i]) lat_lo[i] = 0xFFFF; lat_hi[i] = (unsigned)v & 0xFF; lat_set[i] = 1; last_idx = i; } return 0; }
int WritePMLowB(int v, int off){ return WritePMLow(v, off); }
int WritePMHighB(int v, int off){ return WritePMHigh(v, off); }
static void prog(long i){ dee_flash[i] &= (lat_hi[i] << 16) | lat_lo[i]; }
void UnlockPM(void){
  long i, row, n, half = 0;
  if (dee_cut_at >= 0 && dee_ops >= dee_cut_at) {
    if (NVMCON == 0x4001u && dee_cut_tear && last_idx >= 0) half = 1;
    else longjmp(dee_cut_jmp, 1);
  }
  dee_ops++;
  if (last_idx < 0) return;
  if (NVMCON == 0x4042u) {                      /* page erase, 512 instructions */
    row = last_idx & ~511L;
    for (i = row; i < row + 512; i++) dee_flash[i] = 0xFFFFFFu;
  } else if (NVMCON == 0x4003u) {               /* word program */
    prog(last_idx);
  } else if (NVMCON == 0x4001u) {               /* row program, 64 instructions */
    row = last_idx & ~63L; n = 0;
    for (i = row; i < row + 64; i++) if (lat_set[i]) { if (half && n++ >= 32) break; prog(i); }
  }
  memset(lat_set, 0, sizeof lat_set); last_idx = -1;
  if (half) longjmp(dee_cut_jmp, 1);
}
