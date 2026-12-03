/* Host stand-in for the DEE emulation (fwp_ee_read/fwp_ee_write hooks).
 * Like DataEERead/DataEEWrite: 0xFFFF for an address never written, writes
 * of an unchanged value are skipped. */
#include <stdint.h>
#include <string.h>
#include "fw_params.h"
#include "fwp_host_ee.h"
uint16_t ee_mem[510];
uint8_t  ee_set[510];
int ee_writes = 0;          /* real (changed) word writes */
int ee_fail_after = -1;     /* >= 0: writes after this many "lose power" */
int ee_write_error = 0;     /* 1: report an error code */
/* 20005 fault injection */
int ee_init_fail = 0;       /* DataEEInit() fails this many more times */
int ee_flag_reads = 0;      /* the next N reads raise a DEE error flag (e.g. page corrupt) */
int ee_flip_reads = 0;      /* for the next N reads, every odd-numbered read returns a bit-flipped word (unstable flash read) */
int ee_zero_reads = 0;      /* the next N reads return 0 without an error flag */
int ee_reads = 0;
static int ee_flag = 0;
void ee_erase(void){ memset(ee_set,0,sizeof ee_set); ee_writes=0; ee_fail_after=-1; ee_write_error=0;
  ee_init_fail=0; ee_flag_reads=0; ee_flip_reads=0; ee_zero_reads=0; ee_flag=0; ee_reads=0; }
uint16_t fwp_ee_read(uint16_t a){
  uint16_t v = (a<510 && ee_set[a]) ? ee_mem[a] : 0xFFFFu;
  ee_reads++;
  if (ee_flag_reads > 0) { ee_flag_reads--; ee_flag = 1; return 0xFFFFu; }
  if (ee_zero_reads > 0) { ee_zero_reads--; return 0; }
  if (ee_flip_reads > 0) { ee_flip_reads--; if (ee_reads & 1) return v ^ 0x0100u; }
  return v;
}
uint8_t fwp_ee_init(void){ if (ee_init_fail > 0) { ee_init_fail--; ee_flag = 1; return 6; } return 0; }
uint8_t fwp_ee_error(void){ int e = ee_flag; ee_flag = 0; return (uint8_t)e; }
uint8_t fwp_ee_write(uint16_t v, uint16_t a){
  if (a>=510) return 5;
  if (ee_write_error) return 7;
  if (ee_set[a] && ee_mem[a]==v) return 0;
  if (ee_fail_after >= 0 && ee_writes >= ee_fail_after) return 0;   /* power gone: nothing lands */
  ee_mem[a]=v; ee_set[a]=1; ee_writes++; return 0;
}

/* 20006: flipper offset (DEE bank 0 on the robot) */
int fo_stored = 0, fo_fail = 0; uint16_t fo_val = 0; int fo_writes = 0;
uint8_t fwp_flipper_offset_write(uint16_t v){ if (v >= 360u) return FWP_W_RANGE; if (fo_fail) return FWP_W_STORE_ERR; fo_val = v; fo_stored = 1; fo_writes++; return FWP_W_OK; }
uint16_t fwp_flipper_offset_read(void){ return fo_stored ? fo_val : 0x8000u; }
