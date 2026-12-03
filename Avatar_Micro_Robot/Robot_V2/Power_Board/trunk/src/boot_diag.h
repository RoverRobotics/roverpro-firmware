/*
 * boot_diag.h -- 20005 reset-cause bookkeeping (regs 148/150/152).
 * Header only and free of SFR access so tools/hosttest can run it.
 */
#ifndef BOOT_DIAG_H
#define BOOT_DIAG_H

#include <stdint.h>

/* RCON bits, PIC24FJ256GB106 */
#define BD_RCON_POR     0x0001u
#define BD_RCON_BOR     0x0002u
#define BD_RCON_WDTO    0x0010u
#define BD_RCON_SWR     0x0040u
#define BD_RCON_EXTR    0x0080u
#define BD_RCON_CM      0x0200u
#define BD_RCON_IOPUWR  0x4000u
#define BD_RCON_TRAPR   0x8000u

#define BD_RESET_ABNORMAL (BD_RCON_WDTO | BD_RCON_TRAPR | BD_RCON_IOPUWR | BD_RCON_CM)

/* reg 152 */
#define BOOT_TRAP_NONE  0u
#define BOOT_TRAP_OSC   1u
#define BOOT_TRAP_ADDR  2u
#define BOOT_TRAP_STACK 3u
#define BOOT_TRAP_MATH  4u

/* 20006: reg 154 BOOT_STAGE.  Until READY every register except 40,
 * 72..92, 100 and 154 answers 0x8000 (CAP2_INIT_GATE). */
#define BOOT_STAGE_START      1u  /* reset cause latched, waiting 100 ms        */
#define BOOT_STAGE_MC_INI     2u  /* peripherals, UART up; power bus bring-up   */
#define BOOT_STAGE_POWER_BUS  3u  /* bus on; fan controller init (fan burst)    */
#define BOOT_STAGE_FAN        4u  /* DEE: flipper offset, parameter table       */
#define BOOT_STAGE_PARAMS     5u  /* table loaded; tach/loop/USB init           */
#define BOOT_STAGE_READY      0x00FFu  /* main loop running                     */

/* 20006: may register reg be answered at this boot stage? */
static inline uint8_t boot_diag_reg_available(uint8_t stage, uint8_t reg)
{
  if (stage == BOOT_STAGE_READY) return 1;
  return reg == 40 || (reg >= 72 && reg <= 92) || reg == 100 || reg == 154;
}

/* count and trap live in persistent RAM (garbage after power-up).
 * Power-up, brown-out and MCLR start afresh; WDT, trap, illegal opcode
 * and configuration mismatch resets are counted. */
static inline void boot_diag_record(uint16_t rcon, uint16_t *count, uint16_t *trap, uint16_t *last_trap)
{
  if ((rcon & (BD_RCON_POR | BD_RCON_BOR | BD_RCON_EXTR)) || *count > 0x7FFFu) {
    *count = 0;
    *trap = BOOT_TRAP_NONE;
  } else if (rcon & BD_RESET_ABNORMAL) {
    if (*count < 0x7FFFu) (*count)++;
  }
  *last_trap = *trap > BOOT_TRAP_MATH ? BOOT_TRAP_NONE : *trap;
  *trap = BOOT_TRAP_NONE;
}

/* reg 148: RCON bits 0..9 as latched, bit 13 = TRAPR, bit 14 = IOPUWR; bit 15 never set */
static inline uint16_t boot_diag_rcon_reg(uint16_t rcon)
{
  uint16_t v = rcon & 0x43FFu;
  if (rcon & BD_RCON_TRAPR) v |= 0x2000u;
  return v;
}

#endif
