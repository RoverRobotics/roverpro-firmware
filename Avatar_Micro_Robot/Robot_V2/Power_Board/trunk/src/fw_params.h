/*
 * fw_params.h -- bounded firmware parameter table (20004)
 *
 * Every parameter is a uint16 with a default, a minimum and a maximum that
 * the firmware enforces.  All maxima are < 0x8000 so a value can never be
 * read as "unsupported".  Values are RAM-only until an armed save writes the
 * table, a layout word and a CRC-16 into DEE bank 1.
 *
 * Host protocol (7-byte frame FD L R F cmd val cs, L = R = F = 125):
 *   241 id    select parameter id
 *   242 hi    value bits 15..8
 *   243 lo    value bits 7..0 -> written if the three frames were consecutive
 *   244 0xA5  x3 identical frames: save table to DEE
 *   245 0x5A  x3 identical frames: RAM table <- defaults (not saved)
 * Readback with cmd 10: see fwp_register() and docs/parameters.md.
 */
#ifndef FW_PARAMS_H
#define FW_PARAMS_H

#include <stdint.h>

enum {
  FWP_KP = 0,        /* 1e-4 duty/ERPM                 */
  FWP_KI,            /* 1e-3 duty/(ERPM*s)             */
  FWP_KS_L,          /* 0.1 duty, forward              */
  FWP_KS_R,          /* 0.1 duty, forward              */
  FWP_KV_L,          /* 1e-5 duty/ERPM                 */
  FWP_KV_R,
  FWP_I_MAX,         /* duty                           */
  FWP_U_MAX,         /* duty                           */
  FWP_MEAS_ALPHA,    /* 1/1000, 0 = unfiltered         */
  FWP_SP_ACCEL,      /* ERPM/s, 0 = off                */
  FWP_SP_DECEL,      /* ERPM/s, 0 = off                */
  FWP_SP_SCALE,      /* 0.1 ERPM per host byte step    */
  FWP_WATCHDOG_MS,   /* ms                             */
  FWP_TACH_STALE_MS, /* ms                             */
  FWP_TACH_FAULT_MS, /* ms                             */
  FWP_TACH_FAULT_U,  /* duty                           */
  FWP_ILIM_L,        /* motor current ADC counts, 0 = off */
  FWP_ILIM_R,
  FWP_BAT_OC_TRIP,   /* battery-side current ADC counts */
  FWP_FLIPPER_MIN,   /* flipper effort (duty), 0 = off  */
  FWP_LOWV_WARN,     /* cell voltage ADC counts, 0 = off */
  FWP_KS_L_REV,      /* 0.1 duty, reverse              */
  FWP_KS_R_REV,      /* 0.1 duty, reverse              */
  FWP_OL_RAMP,       /* 20007: open-loop drive ramp, duty/s (was 1 duty per 6 main-loop passes) */
  FWP_U_SLEW,        /* 20007: closed-loop effort rise limit, duty/s */
  /* 20007 protection (tier 2): battery-overcurrent back-off and fan */
  FWP_OC_HOLDOFF_MS, /* ms of effort 0 after a battery trip clears (closed loop) */
  FWP_OC_RAMP,       /* duty/s effort rise limit while ramping back after the hold-off */
  FWP_OC_LATCH_N,    /* trips within OC_WINDOW_MS that latch effort 0 */
  FWP_OC_WINDOW_MS,  /* ms */
  FWP_FAN_T_START,   /* degC: fan chip profile start (50 % duty) */
  FWP_FAN_T_FULL,    /* degC: fan chip profile 100 % duty */
  FWP_FAN_MOTION_MIN,/* fan duty (0..240) at least while the tracks move, 0 = off */
  /* 20008: speed estimate and controller (tier 1); every one at 0 gives the 20007 controller */
  FWP_EST_EDGES,     /* edge intervals averaged by the speed estimate, 0 = 20007 single period */
  FWP_EST_WIN_MS,    /* ms: longest span the averaged intervals may cover */
  FWP_EST_DECAY,     /* 1/100 mean periods without an edge before the estimate decays */
  FWP_KS_RUN_L,      /* 0.1 duty: running friction, forward (0 = KS_L) */
  FWP_KS_RUN_R,
  FWP_KS_RUN_L_REV,  /* 0.1 duty: running friction, reverse (0 = KS_L_REV) */
  FWP_KS_RUN_R_REV,
  FWP_V_BREAK,       /* ERPM: below it the friction term blends to the break-away KS (0 = off) */
  FWP_KA,            /* 1e-6 duty per ERPM/s of setpoint change */
  FWP_KV_HI,         /* 1e-5 duty/ERPM added above V_KNEE (0 = off) */
  FWP_V_KNEE,        /* ERPM */
  FWP_KP_LO,         /* 1e-4 duty/ERPM at V_SCHED and below (0 = KP everywhere) */
  FWP_V_SCHED,       /* ERPM */
  FWP_CL_FLAGS,      /* bit 0 slew-aware integration, bit 1 start without P (and I until edges are due); 20009: bit 2 stick-slip handling, bit 3 DIRO glitch rule, bit 4 thermal derate, bit 5 battery soft limit, bit 6 voltage-compensated FF, bit 7 closed loop on Timer4 time, bit 8 low-voltage derate; default 15 (bits 0..3) */
  /* 20009.  Readback regs 252 / 254: the last two
   * even registers, so these are the last ids a plain register can read back (a later id needs a
   * paged readback, e.g. through reg 140 select). */
  FWP_FLIP_RAMP,     /* open-loop flipper ramp, duty/s (was the fixed 248) */
  FWP_BAT_ILIM_PCT,  /* battery soft limit, % of BAT_OC_TRIP (CL_FLAGS bit 5 switches it on) */
  FWP_COUNT
};

#define FWP_LAYOUT_VERSION   1u
#define FWP_LAYOUT_WORD      ((FWP_LAYOUT_VERSION << 8) | FWP_COUNT)
/* 20007: ids are only ever appended within layout version 1, so a table
 * stored by 20004..20006 (version 1, 23 values) is still read: its values
 * keep their ids, ids 23.. get defaults (reg 104 MIGRATED + DIRTY) */
#define FWP_COUNT_V1_20004   23u
#define FWP_LAYOUT_WORD_20004 ((FWP_LAYOUT_VERSION << 8) | FWP_COUNT_V1_20004)
/* 20008: the 20007 table (32 values) is read the same way; ids 32.. get defaults */
#define FWP_COUNT_V1_20007   32u
#define FWP_LAYOUT_WORD_20007 ((FWP_LAYOUT_VERSION << 8) | FWP_COUNT_V1_20007)
/* 20009: the 20008 table (46 values, 0x012E) is read the same way; ids 46.. get defaults */
#define FWP_COUNT_V1_20008   46u
#define FWP_LAYOUT_WORD_20008 ((FWP_LAYOUT_VERSION << 8) | FWP_COUNT_V1_20008)
#define FWP_CL_FLAGS_20008_BITS 0x0003u   /* the CL_FLAGS bits a 0x012E table can hold (2.0.8: 0..3) */
#define FWP_HAS_CL_PRECISION 1   /* 20008: ids 32..45 present */
#define FWP_HAS_BATCH3 1         /* 20009: ids 46..47, layout 0x0130 */
#define FWP_IS_20009 1           /* 20009 tree (host tests: the 20009-only bounds) */
#define FWP_EE_BASE          255u   /* DEE bank 1; bank 0 holds the flipper offset */

#define FWP_CMD_SELECT       241u
#define FWP_CMD_HI           242u
#define FWP_CMD_LO           243u
#define FWP_CMD_SAVE         244u
#define FWP_SAVE_KEY         0xA5u
#define FWP_CMD_DEFAULTS     245u
#define FWP_DEFAULTS_KEY     0x5Au

/* reg 106 low byte: result of the last write sequence */
#define FWP_W_NONE           0u
#define FWP_W_OK             1u
#define FWP_W_BAD_ID         2u
#define FWP_W_RANGE          3u
#define FWP_W_ABORTED        4u   /* hi received, then a different frame */
#define FWP_W_NOT_NEUTRAL    5u
#define FWP_W_BUSY           6u
#define FWP_W_STORE_ERR      7u   /* 20006: flipper offset: DEE write failed */

/* 20006: ids outside the table (not saved by 244, not touched by 245) */
#define FWP_ID_FLIPPER_OFFSET 64u /* degrees 0..359, stored at once in DEE bank 0 (as cmd 250); reg 156 */

/* reg 104 PARAM_STATUS */
#define FWP_S_LOADED         0x0001u  /* table came from DEE at boot */
#define FWP_S_NO_TABLE       0x0002u  /* nothing stored: defaults    */
#define FWP_S_CRC_FAIL       0x0004u  /* stored CRC wrong: defaults  */
#define FWP_S_LAYOUT_FAIL    0x0008u  /* other layout: defaults      */
#define FWP_S_RANGE_FAIL     0x0010u  /* stored value out of bounds: defaults */
#define FWP_S_DIRTY          0x0020u  /* RAM differs from the stored table */
#define FWP_S_SAVE_FAIL      0x0040u  /* last save failed            */
#define FWP_S_EE_FAIL        0x0080u  /* 20005: DEE init/read error or unstable read at boot: defaults */
#define FWP_S_GUARD          0x0100u  /* 20005: a live value was out of bounds and was reset to its default */
#define FWP_S_MIGRATED       0x0200u  /* 20007: loaded from an older layout-1 table (fewer ids); new ids at defaults (20008: also from 0x0120) */
#define FWP_S_FALLBACK       (FWP_S_CRC_FAIL | FWP_S_LAYOUT_FAIL | FWP_S_RANGE_FAIL | FWP_S_EE_FAIL | FWP_S_GUARD)

/* reg 138 low byte: last save result */
#define FWP_SAVE_NONE        0u
#define FWP_SAVE_OK          1u
#define FWP_SAVE_WRITE_ERR   2u
#define FWP_SAVE_VERIFY_ERR  3u

typedef struct { uint16_t def, min, max; } fwp_meta_t;

extern uint16_t fwp_val[FWP_COUNT];
extern const fwp_meta_t fwp_meta[FWP_COUNT];
extern uint16_t fwp_status;

/* main loop */
void     fwp_defaults(void);
uint8_t  fwp_set(uint8_t id, uint16_t v);
void     fwp_load(void);
uint8_t  fwp_save(void);
uint8_t  fwp_service(void);          /* returns 1 when values changed */
uint16_t fwp_crc16(uint16_t crc, uint16_t word);
uint8_t  fwp_guard(void);            /* 20005: out-of-range RAM values -> default; returns 1 if it fixed any */

/* 20005: the value a consumer must use.  Never out of bounds: a value
 * outside [min,max] reads as the default (no side effect, ISR safe);
 * fwp_guard() in the main loop then repairs RAM and sets FWP_S_GUARD. */
uint16_t fwp_get(uint8_t id);

/* UART RX ISR */
void     fwp_link_frame(uint8_t cmd, uint8_t val, int motors_neutral);
void     fwp_link_abort(void);
void     fwp_request_save(void);
void     fwp_request_defaults(void);

/* reply builder (ADC ISR): *handled = 0 if reg is not a parameter register */
uint16_t fwp_register(uint8_t reg, uint8_t *handled);

/* storage hooks, provided by the platform (DEE on the robot, a fake on the host) */
uint16_t fwp_ee_read(uint16_t addr);
uint8_t  fwp_ee_write(uint16_t val, uint16_t addr);
uint8_t  fwp_ee_init(void);          /* 20005: DataEEInit(), 0 = ok */
uint8_t  fwp_ee_error(void);
uint8_t  fwp_flipper_offset_write(uint16_t v);   /* 20006: FWP_W_OK / _RANGE / _STORE_ERR */
uint16_t fwp_flipper_offset_read(void);          /* 20006: 0..359, 0x8000 = never calibrated */
/* fwp_ee_error() (20005): != 0 if the DEE reported an error since the last call (clears it);
   "address never written" is not an error */

#endif
