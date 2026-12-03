/*
 * fw_version.h -- firmware identity (F6)
 *
 * The real values come from fw_version_gen.h, which the build script
 * (docker/build_power_board.sh, FW_GEN_VERSION=1) generates
 * into the build directory and passes with -DFW_HAVE_GEN_VERSION.  Nothing in
 * this file is edited by hand for a release.
 *
 * A build made any other way (MPLAB GUI, ad-hoc command line) gets the
 * fallback identity below: BuildNO 29999 and FW_BUILD_FLAG_UNCONTROLLED set,
 * so it can never be mistaken for a released image (and never equals 10009).
 */
#ifndef FW_VERSION_H
#define FW_VERSION_H

#ifdef FW_HAVE_GEN_VERSION
#include "fw_version_gen.h"
#define FW_BUILD_FLAGS_BASE   0u
#else
#define FW_BUILD_NO           29999u
#define FW_SEMVER_MAJOR       2u
#define FW_SEMVER_MINOR       0u
#define FW_SEMVER_PATCH       99u
#define FW_GIT_HASH_HI        0x0000u
#define FW_GIT_HASH_LO        0x0000u
#define FW_GIT_DIRTY          1u
#define FW_HASH_IS_CONTENT    0u
#define FW_BUILD_YEAR         0u
#define FW_BUILD_MMDD         0u
#define FW_BUILD_FLAGS_BASE   FW_BUILD_FLAG_UNCONTROLLED
#endif

/* reg 92 BUILD_FLAGS */
#define FW_BUILD_FLAG_DIRTY         0x0001u /* source tree had uncommitted changes      */
#define FW_BUILD_FLAG_CONTENT_HASH  0x0002u /* regs 76/78 = source content hash, not git */
#define FW_BUILD_FLAG_UNCONTROLLED  0x0004u /* not built by the reproducible script      */

#define FW_BUILD_FLAGS (FW_BUILD_FLAGS_BASE \
    | (FW_GIT_DIRTY ? FW_BUILD_FLAG_DIRTY : 0u) \
    | (FW_HASH_IS_CONTENT ? FW_BUILD_FLAG_CONTENT_HASH : 0u))

/* BuildNO values that must never be produced again (field ambiguity). */
#if (FW_BUILD_NO == 10009u) || (FW_BUILD_NO == 20001u) || (FW_BUILD_NO == 20002u) || (FW_BUILD_NO == 20003u) || (FW_BUILD_NO == 20004u) || (FW_BUILD_NO == 20005u) || (FW_BUILD_NO == 20006u) || (FW_BUILD_NO == 20007u) || (FW_BUILD_NO >= 32768u)
#error "FW_BUILD_NO is reserved or >= 32768 (driver reads it as int16)"
#endif

/* reg 90 host-link protocol version implemented by this image */
#define FW_PROTOCOL_VERSION   1u

/* reg 84 CAPABILITIES -- one bit per host-visible behaviour.  Bit 15 is
 * never set, so the value can never be confused with 0x8000 (unsupported). */
#define CAP_UNKNOWN_REG_8000    (1u << 0)  /* unknown reg -> 0x8000, no %60 aliasing     */
#define CAP_REJECT_GT250        (1u << 1)  /* frames with L/R/F byte > 250 are dropped    */
#define CAP_REJECT_ALL_ZERO     (1u << 2)  /* FD 00 00 00 00 00 00 is dropped             */
#define CAP_UART_RECOVERY       (1u << 3)  /* OERR/FERR recovery, 10 ms inter-byte resync */
#define CAP_ARMED_COMMANDS      (1u << 4)  /* 230/240/250 need 3 identical frames + 125s  */
#define CAP_CAL_NO_HANG         (1u << 5)  /* calibration returns, refuses invalid angle  */
#define CAP_TACH_TIMEOUT_250MS  (1u << 6)  /* stale tach period cleared after ~253 ms     */
#define CAP_RPM_HALF_SCALE      (1u << 7)  /* regs 2/4 = motor RPM / 2 (host doubles)     */
#define CAP_TACH_ALL_EDGES      (1u << 8)  /* IC captures every edge (1.0.9 lineage)      */
#define CAP_PROTOCOL_V2         (1u << 9)  /* v2 frames (CRC-8 + sequence) accepted       */
#define CAP_ID_REGS             (1u << 10) /* identity regs 72..92 implemented            */
#define CAP_CLOSED_LOOP_CMD     (1u << 11) /* cmd 240 val 1 can enter closed-loop mode    */
#define CAP_DIAG_COUNTERS       (1u << 12) /* regs 94/96/98 implemented                   */
#define CAP_SOC_A_VALID         (1u << 13) /* reg 34 carries a real SMBus SOC             */
#define CAP_EXT_CAPS            (1u << 14) /* reg 100 CAPABILITIES2 implemented           */
/* reg 84 is built at run time (fw_capabilities()): bit 6 is cleared when the
 * tach stale timeout parameter is not 250 ms, bit 14 is always set. */

#define FW_CAPABILITIES ( CAP_UNKNOWN_REG_8000 | CAP_REJECT_GT250 | CAP_REJECT_ALL_ZERO \
    | CAP_UART_RECOVERY | CAP_ARMED_COMMANDS | CAP_CAL_NO_HANG | CAP_TACH_TIMEOUT_250MS \
    | CAP_RPM_HALF_SCALE | CAP_TACH_ALL_EDGES | CAP_ID_REGS | CAP_CLOSED_LOOP_CMD \
    | CAP_DIAG_COUNTERS )

/* reg 100 CAPABILITIES2 (bit 15 never set) */
#define CAP2_PARAM_TABLE        (1u << 0)  /* cmds 241..245, regs 102..108, 138..146, 160.. */
#define CAP2_CLOSED_LOOP_V2     (1u << 1)  /* cmd 240 val 1 = FF + PI per side, ERPM setpoint */
#define CAP2_LOOP_TELEMETRY     (1u << 2)  /* regs 110..136                               */
#define CAP2_PARAM_SAVE         (1u << 3)  /* armed save to DEE, CRC-checked load at boot  */
#define CAP2_FLIPPER_MIN        (1u << 4)  /* flipper minimum effort parameter            */
#define CAP2_LOWV_STATUS        (1u << 5)  /* low-voltage warning bit (no actuation)      */
#define CAP2_BOOT_DIAG          (1u << 6)  /* 20005: regs 148/150/152, reg 104 bits 7/8, guarded params */
#define CAP2_INIT_GATE          (1u << 7)  /* 20006: reg 154 boot stage; other regs 0x8000 until 0x00FF */
#define CAP2_FLIPPER_OFFSET_ID  (1u << 8)  /* 20006: param id 64 = flipper offset, reg 156 */
#define CAP2_I2C2_JOBS          (1u << 9)  /* 20007: regs 201..221 I2C2 jobs, fan duty/temps; cmd 20 = fan floor, 10 s; fan profile params */
#define CAP2_BAT_OC_CONTEXT     (1u << 10) /* 20007: regs 223..243 trip count/context, peaks, back-off; reg 112 bit 14 */
#define CAP2_PARAMS_20007       (1u << 11) /* 20007: layout 0x0120: ids 23..31 (OL_RAMP, U_SLEW, OC and fan protection); time-based open-loop ramp */
#define CAP2_SPEED_SHIFT        (1u << 12) /* 20007: regs 116..122 = ERPM >> reg 245 (2) */
#define CAP2_CL_PRECISION       (1u << 13) /* 20008: layout 0x012E: ids 32..45 (speed estimate, running friction, KA, KV_HI, KP schedule, CL_FLAGS); reg 247 */

#define FW_CAPABILITIES2 ( CAP2_PARAM_TABLE | CAP2_CLOSED_LOOP_V2 | CAP2_LOOP_TELEMETRY \
    | CAP2_PARAM_SAVE | CAP2_FLIPPER_MIN | CAP2_LOWV_STATUS | CAP2_BOOT_DIAG \
    | CAP2_INIT_GATE | CAP2_FLIPPER_OFFSET_ID | CAP2_I2C2_JOBS | CAP2_BAT_OC_CONTEXT \
    | CAP2_PARAMS_20007 | CAP2_SPEED_SHIFT | CAP2_CL_PRECISION )

#endif /* FW_VERSION_H */
