/*
 * speed_ctrl.h -- per-side drive speed controller (closed-loop mode v2, 20004)
 *
 *   u = kS(dir)*sign(v_sp) + kV*v_sp + Kp*e + I,   e = v_sp - v_meas (same sample)
 *   20008: kS blends from the break-away value (standstill) to the running
 *   value; + kV_hi above v_knee; + ka * d|v_sp|/dt; Kp scheduled at creep.
 *
 * Units:
 *   speed  ERPM  = 1250000 / tach period [16 us ticks], i.e. 2 x regs 2/4.
 *                  1 m/s of track = 14085 ERPM (driver: 192 ERPM per wheel
 *                  RPM, 0.8179 m per wheel turn).
 *   effort duty  = PWMxDuty() argument, 0..1000 = 0..100 % (sign = direction)
 *
 * No hardware access here: the same file is compiled natively by
 * tools/hosttest.  The loop runs at a fixed SC_DT_S.
 */
#ifndef SPEED_CTRL_H
#define SPEED_CTRL_H

#include <stdint.h>

#define SC_DT_S              0.010f   /* 100 Hz: 10 x 1 ms Timer1 ticks */
#define SC_ERPM_PER_INV_TICK 1250000.0f
/* Timer4 (3951.6 Hz) ticks -> Timer5 (62.5 kHz) ticks */
#define SC_T5_PER_T4         15.8164f
#define SC_PERIOD_MIN        20u      /* < 20 ticks = > 62500 ERPM: not physical */
#define SC_TACH_OK_TO_CLEAR  10u      /* good samples needed to leave FF-only */
#define SC_ILIM_STEP_DOWN    20.0f    /* duty per sample while over the limit */
#define SC_ILIM_STEP_UP      10.0f    /* duty per sample while under it */
#define SC_ACC_MAX           32000.0f /* 20008: |d sp/dt| used by the ka term, ERPM/s (the slew maximum) */

/* sc_tach() results */
#define SC_TACH_NONE  0   /* no edge pair within the stale timeout (speed 0) */
#define SC_TACH_OK    1
#define SC_TACH_BAD   2   /* implausible period */

/* per-side fault bits (sc_side_t.faults) */
#define SC_F_TACH     0x01  /* driving without tach edges: feedforward only */
#define SC_F_ILIM     0x02  /* motor current above limit: effort folded back */
#define SC_F_SAT      0x04  /* effort at its cap */
#define SC_F_MEAS_BAD 0x08  /* implausible tach period this sample */

/* 20007: battery-overcurrent back-off (closed loop).  After the board's
 * battery trip (OverCurrent, ~100 ms) the controllers stay reset for the
 * hold-off, then ramp back: the setpoint at SP_ACCEL and the effort at most
 * at the ramp-back rate (instead of U_SLEW) for as long as a full-scale ramp
 * at that rate takes.  latch_n trips within the window latch effort 0 until
 * both drive commands return to 0.  All four are parameters (ids 25..28);
 * the SC_OC_* values are the defaults, used until sc_oc_config(). */
#define SC_OC_HOLDOFF   50u     /* samples: 0.5 s */
#define SC_OC_WINDOW    1000u   /* samples: 10 s */
#define SC_OC_LATCH_N   3u
#define SC_OC_RAMP      330.0f  /* duty/s */

#define SC_OC_NORMAL    0u
#define SC_OC_TRIPPED   1u      /* board trip active */
#define SC_OC_HOLD      2u      /* hold-off after the trip */
#define SC_OC_LATCHED   3u      /* repeated trips: effort 0 until the command is 0 */
#define SC_OC_RAMPBACK  4u      /* driving again, effort rise limited to the ramp-back rate */

typedef struct {
  uint8_t  state;
  uint8_t  in_window;          /* trips counted in the current window */
  uint16_t hold;               /* samples left in SC_OC_HOLD / SC_OC_RAMPBACK */
  uint16_t window_age;         /* samples since the first trip of the window */
  uint16_t trips_seen;         /* last trip count seen (counted by the 1 kHz check) */
  /* configuration */
  uint16_t holdoff_n;          /* samples */
  uint16_t window_n;           /* samples */
  uint8_t  latch_n;
  float    ramp;               /* duty/s */
  uint16_t rampback_n;         /* samples: 1000 duty at "ramp" */
} sc_oc_t;

typedef struct {
  float kp;            /* duty per ERPM */
  float ki;            /* duty per ERPM*s */
  float ks;            /* duty, forward (v_sp > 0) */
  float ks_rev;        /* duty, reverse (v_sp < 0) */
  float kv;            /* duty per ERPM */
  float i_max;         /* duty, |I| <= i_max */
  float u_max;         /* duty, |u| <= u_max */
  float alpha;         /* measured-speed IIR, 0 = raw .. 0.95 */
  float accel;         /* setpoint slew, ERPM/s, 0 = off */
  float decel;         /* ERPM/s, 0 = off */
  float tach_fault_u;  /* |u| at or above which missing edges count as a fault */
  uint16_t tach_fault_n;  /* samples */
  uint16_t ilim;       /* motor current limit, ADC counts, 0 = off */
  float u_slew;        /* 20007: |effort| rise limit, duty/s above kS, 0 = off */
  /* 20008 (all 0 = the 20007 controller) */
  float ks_run;        /* duty, running friction forward (0 = use ks) */
  float ks_run_rev;    /* duty, running friction reverse (0 = use ks_rev) */
  float v_break;       /* ERPM: below it the friction term blends from ks_run to ks */
  float kv_hi;         /* duty per ERPM added above v_knee */
  float v_knee;        /* ERPM */
  float ka;            /* duty per ERPM/s of setpoint change */
  float kp_lo;         /* duty per ERPM at v_sched and below (0 = kp at every speed) */
  float v_sched;       /* ERPM: kp_lo at and below it, kp from 2 * v_sched up */
  uint8_t flags;       /* SC_FL_* */
  /* 20009: the whole feedforward (kS, kV, kV_hi, ka terms) is multiplied
   * by this; set every sample by the glue (voltage compensation, CL_FLAGS bit 6).
   * 0 = 1.0, so a zero-initialised sc_gains_t keeps the 20008 controller. */
  float ff_scale;
} sc_gains_t;

/* 20008 sc_gains_t.flags (parameter CL_FLAGS) */
#define SC_FL_AW_SLEW  0x01  /* integrate against the rise limit unless ff + I alone reaches it */
#define SC_FL_START    0x02  /* no P while the tach has no reading; no I until two edges are overdue */
/* 20009 (docs/closed-loop.md).  Both need the glue to
 * set sc_side_t.since_edge (seconds since the last tach edge of any kind,
 * filtered ones included); with since_edge < 0 (not set) they act as off. */
#define SC_FL_STICK    0x04  /* low-speed handling: hold the last reading through
                              * direction-filter blanks while edges still arrive,
                              * break-away kick when truly stuck, drop to the
                              * learned running level on break-away, tach-fault
                              * guard counts only real absence of edges and retries */
#define SC_FL_DIRGLITCH 0x08 /* used by the glue/ISR only (InputCapture.c): a DIRO
                              * change that lasts one edge is a glitch, not a reversal */

/* 20009 SC_FL_STICK constants (compile time; parameters if the bench needs them) */
#define SC_STICK_HOLD_S      0.25f   /* longest a reading is held through a blank */
#define SC_STICK_EDGE_K      3.0f    /* "edges still arrive": an edge within K expected intervals */
#define SC_STICK_EDGE_MIN_S  0.03f   /* ... and at least this long */
#define SC_STICK_KICK_RATE   1500.0f /* duty/s: effort rise while stuck (I alone: ki*sp, ~50 duty/s at 0.06 m/s) */
#define SC_STICK_KICK_MARGIN 5.0f    /* duty below the learned break-away the kick starts from */
#define SC_STICK_SLIP_N      15u     /* samples after break-away in which P may not cut below the running level */
#define SC_STICK_RUN_ALPHA   0.02f   /* learning rate per sample of the running integral */
#define SC_STICK_RUN_N       30u     /* samples of steady motion before learning (0.3 s) */
/* 20009: slow stall.  With the
 * net-step rule a stuck side that rocks keeps edges arriving and the reading
 * decays as 1/t (2..10 mm/s on the ground) instead of going to 0, so the stuck
 * rule above (no reading, no edge) never fires.  Stall = the reading in the
 * commanded direction stays below SC_STALL_PCT of the setpoint (and not above
 * it backwards) without rising for SC_STALL_N samples once the side has moved in this command
 * (SC_STALL_START_N before that), with the setpoint slewed to the command and
 * at most SC_STALL_SP_MAX.  Then the integral rises at SC_STICK_KICK_RATE, past
 * the effort rise limit up to SC_STALL_U_MAX, never above TACH_FAULT_U; it ends
 * at the first progress edge (the reading rises) or when the reading reaches
 * SC_STALL_END_PCT of the setpoint, keeping half of what the kick added, with
 * the post-break-away floor of the stuck rule (SC_STICK_SLIP_N). */
/* 20009: the ground stall seen with the first slow-stall rule was a CREEP
 * (left at 14..22 mm/s = 23..37 % of 0.06 m/s for ~0.6 s; each new progress edge
 * made the reading rise again), so a "below 25 % and not rising" rule fired late.
 * Now:
 *  - Detect: a reading below SC_STALL_PCT of the setpoint for SC_STALL_N samples
 *    (SC_STALL_START_N before the side first reached SC_STALL_PCT in this command)
 *    with no net rise over that window (more than SC_STALL_RISE of the setpoint) is
 *    a stall: a stopped track's reading decays, a creeping one stays flat, a slow
 *    start rises (ground starts: 28 -> 55 mm/s over 1 s).  Rises within the window
 *    do not matter (each creep edge is one).  A setpoint still slewing is a new command.
 *  - Kick (stuck 2): the integral rises at SC_STICK_KICK_RATE.  At the first rise
 *    of the reading (progress) it keeps SC_STALL_KEEP of what it added and
 *    pauses (stuck 3: normal PI).  The reading at SC_STALL_PCT ends it (post-break-
 *    away floor SC_STICK_SLIP_N); still below after SC_STALL_HOLD_N samples (a
 *    creep: each creep edge is a rise) it kicks on.
 *  Host model: keeping more or pausing at the full kick surged ~25 % more;
 *  keeping less, a bleed, a slower kick or a cut on a surge re-stalled or lengthened
 *  the stops without lowering the surge. */
#ifndef SC_STALL_PCT
#define SC_STALL_PCT         0.50f
#endif
#define SC_STALL_END_PCT     0.60f   /* a reading this high ends the kick even without a rise */
#ifndef SC_STALL_N
#define SC_STALL_N           10u     /* 0.1 s */
#endif
#define SC_STALL_START_N     50u     /* 0.5 s */
#ifndef SC_STALL_RISE
#define SC_STALL_RISE        0.05f   /* net rise over the window that counts as progress */
#endif
#define SC_STALL_HOLD_N      5u      /* 0.05 s */
#ifndef SC_STALL_KEEP
#define SC_STALL_KEEP        0.5f
#endif
#define SC_STALL_SP_MAX      4225.0f /* ERPM, 0.3 m/s */
/* 20009: very low setpoints.  At 0.1 rad/s in
 * place (0.02 m/s, 282 ERPM per side) a track cannot run steadily at the setpoint (its
 * friction falls with speed faster than the speed term rises), so it stick-slips; without
 * this rule each slow-stall kick reached ~70 duty above the running effort before the first
 * progress edge (one per 70 ms at 282 ERPM), and the running-level floor after it kept
 * P from cutting the surge: up to 13.6 x the setpoint, IMU yaw peaks 0.56 rad/s
 * (ground test).  While the command and the slewed setpoint are both below
 * SC_STALL_LO_SP, both kicks (stuck rule and slow stall) rise at SC_STICK_KICK_RATE x
 * |sp| / SC_STALL_LO_SP, and a slow-stall kick that ends sets no floor.  Otherwise
 * (including a ramp through it to a higher command) the slow-stall rule above runs unchanged. */
#ifndef SC_STALL_LO_SP
#define SC_STALL_LO_SP       563.0f  /* ERPM, 0.04 m/s */
#endif
#define SC_STALL_U_MAX       250.0f  /* duty: the kick may pass U_SLEW up to here (ground break-away 117..226) */
/* 20009: safety rules.
 * A stuck or blocked track keeps being pushed (design decision): no control
 * path gives up to feedforward-only because a track does not travel.  The only FF-only
 * latch left is the no-reading guard (TACH_FAULT_U / TACH_FAULT_MS; with STICK it
 * counts only a real absence of edges and retries SC_TACH_RETRY_MAX times).
 *  - Kick ceiling: while edges arrive, what the kicks (stuck rule, slow stall) ADD stops at
 *    SC_STALL_U_MAX, or at the learned break-away + SC_KICK_BRK_MARGIN if lower.  ff, P and the
 *    normal PI integral (ki * e) are never limited by it (a development image clamped ff + P + I
 *    at 250: 0.3..0.5 m/s starts with a break-away of 260..350 never started).  With no edge at
 *    all the kick runs to TACH_FAULT_U (dead-sensor timing).  ff + the integral
 *    stays at or below TACH_FAULT_U while a kick runs: that is what a held or blocked track is
 *    pushed with (P on top), indefinitely; a load that needs more than TACH_FAULT_U needs the
 *    parameter raised (flags 3 has no such bound: its integral goes on at ki * e).
 *  - No-progress REPORT (never acts on the output): |u| >= max(SC_NP_U_MIN, ff + the learned
 *    running integral + SC_NP_MARGIN) for SC_NP_N samples in a row while the net hall
 *    position (chatter and rocking net to 0) has not advanced SC_NP_STEPS in the commanded
 *    direction sets sc_side_t.np (reg 161) and counts one episode (np_cnt, saturates).
 *  - Overspeed after a slow-stall kick (STICK, stuck 2/3 and SC_POST_N samples after,
 *    |sp| >= SC_STALL_LO_SP): a reading above o1 = min(SC_OVR_K x |sp|, |sp| + SC_OVR_ABS)
 *    drops the integral to the pre-kick value at once and caps the effort at ff + that value;
 *    above o2 = min(SC_OVR_KC2 x |sp|, |sp| + SC_OVR_ABS2) the cap is ff.  SC_OVR_NP: the
 *    same after SC_NP_ARM_N samples at the report level without progress (every CL_FLAGS),
 *    back to the integral at the last progress, from o2 only.  It acts only on a track that
 *    already moves well above the setpoint (a release), never on a stuck one.
 *  - The post-break-away floor applies only below the setpoint and only with a learned
 *    running value; the integral may unwind (to 0) while P holds the output at its floor.
 *  - A held reading (STICK) needs net forward travel since the last OK reading: a
 *    back-step edge alone no longer fakes progress and ends a kick.
 *  - A slow-stall kick (stuck 2/3) ends when the command leaves the stick band. */
#define SC_KICK_BRK_MARGIN   150.0f  /* duty above the learned break-away (100 cut a 0.06 m/s model stall short: seed 105) */
#define SC_NP_U_MIN          150.0f  /* duty: the report never counts below this effort */
#ifndef SC_NP_MARGIN
#define SC_NP_MARGIN         75.0f   /* duty above ff + the learned running integral */
#endif
#ifndef SC_NP_N
#define SC_NP_N              50u     /* samples in a row (0.5 s) */
#endif
#define SC_NP_HYST           25.0f   /* duty below the level that ends a reported episode */
#define SC_NP_STEPS          4       /* net hall steps (~6 mm of track) that count as progress */
#define SC_NP_CNT_MAX        127u    /* episodes since boot, saturates (reg 161, 7 bit per side) */
#ifndef SC_OVR_K
#define SC_OVR_K             3.0f
#endif
#ifndef SC_OVR_KC2
#define SC_OVR_KC2           4.0f
#endif
#define SC_POST_N            50u     /* samples (0.5 s) after a slow-stall kick */
#ifndef SC_OVR_NP
#define SC_OVR_NP            1       /* the overspeed rule also after a reported no-progress stretch */
#endif
#ifndef SC_NP_ARM_N
#define SC_NP_ARM_N          20u     /* samples at the report level without progress that arm it */
#endif
#ifndef SC_OVR_ABS
#define SC_OVR_ABS           2817.0f /* ERPM (0.2 m/s): overspeed also above sp + this */
#endif
#ifndef SC_OVR_ABS2
#define SC_OVR_ABS2          4225.0f /* ERPM (0.3 m/s): the cap at ff also above sp + this */
#endif
/* 20009: overspeed rule details */
#ifndef SC_KICK_CEIL_ON
#define SC_KICK_CEIL_ON      0       /* the kick ceiling above only below SC_STALL_LO_SP (with it, heavy rocking stops were 2..3x longer) */
#endif
#ifndef SC_KICK_CEIL
#define SC_KICK_CEIL         SC_STALL_U_MAX   /* duty, only with SC_KICK_CEIL_ON */
#endif
#ifndef SC_OVR_DROP_N
#define SC_OVR_DROP_N        2u      /* readings in a row above o1 before the integral drops */
#endif
#ifndef SC_OVR_LO
#define SC_OVR_LO            1       /* the overspeed rule after a kick below SC_STALL_LO_SP too */
#endif
#ifndef SC_OVR_LO_K1
#define SC_OVR_LO_K1         6.0f    /* x |sp|: integral back to the pre-kick value (model, low plants: 5x re-stalled B 16 -> 17 %, 4x -> 28 %) */
#endif
#ifndef SC_OVR_LO_K2
#define SC_OVR_LO_K2         8.0f    /* x |sp|: effort capped at ff */
#endif
/* 20009: START PHASE of a command (STICK, |sp| >=
 * SC_STALL_LO_SP).  From the command start (sc_reset / reversal) until SC_ST_WIN_N samples after
 * its first progress (SC_NP_STEPS net hall steps), the overspeed rules do not act ("base rules":
 * the kicks, the reading hold and the start cap only):
 * no np_post arming (so neither the SC_OVR_NP rule nor sc_kick_window() == 2), no overspeed rule
 * after a slow-stall kick (the low band keeps its rule), and sc_kick_window() == 0 (the start cap
 * and the plausibility hold apply).  A heavy-stiction start from rest surges at break-away
 * (4..7x sp); the overspeed rules cut that surge back to the integral at the start of the command
 * (0) and the track re-stuck (model, 0.06 m/s: re-stall 0.42 / 1.37 s, base rules 0.19 / 0.31 s).
 * A push without progress from the start counts as a HOLD (a track held / blocked before the
 * command: the overspeed rules stay, release 8x / 0.16 s, base rules 22x / 3 s) when ff + I sat at
 * the kick bound min(cap, TACH_FAULT_U) for SC_ST_BND_N samples of a kick (the strongest push
 * allowed did not move it).  Only this bound leg classifies a HOLD: a time leg ("0.5 s at the
 * report level") also caught heavy starts that rock while stopped, which then re-stalled; the
 * bound leg needs SC_ST_BND_N = 7 samples (break-away 370..400 reached the bound for 5..6 samples).
 * Window end: WIN ends after SC_ST_WIN_N samples only when the side then runs steadily
 * (SC_STICK_RUN_N samples within 25 % of sp, the i_run learning gate) or has pushed SC_ST_WIN_NP
 * samples at the report level without progress (a hold: then the overspeed rules, np_post arms).
 * A heavy start that re-stalls right after the window (stick-slip, never steady) keeps the base
 * rules (otherwise the overspeed rule after the re-stall's kick cut it and it re-stalled again,
 * 0.57 s vs 0.36 s in the model).
 * The phase never raises the effort: it only keeps rules from lowering it.
 * SC_START_PHASE 0 compiles these rules without the start phase. */
#ifndef SC_START_PHASE
#define SC_START_PHASE       1
#endif
#define SC_ST_START          0u      /* no progress yet in this command */
#define SC_ST_HOLD           1u      /* pushed without progress from the start: held / blocked */
#define SC_ST_WIN            2u      /* first progress came from START: base rules (see the window end) */
#define SC_ST_RUN            3u      /* all rules, overspeed included (also after the release of a HOLD) */
#ifndef SC_ST_BND_N
#define SC_ST_BND_N          7u      /* samples at the kick bound */
#endif
#ifndef SC_ST_WIN_N
#define SC_ST_WIN_N          100u    /* samples (1 s) after the first progress, at least */
#endif
#ifndef SC_ST_WIN_NP
#define SC_ST_WIN_NP         40u     /* samples at the report level without progress that end WIN */
#endif
#define SC_TACH_RETRY_N      100u    /* samples latched with no edge before a retry (1 s) */
#define SC_TACH_RETRY_MAX    3u      /* retries per episode (an edge ends the episode) */

typedef struct {
  float sp;        /* setpoint after slew, ERPM */
  float meas;      /* filtered measured speed, ERPM */
  float integ;     /* integral term, duty (in the direction of sp) */
  float u;         /* last output, duty, signed */
  float u_cap;     /* current-limit foldback cap, duty */
  uint16_t nofb;   /* samples driven hard without tach */
  uint16_t fb_ok;  /* consecutive samples with tach while in FF-only */
  uint8_t faults;  /* SC_F_* of the last sample */
  uint8_t latched; /* SC_F_TACH persists across samples */
  float sp_prev;   /* 20008: |sp| of the previous sample, for the ka term */
  uint16_t noread; /* 20008: samples driven without a speed reading (SC_FL_START) */
  float base;      /* 20008: ff + I of the last sample (SC_FL_AW_SLEW) */
  /* 20009 SC_FL_STICK.  since_edge is an input set by the glue before each
   * sc_step (s; < 0 = unknown); the rest is controller state.  sc_reset
   * keeps the learned values (u_brk, i_run, *_ok) and since_edge. */
  float since_edge;   /* input: seconds since the last tach edge (any edge) */
  float last_ok;      /* |reading| of the last OK sample, ERPM */
  float ok_age;       /* seconds since that sample */
  float u_brk[2];     /* learned break-away effort, duty, [0] fwd [1] rev */
  float i_run[2];     /* learned running integral, duty, [0] fwd [1] rev */
  uint8_t brk_ok;     /* bit 0/1: u_brk[0/1] learned */
  uint8_t run_ok;     /* bit 0/1: i_run[0/1] learned */
  uint8_t stuck;      /* 1 while kicking (no reading, no edge), 2 = slow-stall kick, 3 = kick paused (progress seen) */
  uint8_t slip_n;     /* samples left with the running-level floor */
  uint16_t steady_n;  /* samples of steady motion (learning gate) */
  uint16_t retry_n;   /* samples latched with no edge */
  uint8_t retries;    /* tach-fault retries in this episode */
  uint8_t held;       /* 1: this sample used a held reading (telemetry) */
  uint16_t kicks;     /* break-away kicks since boot (telemetry, wraps) */
  uint16_t still_n;   /* samples without a (held) reading since the last one */
  /* 20009 slow stall (transient, cleared by sc_reset) */
  uint8_t moved;      /* 1: the reading reached SC_STALL_PCT of the setpoint in this command */
  uint8_t slow_n;     /* samples in a row below SC_STALL_PCT */
  float i_pre;        /* integral when the slow-stall kick started */
  float m_prev;       /* reading in the commanded direction, previous sample (ERPM) */
  float m_win;        /* reading when the current low window started (ERPM) */
  uint16_t stalls;    /* slow-stall kicks since boot (also counted in kicks; telemetry) */
  /* 20009.  pos / pos_ok are inputs set by the glue before each sc_step (pos_ok 0 =
   * not set: the no-progress report and the travel test of the reading hold are off) */
  int16_t  pos;       /* input: net hall steps, robot-forward positive, wraps */
  uint8_t  pos_ok;    /* input: 1 = pos is valid */
  uint8_t  post_n;    /* samples left in the window after a slow-stall kick */
  int16_t  pos_okat;  /* pos at the last OK reading */
  uint8_t  ovr;       /* last sample: 1 = effort capped (overspeed), 2 = integral dropped (and capped) */
  uint16_t ovrs;      /* samples with an overspeed bound since boot (telemetry, wraps) */
  uint8_t  ovr_n;     /* OK readings in a row above o1 (integral drop debounce) */
  /* 20009: no-progress REPORT (telemetry only, never changes the output) */
  int16_t  np_pos;    /* anchor: pos at the last progress (or push-back) */
  uint16_t np_n;      /* samples in a row at high effort without progress */
  uint8_t  np;        /* 1: the track is not progressing under high effort (reg 161) */
  uint8_t  np_cnt;    /* episodes since boot, saturates at SC_NP_CNT_MAX (reg 161) */
  uint8_t  np_post;   /* samples left in which a release arms the overspeed rule (SC_OVR_NP) */
  float    i_np;      /* integral at the last progress */
  /* 20009: start phase of the command (SC_START_PHASE; transient, cleared by sc_reset) */
  uint8_t  st;        /* SC_ST_* */
  uint8_t  st_n;      /* WIN: samples left of SC_ST_WIN_N */
  uint8_t  st_b;      /* START: samples at the kick bound */
} sc_side_t;
/* 20009: 1 while a kick runs (stuck 1..3) or a slow-stall kick just ended (the glue
 * then lets sc_plaus pass high readings); 2 while np_post is armed (sc_plaus then ends the
 * start cap for the command).  sp_cmd is this sample's command (as given to sc_plaus): a
 * command of the other sign than the side's setpoint (a reversal, also during its SP_DECEL ramp)
 * gets 0, since sc_step clears this state on the reversal; 0 in the start phase (above). */
#define SC_KICK_WIN_CMD      1   /* sc_kick_window() takes the command */
uint8_t sc_kick_window(const sc_side_t *s, float sp_cmd);

/* 20008: tach edge ring for the multi-edge speed estimate.  The IC ISR
 * pushes the capture time (Timer5, 16 us ticks) of every edge it accepts
 * as a period and restarts the ring with the current edge whenever it
 * reports no period (first edge after stale, direction change and its
 * 5-edge filter; rc2: the filtered edges too, so the first accepted edge
 * measures from the edge before it).  The main loop takes a copy
 * (IC_edges) with interrupts held off. */
#define SC_RING_N      8u
#define SC_EST_RC2     1    /* 20008 rc2 estimate rules (see sc_est) */
typedef struct {
  uint16_t ts[SC_RING_N];   /* capture times, ts[head] newest */
  uint8_t  head;
  uint8_t  n;               /* valid entries, 0..SC_RING_N */
} sc_ring_t;

typedef struct {
  uint16_t ts[SC_RING_N];   /* newest first */
  uint8_t  n;
  uint16_t now;             /* Timer5 when the copy was taken */
} sc_edges_t;

void    sc_ring_push(volatile sc_ring_t *r, uint16_t capture);
void    sc_ring_reset(volatile sc_ring_t *r);
void    sc_ring_copy(const volatile sc_ring_t *r, sc_edges_t *e);   /* caller holds interrupts off */
/* period as IC_period() (NONE / BAD only); max_edges 1..SC_RING_N-1; win
 * in Timer5 ticks; decay in 1/100: the estimate is bounded by decay/100
 * edges per "time since the newest edge" once that time exceeds decay/100
 * mean periods.  rc2: needs 2 edges in the ring; averages 1 interval only
 * while the ring holds 2 edges, else 2 (beyond win if need be) or an even
 * count up to max_edges within win.  Returns SC_TACH_*; *used = intervals
 * averaged. */
uint8_t sc_est(const sc_edges_t *e, uint16_t period, int8_t sign, uint8_t max_edges,
               uint16_t win, uint16_t decay, float *erpm, uint8_t *used);

/* 20009: speed plausibility, with CL_FLAGS bit 3.  A reading whose
 * magnitude exceeds SC_PLAUS_K x max(|setpoint|, |last accepted reading|) +
 * SC_PLAUS_ABS is held at the last accepted reading, at most SC_PLAUS_RUN samples
 * in a row (a real jump, e.g. the robot pushed by hand, is then accepted). */
#define SC_PLAUS_K    3.0f
#define SC_PLAUS_ABS  1500.0f   /* ERPM, ~0.11 m/s */
#define SC_PLAUS_RUN  4u
/* 20009: start cap.  In about 1 of 32
 * side-starts at 0.06 m/s on concrete (ground test) the first reading after a
 * start/reversal read ~0.11 m/s (1.9 x sp) for one telemetry poll although
 * IC_REV_SKIP skips 3 progress edges after a reversal: the track cannot be
 * that fast 0.15 s after a start with the integral still near 0 (the first
 * intervals are faster rotor steps, e.g. gear lash).  While SC_STALL_LO_SP <=
 * |command| < SC_PLAUS_START_SP, an OK reading in the commanded direction is limited to
 * |sp| x SC_PLAUS_START_K for the first SC_PLAUS_START_N0 OK readings of a
 * command (a new command = from 0 or a sign change), then the bound grows by
 * SC_PLAUS_START_STEP x |sp| per OK reading (1.9 x at 0.25 s after the first
 * reading); from the SC_PLAUS_START_NMAX-th (3.0 x, 0.47 s) on there is no cap.  It
 * caps, it does not hold: P still sees a fast side, and a reading below the
 * bound is never touched.  Model: the artefact 7/32 -> 0/32 starts,
 * start time unchanged.  Not below SC_STALL_LO_SP: at 0.02 m/s the first reading
 * comes ~0.4 s after a start and the cap kept P from cutting real start surges
 * (model: true max 4.8 -> 6.4 x sp).  A bleed of the kept kick
 * after a slow stall was also tried; it re-stalled the sticky plant and was dropped. */
#define SC_PLAUS_START_SP    4225.0f  /* ERPM, 0.3 m/s (= SC_STALL_SP_MAX) */
#ifndef SC_PLAUS_START_K
#define SC_PLAUS_START_K     1.4f    /* x |sp| */
#endif
#ifndef SC_PLAUS_START_STEP
#define SC_PLAUS_START_STEP  0.05f   /* x |sp| per OK reading after SC_PLAUS_START_N0 */
#endif
#ifndef SC_PLAUS_START_N0
#define SC_PLAUS_START_N0    15u     /* OK readings at SC_PLAUS_START_K before the bound grows */
#endif
#define SC_PLAUS_START_NMAX  47u     /* no cap from this OK reading on (bound 3.0 x |sp|) */
#define SC_PLAUS_PASS_K      1.9f    /* a kick-window reading passes the cap only above max(o1, this x |sp|) */
typedef struct {
  float   last;      /* last accepted reading, ERPM */
  uint8_t run;       /* rejections in a row */
  uint8_t rejects;   /* since boot, wraps (reg 247 bits 3..7 / 11..15, 5 bit) */
  int8_t  st_sg;     /* sign of the command of the current start (0 = none) */
  uint8_t st_n;      /* OK readings since that start (counts to SC_PLAUS_START_NMAX) */
  uint8_t open;      /* input (glue): 1 = a kick runs or just ended: the plausibility rule holds
                      * nothing (a break-away / release is exactly such a jump; holding it
                      * hid the lunge from P for 40 ms).  The start cap still applies. */
} sc_plaus_t;
float sc_plaus(sc_plaus_t *p, float v, float sp, uint8_t tach_state);

void  sc_reset(sc_side_t *s, const sc_gains_t *g);
void  sc_init_learned(sc_side_t *s);   /* 20009: once at power-up, before sc_reset */
uint8_t sc_tach(uint16_t period, uint32_t since_edge_t4, int8_t sign, float *erpm);
float sc_slew(float cur, float tgt, float accel, float decel, float dt);
float sc_step(sc_side_t *s, const sc_gains_t *g, float sp_cmd,
              float meas_raw, uint8_t tach_state, uint16_t current,
              uint8_t stop_now);
/* 20007: battery-overcurrent log (regs 223..241).  Written by the main
 * loop, read by the reply ISR (16-bit fields, atomic on the PIC24). */
typedef struct {
  uint16_t trips;        /* since boot, 15 bit */
  uint16_t loop_at;      /* reg 132 value at the last trip */
  uint32_t sample_at;    /* controller sample count at the last trip */
  uint16_t bat[2];       /* battery-side A/B counts at the trip */
  int16_t  u[2];         /* drive efforts (duty) at the trip */
  uint16_t info;         /* lo: drive mode, bit 8/9: side A/B at or over the trip level */
  uint16_t peak[2];      /* peak A/B counts since the last read */
  uint8_t  peak_clear[2];
} sc_oclog_t;

void     sc_oclog_current(volatile sc_oclog_t *l, uint16_t a, uint16_t b);
void     sc_oclog_trip(volatile sc_oclog_t *l, uint16_t a, uint16_t b, uint16_t level,
                       uint16_t loop_count, uint32_t sample, int16_t u_l, int16_t u_r, uint8_t mode);
uint16_t sc_oclog_age(volatile sc_oclog_t *l, uint32_t sample_now);   /* 0.1 s units, 0x7FFF = none / saturated */
uint16_t sc_oclog_peak_read(volatile sc_oclog_t *l, uint8_t side);   /* read clears */

/* 20007: once per controller sample; returns 1 while both sides must stop */
void    sc_oc_init(sc_oc_t *o, uint16_t trips_now);   /* defaults + reset */
void    sc_oc_config(sc_oc_t *o, uint16_t holdoff_ms, float ramp, uint8_t latch_n, uint16_t window_ms);
void    sc_oc_reset(sc_oc_t *o, uint16_t trips_now);   /* state only, keeps the configuration */
float   sc_oc_u_slew(const sc_oc_t *o, float u_slew);  /* effort rise limit to use this sample */
uint8_t sc_oc_step(sc_oc_t *o, uint8_t oc_active, uint16_t trips_now, uint8_t cmd_zero);

#endif
