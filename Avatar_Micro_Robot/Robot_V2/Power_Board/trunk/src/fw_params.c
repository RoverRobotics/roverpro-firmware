/*
 * fw_params.c -- see fw_params.h.  20005: DEE-checked load, fwp_get/fwp_guard.
 * 20006: id 64 = flipper offset (outside the table), reg 156.  No hardware access; storage goes through
 * fwp_ee_read()/fwp_ee_write() so tools/hosttest can compile this file.
 *
 * Defaults: everything that existed in 20003 keeps its 20003 value
 * (watchdog 333 ms, tach stale 250 ms, battery trip 512 counts, no flipper
 * minimum, no slew, no current limit).  The 20003 closed-loop gains in these
 * units would be Kp 400 (0.04 duty/ERPM) and Ki 240 (0.24 duty/(ERPM*s)):
 * 1 old "au" = 12.5 ERPM, effort 1.0 = 1000 duty, PID at 100 Hz.  With the
 * measured plant gain (54 ERPM/duty) that is a loop gain of ~2.2 and the
 * host-test model overshoots 65 % at 0.06 m/s, so the defaults are
 * Kp 150 (0.015) and Ki 60 (0.06, Ti = 0.25 s), tuned on the model
 * (tools/hosttest/test_ctrl.c, tau 120 ms assumed, not yet measured).
 * Feedforward and setpoint scale come from the B8
 * bench run on 20003 (jack, no load, regs 2/4 = ERPM/2):
 *   left  reg ~ 217*(byte offset - 7.2), right ~ 216*(offset - 8.0)
 *   -> kV = 8 duty / 434 ERPM = 0.0184 duty/ERPM both sides.
 * kS per side and direction from the 1-byte break-away sweep (jack test
 * batch, each track alone): L fwd 8, L rev 9, R fwd 9, R rev 9 bytes
 * -> 64 / 72 / 72 / 72 duty (1 byte = 8 duty).
 * The 20003 feedforward (6.7 duty + 0.056 duty/ERPM) was ~9x too low in kS.
 * SP_SCALE 2817 = the driver's open-loop scale (50 byte steps per m/s,
 * 14085 ERPM per m/s); 250 reproduces the 20003 creep mapping.
 *
 * 20007:
 *  - SP_ACCEL default 20000 ERPM/s (1.42 m/s^2), minimum 2000: a full-scale
 *    setpoint step from rest no longer reaches the bridge as one jump.  The
 *    open-loop ramp (660 duty/s, measured) leaves an effort excess over the
 *    back-EMF of about 660 duty/s * tau (0.13 s) = 86 duty; the closed loop
 *    following a setpoint ramp a leaves (kV + Kp) * a * tau = 0.0334 * a * 0.13,
 *    which is the same 86 duty at a = 19 800 ERPM/s.  Bench (jack, fresh
 *    pack): +100 from rest at 16 000 / 24 000 ERPM/s, peaks 180 / 211 raw
 *    total, no trip.  0 ("off") is no longer accepted.
 *  - SP_DECEL default 28000 ERPM/s (1.99 m/s^2, the driver's decel); it
 *    limits reductions to a non-zero setpoint and reversals.  A zero
 *    command still stops at once (as open loop and 20004..20006).
 *  - SP_SCALE maximum 5000 (byte 250 = 62 500 ERPM = 4.4 m/s; the tach
 *    plausibility limit SC_PERIOD_MIN is 62 500 ERPM): 40 byte steps per m/s
 *    is SP_SCALE 3521 (byte 250 = 44 016 ERPM = 3.1 m/s).
 *  - OL_RAMP (id 23) 660 duty/s: the open-loop ramp measured on a test robot
 *    with 20006 (0 -> 981 duty in 1.49 s, 2026-11-23), now time based.
 *  - U_SLEW (id 24) 660 duty/s: closed-loop effort may rise no faster than
 *    the open-loop ramp (above the break-away kS, which is applied at once).
 *  - ids 25..31 are protection settings (the driver writes them only with an
 *    explicit unlock): battery-trip hold-off 500 ms, ramp-back 330 duty/s
 *    (half the normal rise limit: the pack has just been at its limit),
 *    3 trips in 10 s latch; fan profile 40 -> 50 degC as FANCtrlIni
 *    programs it, 50 % while the tracks move.  Minimums keep each of them
 *    from being switched off except FAN_MOTION_MIN (0 = no motion floor;
 *    the chip's own profile still runs).
 *
 * 20008 (docs/closed-loop.md):
 *  - KP 150 -> 250: with the multi-edge estimate the measurement noise is
 *    lower, so the higher gain no longer turns noise into effort.
 *  - EST_EDGES 6 / EST_WIN_MS 40 / EST_DECAY 150: speed from up to 6 edge
 *    intervals within 40 ms; decay only after 1.5 mean periods without an
 *    edge.
 *  - KS_RUN_*: running friction from the J2 jack sweep (line through the
 *    steady points above break-away, kV fixed): 60.6 / 62.1 / 59.6 / 62.5
 *    duty; the break-away KS_* stay for the effort step at the start.
 *  - KA 900 = tau * kV (0.05 s * 0.0184) of the unloaded jack track.
 *  - V_BREAK, KV_HI, KP_LO 0 = off (kept for the ground session).
 *  - CL_FLAGS 3 = slew-aware integration + start without P.
 *
 * 20009 (docs/closed-loop.md, docs/effort-limits.md, docs/parameters.md):
 *  - TACH_FAULT_U default 150 -> 400: on concrete a loaded side needs up to
 *    ~170 duty to break away, and 150 latched FF-only on a stall (first
 *    ground run); 400 removed the misfire (second run).  Stored tables keep
 *    their value.
 *  - CL_FLAGS bit 2 SC_FL_STICK (reading hold through direction-filter
 *    blanks, break-away kick, running-level floor, tach-fault guard on real
 *    edge absence + retry), bit 3 SC_FL_DIRGLITCH (net-step rule: a back step
 *    is not a reversal, InputCapture.c).
 *  - CL_FLAGS bit 4 = thermal derate (board_health.h; drive efforts capped
 *    above 60 degC on the fan-chip inputs).  Off by default.
 *  - ids 46..47 appended, layout 0x012E -> 0x0130; a stored 0x012E table is
 *    read (values keep their ids, 46..47 at defaults, MIGRATED | DIRTY).
 *    FLIP_RAMP 248 duty/s = the fixed 20007 rate; BAT_ILIM_PCT 80 = the soft
 *    limit at 0.8 x BAT_OC_TRIP, used only with CL_FLAGS bit 5 (off by
 *    default; it can only lower the effort, BAT_OC_TRIP and the trip itself
 *    are unchanged).  CL_FLAGS bit 5 battery soft limit, bit 6 voltage-
 *    compensated feedforward, bit 7 closed loop scheduled on Timer4 time (true
 *    100 Hz), bit 8 low-voltage derate (board_health.h); all off by default.
 *    CL_FLAGS range 0..511.
 *  - CL_FLAGS default 3 -> 15 (bits 2 and 3 on).  Upgrade from a 0x012E
 *    table (2.0.8 stored 0..3): bits 2 and 3 did not exist there, so they
 *    take the new default and the stored bits 0/1 are kept (3 -> 15,
 *    0 -> 12, 1 -> 13, 2 -> 14).  A value stored in layout 0x0130 is kept
 *    as it is.
 */
#include "fw_params.h"

const fwp_meta_t fwp_meta[FWP_COUNT] = {
  /*  def    min    max */
  {   250,     0, 10000 },  /* KP            20008: was 150 */
  {    60,     0, 10000 },  /* KI            */
  {   640,     0,  3000 },  /* KS_L (forward) */
  {   720,     0,  3000 },  /* KS_R (forward) */
  {  1843,     0, 20000 },  /* KV_L          */
  {  1843,     0, 20000 },  /* KV_R          */
  {  1000,     0,  1000 },  /* I_MAX         */
  {  1000,     0,  1000 },  /* U_MAX         */
  {     0,     0,   950 },  /* MEAS_ALPHA    */
  { 20000,  2000, 32000 },  /* SP_ACCEL      20007: was 0 (off), 0..32000 */
  { 28000,     0, 32000 },  /* SP_DECEL      20007: was 0 */
  {  2817,   100,  5000 },  /* SP_SCALE      20007: max was 3000 */
  {   333,   100,  1000 },  /* WATCHDOG_MS   */
  {   250,    50,  1000 },  /* TACH_STALE_MS */
  {   500,   100,  5000 },  /* TACH_FAULT_MS */
  {   400,    20,  1000 },  /* TACH_FAULT_U  20009: was 150 (misfired on a loaded stall on the ground) */
  {     0,     0,  1023 },  /* ILIM_L        */
  {     0,     0,  1023 },  /* ILIM_R        */
  {   512,   200,   512 },  /* BAT_OC_TRIP   */
  {     0,     0,   500 },  /* FLIPPER_MIN   */
  {     0,     0,  1023 },  /* LOWV_WARN     */
  {   720,     0,  3000 },  /* KS_L_REV      */
  {   720,     0,  3000 },  /* KS_R_REV      */
  {   660,   100,  2000 },  /* OL_RAMP       20007 */
  {   660,   100, 10000 },  /* U_SLEW        20007 */
  {   500,   100,  5000 },  /* OC_HOLDOFF_MS 20007 protection */
  {   330,    50,  2000 },  /* OC_RAMP       20007 protection */
  {     3,     1,    10 },  /* OC_LATCH_N    20007 protection */
  { 10000,  1000, 30000 },  /* OC_WINDOW_MS  20007 protection */
  {    40,    25,    50 },  /* FAN_T_START   20007 protection (FANCtrlIni value) */
  {    50,    30,    70 },  /* FAN_T_FULL    20007 protection (FANCtrlIni value); used as >= start + 4 */
  {   120,     0,   240 },  /* FAN_MOTION_MIN 20007 protection (50 %) */
  {     6,     0,     7 },  /* EST_EDGES     20008 */
  {    40,     5,   200 },  /* EST_WIN_MS    20008 */
  {   150,   100,   400 },  /* EST_DECAY     20008 */
  {   606,     0,  3000 },  /* KS_RUN_L      20008 */
  {   621,     0,  3000 },  /* KS_RUN_R      20008 */
  {   596,     0,  3000 },  /* KS_RUN_L_REV  20008 */
  {   625,     0,  3000 },  /* KS_RUN_R_REV  20008 */
  {     0,     0,  5000 },  /* V_BREAK       20008 */
  {   900,     0, 10000 },  /* KA            20008 */
  {     0,     0,  2000 },  /* KV_HI         20008 */
  { 14000,  1000, 32000 },  /* V_KNEE        20008 */
  {     0,     0, 10000 },  /* KP_LO         20008 */
  {     0,     0, 10000 },  /* V_SCHED       20008 */
  {    15,     0,   511 },  /* CL_FLAGS      20008 (0..3, default 3); 20009: max 511 (bit 2 SC_FL_STICK, 3 SC_FL_DIRGLITCH, 4 thermal derate, 5 battery soft limit, 6 voltage-compensated FF, 7 Timer4 scheduling, 8 low-voltage derate), default 15 */
  {   248,    50,  2000 },  /* FLIP_RAMP     20009: open-loop flipper ramp duty/s, default = the fixed 20007 rate */
  {    80,    50,    95 },  /* BAT_ILIM_PCT  20009: soft limit at this % of BAT_OC_TRIP (only with CL_FLAGS bit 5) */
};

uint16_t fwp_val[FWP_COUNT];
uint16_t fwp_status = 0;

static uint16_t fwp_saved_crc = 0;
static uint8_t  fwp_saved_valid = 0;
static uint8_t  fwp_last_id = 0xFF;
static uint8_t  fwp_last_result = FWP_W_NONE;
static uint16_t fwp_write_count = 0;
static uint8_t  fwp_save_result = FWP_SAVE_NONE;
static uint8_t  fwp_save_count = 0;

/* RX ISR -> main loop.  The ISR fills id/value/code, then sets pend. */
static volatile uint8_t  fwp_seq = 0;        /* 0 idle, 1 id selected, 2 hi received */
static volatile uint8_t  fwp_sel = 0xFF;     /* selected id (also for regs 140..146) */
static volatile uint8_t  fwp_hi = 0;
static volatile uint8_t  fwp_pend = 0;
static volatile uint8_t  fwp_pend_id = 0;
static volatile uint16_t fwp_pend_val = 0;
static volatile uint8_t  fwp_pend_code = 0;  /* 0 = apply, else a result to record */
static volatile uint8_t  fwp_busy = 0;
static volatile uint8_t  fwp_req_save = 0;
static volatile uint8_t  fwp_req_defaults = 0;

uint16_t fwp_crc16(uint16_t crc, uint16_t word)
{
  uint8_t i, k;
  uint8_t b;
  for (k = 0; k < 2; k++) {
    b = k == 0 ? (uint8_t)(word >> 8) : (uint8_t)word;
    crc ^= (uint16_t)b << 8;
    for (i = 0; i < 8; i++)
      crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
  }
  return crc;
}

/* 20007: layout word and count as parameters (the 20004 table has 23) */
static uint16_t fwp_table_crc_n(uint16_t layout, const uint16_t *v, uint8_t n)
{
  uint8_t i;
  uint16_t crc = fwp_crc16(0xFFFFu, layout);
  for (i = 0; i < n; i++) crc = fwp_crc16(crc, v[i]);
  return crc;
}

static uint16_t fwp_table_crc(const uint16_t *v)
{
  return fwp_table_crc_n(FWP_LAYOUT_WORD, v, FWP_COUNT);
}

static void fwp_update_dirty(void)
{
  if (fwp_saved_valid && fwp_table_crc(fwp_val) == fwp_saved_crc) fwp_status &= ~FWP_S_DIRTY;
  else fwp_status |= FWP_S_DIRTY;
}

void fwp_defaults(void)
{
  uint8_t i;
  for (i = 0; i < FWP_COUNT; i++) fwp_val[i] = fwp_meta[i].def;
  fwp_update_dirty();
}

uint8_t fwp_set(uint8_t id, uint16_t v)
{
  if (id >= FWP_COUNT) return FWP_W_BAD_ID;
  if (v < fwp_meta[id].min || v > fwp_meta[id].max) return FWP_W_RANGE;
  fwp_val[id] = v;
  fwp_update_dirty();
  return FWP_W_OK;
}

/* 20005: read words [first, first+n) twice; 0 only if the DEE reported no
 * error and both passes agree (a flash read under a bad supply or a DEE in
 * an unexpected state must not become a live table). */
static uint8_t fwp_read_stable(uint16_t first, uint8_t n, uint16_t *out)
{
  uint8_t i, pass;
  uint16_t w;
  for (pass = 0; pass < 2; pass++) {
    for (i = 0; i < n; i++) {
      w = fwp_ee_read(first + i);
      if (pass == 0) out[i] = w;
      else if (out[i] != w) return 1;
    }
    if (fwp_ee_error()) return 1;
  }
  return 0;
}

static uint8_t fwp_read_retry(uint16_t first, uint8_t n, uint16_t *out)
{
  if (!fwp_read_stable(first, n, out)) return 0;
  return fwp_read_stable(first, n, out);
}

/* Boot: use the stored table only if the DEE initialises and reads without
 * error (twice, identical), and layout, CRC and every bound check pass;
 * otherwise defaults, with the reason in fwp_status.  Defaults are in RAM
 * before the first DEE access, so no path leaves zeros or a partial table. */
void fwp_load(void)
{
  uint16_t tmp[FWP_COUNT + 2];       /* [0] layout, [1..n] values, [n+1] CRC */
  uint8_t i, n;

  fwp_status = 0;
  fwp_saved_valid = 0;
  for (i = 0; i < FWP_COUNT; i++) fwp_val[i] = fwp_meta[i].def;

  (void)fwp_ee_error();              /* drop flags left by earlier DEE users */
  if (fwp_ee_init() != 0 && fwp_ee_init() != 0) {
    fwp_status |= FWP_S_EE_FAIL;
    goto out;
  }
  if (fwp_read_retry(FWP_EE_BASE, 1, tmp)) {
    fwp_status |= FWP_S_EE_FAIL;
    goto out;
  }
  if (tmp[0] == 0xFFFFu) {           /* never saved (or erased) */
    fwp_status |= FWP_S_NO_TABLE;
    goto out;
  }
  /* 20007: the current layout, or the 20004..20006 one (same ids, fewer) */
  if (tmp[0] == FWP_LAYOUT_WORD) n = FWP_COUNT;
  else if (tmp[0] == FWP_LAYOUT_WORD_20008) n = FWP_COUNT_V1_20008;   /* 20009 */
  else if (tmp[0] == FWP_LAYOUT_WORD_20007) n = FWP_COUNT_V1_20007;
  else if (tmp[0] == FWP_LAYOUT_WORD_20004) n = FWP_COUNT_V1_20004;
  else {
    fwp_status |= FWP_S_LAYOUT_FAIL;
    goto out;
  }
  if (fwp_read_retry(FWP_EE_BASE, (uint8_t)(n + 2u), tmp)) {
    fwp_status |= FWP_S_EE_FAIL;
    goto out;
  }
  if (tmp[0] != (n == FWP_COUNT ? FWP_LAYOUT_WORD : n == FWP_COUNT_V1_20008 ? FWP_LAYOUT_WORD_20008
                 : n == FWP_COUNT_V1_20007 ? FWP_LAYOUT_WORD_20007 : FWP_LAYOUT_WORD_20004)) {   /* changed between the two reads */
    fwp_status |= FWP_S_EE_FAIL;
    goto out;
  }
  if (tmp[n + 1] != fwp_table_crc_n(tmp[0], tmp + 1, n)) {
    fwp_status |= FWP_S_CRC_FAIL;
    goto out;
  }
  if (n == FWP_COUNT_V1_20004) {
    /* 20007: "0 = off" in an old table was the old default; the slews now
     * have non-zero defaults (and SP_ACCEL no longer accepts 0) */
    if (tmp[1 + FWP_SP_ACCEL] == 0u) tmp[1 + FWP_SP_ACCEL] = fwp_meta[FWP_SP_ACCEL].def;
    if (tmp[1 + FWP_SP_DECEL] == 0u) tmp[1 + FWP_SP_DECEL] = fwp_meta[FWP_SP_DECEL].def;
  }
  if (n < FWP_COUNT_V1_20008) {
    /* 20008: the old KP default goes with the old single-period estimate.
     * 20009: only for tables older than 20008 -- a 20008 table's KP
     * (150 is a legitimate choice there, see the ROS 2 driver configuration) is kept */
    if (tmp[1 + FWP_KP] == 150u) tmp[1 + FWP_KP] = fwp_meta[FWP_KP].def;
  }
  if (n == FWP_COUNT_V1_20008) {
    /* 2.0.9: CL_FLAGS bits 2 and 3 did not exist in a 0x012E table (2.0.8 accepted 0..3), so no stored
     * value chose them: they take the 2.0.9 default (on), the stored bits 0 and 1 are kept.  The 2.0.8
     * default 3 becomes 15; a table saved in layout 0x0130 keeps whatever it holds. */
    tmp[1 + FWP_CL_FLAGS] |= (uint16_t)(fwp_meta[FWP_CL_FLAGS].def & ~FWP_CL_FLAGS_20008_BITS);
  }
  for (i = 0; i < n; i++) {
    if (tmp[1 + i] < fwp_meta[i].min || tmp[1 + i] > fwp_meta[i].max) {
      fwp_status |= FWP_S_RANGE_FAIL;
      goto out;
    }
  }
  for (i = 0; i < n; i++) fwp_val[i] = tmp[1 + i];
  if (n == FWP_COUNT) {
    fwp_saved_crc = tmp[FWP_COUNT + 1];
    fwp_saved_valid = 1;
  } else {
    fwp_status |= FWP_S_MIGRATED;    /* not saved in this layout yet: DIRTY */
  }
  fwp_status |= FWP_S_LOADED;
out:
  (void)fwp_guard();                 /* last word on what goes live */
  fwp_update_dirty();
}

/* 20005 */
uint16_t fwp_get(uint8_t id)
{
  uint16_t v;
  if (id >= FWP_COUNT) return 0;
  v = fwp_val[id];
  if (v < fwp_meta[id].min || v > fwp_meta[id].max) return fwp_meta[id].def;
  return v;
}

uint8_t fwp_guard(void)
{
  uint8_t i, fixed = 0;
  for (i = 0; i < FWP_COUNT; i++) {
    if (fwp_val[i] < fwp_meta[i].min || fwp_val[i] > fwp_meta[i].max) {
      fwp_val[i] = fwp_meta[i].def;
      fixed = 1;
    }
  }
  if (fixed) {
    fwp_status |= FWP_S_GUARD;
    fwp_update_dirty();
  }
  return fixed;
}

/* Values first, then layout, CRC last: an interrupted save fails the CRC at
 * the next boot and falls back to defaults instead of a mixed table.
 * DataEEWrite skips words that did not change. */
uint8_t fwp_save(void)
{
  uint8_t i, err = 0;
  uint16_t crc;

  (void)fwp_guard();                 /* 20005: never store an out-of-range value */
  (void)fwp_ee_error();
  crc = fwp_table_crc(fwp_val);

  for (i = 0; i < FWP_COUNT; i++) err |= fwp_ee_write(fwp_val[i], FWP_EE_BASE + 1u + i);
  err |= fwp_ee_write(FWP_LAYOUT_WORD, FWP_EE_BASE);
  err |= fwp_ee_write(crc, FWP_EE_BASE + 1u + FWP_COUNT);

  if (fwp_save_count < 0x7F) fwp_save_count++;   /* reg 138 stays < 0x8000 */
  if (err) {
    fwp_save_result = FWP_SAVE_WRITE_ERR;
  } else {
    fwp_save_result = FWP_SAVE_OK;
    if (fwp_ee_read(FWP_EE_BASE) != FWP_LAYOUT_WORD ||
        fwp_ee_read(FWP_EE_BASE + 1u + FWP_COUNT) != crc) fwp_save_result = FWP_SAVE_VERIFY_ERR;
    for (i = 0; i < FWP_COUNT; i++)
      if (fwp_ee_read(FWP_EE_BASE + 1u + i) != fwp_val[i]) fwp_save_result = FWP_SAVE_VERIFY_ERR;
    if (fwp_ee_error()) fwp_save_result = FWP_SAVE_VERIFY_ERR;   /* 20005 */
  }
  if (fwp_save_result == FWP_SAVE_OK) {
    fwp_saved_crc = crc;
    fwp_saved_valid = 1;
    fwp_status &= ~FWP_S_SAVE_FAIL;
  } else {
    fwp_status |= FWP_S_SAVE_FAIL;
  }
  fwp_update_dirty();
  return fwp_save_result;
}

uint8_t fwp_service(void)
{
  uint8_t changed = 0;
  uint8_t id, code;
  uint16_t v;

  if (fwp_pend) {
    id = fwp_pend_id;
    v = fwp_pend_val;
    code = fwp_pend_code;
    fwp_pend = 0;
    if (code == 0 && id == FWP_ID_FLIPPER_OFFSET) {
      code = fwp_flipper_offset_write(v);            /* 20006 */
    } else if (code == 0) {
      code = fwp_set(id, v);
      if (code == FWP_W_OK) changed = 1;
    }
    fwp_last_id = id;
    fwp_last_result = code;
    fwp_write_count++;
  }
  if (fwp_busy) {
    fwp_busy = 0;
    fwp_last_result = FWP_W_BUSY;
    fwp_write_count++;
  }
  if (fwp_req_defaults) {
    fwp_req_defaults = 0;
    fwp_defaults();
    changed = 1;
  }
  if (fwp_req_save) {
    fwp_req_save = 0;
    fwp_save();
  }
  return changed;
}

static void fwp_post(uint8_t id, uint16_t v, uint8_t code)
{
  if (fwp_pend) { fwp_busy = 1; return; }
  fwp_pend_id = id;
  fwp_pend_val = v;
  fwp_pend_code = code;
  fwp_pend = 1;
}

void fwp_link_abort(void)
{
  if (fwp_seq == 2) fwp_post(fwp_sel, 0, FWP_W_ABORTED);
  fwp_seq = 0;
}

/* Called for every valid frame.  241/242/243 must be consecutive frames with
 * all motor bytes at 125; anything else in between cancels the sequence. */
void fwp_link_frame(uint8_t cmd, uint8_t val, int motors_neutral)
{
  if (cmd == FWP_CMD_SELECT || cmd == FWP_CMD_HI || cmd == FWP_CMD_LO) {
    if (!motors_neutral) {
      if (fwp_seq != 0 || cmd != FWP_CMD_SELECT) fwp_post(fwp_sel, 0, FWP_W_NOT_NEUTRAL);
      else fwp_post(val, 0, FWP_W_NOT_NEUTRAL);
      fwp_seq = 0;
      return;
    }
    if (cmd == FWP_CMD_SELECT) {
      fwp_sel = val;
      fwp_seq = 1;
    } else if (cmd == FWP_CMD_HI && fwp_seq == 1) {
      fwp_hi = val;
      fwp_seq = 2;
    } else if (cmd == FWP_CMD_LO && fwp_seq == 2) {
      fwp_post(fwp_sel, ((uint16_t)fwp_hi << 8) | val, 0);
      fwp_seq = 0;
    } else {
      fwp_link_abort();            /* hi without select, lo without hi */
    }
    return;
  }
  fwp_link_abort();
}

void fwp_request_save(void) { fwp_req_save = 1; }
void fwp_request_defaults(void) { fwp_req_defaults = 1; }

uint16_t fwp_register(uint8_t reg, uint8_t *handled)
{
  uint8_t sel = fwp_sel;
  *handled = 1;
  if (reg >= 160u && !(reg & 1u) && (uint8_t)((reg - 160u) >> 1) < FWP_COUNT)
    return fwp_val[(reg - 160u) >> 1];
  switch (reg) {
    case 102: return FWP_LAYOUT_WORD;
    case 104: return fwp_status;
    case 106: return ((uint16_t)fwp_last_id << 8) | fwp_last_result;
    case 108: return fwp_write_count & 0x7FFFu;
    case 138: return ((uint16_t)fwp_save_count << 8) | fwp_save_result;
    case 140: return sel;
    case 142: return sel < FWP_COUNT ? fwp_meta[sel].min : sel == FWP_ID_FLIPPER_OFFSET ? 0u : 0x8000u;
    case 144: return sel < FWP_COUNT ? fwp_meta[sel].max : sel == FWP_ID_FLIPPER_OFFSET ? 359u : 0x8000u;
    case 146: return sel < FWP_COUNT ? fwp_meta[sel].def : 0x8000u;
    case 156: return fwp_flipper_offset_read();      /* 20006 */
  }
  *handled = 0;
  return 0x8000u;
}
