# Parameter table

Since 2.0.4 the tunable values of the controller and of the protections are a table of 16-bit parameters with
bounds enforced by the firmware (`src/fw_params.c`). This page describes 2.0.8 (layout 0x012E, ids 0–45, plus the
flipper offset id 64).

## Reading and writing

- **Read:** register `160 + 2·id` (cmd 10). Every maximum is below 0x8000, so a value never reads as "unsupported".
- **Write:** three consecutive frames, each with `L = R = F = 125` (motors neutral):

  ```
  FD 7D 7D 7D F1 <id> cs     select the id (cmd 241)
  FD 7D 7D 7D F2 <hi> cs     value bits 15..8 (cmd 242)
  FD 7D 7D 7D F3 <lo> cs     value bits 7..0, then applied (cmd 243)
  ```

  Any other frame in between (including a register read, a bad frame or a timed-out partial frame) cancels the write.
  The main loop applies it within about 1 ms: bounds check, RAM value, side effects (gains, timeouts). The result is
  in register 106 (hi = id, lo = 1 OK, 2 BAD_ID, 3 OUT_OF_RANGE, 4 ABORTED, 5 NOT_NEUTRAL, 6 BUSY, 7 STORE_ERR) and
  register 108 counts writes. After cmd 241, registers 140–146 show the id, minimum, maximum and default.
- **Writes change RAM only.** Save with cmd 244 / val 0xA5, sent as 3 identical frames with the motors neutral; the
  result is in register 138. cmd 245 / val 0x5A (armed the same way) restores the defaults in RAM.
- **Example:** set KS_R (id 3) to 700 = 0x02BC: `FD 7D 7D 7D F1 03 92`, `FD 7D 7D 7D F2 02 92`,
  `FD 7D 7D 7D F3 BC D6`; read register 106 → `FD 6A 03 01 91` (id 3, OK); read register 166 → 700.

Every write is a standstill operation: a parameter can change live behaviour, so the motors must be neutral.

## Storage

- The table is stored in the data-EEPROM emulation (bank 1): a layout word, the values, then a CRC-16/CCITT-FALSE
  over the layout word and the values. The save order is values → layout → CRC, so a save cut by a reset fails the CRC
  at the next boot instead of loading a mixed table. A save is verified by reading everything back.
- **At boot** (since 2.0.5) the data EEPROM is initialised with one retry, every block is read twice and must match,
  and the DEE error flags are checked. A missing table loads the defaults (NO_TABLE). A table with a wrong layout,
  a bad CRC, a value out of bounds or a DEE error loads **all** defaults and sets a status bit in register 104 and
  register 112 bit 11.
- **At run time** (since 2.0.5) `fwp_get()` never returns an out-of-range value, and a guard repairs a corrupted RAM
  value on every main-loop pass (register 104 bit 8).
- **Migration** (since 2.0.7): a table written by an earlier 2.0.x build is loaded with its values kept under the same
  ids and the new ids at their defaults; register 104 shows LOADED | DIRTY | MIGRATED. Save once to store the new
  layout. Special cases: 2.0.7 turns a stored SP_ACCEL/SP_DECEL of 0 (the old "off" default) into the new defaults;
  2.0.8 turns a stored KP of 150 (the old default) into 250.
- A PICkit programming erases the table and the flipper offset.

## Parameters

Tier 2 parameters are protections: a host should write them only after an explicit unlock.

| id | reg | Name | Unit | Default | Min | Max | Since | Meaning |
|---|---|---|---|---|---|---|---|---|
| 0 | 160 | KP | 1e-4 duty/ERPM | 250 | 0 | 10000 | 2.0.4 | proportional gain (150 before 2.0.8) |
| 1 | 162 | KI | 1e-3 duty/(ERPM·s) | 60 | 0 | 10000 | 2.0.4 | integral gain |
| 2 | 164 | KS_L | 0.1 duty | 640 | 0 | 3000 | 2.0.4 | break-away feedforward, left forward |
| 3 | 166 | KS_R | 0.1 duty | 720 | 0 | 3000 | 2.0.4 | break-away feedforward, right forward |
| 4 | 168 | KV_L | 1e-5 duty/ERPM | 1843 | 0 | 20000 | 2.0.4 | speed feedforward, left |
| 5 | 170 | KV_R | 1e-5 duty/ERPM | 1843 | 0 | 20000 | 2.0.4 | speed feedforward, right |
| 6 | 172 | I_MAX | duty | 1000 | 0 | 1000 | 2.0.4 | integral limit |
| 7 | 174 | U_MAX | duty | 1000 | 0 | 1000 | 2.0.4 | effort limit |
| 8 | 176 | MEAS_ALPHA | 1/1000 | 0 | 0 | 950 | 2.0.4 | low-pass on the measured speed (0 = off) |
| 9 | 178 | SP_ACCEL | ERPM/s | 20000 | 2000 | 32000 | 2.0.4 | setpoint acceleration limit (since 2.0.7 always on) |
| 10 | 180 | SP_DECEL | ERPM/s | 28000 | 0 | 32000 | 2.0.4 | setpoint deceleration limit (0 = none); a zero command always stops at once |
| 11 | 182 | SP_SCALE | 0.1 ERPM per byte step | 2817 | 100 | 5000 | 2.0.4 | closed-loop setpoint per track byte step (2817 = 0.02 m/s per step) |
| 12 | 184 | WATCHDOG_MS | ms | 333 | 100 | 1000 | 2.0.4 | comms watchdog: motors stop without a valid frame |
| 13 | 186 | TACH_STALE_MS | ms | 250 | 50 | 1000 | 2.0.4 | tach period cleared this long after the last edge |
| 14 | 188 | TACH_FAULT_MS | ms | 500 | 100 | 5000 | 2.0.4 | no tach data for this long … |
| 15 | 190 | TACH_FAULT_U | duty | 150 | 20 | 1000 | 2.0.4 | … at or above this effort → tach fault, feedforward only |
| 16 | 192 | ILIM_L | ADC counts | 0 | 0 | 1023 | 2.0.4 | motor current limit, left (0 = off; closed loop only) |
| 17 | 194 | ILIM_R | ADC counts | 0 | 0 | 1023 | 2.0.4 | motor current limit, right |
| 18 | 196 | BAT_OC_TRIP | ADC counts | 512 | 200 | 512 | 2.0.4 | battery overcurrent trip level; can only be lowered (tier 2) |
| 19 | 198 | FLIPPER_MIN | duty | 0 | 0 | 500 | 2.0.4 | minimum non-zero flipper effort (0 = off) |
| 20 | 200 | LOWV_WARN | ADC counts | 0 | 0 | 1023 | 2.0.4 | low-voltage warning bit in register 112 (0 = off; no action) |
| 21 | 202 | KS_L_REV | 0.1 duty | 720 | 0 | 3000 | 2.0.4 | break-away feedforward, left reverse |
| 22 | 204 | KS_R_REV | 0.1 duty | 720 | 0 | 3000 | 2.0.4 | break-away feedforward, right reverse |
| 23 | 206 | OL_RAMP | duty/s | 660 | 100 | 2000 | 2.0.7 | open-loop drive ramp |
| 24 | 208 | U_SLEW | duty/s | 660 | 100 | 10000 | 2.0.7 | closed-loop effort rise limit above kS |
| 25 | 210 | OC_HOLDOFF_MS | ms | 500 | 100 | 5000 | 2.0.7 | effort 0 after a battery trip clears (tier 2) |
| 26 | 212 | OC_RAMP | duty/s | 330 | 50 | 2000 | 2.0.7 | effort rise limit during the ramp-back (tier 2) |
| 27 | 214 | OC_LATCH_N | trips | 3 | 1 | 10 | 2.0.7 | trips within OC_WINDOW_MS that latch effort 0 (tier 2) |
| 28 | 216 | OC_WINDOW_MS | ms | 10000 | 1000 | 30000 | 2.0.7 | latch window (tier 2) |
| 29 | 218 | FAN_T_START | °C | 40 | 25 | 50 | 2.0.7 | fan profile start, 50 % duty (tier 2) |
| 30 | 220 | FAN_T_FULL | °C | 50 | 30 | 70 | 2.0.7 | fan profile 100 % duty; used as at least FAN_T_START + 4 (tier 2) |
| 31 | 222 | FAN_MOTION_MIN | 0..240 = 0..100 % | 120 | 0 | 240 | 2.0.7 | fan minimum while the tracks move and 5 s after (0 = off) (tier 2) |
| 32 | 224 | EST_EDGES | intervals | 6 | 0 | 7 | 2.0.8 | intervals the speed estimate may average (0 = single period, the 2.0.7 estimate) |
| 33 | 226 | EST_WIN_MS | ms | 40 | 5 | 200 | 2.0.8 | time window of the averaged intervals |
| 34 | 228 | EST_DECAY | 1/100 mean periods | 150 | 100 | 400 | 2.0.8 | when the estimate starts to decay after the last edge |
| 35 | 230 | KS_RUN_L | 0.1 duty | 606 | 0 | 3000 | 2.0.8 | running-friction feedforward, left forward (0 = use KS_L) |
| 36 | 232 | KS_RUN_R | 0.1 duty | 621 | 0 | 3000 | 2.0.8 | right forward |
| 37 | 234 | KS_RUN_L_REV | 0.1 duty | 596 | 0 | 3000 | 2.0.8 | left reverse |
| 38 | 236 | KS_RUN_R_REV | 0.1 duty | 625 | 0 | 3000 | 2.0.8 | right reverse |
| 39 | 238 | V_BREAK | ERPM | 0 | 0 | 5000 | 2.0.8 | blend from break-away to running kS below this speed (0 = off) |
| 40 | 240 | KA | 1e-6 duty per ERPM/s | 900 | 0 | 10000 | 2.0.8 | acceleration feedforward |
| 41 | 242 | KV_HI | 1e-5 duty/ERPM | 0 | 0 | 2000 | 2.0.8 | extra kV above V_KNEE (0 = off) |
| 42 | 244 | V_KNEE | ERPM | 14000 | 1000 | 32000 | 2.0.8 | start of KV_HI |
| 43 | 246 | KP_LO | 1e-4 duty/ERPM | 0 | 0 | 10000 | 2.0.8 | KP at or below V_SCHED (0 = KP everywhere) |
| 44 | 248 | V_SCHED | ERPM | 0 | 0 | 10000 | 2.0.8 | KP schedule: KP_LO up to V_SCHED, KP from 2·V_SCHED |
| 45 | 250 | CL_FLAGS | bits | 3 | 0 | 3 | 2.0.8 | bit 0 slew-aware integration, bit 1 start without P/I (0 = 2.0.7 behaviour) |
| 64 | 156 | flipper offset | degrees | – | 0 | 359 | 2.0.6 | stored at once in data EEPROM (bank 0), not part of the table and not changed by cmd 245 |

**2.0.7 behaviour on a 2.0.8 board:** KP 150, EST_EDGES 0, KS_RUN_* 0, KA 0, CL_FLAGS 0. This allows A/B tests on
the same image.

## Adding a parameter

1. Append an id in `fw_params.h` (never renumber), with its bounds and default in `fwp_meta[]`. Every maximum must
   stay below 0x8000, and the readback register `160 + 2·id` must stay at or below 254.
2. Bump the layout word (`(version << 8) | count`) and add a migration from the previous layout in `fwp_load()`.
3. Read the value through `fwp_get()` only, so the guard applies.
4. Extend `tools/hosttest/test_params.c` (bounds, migration, a save cut at every word) and document the parameter
   here and in the changelog.
