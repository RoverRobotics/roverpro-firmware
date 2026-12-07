# Changelog

Notable changes to the Rover Pro power-board firmware (`Avatar_Micro_Robot/Robot_V2/Power_Board/trunk`). Each entry
lists the problems found, the evidence, the fix and what is still open. Dates are build dates. Versions are
`a.bb.cc` with BuildNO `a*10000 + bb*100 + cc` (register 40). Register and parameter details are in
[docs/registers.md](docs/registers.md) and [docs/parameters.md](docs/parameters.md).

"Test robot" means a company robot on a jack or on the ground; "host tests" means `tools/hosttest`, which compiles
the firmware's own code with gcc.

## [Unreleased]

### Added
- Reproducible Docker build (`build.sh`), release table (`release/builds.txt`), host tests and CI on this branch.
- README with the source layout, build, flashing, protocol, changing the firmware safely and troubleshooting;
  design notes in `docs/`.
- `docs/compare-2.0.0-to-2.0.9.md` (2.0.0 against 2.0.9 by area) and `docs/development-2.0.9.md` (how 2.0.9 was
  developed and tested); README with the release table, release verification, rollback and ROS 2 driver notes.

## [2.0.9] - 2026-12-07 (BuildNO 20009)

Compared with 2.0.8-rc2. Source hash `0abbf2e6`, md5 `93527f4bc6c87ca2cd999647c1b7922c`.

**What an integrator notices with the defaults:** `CL_FLAGS` defaults to 15 (3 before), so the low-speed stick-slip
handling and the net-step speed reading below are on in firmware closed loop; a table saved by 2.0.8 is migrated to
match (see Registers and parameters). The parameter layout is 0x0130 (two new ids), the `TACH_FAULT_U` default is
400, start-up runs a longer and checked fan burst, the fan stays quiet while driving a cool robot, the open-loop
flipper stops before it reverses, the serial link rejects more, and there are new diagnostic registers. Every new
protection (thermal derate, battery soft limit, low-voltage derate) is **off** by default. No new capability bits:
detect 2.0.9 by BuildNO ≥ 20009 and layout 0x0130.

### Control: low-speed stick-slip and stalls (`CL_FLAGS` bits 2 and 3, on by default)
- **Problem.** Slow turns in place on the ground (the open item of 2.0.8): on concrete at 0.06 m/s per side, the
  loaded side that runs in reverse read zero speed 45–83 % of the time while it was moving, the controller pushed
  through the false zeros and the track lurched, and a side could stick at the start of a turn or mid-turn for up to
  about 4 s. The other three side/direction combinations were smooth. The zeros came from the direction filter:
  a loaded motor that turns slowly rocks back and forth by a step in the gearbox backlash, the motor driver reports
  each back step as a direction change, and every change blanked the speed for 5 edges.
- **Net-step rule (bit 3).** A back step is no longer a reversal: the edges that return to the travel direction
  cancel it, and only real progress gives a speed interval, measured from the last progress edge. A reversal is
  believed after 2 net steps when the command asks for the new direction, 3 with no command and 6 against the command.
  After a reversal the next 3 progress edges only set the reference, because the first steps after a reversal run
  through the gearbox lash faster than the track moves.
- **Speed plausibility (bit 3).** A reading above 3 × max(setpoint, last accepted reading) + about 0.11 m/s is held at
  the last accepted reading for at most 4 samples (40 ms); after that it is believed (for example a robot pushed by
  hand).
- **Start-reading cap (bit 3).** For commands from 0.04 m/s up to 0.3 m/s, after a start or a reversal a reading in
  the commanded direction is capped at 1.4 × the setpoint for the first 15 readings, then the cap widens by 0.05 ×
  per reading and is gone after 47 readings (about 0.5 s). It caps, it does not hold: the controller still sees a
  side that is faster than the setpoint. It removed occasional first readings of about twice the setpoint at the
  start of a slow turn.
- **Stick-slip handling (bit 2).** Through a short blank of the speed reading while edges still arrive, the last good
  reading is held (up to 0.25 s). A side that is truly stuck, or whose reading stays below 50 % of the setpoint
  without rising for 0.1 s (0.5 s at the start of a command), gets a break-away kick: the integral rises at
  1500 duty/s instead of a few tens of duty/s. The kick may pass the `U_SLEW` rise limit only up to 250 duty and
  never exceeds `TACH_FAULT_U`; at the first sign of progress it keeps half of what it added. Below 0.04 m/s the
  kick rises in proportion to the setpoint and no floor holds the effort after it, so the surge after a break-away is
  smaller. Only for setpoints up to 0.3 m/s, once the setpoint has finished slewing.
- **Tach-fault guard (bit 2).** With bit 2 the guard counts only a real absence of tach edges (a filter blank is not
  one), and a latched side is retried up to 3 times (after 1 s without edges each), never above `TACH_FAULT_U`, before
  it stays on feedforward only.
- **`TACH_FAULT_U` default 150 → 400.** At 150, a loaded side that needed about 170 duty to break free latched
  feedforward-only on the ground. A table saved on a board keeps its stored value, and a host that writes its own
  value at start overrides the new default.
- **Phantom reading (bit 3).** A side that only rocks no longer keeps its last reading alive: the stale timeout also
  runs on the time since the last progress edge.
- **Held and blocked tracks (bit 2).** A stuck or blocked track keeps being pushed: no rule gives up to feedforward
  only because a track does not travel; the only such path is the tach-fault guard (a real absence of edges at
  `TACH_FAULT_U` or more, as a dead sensor gives). Register 161 reports, per side, a track that does not progress
  under high effort (telemetry only).
- **Releases (bit 2).** After a slow-stall kick, and after 0.2 s of pushing without progress, a reading far above the
  setpoint (3 × / 4 × the setpoint or the setpoint + 0.2 / 0.3 m/s; 6 × / 8 × below 0.04 m/s), seen on 2 samples
  in a row, drops the integral back and caps the effort, so a track that is let go does not run away. During the
  start of a command (until it runs steadily after its first progress) these rules do not act, because a heavy track
  breaking away from rest must not be cut. Below 0.04 m/s what a kick adds is capped at 250 duty (or the learned
  break-away + 150). In the model a track held or blocked for 1–5 s ran above 1.2 × the setpoint for about 0.2 s after
  the release (before: 2–3 s, peaks up to about 22 ×).
- **All `CL_FLAGS`:** a positive integral unwinds to 0 while the output sits at its floor (a large overspeed); 2.0.8
  froze it there. With `CL_FLAGS` 3 everything else in this section is off and the speed reading is that of 2.0.8.

### Fan
- **Cold-start burst.** After a battery plug-in the start-up fan burst was not heard; after a reset it was. The fan
  controller is now set up with bounded, acknowledged writes that are read back and retried: the board clears the
  bus, waits up to 1 s for the chip to answer, then runs the burst. The burst is about 4.9 s (2.4 s in 2.0.8), which
  adds about 2.5 s to every start. If the chip never answers, start-up continues without waiting for the burst.
- **Late burst.** On some robots the fan's 12 V supply comes up well after the board starts, so even the longer burst
  is silent at a cold start. After a power-on or brown-out start (not after a reset) the board runs the fan at full
  duty once more, from 12 s to 18 s after the main loop starts. It goes through the normal fan floor, so it never
  delays start-up, never lowers the duty a hot board needs, and a host fan command still works.
- **Fan tach.** The fan controller's tach input is read about every 0.25 s. If the tach shows rotation once, a fan that
  then stays stopped at 50 % duty or more for 10 s can be reported as not spinning, but that alarm is off in the
  release build: on a test robot the tach did not tell a turning fan from a stopped one. On boards where the tach
  never reads (no tach signal), it is reported as unavailable. The start-up burst is never extended on the tach.
- **Motion floor only when warm.** The 50 % fan floor while the tracks move (`FAN_MOTION_MIN`) now applies only from
  `FAN_T_START` − 5 °C (35 °C with the defaults), off again 2 °C below, and always when no temperature is valid. A
  cool robot no longer runs the fan while driving. The host floor (cmd 20) is not gated.

### Protection
- **I2C2 robustness.** The bus is now also cleared after 4 failed transactions in a row and after a collision at a
  START; a START is issued only with both lines high; the clear waits for a slave that stretches the clock. Every
  start-up I2C wait on both buses is bounded (a bus held low at start-up could hang the boot until a watchdog
  reset). SMBus input levels on I2C2 and I2C3. Battery A is read with a repeated START (SMBus Read Word) and falls
  back to STOP + START by itself after 8 failures. New counters and bus state in registers 101–107.
- **Battery name read at start-up** is bounded, retried with a bus clear between rounds, and recorded (register 109:
  the power-bus path taken and the read status per bus; registers 111–129: the bytes read). A long first start with a
  recognised pack is the deliberate pulsed power-bus bring-up, not a failed read; the record shows which it was.
- **Thermal derate (`CL_FLAGS` bit 4, off).** Drive effort capped from 60 °C (1000) down to 500 at 70 °C on the
  hotter fan-controller input, 750 when no temperature has been valid for 10 s; the cap moves at most 100 duty/s.
  Thresholds are placeholders, not component ratings.
- **Battery soft limit (`CL_FLAGS` bit 5, off; `BAT_ILIM_PCT`, id 47).** When a pack's current reaches
  `BAT_ILIM_PCT` % (default 80 %) of the trip level, the drive effort cap folds down (to a floor of 150) until the
  current falls, so a hard spin is held below the trip instead of tripping. It can only lower the effort; the trip
  level and the trip itself are unchanged.
- **Low-voltage derate (`CL_FLAGS` bit 8, off).** Drive effort capped from 13.2 V per section (1000) down to 400 at
  12.4 V, on the lower valid section voltage filtered over about 1 s; register 112 bit 9 is also set while it limits.
  **The thresholds are placeholders** until the pack's discharge limits are confirmed; do not enable it by default.
- The three caps and `U_MAX` combine as a minimum. They apply to the closed loop (so the integrator sees them) and to
  every open-loop drive PWM write. The flipper is not derated. See [docs/effort-limits.md](docs/effort-limits.md).
- **Battery trip counter documented and traced.** The trip counter counts every millisecond in which a pack is at or
  over the trip level and resets only once a pack is at or below 2/3 of it, so separate spikes during a hard spin add
  up to a trip. Earlier documentation called this "10 consecutive ms". The rule is unchanged (a consecutive rule would
  trip later); register 145 shows the count.
- **Overcurrent test hook.** cmd 236 / val 0x3C (3 identical frames, motors neutral) unlocks the hook for 60 s (RAM
  only); then cmd 235 / val 0xC3 (3 identical frames, motors may run) injects one battery trip through the normal trip
  path, so the back-off and latch can be tested on a jack. An injected trip has neither pack bit set in register 223.
  Status in register 147. Never used in normal driving.
- **Motor driver fault outputs** (FF1/FF2 of both drive motors) are monitored only (registers 135/137); they do not
  stop a motor yet.

### Flipper
- **Reversal goes to 0 first.** In open loop the flipper ramped down through 0 at the ramp rate on a reversal, so from
  half duty it kept pushing the old way for about 2 s (the reversal overrun). It now goes to duty 0 at once and ramps
  up in the new direction; register 155 counts these reversals. The ramp is parameter `FLIP_RAMP` (id 46, default
  248 duty/s, the rate of 2.0.8).

### Control: other opt-in changes
- **Voltage-compensated feedforward (`CL_FLAGS` bit 6, off).** The feedforward is scaled by 931 / (pack voltage in
  counts, about 16.05 V per section), filtered over about 1 s and clamped to 0.90–1.25, so a part-charged pack gets
  the same speed response. In the host model this removed most of the extra low-battery step error.
- **Loop on Timer4 time (`CL_FLAGS` bit 7, off).** The controller pass takes about 1 ms with both sides driving, so
  the 10 ms loop loses a Timer1 tick and runs at 87–91 Hz. Bit 7 schedules it on Timer4 time at a true 100 Hz. Off
  by default because the gains were tuned on the slower loop. Register 157 shows the samples per second.

### Registers and parameters
- **Parameter layout 0x012E → 0x0130:** id 46 `FLIP_RAMP`, id 47 `BAT_ILIM_PCT` (readback registers 252/254).
  `CL_FLAGS` range 0–3 → 0–511 (bits 2–8 above), default 3 → 15. A saved 2.0.8 table loads with its values kept and
  ids 46–47 at their defaults (LOADED | DIRTY | MIGRATED); save once to store the new layout. **`CL_FLAGS` on upgrade:**
  a 2.0.8 table can only hold bits 0 and 1, so bits 2 and 3 take the new default (on) and the stored bits 0/1 are kept:
  3 (the 2.0.8 default) becomes 15, 0 → 12, 1 → 13, 2 → 14. A value saved in layout 0x0130 is kept as it is, so to
  run 2.0.9 with the 2.0.8 rules write `CL_FLAGS` 3 and save. A host that writes `CL_FLAGS` at start overrides all of
  this. The 2.0.8 rule that turns
  a stored KP of 150 into 250 now applies only to tables older than 2.0.8. Registers 252/254 are the last even
  registers, so a further parameter will need a different readback.
- New odd registers 101–159 (I2C2 health, start-up battery record, effort caps, motor driver fault pins, soft limit,
  trip counter, test hook, voltage scale, tach interval probe, flipper reversals, loop rate, fan tach) and 249–255
  (direction changes, kicks, fan start-up status). Register 247 bits 3–7 / 11–15 count plausibility rejections;
  register 221 bit 7 shows the motion floor held off; register 112 bit 9 is also set while the low-voltage derate
  limits. See [docs/registers.md](docs/registers.md).
- The unused `PID.c` and `Filters.c` modules were removed (dead code; no instruction of the remaining functions
  changed), which keeps the image inside the small code model's call range as it grows.

### Serial link
- **Every reject path disarms.** A bad frame, an inter-byte timeout, a framing/parity error byte, an overrun flush
  and a byte between frames that is not a frame start now all disarm the 3-frame commands and cancel a 241/242/243
  parameter write. Before, only a bad frame did, so a 240 could still fire, or two parameter writes could splice,
  across a lost frame. Register 96 counts one reject per incident (a run of stray bytes), not one per byte.
- **USB OUT packets** are parsed within the buffers and the received length (the parser walked to a terminator
  whatever the host had sent). USB is not used on the Rover Pro serial build.

### Verified
- Host tests on the firmware's own code: speed reading and controller on a ground model with gear backlash, rocking,
  stick-slip, creep stalls, very low setpoints, heavy starts, held, blocked and released tracks; the fan start-up and
  I2C engine on the bus model; every effort cap; the test hook through the real battery check; the serial reject
  paths and the USB parser; parameter migration (including the `CL_FLAGS` upgrade rule) with a save cut at every
  word. Fuzzing of the speed controller and of the serial parser found no violation.
- Test robot: development images of this build were run on the jack and on concrete (turns in place at 0.1–0.7 rad/s,
  repeated starts, the fan at cold start and after a reset), on a rubber mat, and in tape-measured distance,
  straightness, stopping and turn tests. The release image passed identity, start-up, fan, closed-loop turns on
  concrete and teleoperation. Details: [docs/development-2.0.9.md](docs/development-2.0.9.md).

### Open
- After a real stall at 0.04–0.1 m/s the break-away can still read about 1.8 × the setpoint for about 0.3 s: the surge
  is the friction drop at break-away, and every firmware variant that cut it made the track stall again.
- Below about 0.04 m/s per side (slow turns in place under about 0.13 rad/s) a loaded track cannot run steadily at the
  setpoint on concrete; it still stick-slips, with smaller lurches than before.
- A track held by hand from the start of a command and then let go can still run above the setpoint for up to about
  3 s (as without the release rules): during the start of a command the firmware cannot tell a hand's give from a
  heavy track's partial slip, and cutting a heavy start makes it stall again. On the jack, releases after hand holds
  (also while running) peaked at 2.4–6.4 × the setpoint and stayed above 1.2 × for 3–4.8 s, longer than the model's
  0.2 s.
- On a high-grip rubber mat, break-away surges of about 1.8 × the setpoint at 0.06 m/s per side, single ones up to
  about 8.5 × at 0.02 m/s.
- The low-voltage and thermal thresholds are placeholders; the decoding of the motor driver fault outputs is not
  confirmed; the fan tach does not read on every board.
- The 1 ms software timers (including the comms watchdog) run about 10 % slow while both sides drive in closed loop,
  as in 2.0.8.

## [2.0.8-rc2] - 2026-11-23 (BuildNO 20008)

### Fixed
- **Speed spikes when a side starts in the opposite direction.** On the jack, 2.0.8-rc1 read 6 000–39 000 ERPM for
  about 0.2 s at such starts. Cause: the capture ISR's direction filter (since 2.0.3) did not update `last_value`, so
  the first accepted edge was measured from the last edge before the stop, modulo the 16-bit Timer5; and the
  multi-edge estimate fell back to that period without a decay bound. Every filtered edge now restarts the
  measurement, and readings come only from ring edges. This also fixes registers 2/4 and the single-period path.
- The estimate averages whole tach cycles (cancels rise/fall asymmetry) and uses integer arithmetic.

### Verified
- New host test with the real ISR and estimate at 1 µs edge timing: fails on rc1, passes on rc2.
- Test robot: no spikes on the jack; a full-battery endurance run; a 20-minute ground drive at about 2.5 m/s.

### Open
- Slow turns in place on the ground (about 0.06 m/s per side): a track rocks on the spot, the direction filter
  blanks the speed after each rock (false zero readings, the controller over-drives), and a side can stick at the
  start of the turn. Turns of 0.6 rad/s or more are not affected. Addressed in 2.0.9.

## [2.0.8-rc1] - 2026-11-23 (BuildNO 20008)

Superseded by rc2, which has the same BuildNO; tell them apart by the source hash (registers 76/78).

### Changed
- **Closed-loop precision.** In a plant model fitted to a test robot, 2.0.7 had 3.8 % mean steady-state error (up
  to 16 % at 2–2.5 m/s) against 1.3 % for 2.0.6: the U_SLEW rise limit with conditional integration biased the
  integrator, the single-period speed estimate was noisy, and the linear feedforward under-drove at high speed.
  - Multi-edge speed estimate (`EST_EDGES`, `EST_WIN_MS`, `EST_DECAY`) from an 8-entry ring of capture times.
  - Running-friction feedforward (`KS_RUN_*`, `V_BREAK`), acceleration feedforward (`KA`), high-speed kV (`KV_HI`,
    `V_KNEE`), KP schedule (`KP_LO`, `V_SCHED`), slew-aware integration and a start without P/I (`CL_FLAGS`).
  - KP default 150 → 250.
  - Model result: 1.0 % mean / 3.7 % worst steady-state error, 8 % mean overshoot, 0.34 s to 90 % at 0.5 m/s.
- Parameters 32–45, layout 0x0120 → 0x012E; a stored KP of 150 (the old default) migrates to 250.
- Register 247: intervals averaged by the estimate; capability bit 13 in register 100.

### Known problem
- Start-up spikes, fixed in rc2.

## [2.0.7] - 2026-11-23 (BuildNO 20007)

### Fixed
- **I2C2 never worked at run time** (shown by running the 2.0.6 code on a bus model): the state machine re-issued
  STOP forever and the bus was reset every 25 ms; temperatures were read without a register pointer (register 20
  always 102); battery A was never addressed (register 34 always 255); the fan was never written after start-up
  (cmd 20 had no effect). New non-blocking I2C2 job engine with per-transaction timeouts, bus recovery and counters.
- A 1 kHz toggle of RF5 (SCL2) by read-modify-write of PORTF, which also rewrote the flipper brake/coast latches.
- **Repeated battery-overcurrent trips** until the pack's own protection cut power: after a trip, the closed loop
  came back with full effort at once (25 trips in 3 s in the host model). Now hold-off, ramp-back and a latch after
  3 trips in 10 s (register 112 bit 14, cleared by a zero command).
- Motor current registers 10/12 froze after a protective stop; refreshed every 4 ms in every state now.
- A tach quantisation error that faked a speed decay above about 20 000 ERPM.

### Changed
- Fan: the controller's automatic profile stays in charge; a host floor (cmd 20, held 10 s) or a motion floor
  (`FAN_MOTION_MIN`) can only raise the duty. Fan duty and temperatures in registers 215–221.
- Setpoint slews on by default (`SP_ACCEL` 20 000, `SP_DECEL` 28 000 ERPM/s; a zero command still stops at once);
  effort rise limit `U_SLEW` 660 duty/s.
- Open-loop ramp is time based (`OL_RAMP`, 660 duty/s as measured on a robot), not counted in main-loop passes
  (0.6–6 s to full depending on load before).
- Wide speed range: `SP_SCALE` up to 5000 (about 4.4 m/s); speed telemetry 116–122 = ERPM >> register 245.
- Start-up fan burst 1.6 → 2.4 s.

### Added
- Parameters 23–31 (ramp, rise limit, overcurrent back-off, fan profile), layout 0x0117 → 0x0120 with migration.
- Registers 201–213 (I2C2 jobs), 215–221 (fan), 223–243 (overcurrent count, context, peaks, back-off state).

### Verified
- Host tests on bus, current and overcurrent models. Test robot: battery A, temperatures and fan duty read
  correctly over about 2300 I2C2 transactions with no error. No jack test reached the lowest trip level, so the
  back-off was exercised in the model only.

## [2.0.6] - 2026-11-20 (BuildNO 20006)

### Fixed
- **Start-up took about 25 s** on 2.0.5 (measured on a test robot): the power-on bit in RCON was never cleared, so
  every boot took the slow pulsed power-bus bring-up, followed by an 8 s fan burst. RCON is now latched and cleared:
  software, watchdog and trap resets take the fast branch. Fan burst 8 → 1.6 s.

### Added
- Init gate: register 154 = boot stage, 0x00FF when ready; until then every register except 40, 72–92, 100 and 154
  answers 0x8000.
- Flipper angle offset as parameter id 64 (register 156), so it can be backed up before a reflash and restored after.

### Verified
- Simulated with the real image: warm reset 8.9 → 2.4 s, cold start 23 → 16.6 s. Host tests for the gate (all 256
  registers before and after ready) and id 64.

## [2.0.5] - 2026-11-20 (BuildNO 20005)

### Fixed
- **Parameters read 0 after a reset on 2.0.4.** The stored table was intact; the board was still starting up (or
  restarting): "all zero, status 0" only exists before the parameter load. The watchdog was cleared only between the
  long start-up busy-waits; it is now cleared inside them too.
- Parameter load checked: data-EEPROM init retried, every block read twice, DEE error flags checked; any failure
  loads defaults with `EE_FAIL`. A runtime guard keeps every parameter in range.
- Microchip DEE emulation: pack a full page at init, pack and retry a write to a full page, erase the pack target first.
- cmd 230 (reset) executed by the main loop, so it cannot cut a save or a pack.

### Added
- Reset diagnostics: registers 148 (reset cause), 150 (abnormal resets), 152 (last trap).

### Verified
- Host tests: every reset cause, 20 000 random EEPROM images, 3524 power cuts during saves and packs on a flash
  model (0 bad; the original DEE code left 12 unwritable). Test robot: table loaded on every boot, no resets; start-up
  still about 25 s (fixed in 2.0.6).

## [2.0.4] - 2026-11-19 (BuildNO 20004)

### Changed
- **Closed-loop speed control v2.** The 2.0.3 closed loop zeroed targets below 25 byte steps, had one feedforward for
  both sides about 3x off the measured motor, used the previous sample's error, forced ±500 in turns, had compiled-in
  gains and no telemetry. New controller per side every 10 ms: feedforward (kS per side and direction from a
  break-away sweep, kV) + PI, never against the setpoint, never 0 while moving, tach fault → feedforward only,
  optional current limit and setpoint slews.

### Added
- Parameter table: 23 bounded parameters, written with cmds 241/242/243 (motors neutral), saved with an armed
  cmd 244 (layout word + CRC), defaults with cmd 245.
- Loop telemetry: registers 100–146.

### Known problem
- Parameters read 0 for a while after a reset (fixed in 2.0.5/2.0.6).

## [2.0.3] - 2026-11-19 (BuildNO 20003)

### Fixed
- **UART overrun left the board deaf** until a power cycle (reception stops while OERR is set): errors are now
  cleared and counted, the FIFO is drained, a partial frame is dropped after 10 ms, and the parser resynchronises.
- **Frames that moved the robot by mistake:** bytes above 250 (a 0x00→0xFF flip turned full reverse into an
  uncapped value) and the all-zero frame (full reverse on all three motors) are rejected. The checksum is unchanged.
- **Flipper calibration hung** until the watchdog fired, and could store an invalid offset: it now refuses an invalid
  angle, checks its flash writes and returns.
- **Tach:** stale timeout 5 s → 250 ms (2.0.2 kept reporting speed for about 5 s after a stop); a race between the
  capture ISR and the main loop gave spurious zero readings; division by zero before the first edge; a phantom spike
  at the first edge after a stop.
- **Memory:** a write to `EncoderInterval[3]` (a 3-element array) overwrote the side-fan variables about 6000 times
  a second; a coast step called the wrong PWM channel.

### Added
- Armed commands: 230 (reset), 240 (control mode), 250 (calibration) need 3 identical frames with the motors neutral.
- Identity and diagnostics: registers 72–98 (version, source hash, date, capability bits, bootloader fingerprint,
  UART errors, frame rejects, calibration result); unknown registers answer 0x8000.
- BuildNO generated by the build; a build outside the build script reports 29999.

### Verified
- Host tests (frame parser fuzzing, tach). Test robot: identity, bad-frame rejection and armed reset.

## [2.0.2] - shipped (BuildNO 20002)

1.0.9 plus build fixes for MPLAB 8 / XC16 v1.24, the input-capture timeout widened to 16 bit (which turned the stale
timeout into about 5 s), the flipper angle wrap and dead-zone fix from 2.0.0, and BuildNO 20002. The other 2.0.0
changes are not in this line. Rebuilds byte-identical to the shipped hex (`./build.sh repro`).

[Unreleased]: https://github.com/RoverRobotics/roverpro-firmware/compare/v2.0.9...release/2.1
[2.0.9]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.9
[2.0.8-rc2]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.8-rc2
[2.0.8-rc1]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.8-rc1
[2.0.7]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.7
[2.0.6]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.6
[2.0.5]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.5
[2.0.4]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.4
[2.0.3]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.3
[2.0.2]: https://github.com/RoverRobotics/roverpro-firmware/tree/release/2.1
