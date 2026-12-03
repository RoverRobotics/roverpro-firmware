# Changelog

Notable changes to the Rover Pro power-board firmware (`Avatar_Micro_Robot/Robot_V2/Power_Board/trunk`). Each entry
lists the problems found, the evidence, the fix and what is still open. Dates are build dates. Versions are
`a.bb.cc` with BuildNO `a*10000 + bb*100 + cc` (register 40). Register and parameter details are in
[docs/registers.md](docs/registers.md) and [docs/parameters.md](docs/parameters.md).

"Test robot" means a company robot on a jack or on the ground; "host tests" means `tools/hosttest`, which compiles
the firmware's own code with gcc.

## [Unreleased]

The next build (2.0.9) is in progress.

### Added
- Reproducible Docker build (`build.sh`), release table (`release/builds.txt`), host tests and CI on this branch.
- README with the source layout, build, flashing, protocol, changing the firmware safely and troubleshooting;
  design notes in `docs/`.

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

[Unreleased]: https://github.com/RoverRobotics/roverpro-firmware/compare/v2.0.8-rc2...release/2.1
[2.0.8-rc2]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.8-rc2
[2.0.8-rc1]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.8-rc1
[2.0.7]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.7
[2.0.6]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.6
[2.0.5]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.5
[2.0.4]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.4
[2.0.3]: https://github.com/RoverRobotics/roverpro-firmware/releases/tag/v2.0.3
[2.0.2]: https://github.com/RoverRobotics/roverpro-firmware/tree/release/2.1
