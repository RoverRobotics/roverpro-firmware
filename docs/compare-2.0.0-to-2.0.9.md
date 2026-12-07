# Power-board firmware: 2.0.0 compared with 2.0.9

This page compares the last public release of the Rover Pro power-board firmware before the 2.0.x line in this
repository, **2.0.0**, with the current release, **2.0.9** (BuildNO 20009). It lists what a user or integrator
notices, area by area, and which build introduced each change. The details and the evidence for each change are in
[CHANGELOG.md](../CHANGELOG.md), the [release notes](../release/notes/) and the other pages in `docs/`. How 2.0.9 was
developed and tested is in [development-2.0.9.md](development-2.0.9.md).

## Where the two builds come from

| | 2.0.0 | 2.0.9 |
|---|---|---|
| Source | branch `release/2.0.0`, tag `2.0.0` (2026-03-17) | tag `v2.0.9`, line `release/2.1` |
| Reports (register 40, BuildNO) | **10009**, the same as 1.0.9. Register 88 = 211 tells 2.0.0 from 1.0.9 | **20009**; version, source hash and build date in registers 72–82 |
| Based on | 1.0.9 plus its own changes (below) | 2.0.2 (build 20002, the shipped image = 1.0.9 plus build fixes and the 2.0.0 flipper angle fix), then 2.0.3 … 2.0.8-rc2 |
| Hex | committed to the branch (`bin/firmware-2.0.0-v3.hex`), built on Windows with MPLAB 8 | attached to the GitHub release; rebuilt byte-for-byte from the tag with `./build.sh check` |

**2.0.9 does not descend from 2.0.0.** The shipped 2.0.2 image was built from 1.0.9, and only the flipper angle fix of
2.0.0 was carried into it. The other 2.0.0 changes are not in 2.0.2 … 2.0.9:

| 2.0.0 change | In 2.0.9? | What 2.0.9 does instead |
|---|---|---|
| Straight-line correction in open loop: the left/right RPM difference corrects both duties (P, or PI below about 1.25 m/s), at most ±15 duty, only while both tracks are commanded the same way | no | Firmware closed loop (2.0.4+): each side is held at its own speed setpoint. On concrete at 0.2 m/s a 3 m run drifted ≤ 2 cm sideways ([development-2.0.9.md](development-2.0.9.md#tape-tests)) |
| Open-loop ramp of 2 duty per step with a 250 ms pause at 0 on a reversal | no | Time-based open-loop ramp `OL_RAMP` (660 duty/s, 2.0.7); in closed loop, setpoint slews `SP_ACCEL` / `SP_DECEL` (2.0.7). A zero command stops at once in both |
| Drive duty capped at 90 % (`MaxDuty` 900) | no | `U_MAX` parameter (default 1000 = 100 %, closed loop) |
| Tach captured on rising edges only | no | Every edge is captured (as 1.0.9); register 2/4 = motor RPM / 2, the host doubles it (capability bit 7) |
| Low-speed (closed-loop) mode switch disabled, because a corrupted frame could select it | — | The mode switch (cmd 240) exists again, but needs 3 identical valid frames with the motors neutral (2.0.3) |
| Register 88 = 211 (firmware version id) | no | Version, source hash, build date, capability bits in registers 72–92 and 100 (2.0.3) |

Everything else in 2.0.0 is the 1.0.9 code. So the 1.0.9 defects that 2.0.3 … 2.0.9 fixed (serial link, tach, I2C2
bus, start-up, watchdog) are also in 2.0.0.

## What an integrator notices first

- **A driver that knows the build is required.** 2.0.0 works with any Rover Pro driver. 2.0.9 needs a driver with
  the capability handshake (registers 1, 40, 84), parameter layout 0x0130 and the 2.0.9 registers; with an older
  driver track speed reads at half its value and battery data is invalid. See the
  [README](../README.md#ros-2-driver-compatibility).
- **Closed-loop speed control in the firmware.** 2.0.0 has none in use. 2.0.9 boots in open loop as before and
  switches to its own speed controller on an armed cmd 240 / 1; the ROS 2 driver does this by itself on 2.0.9
  (`control_mode: auto`).
- **Smooth slow driving and slow turns on the ground** in firmware closed loop (2.0.9, on by default).
- **Tunable, stored parameters** (2.0.4): 48 bounded parameters, saved with a layout word and a CRC.
- **Faster, checked start-up** (2.0.5, 2.0.6) with an init gate (register 154): a cold start of 2.0.9 reached
  ready in about 13.4 s on a test robot; a warm reset takes about 2.4 s (simulated).
- **Many diagnostic registers** (2.0.3 … 2.0.9) and a reproducible build with host tests and CI.

## Closed-loop speed control and low-speed behaviour

| Behaviour | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| Control modes | Open loop only: track bytes set the duty; the firmware's low-speed closed-loop mode is never entered | Open loop at boot; firmware closed loop after cmd 240 / 1 (armed): track bytes are speed setpoints, `(byte − 125) × SP_SCALE / 10` ERPM, 0.02 m/s per byte step | 2.0.4 |
| Speed controller | – | Per side every 10 ms: feedforward (break-away kS per side and direction, kV, running friction, acceleration) + PI, never against the setpoint, never 0 while moving | 2.0.4, 2.0.8 |
| Speed estimate | Single tach period (rising edges) | Multi-edge estimate from a ring of capture times; whole tach cycles averaged | 2.0.8, 2.0.8-rc2 |
| Stale speed after a stop | About 5 s (16-bit input-capture timeout, as 2.0.2) | 250 ms (`TACH_STALE_MS`) | 2.0.3 |
| Speed spikes when a side starts in the other direction | n/a (open loop) | Fixed (spikes of 6 000–39 000 ERPM for about 0.2 s on 2.0.8-rc1) | 2.0.8-rc2 |
| Steady-state precision (plant model fitted to a test robot) | – | 1.0 % mean / 3.7 % worst steady-state error, 0.34 s to 90 % at 0.5 m/s | 2.0.8 |
| Slow turns in place on the ground | Open loop: the dead band (about 0.16 m/s before a track moves) and the load decide the speed | The loaded side no longer reads false zeros (net-step direction rule); stuck or creeping sides get a bounded break-away kick. On concrete at 0.06 m/s per side: 0 % zero readings, readings ≤ 0.078 m/s (1.3 × the setpoint) | 2.0.9 (`CL_FLAGS` bits 2, 3) |
| First reading after a start or reversal at 0.04–0.3 m/s | – | Capped at 1.4 × the setpoint, widening to no cap after about 0.5 s | 2.0.9 (bit 3) |
| Very slow setpoints (below 0.04 m/s per side) | – | Gentler kicks; a loaded track still stick-slips on concrete, with smaller lurches | 2.0.9 |
| Setpoint resolution | – | 0.02 m/s per side per byte step (`SP_SCALE` 2817): an in-place turn of 0.1 rad/s is sent as 0.02 m/s per side, not 0.03 | 2.0.4 |
| Effort rise, setpoint slews | – | `U_SLEW` 660 duty/s; `SP_ACCEL` 20 000, `SP_DECEL` 28 000 ERPM/s; a zero command stops at once | 2.0.7 |
| Optional | – | Voltage-compensated feedforward (bit 6, off); loop on Timer4 time at a true 100 Hz (bit 7, off) | 2.0.9 |

## Stall and stick-slip handling

| Behaviour | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| Direction flicker of a loaded, slowly turning motor (back steps in the gearbox backlash) | Every direction change blanks the speed for 5 edges (as 1.0.9) | Back steps cancel against the steps that return; a reversal needs 2 / 3 / 6 net steps (command agrees / no command / command against); 3 progress edges skipped after a reversal (gear lash) | 2.0.9 (bit 3) |
| Stuck or creeping side | – | Last reading held through a short blank (≤ 0.25 s); a side stuck or below 50 % of the setpoint for 0.1 s gets a break-away kick (1500 duty/s, at most 250 duty past `U_SLEW`, never above `TACH_FAULT_U`), setpoints up to 0.3 m/s | 2.0.9 (bit 2) |
| Held or blocked track | – | Keeps being pushed (bounded by `TACH_FAULT_U` 400 plus P); register 161 reports a track that does not progress under high effort (report only) | 2.0.9 |
| Dead tach sensor | – | Tach-fault guard: no edges at an effort ≥ `TACH_FAULT_U` for `TACH_FAULT_MS` → feedforward only; with bit 2 retried up to 3 times | 2.0.4, 2.0.9 |
| `TACH_FAULT_U` default | – | 400 (150 in 2.0.4–2.0.8: a loaded side that needed about 170 duty to break free latched feedforward-only) | 2.0.9 |
| Track let go after a hold | – | Overspeed rules after a kick or a push without progress drop the integral back and cap the effort (see limitations) | 2.0.9 |
| Integral at the output floor | – | Unwinds to 0 (2.0.8 froze it) | 2.0.9 |

## Battery over-current protection and recovery

| Behaviour | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| Trip | Bridges off when a pack's 4-sample mean reaches 512 counts in the 11th counted millisecond; released 100 ms after the current falls | Unchanged rule; the level is the parameter `BAT_OC_TRIP` (can only be lowered) | 2.0.4 |
| Trip counter | Counts every millisecond at or over the level, resets only once a pack is at or below 2/3 of it | Unchanged; now documented correctly (it is not "10 consecutive ms") and traced in register 145 | 2.0.9 |
| After a trip in closed loop | – | Hold-off 500 ms, ramp-back at `OC_RAMP` 330 duty/s, latch after 3 trips in 10 s (register 112 bit 14, cleared by a zero command). Before 2.0.7 the closed loop came back at full effort and could trip until the pack's own protection cut power | 2.0.7 |
| Trip log | – | Count, time, pack, mode, currents, efforts and peaks in registers 223–243 | 2.0.7 |
| Motor current registers 10/12 after a protective stop | Froze | Refreshed every 4 ms in every state | 2.0.7 |
| Battery soft limit | – | Effort cap folds down from `BAT_ILIM_PCT` (80 %) of the trip level (`CL_FLAGS` bit 5, **off**) | 2.0.9 |
| Test hook | – | cmd 236 / 0x3C ×3 unlocks for 60 s, cmd 235 / 0xC3 ×3 injects one trip through the normal path (bench only) | 2.0.9 |

## Watchdog, boot and reset

| Behaviour | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| Comms watchdog | 333 ms without a valid frame stops the motors | Unchanged; the parameter `WATCHDOG_MS` | 2.0.4 |
| Watchdog during start-up | Cleared only between the long start-up waits | Cleared inside every busy-wait and between steps | 2.0.5 |
| Start-up path | Same code as 1.0.9: without the bootloader every start took the slow pulsed power-bus bring-up, then a long fan burst (about 25 s to a running loop was measured with this code) | Reset cause latched and cleared: warm resets take the fast branch (about 2.4 s, simulated); cold start about 13.4 s on a test robot (up to about 17 s with an unrecognised battery name) | 2.0.6 |
| Ready indication | None: registers read values from before the start-up finished | Init gate: register 154 = boot stage, 0x00FF when ready; until then every register except identity answers 0x8000 | 2.0.6 |
| Reset diagnostics | – | Registers 148 (reset cause), 150 (abnormal resets), 152 (last trap) | 2.0.5 |
| Reset command (cmd 230) | One frame resets the board at once | Armed (3 identical frames, motors neutral), executed by the main loop so it never cuts a parameter save | 2.0.3, 2.0.5 |
| Start-up I2C waits | Unbounded (a bus held low could hang the boot until a watchdog reset) | Bounded on both buses | 2.0.9 |
| Battery name read at start-up | Unbounded, not recorded | Bounded, retried, recorded in registers 109, 111–129 | 2.0.9 |

## Parameters, storage, layouts and migration

| Behaviour | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| Tunable values | Compiled in | Parameter table, ids 0–47 plus the flipper offset (id 64); bounds enforced; written with cmds 241/242/243 (motors neutral), saved with an armed cmd 244, defaults with cmd 245 | 2.0.4 |
| Storage | Flipper offset only (data-EEPROM emulation) | Table with a layout word and a CRC-16; save order values → layout → CRC; every save read back | 2.0.4 |
| Load at boot | – | Data EEPROM init retried, every block read twice, error flags checked; any failure loads all defaults and says why (register 104, register 112 bit 11); a runtime guard keeps every value in range | 2.0.5 |
| Data-EEPROM emulation | Microchip code as shipped (could leave a page unwritable after a power cut during a pack) | Three fixes; 3524 power cuts during saves and packs in a flash model left 0 bad tables | 2.0.5 |
| Layout and migration | – | Layout 0x0130. Tables of earlier 2.0.x builds are migrated (values kept, new ids at defaults, register 104 MIGRATED); save once to keep it. A 2.0.8 table gets `CL_FLAGS` bits 2 and 3 on (3 → 15) | 2.0.7 … 2.0.9 |
| Flipper offset | Stored by calibration only | Also readable and writable as parameter id 64 (register 156), so it can be backed up before a PICkit flash | 2.0.6 |

## Serial link robustness

| Behaviour | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| Frame check | Checksum `sum % 255 == 0` only | Same checksum, plus: bytes above 250 and the all-zero frame are rejected (a single 0x00→0xFF flip could turn full reverse into an out-of-range value; the all-zero frame is full reverse on all three motors) | 2.0.3 |
| UART overrun | Reception stopped until a power cycle | Errors cleared and counted, FIFO drained, partial frame dropped after 10 ms, parser resynchronises | 2.0.3 |
| Commands that act | Reset (230), flipper calibration (250) on one frame | 230, 240, 244, 245, 250 (and the 2.0.9 test hook) act only after 3 identical consecutive valid frames with the motors neutral | 2.0.3 |
| Reject paths | – | Every reject (bad frame, inter-byte timeout, framing/parity error, overrun, a stray byte between frames) disarms the 3-frame commands and cancels a parameter write | 2.0.9 |
| Unknown registers | Answer stale data or the value of `reg % 60` | Answer 0x8000 ("unsupported"); never used as a value | 2.0.3 |
| Link counters | – | UART errors (register 94), frame rejects (96) | 2.0.3 |
| USB OUT parser (not used on the serial build) | Walked to a terminator whatever the host sent | Bounded by the buffer and the received length | 2.0.9 |

## I2C, fan and thermal

| Behaviour | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| I2C2 at run time | Same code as 1.0.9: the state machine re-issued STOP forever and reset the bus every 25 ms; temperatures were read without a register pointer (register 20 always 102); battery A was never addressed (register 34 always 255); the fan was never written after start-up | Non-blocking job engine with per-transaction timeouts, bus recovery and counters (registers 201–213) | 2.0.7 |
| I2C2 recovery | – | Bus cleared also after 4 failed transactions and after a collision; START only with both lines high; clock-stretch aware clear; SMBus input levels; battery A with a repeated START (automatic fallback); registers 101–107 | 2.0.9 |
| Fan after start-up | The fan controller's automatic profile; a host fan command had no effect | Automatic profile stays in charge; a host floor (cmd 20, held 10 s) or a motion floor can only raise the duty; duty and temperatures in registers 215–221 | 2.0.7 |
| Motion floor | – | 50 % while the tracks move, from 35 °C (`FAN_T_START` − 5 °C) only: a cool robot drives quietly | 2.0.7, 2.0.9 |
| Start-up fan burst | Long (about 8 s), unchecked writes | About 4.9 s, writes acknowledged, read back and retried; waits up to 1 s for the fan controller; a second burst 12–18 s after a power-on start for robots whose fan supply comes up late | 2.0.9 |
| Fan tach | – | Read at run time (register 159); the "not spinning" alarm is **off** (the tach did not read reliably on a test robot) | 2.0.9 |
| Thermal derate | – | Effort cap from 60 °C (`CL_FLAGS` bit 4, **off**, placeholder thresholds) | 2.0.9 |
| Low-voltage derate | – | Effort cap from 13.2 V per section (`CL_FLAGS` bit 8, **off**, placeholder thresholds) | 2.0.9 |

## Flipper

| Behaviour | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| Angle wrap and dead zone | Fixed in 2.0.0 | Same fix (carried into 2.0.2) | 2.0.2 |
| Calibration (cmd 250) | One frame; could hang until the watchdog fired and could store an invalid offset | Armed; refuses an invalid angle, checks its flash writes, returns | 2.0.3 |
| Offset backup | – | Parameter id 64 / register 156 | 2.0.6 |
| Reversal in open loop | Ramp through 0 at the drive ramp rate, then a 250 ms pause at 0 | Duty 0 at once, then ramp in the new direction (`FLIP_RAMP`, 248 duty/s); before, from half duty it kept pushing the old way for about 2 s; reversals counted in register 155 | 2.0.9 |
| Brake/coast latches | Rewritten 1000 times a second by a read-modify-write of PORTF | Fixed | 2.0.7 |

The 2.0.9 flipper reversal is verified in host tests; it has not yet been run on a robot with a flipper motor.

## Telemetry and diagnostic registers

| Area | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| Identity | BuildNO 10009, register 88 = 211 | Registers 40, 72–92, 100: BuildNO, version, source hash, build date, build flags, capability bits, bootloader fingerprint | 2.0.3 |
| Link | – | UART errors, frame rejects, calibration result | 2.0.3 |
| Closed loop | – | Registers 100–146: setpoints, readings, efforts, integrals, faults, loop timing | 2.0.4 |
| Parameters | – | Readback registers 160 + 2·id, status 104, write result 106, layout 102 | 2.0.4 |
| Boot and resets | – | 148–154 | 2.0.5, 2.0.6 |
| I2C2, fan, over-current | – | 201–243 | 2.0.7 |
| 2.0.9 additions | – | I2C2 health 101–107, start-up battery record 109–129, effort caps 131–143, trip counter 145, test hook 147, voltage scale 149, tach interval probe 151/153, flipper reversals 155, loop rate 157, fan tach 159, no-progress report 161, direction changes 249/251, kicks 253, fan start-up 255 | 2.0.9 |

The full map is in [registers.md](registers.md).

## Build reproducibility and verification

| | 2.0.0 | 2.0.9 | Since |
|---|---|---|---|
| Build | MPLAB 8 on Windows; hex and ELF committed | Docker with MPLAB XC16 v1.24 (checked by sha256), `--network none`; the shipped 2.0.2 hex is reproduced byte for byte (`./build.sh repro`) | repository tooling |
| Identity of a build | Build date and time strings only | BuildNO from the version; source hash over the trunk sources in registers 76/78; build date pins `__DATE__`/`__TIME__` | 2.0.3 |
| Release check | – | `./build.sh check` (working tree against its release) and `./build.sh verify-all` (every line of `release/builds.txt` rebuilt from its commit) | repository tooling |
| Image checks | – | `./build.sh hexcheck` (memory ranges, configuration words, BuildNO, parameter layout); branch-range scan for the small code model | repository tooling |

## Tests and CI

| | 2.0.0 | 2.0.9 |
|---|---|---|
| Host tests | None | `tools/hosttest/run_tests.sh`: the firmware's own C code compiled with gcc under AddressSanitizer and UndefinedBehaviorSanitizer, on bus, flash, current and ground models: serial parser and reject paths, tach and speed estimate, controller, stick-slip, held / blocked / released tracks, heavy starts, parameters and migration with a save cut at every word, data-EEPROM power cuts, I2C2 and fan start-up, effort caps, over-current back-off and the test hook |
| Fuzzing | None | Speed controller and serial parser fuzzed during 2.0.9 development; no violation found |
| CI | None | GitHub Actions: host tests, ShellCheck, firmware build, `repro` and `verify-all` |

## Known limitations of 2.0.9

- A track held by hand and then let go can run above the setpoint for a few seconds. On a test robot on the jack,
  releases after hand holds peaked at 2.4–6.4 × the setpoint and stayed above 1.2 × for 3–4.8 s; the case of a
  track held from the very start of a command is the one the firmware cannot tell from a heavy start.
- On high-grip surfaces a loaded track breaking away from a stall can briefly surge: on a rubber mat, about 1.8 ×
  the setpoint at 0.06 m/s per side, and single break-aways up to about 8.5 × at 0.02 m/s per side.
- Below about 0.04 m/s per side a loaded track still stick-slips on concrete (smaller lurches than 2.0.8).
- Setpoints are quantised to 0.02 m/s per side.
- The fan tach does not read reliably on every board; the "not spinning" alarm is off.
- The thermal and low-voltage derates and the battery soft limit are off by default; their thresholds wait for
  component and pack ratings.
- The 1 ms software timers (including the comms watchdog) run about 10 % slow while both sides drive in closed loop.
