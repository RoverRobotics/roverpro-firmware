# Rover Pro firmware

Firmware for the Rover Robotics **Rover Pro** power board (Microchip PIC24FJ256GB106). The board drives the two track
motors and the flipper motor, measures their speed and current, switches the power bus between the two battery packs,
talks to the batteries and the fan controller over I2C/SMBus, and takes commands from the robot computer over a serial
link.

**The current release is 2.0.9 (BuildNO 20009), the recommended build.** It adds smooth slow driving and slow turns
on the ground in firmware closed loop, a checked fan start-up and a more robust I2C bus and serial link
([release note](release/notes/v2.0.9.md)). What changed since 2.0.0, the last release before this line, is in
[docs/compare-2.0.0-to-2.0.9.md](docs/compare-2.0.0-to-2.0.9.md); how 2.0.9 was developed and tested is in
[docs/development-2.0.9.md](docs/development-2.0.9.md).

This branch, `release/2.1`, carries the 2.0.x line of the power-board firmware (builds 20002 to 20009) with its full
history, a reproducible build, host tests and CI. Older code (1.0.x, 2.0.0 and the other boards of the original Avatar
robot) is kept as it was.

> [!IMPORTANT]
> Firmware 2.0.3 and later must be used with a ROS 2 driver that recognises them (capability handshake on registers
> 1, 40 and 84, parameter layout check on register 102). With an older driver, track speed reads at half its value and
> battery data is invalid. See [ROS 2 driver compatibility](#ros-2-driver-compatibility).

## Upgrading

**Coming from the public v1.0.9 or v2.0.0 releases?** Read
[docs/upgrading-to-2.0.9.md](docs/upgrading-to-2.0.9.md) first. A PICkit flash erases the flipper angle offset (the
only thing those builds store), so note the flipper's reference pose before flashing and recalibrate the flipper
afterwards. Nothing else needs migrating. (The guide is based on the firmware sources and the release images; not
yet confirmed on a robot.)

## What the firmware does

- **Drive:** two track motors, open loop (track bytes = duty) or firmware closed loop (track bytes = speed setpoints;
  feedforward + PI per side every 10 ms on a multi-edge tach estimate, with low-speed stick-slip handling in 2.0.9).
- **Flipper:** open-loop drive with a ramp, angle from two potentiometers, stored angle offset and calibration.
- **Power:** switches the power bus between the two battery packs, reads the packs over SMBus, protects them with a
  battery over-current trip, back-off and latch.
- **Fan and temperatures:** sets up the fan controller (MAX6615) at start-up, reads temperatures and the fan duty,
  and raises the fan duty while driving a warm robot or on a host request.
- **Host link:** 7-byte frames over a 57600 baud serial link, a comms watchdog, armed (3-frame) commands, register
  reads for telemetry and diagnostics, and a stored, bounded parameter table.
- **Identity:** every build since 2.0.3 reports its BuildNO, version, source hash and build date, so a host can
  tell exactly which source a board runs.

## Contents

- [Upgrading](#upgrading)
- [What the firmware does](#what-the-firmware-does)
- [Releases](#releases)
- [Repository layout](#repository-layout)
- [Power-board source files](#power-board-source-files)
- [Building](#building)
- [Flashing](#flashing)
- [Serial protocol](#serial-protocol)
- [Control modes](#control-modes)
- [Changing the firmware safely](#changing-the-firmware-safely)
- [ROS 2 driver compatibility](#ros-2-driver-compatibility)
- [Troubleshooting](#troubleshooting)
- [Further documentation](#further-documentation)

## Releases

Hex files are attached to the GitHub releases of this repository, not committed (the only committed hexes of the
2.0.x line are the 2.0.9 development images, kept as history, see below). Every release has a manifest with
its BuildNO, source hash and md5, and every line of [release/builds.txt](release/builds.txt) can be rebuilt
byte-for-byte from its commit (`./build.sh verify-all`, also run by CI).

Each version has a tag (`v2.0.2` … `v2.0.9`) on the commit that holds exactly its source. The 2.0.x history
was merged into `release/2.1` as one commit (#36), so the per-build commits, with what changed and why in each
message, are read through the tags: `git log v2.0.8-rc2`, `git show v2.0.5`, `git diff v2.0.6 v2.0.7`.

| Version | BuildNO | Build date | Source hash | Status | Summary |
|---|---|---|---|---|---|
| **2.0.9** | 20009 | 2026-12-07 | `0abbf2e6` | **Recommended** | Low-speed stick-slip handling (on by default), fan start-up, I2C and serial-link robustness, effort caps (opt-in) |
| 2.0.8-rc2 | 20008 | 2026-11-23 | `c1baf576` | Previous build; safe rollback target | Speed estimate start-up fix |
| 2.0.8-rc1 | 20008 | 2026-11-23 | `891ec7d0` | Superseded by rc2 | Closed-loop precision (multi-edge speed estimate, feedforward terms) |
| 2.0.7 | 20007 | 2026-11-23 | `5c3ef2ae` | Superseded | I2C2 jobs (fan, temperatures, battery A), fan floor, battery-overcurrent back-off, time-based ramp |
| 2.0.6 | 20006 | 2026-11-20 | `9e2b112c` | Superseded | Init gate (reg 154), fast reset, flipper offset as a parameter |
| 2.0.5 | 20005 | 2026-11-20 | `0242d8b9` | Superseded | Watchdog-safe start-up, checked parameter load, data-EEPROM fixes |
| 2.0.4 | 20004 | 2026-11-19 | `94f00458` | Superseded | Closed-loop speed control v2, parameter table |
| 2.0.3 | 20003 | 2026-11-19 | `6a69e4ac` | Superseded | Serial link hardening, tach fixes, identity registers |
| 2.0.2 | 20002 | – (no date register) | – | Shipped baseline | 1.0.9 + build fixes + the 2.0.0 flipper angle fix; rebuilds byte-identical to the shipped hex (`./build.sh repro`) |

The build date (registers 80/82) and source hash (registers 76/78) identify the published image; the md5 of each hex
is in [release/builds.txt](release/builds.txt) and in its release note. 2.0.8-rc1 and rc2 share BuildNO 20008: tell
them apart by the source hash.

**Why 2.0.9 is recommended.** Besides the host tests, the release image was checked on a test robot: identity, a
clean power-cycle start, the start-up fan burst, closed-loop in-place turns on concrete, and teleoperation with the
ROS 2 driver in firmware closed loop. Its control code, identical in the last development image, also passed slow
turns on concrete and a rubber mat and tape-measured distance, straightness, stopping and turn tests
([docs/development-2.0.9.md](docs/development-2.0.9.md)). Known limitations are listed in the
[release note](release/notes/v2.0.9.md#open).

Release notes: [v2.0.9](release/notes/v2.0.9.md), [v2.0.8-rc2](release/notes/v2.0.8-rc2.md),
[v2.0.8-rc1](release/notes/v2.0.8-rc1.md), [v2.0.7](release/notes/v2.0.7.md), [v2.0.6](release/notes/v2.0.6.md),
[v2.0.5](release/notes/v2.0.5.md), [v2.0.4](release/notes/v2.0.4.md), [v2.0.3](release/notes/v2.0.3.md).

What changed in each build, and why, is in [CHANGELOG.md](CHANGELOG.md).

**Development images.** The 14 development images built on the way to 2.0.9 are kept as history in
[release/dev-2.0.9](release/dev-2.0.9/README.md) (`dev.1` … `dev.14`, with checksums, stage and known problems). They
are not for normal use, cannot be rebuilt from this repository and are not in `release/builds.txt`; do not flash them
on robots in service.

A board reports what it runs: register 40 = BuildNO, registers 72/74 = version, 76/78 = source hash, 80/82 = build
date. Match the source hash with the release manifest to know exactly which source a board runs.

## Repository layout

| Path | What it is |
|---|---|
| `Avatar_Micro_Robot/Robot_V2/Power_Board/trunk/` | **The Rover Pro power-board firmware** (MPLAB 8 project `firmware.mcp`) |
| `Avatar_Micro_Robot/...` (other folders) | Other boards and older branches of the original Avatar robot; not built for the Rover Pro |
| `Avatar_Controller/`, `Common/` | Handheld controller firmware and shared code of the original robot |
| `bootypic/` | Submodule: the bootloader, and the application linker script the firmware is linked with |
| `build.sh`, `docker/` | Reproducible build in Docker with MPLAB XC16 v1.24 |
| `tools/hosttest/` | Host tests: the firmware's own C code compiled with gcc, ASan and UBSan |
| `tools/*.py`, `tools/shipped_plib_i2c_shim.s` | Hex checks and image comparison tools; the plib I2C machine code of the shipped image |
| `release/builds.txt`, `release/notes/` | Release table (BuildNO, date, source hash, md5) and release notes |
| `release/dev-2.0.9/` | The 2.0.9 development images with manifests: history only, not for use, not reproducible from this repository |
| `docs/` | Design notes: registers, parameters, closed loop, start-up, battery overcurrent, fan |
| `.github/workflows/ci.yml` | CI: host tests, ShellCheck, firmware build and reproducibility checks |

## Power-board source files

Paths are relative to `Avatar_Micro_Robot/Robot_V2/Power_Board/trunk/`. The build compiles the `.c` and `.s` files
listed in `firmware.mcp`, in that order.

| File | What it does |
|---|---|
| `src/main.c` | Start-up, then the main loop (`ProcessIO()` → `Device_MotorController_Process()`) |
| `src/device_robot_motor.c` | Most of the board: initialisation (`MC_Ini`), power bus bring-up (`handle_power_bus`), PWM and H-bridge state machine, motor current and battery-current checks (overcurrent trip), the serial link (RX ISR, frame checks, armed commands, register replies), the open-loop ramp, flipper angle and calibration, fan start-up (`FANCtrlIni`), battery name detection |
| `src/device_robot_motor.h` | Pin assignments, states, shared declarations |
| `src/device_robot_motor_loop.c/.h` | Glue between the board and the speed controller: every 10 ms reads the tach, runs `speed_ctrl.c`, applies the effort, fills the loop telemetry registers |
| `closed_loop_control/speed_ctrl.c/.h` | The drive speed controller (feedforward + PI per side), the multi-edge speed estimate, setpoint slews, tach-fault and battery-overcurrent back-off logic |
| `closed_loop_control/core/InputCapture.c/.h` | Input-capture ISRs for the motor tach signals: period, direction (DIRO) filter, stale timeout, edge ring for the estimate |
| `closed_loop_control/PID.c`, `Filters.c` | The pre-2.0.4 controller; still compiled, no longer used |
| `src/fw_params.c/.h` | Parameter table: ids, defaults and bounds, the 241/242/243 write protocol, save to data EEPROM with layout word and CRC, migration of older tables, runtime guard |
| `src/fw_version.h` | Firmware identity: BuildNO, version, source hash, capability bits (values come from the generated `fw_version_gen.h`) |
| `src/boot_diag.h` | Reset-cause bookkeeping (registers 148, 150, 152) |
| `src/i2c2_jobs.c/.h` | Non-blocking I2C2 job engine: fan controller (MAX6615 at 0x18) temperatures, duty and control, battery A (SBS at 0x0B) |
| `src/device_robot_motor_i2c.c/.h` | I2C glue: the PIC I2C2 hardware layer for the job engine, fan floor sources, battery B on I2C3 |
| `src/DEE Emulation 16-bit.c/.h`, `src/Flash Operations.s` | Microchip data-EEPROM emulation in program flash (parameters, flipper offset), with fixes from 2.0.5 |
| `src/stdfunctions.c` | Busy-wait delays (`block_ms`) and small helpers; clears the watchdog while waiting |
| `src/interrupt_switch.c/.h` | Interrupt vector dispatch |
| `src/usb_*.c`, `usb_config.*`, `src/SA1xLibrary/` | USB stack and the SA1x library of the original design; compiled, not used on the Rover Pro serial build |
| `src/robotex/`, `src/testing.c`, `src/debug_uart.c` | Peripheral helpers, factory test code and a debug UART |
| `HardwareProfile.h`, `registers.h`, `src/p24FJ256GB106.h` | Board and register definitions |

## Building

You need Docker and git; nothing else is installed on the host. The build runs with `--network none`.

The build does not need the `bootypic` submodule: the toolchain image fetches the pinned bootypic commit itself. (The
submodule URL uses SSH; to check it out over HTTPS run
`git -c url."https://github.com/".insteadOf="git@github.com:" submodule update --init`.)

```bash
git clone -b release/2.1 https://github.com/RoverRobotics/roverpro-firmware.git
cd roverpro-firmware
./build.sh image                  # once: toolchain image (downloads XC16 v1.24 from Microchip, checks sha256)
./build.sh build 2.0.9            # build this tree as version 2.0.9 -> out/firmware-20009.hex + manifest
```

| Command | What it does |
|---|---|
| `./build.sh build SEMVER [YYYY-MM-DD]` | Builds the trunk of the working tree. BuildNO = `a*10000 + bb*100 + cc` for `a.bb.cc`; the date (default today) goes into registers 80/82 and pins `__DATE__`/`__TIME__`, so the same source and date give the same hex |
| `./build.sh repro` | Rebuilds 2.0.2 (build 20002) from its commit and checks it is byte-identical to the shipped hex |
| `./build.sh check` | Builds the working tree as the release with the same source hash and compares the md5 |
| `./build.sh verify-all` | Rebuilds every release in `release/builds.txt` from its commit |
| `./build.sh hexcheck out/firmware-NNNNN.hex` | Record checksums, memory ranges, BuildNO and parameter layout of a built hex |

**Verifying a release hex.** To check that a published `firmware-20009.hex` is exactly the 2.0.9 source:

```bash
git checkout v2.0.9
./build.sh check          # rebuilds the tree as 2.0.9 and compares the md5 with release/builds.txt
./build.sh verify-all     # optional: rebuilds every release in release/builds.txt from its commit
md5sum firmware-20009.hex # must be 93527f4bc6c87ca2cd999647c1b7922c (the hex has CRLF line endings)
tools/hosttest/run_tests.sh   # host tests (gcc with ASan/UBSan; no Docker needed)
```

Notes:

- **Toolchain.** MPLAB XC16 v1.24 in Free mode: the version `firmware.mcp` names and the last one with the legacy
  peripheral library the code uses. The build follows `firmware.mcp` the way MPLAB 8 does (file order, include paths,
  `-O0`, the bootypic application linker script).
- **plib I2C.** The shipped 20002 image contains an optimised build of 24 legacy-plib I2C functions that the Linux
  XC16 v1.24 does not have. `tools/shipped_plib_i2c_shim.s` holds exactly that machine code and every build links it,
  so all releases use the same I2C code as the shipped image.
- **Source hash.** Registers 76/78 carry a sha256 over the trunk's `.c`, `.h`, `.s` files and `firmware.mcp`, not the
  git hash, so the same source gives the same hex from any checkout. A build outside `build.sh` (for example from the
  MPLAB IDE) reports BuildNO 29999 and sets the "uncontrolled build" flag in register 92.
- **Reserved BuildNOs.** 10009, 20001 and every BuildNO already released are refused by the build, so a new build
  needs a new version number.
- **The release hexes were rebuilt from this repository.** For 2.0.3 to 2.0.8 the images first flashed on test
  robots during development had the same machine code, but comments in the source that named internal paths were
  rewritten for this repository, so their source hashes (registers 76/78) differ from the published releases. Each
  release note lists both. From 2.0.9 the comments are rewritten before the release build, so the published image is
  the release image; development images of 2.0.9 also reported BuildNO 20009, with other source hashes.

## Flashing

The hex is an application image linked for the bootypic layout; it also runs on boards without the bootloader.

**PICkit (MPLAB IPE):** device PIC24FJ256GB106, board powered by the robot (not by the PICkit), load the hex,
Program, then power-cycle the robot.

**Bootloader (bootypic):** expected to keep the stored parameters and the flipper offset, because the board side
erases only the pages the host tool asks for. **Not verified:** the host tool's behaviour has not been checked, so do
not rely on it. Boards on 1.0.9 or 2.0.0 have no bootloader in their image; upgrade them with a PICkit
([docs/upgrading-to-2.0.9.md](docs/upgrading-to-2.0.9.md)).

> [!NOTE]
> TODO (maintainers): step-by-step bootloader flashing instructions (host tool, port, how to enter the bootloader,
> how to confirm) are not yet documented in this repository. Until they are, use the PICkit procedure above and
> restore the parameters and the flipper offset as described below.

> [!WARNING]
> Programming with a PICkit erases the data-EEPROM emulation area: **saved parameters and the flipper angle offset
> are lost.** Before flashing, read the offset (register 156 on 2.0.6 and later) and any parameters you changed, and
> write them back afterwards (parameter id 64 for the offset, then save with cmd 244). Otherwise recalibrate the
> flippers (cmd 250).

After flashing, check the board answers with the expected identity: register 40 (BuildNO) and registers 76/78 (source
hash) must match the release manifest. On 2.0.6 and later wait for register 154 = 0x00FF (ready) before reading
anything else.

### Rolling back

Keep the previous hex at hand (for 2.0.9: `firmware-20008.hex` of 2.0.8-rc2) and flash it the same way. Moving
between builds keeps the stored parameter table only when the newer build can migrate it (each build since 2.0.7
migrates the tables of earlier 2.0.x builds); an older build does not read a newer layout:

- **2.0.9 → 2.0.8-rc2 is safe.** 2.0.8 rejects the 2.0.9 parameter table (layout 0x0130), runs on its own defaults
  and flags it in telemetry (register 104 LAYOUT_FAIL, register 112 bit 11). The table stays stored: settings saved
  under 2.0.9 come back when 2.0.9 is flashed again, unless a save (cmd 244) was done on 2.0.8.
- A PICkit flash in either direction erases the table and the flipper offset (see the warning above).
- After a rollback, use a driver setting that suits the older build (see
  [ROS 2 driver compatibility](#ros-2-driver-compatibility)): with `control_mode: auto` the driver selects open loop on
  2.0.8 and older by itself.

## Serial protocol

UART at 57600 baud, 8N1. The host sends 7-byte frames and the board answers register reads with 5-byte replies.

```
host -> board   FD  L  R  F  cmd  val  cs      cs = 255 - (L + R + F + cmd + val) % 255
board -> host   FD  reg  hi  lo  cs            cs = 255 - (reg + hi + lo) % 255, value = (hi << 8) | lo
```

- `L`, `R`, `F`: left track, right track, flipper; 125 = stop, 0..250 = full reverse..full forward. Bytes above 250
  and the all-zero frame are rejected.
- If no valid frame arrives for 333 ms (`WATCHDOG_MS`), the motors stop.
- A register that a build does not implement answers **0x8000** ("unsupported"); never treat 0x8000 as data.

| cmd | val | Meaning |
|---|---|---|
| other | – | motors only (cmd ignored) |
| 10 | reg | read register `reg`; the board answers with a reply frame |
| 20 | 0..240 | fan floor for 10 s (2.0.7+); 0 releases |
| 230 | – | reset the board (armed: 3 identical frames, motors 125) |
| 235 | 0xC3 | 2.0.9, bench only: inject one battery trip while the test hook is unlocked (3 identical frames) |
| 236 | 0x3C | 2.0.9, bench only: unlock the battery-trip test hook for 60 s (armed) |
| 240 | 0 / 1 | open loop / firmware closed loop (armed) |
| 241, 242, 243 | id, hi, lo | write a parameter (three consecutive frames, motors 125) |
| 244 | 0xA5 | save parameters to data EEPROM (armed) |
| 245 | 0x5A | parameters to defaults in RAM (armed) |
| 250 | 250 | store the current flipper angle as the offset (armed) |

Armed commands act only after 3 identical consecutive valid frames with `L = R = F = 125`, and fire once until a
different frame arrives.

The full register map is in [docs/registers.md](docs/registers.md); the parameters are in
[docs/parameters.md](docs/parameters.md).

## Control modes

- **Open loop (default):** the track bytes set the PWM duty (`8 x (byte - 125)`, 0..1000 = 0..100 %), reached through
  the time-based ramp `OL_RAMP` (660 duty/s). The flipper is always open loop.
- **Firmware closed loop (cmd 240/1):** the track bytes set a speed setpoint, `(byte - 125) x SP_SCALE / 10` ERPM
  (1 m/s = 14 085 ERPM). Each side runs a feedforward + PI controller every 10 ms on a multi-edge tach estimate. See
  [docs/closed-loop.md](docs/closed-loop.md).

In both modes a zero command stops at once, the comms watchdog stops the motors, and a battery overcurrent trip
switches the bridges off (with the back-off described in [docs/battery-overcurrent.md](docs/battery-overcurrent.md)).

## Changing the firmware safely

1. **Branch from `release/2.1`.** Edit the files under `Avatar_Micro_Robot/Robot_V2/Power_Board/trunk/`. A new source
   file must be added to `firmware.mcp` (`[FILE_INFO]`), because the build follows it.
2. **Run the host tests:** `tools/hosttest/run_tests.sh`. They compile the real firmware code. Add a test for every
   behaviour change; the suites show the pattern (extract a function with an `extract_*.py` script, or compile a
   whole file against stubs and the bus/flash models).
3. **Check the old builds still reproduce:** `./build.sh repro` and `./build.sh verify-all`. This proves the toolchain
   and the tooling did not change under you.
4. **Build with a new version number:** `./build.sh build 2.x.y`, then `./build.sh hexcheck out/firmware-NNNNN.hex`.
5. **Mind the limits of the chip:**
   - The code is built at `-O0` with the small code model: calls and branches reach ±32 K words. When the image
     grows, the link fails (never silently) with a relocation error; `tools/branchscan.py` shows the tightest branches.
     Files whose calls go out of range are compiled with `-mlarge-code`: list their names in the trunk's
     `large_code.txt` (the build reads it; 2.0.9 is the first build that needs it).
   - The main loop and the 1 kHz tick must stay short: the motor control loop runs every 10 ms on a polled tick, and
     a long pass delays it (register 134 shows the longest loop interval).
   - Data EEPROM: every full parameter save costs flash wear; the table keeps a layout word and a CRC. When you add
     parameters, append ids, bump the layout word and add a migration from the previous layout in `fw_params.c`.
   - Registers: keep the meaning of existing registers. New telemetry goes into free odd registers above 100
     (even registers 160 and up are parameter readbacks); unknown registers must keep answering 0x8000.
6. **Test on a robot on a jack before the ground**, with the previous hex at hand, and only then release. Update
   `CHANGELOG.md`, add a line to `release/builds.txt` and a note in `release/notes/`.

## ROS 2 driver compatibility

| Firmware | BuildNO | Driver needed |
|---|---|---|
| 1.0.9, 2.0.0 | 10009 | Any Rover Pro driver |
| 2.0.2 | 20002 | Driver that knows 20002 (doubles the track speed, battery from register 24) |
| 2.0.3 – 2.0.6 | 20003 – 20006 | Driver with the capability handshake (registers 1, 40, 84) |
| 2.0.7 | 20007 | As above, plus parameter layout 0x0120 and speed telemetry scale (register 245) |
| 2.0.8 | 20008 | As above, plus parameter layout 0x012E (ids 32–45) |
| 2.0.9 | 20009 | As above, plus parameter layout 0x0130 (ids 46–47), `CL_FLAGS` 0–511 (default 15) and the registers listed in [docs/registers.md](docs/registers.md) (no new capability bit: detect by BuildNO) |

The driver update for 2.0.3 and later, including 2.0.9, is being prepared in the Rover Robotics ROS 2 driver
([roverrobotics_ros2](https://github.com/RoverRobotics/roverrobotics_ros2), ROS 2 Jazzy, branch `jazzy`). Until it
is released, robots on the published driver should stay on 1.0.9/2.0.0. The handshake a driver should use is
described in [docs/registers.md](docs/registers.md#identifying-the-firmware).

With that driver (`config/pro_config.yaml`):

- **`control_mode: auto`** (the shipped value) selects the **firmware closed loop on 2.0.9** (parameter layout
  0x0130) and **open loop on 2.0.8 and older**. It is decided each time the board's layout is read, with the motors
  neutral; the switch is the armed cmd 240. The board itself still boots in open loop. `open_loop`,
  `host_closed_loop` and `firmware_closed_loop` can be set explicitly instead.
- **`CL_FLAGS` 15** is written on 2.0.9 boards (the firmware default too), so the low-speed handling is on; on 2.0.8
  the driver keeps 3.
- The driver logs the firmware identity at start-up and reports it in `/diagnostics`.

## Troubleshooting

| Symptom | Likely cause and what to do |
|---|---|
| Board answers 0x8000 to everything except a few registers | It is still starting up (2.0.6+): wait for register 154 = 0x00FF. A cold start takes up to about 20 s |
| Motors stop every ~0.3 s while driving | Host frames arrive less often than every 333 ms, or are rejected: check register 96 (frame rejects) and 94 (UART errors) |
| Parameters read their defaults after a reset | Check register 104: NO_TABLE (nothing saved yet), CRC_FAIL / LAYOUT_FAIL / RANGE_FAIL (stored table refused), EE_FAIL (data EEPROM error), MIGRATED (older table converted, save to keep it) |
| Speed reads half of the real value | Driver does not know the build: it must double registers 2/4 (capability bit 7) |
| Track stops and will not restart in closed loop | Battery overcurrent latch (register 112 bit 14): send a zero command to clear it, then reduce acceleration or load |
| A side runs at feedforward only (register 112 bit 0/1) | Tach fault: no tach signal while the effort was high. A stalled track looks the same as a broken sensor |
| Flipper angle invalid (65535) or wrong after a flash | The flipper offset was erased by the PICkit: write it back (id 64) or recalibrate (cmd 250) |
| Fan never changes speed (before 2.0.7) | The I2C2 state machine of 2.0.6 and earlier never wrote the fan; use 2.0.7 or later |

## Further documentation

- [CHANGELOG.md](CHANGELOG.md): every build, the problems found, the evidence and the fix
- [release/notes/](release/notes/): one release note per build, with its identity, driver needs and upgrade notes
- [docs/upgrading-to-2.0.9.md](docs/upgrading-to-2.0.9.md): upgrading from 1.0.9 or 2.0.0, flipper recalibration
- [docs/compare-2.0.0-to-2.0.9.md](docs/compare-2.0.0-to-2.0.9.md): what changed between 2.0.0 and 2.0.9, by area
- [docs/development-2.0.9.md](docs/development-2.0.9.md): how 2.0.9 was developed, tested and measured
- [docs/registers.md](docs/registers.md): register map and firmware identification
- [docs/parameters.md](docs/parameters.md): parameter table, write/save protocol, storage
- [docs/closed-loop.md](docs/closed-loop.md): speed controller, speed estimate, the 2.0.8 start-up fix, 2.0.9 low-speed handling
- [docs/startup-and-reset.md](docs/startup-and-reset.md): start-up sequence, the "parameters read 0" investigation, init gate
- [docs/battery-overcurrent.md](docs/battery-overcurrent.md): trip, back-off, latch, logging
- [docs/fan-and-i2c2.md](docs/fan-and-i2c2.md): fan controller, I2C2 job engine
- [docs/effort-limits.md](docs/effort-limits.md): thermal, battery and low-voltage effort caps (2.0.9)
- [docs/build.md](docs/build.md): how the reproducible build was established

## License

Apache License 2.0, see [LICENSE](LICENSE) and [NOTICE](NOTICE). Files from Microchip (the USB stack,
device headers and linker scripts, and the plib I2C machine code in `tools/shipped_plib_i2c_shim.s`)
keep Microchip's licence terms, and the `bootypic` bootloader keeps its own licence; see NOTICE.
