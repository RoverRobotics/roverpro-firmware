# Power-board registers

The host reads a register with a frame whose cmd is 10 and val is the register number (see the
[serial protocol](../README.md#serial-protocol)). The board answers `FD reg hi lo cs`; the value is the big-endian
16-bit word `(hi << 8) | lo`. This page describes 2.0.8 and 2.0.9 (BuildNO 20009; marked
"2.0.9" below); the "since" column gives the first build with the register. A register or bit marked 2.0.9 answers
0x8000 (or reads 0) on 2.0.8 and earlier.

**0x8000 means "unsupported".** Since 2.0.3 every register a build does not implement answers 0x8000 (1.0.9, 2.0.0
and 2.0.2 answered stale data or `reg % 60` instead). No register ever uses 0x8000 as a value. On 2.0.6 and later
every register except 40, 72–92, 100 and 154 answers 0x8000 until start-up is complete (register 154 = 0x00FF).

## Identifying the firmware

Older builds alias unknown registers, so register 84 alone cannot be trusted. A driver should:

1. With the motors neutral, read register 40 three times. It must be stable: that is the BuildNO.
2. Read register 1 (the probe). 2.0.3 and later answer 0x8000; 1.0.9, 2.0.0 and 2.0.2 answer with stale data.
3. If the probe is 0x8000, read 84 (capabilities), 100 (capabilities 2), 72/74 (version), 76/78 (source hash),
   80/82 (build date), 92 (build flags), and drive behaviour from the capability bits, not from the BuildNO.
   2.0.9 adds no capability bit: its registers (odd 101–159, 249–255) exist when BuildNO ≥ 20009 and register 102
   is 0x0130.
4. Otherwise use the legacy rules: 20002 → double registers 2/4, battery from register 24; 10009 with register 88 =
   211 → 2.0.0; 10009 with register 88 = 65534 (stopped) → 1.0.9.
5. Re-read register 40 every few seconds. If it changes, the board reset or was reflashed: repeat the handshake.

## Map

### Motors, batteries, flipper (since 1.0.x)

| reg | Content | Notes |
|---|---|---|
| 0 | total battery current | sum of battery A + B current, ADC counts, 4-sample mean |
| 2 / 4 | left / right motor speed | **motor RPM / 2** (capability bit 7): the host doubles it |
| 6 / 8 | flipper potentiometer 1 / 2 | 0–1023 ADC |
| 10 / 12 | left / right motor current | ADC counts (3.22 mV per count at the sensor amplifier), mean of 8 x 1 ms; since 2.0.7 also refreshed after a protective stop |
| 14 / 16 | encoder counts | always 0 |
| 18 | "fault flags" | hi = RD1, lo = RE5, which is the right motor **direction** pin, not a fault |
| 20 / 22 | fan-controller temperature inputs 1 / 2 | 2.0.7+: real values, 255 = invalid (before: 102 / 255, meaningless) |
| 24 / 26 | battery A / B voltage | ADC counts |
| 28 / 30 | left / right tach period | 16 µs ticks; 65534 = stopped |
| 32 | flipper tach period | always 0 (the flipper has no tach) |
| 34 / 36 | battery A / B state of charge | % from SMBus; A is read since 2.0.7 (255 before) |
| 38 | charger state | 0xDADA = docked |
| 40 | BuildNO | 10009 (1.0.9, 2.0.0), 20002, 20003 … |
| 42 / 44 | battery A / B current | ADC counts; the overcurrent trip uses these |
| 46 | flipper angle | 0–359 degrees; 65535 = both potentiometers invalid |
| 48 | side fan speed / fan floor | 2.0.3+: the real value (was overwritten by a memory bug); 2.0.7+: active host cmd-20 floor |
| 50 | closed-loop request | 0 / 1 (cmd 240) |

### Identity and link diagnostics (since 2.0.3)

| reg | Content |
|---|---|
| 1 (and every unimplemented register) | 0x8000 |
| 72 | version major (hi) and minor (lo): 2.0 → 0x0200 |
| 74 | version patch (lo) |
| 76 / 78 | source hash, first / last 4 hex digits (sha256 over the trunk sources) |
| 80 / 82 | build year / month x 100 + day |
| 84 | capability bits (below) |
| 86 | bootloader fingerprint: CRC-16/CCITT-FALSE over program memory 0x0400–0x19FE; 0x4CFE = no bootloader |
| 88 | BuildNO (alias of 40) |
| 90 | protocol version (1) |
| 92 | build flags: bit 0 dirty tree, bit 1 source hash is a content hash, bit 2 uncontrolled build (BuildNO 29999) |
| 94 | UART errors (overrun, framing, parity) since boot |
| 96 | rejected frames (checksum, byte > 250, all-zero frame, inter-byte timeout) since boot. 2.0.9: also bytes between frames that are not a frame start, counted once per incident (a run of such bytes, or the rest of a frame already counted) |
| 98 | flipper calibration result: 0 none, 1 stored, 2 refused (angle invalid), 3 flash write error |

**Capability bits, register 84:** 0 unknown registers answer 0x8000 · 1 rejects bytes > 250 · 2 rejects the all-zero
frame · 3 UART error recovery and resync · 4 armed commands · 5 calibration never hangs · 6 tach stale timeout 250 ms
(cleared when `TACH_STALE_MS` is changed) · 7 registers 2/4 are RPM / 2 · 8 tach captures every edge · 9 protocol v2
(never set) · 10 identity registers 72–92 · 11 cmd 240 enters closed loop · 12 diagnostic registers 94–98 · 13 register
34 is real · 14 register 100 implemented (2.0.4+) · 15 never set.

### Closed loop and parameters (since 2.0.4)

| reg | Content | Since |
|---|---|---|
| 100 | capability bits 2: 0 parameter table, 1 closed loop v2, 2 loop telemetry, 3 data-EEPROM save, 4 flipper minimum, 5 low-voltage status, 6 boot diagnostics (2.0.5), 7 init gate, 8 flipper offset id 64 (2.0.6), 9 I2C2 jobs and fan, 10 overcurrent back-off and log, 11 layout 0x0120 and time-based ramp, 12 scaled speed telemetry (2.0.7), 13 closed-loop precision (2.0.8) | 2.0.4 |
| 102 | parameter layout word (0x0117 in 2.0.4–2.0.6, 0x0120 in 2.0.7, 0x012E in 2.0.8, 0x0130 in 2.0.9) | 2.0.4 |
| 104 | parameter status: 0 LOADED, 1 NO_TABLE, 2 CRC_FAIL, 3 LAYOUT_FAIL, 4 RANGE_FAIL, 5 DIRTY, 6 SAVE_FAIL, 7 EE_FAIL (2.0.5), 8 GUARD (2.0.5), 9 MIGRATED (2.0.7) | 2.0.4 |
| 106 | last parameter write: hi = id, lo = result (1 OK, 2 BAD_ID, 3 OUT_OF_RANGE, 4 ABORTED, 5 NOT_NEUTRAL, 6 BUSY, 7 STORE_ERR) | 2.0.4 |
| 108 | parameter write counter | 2.0.4 |
| 110 | drive mode: 0 open loop, 1 changing to closed loop, 2 closed loop, 3 changing to open loop | 2.0.4 |
| 112 / 114 | loop faults, live / sticky since closed-loop entry: 0/1 tach fault L/R (feedforward only), 2/3 current limit L/R, 4/5 effort saturated L/R, 6/7 bad tach period L/R, 8 battery overcurrent active, 9 low voltage (below `LOWV_WARN`; 2.0.9: also while the low-voltage derate limits), 10 loop interval > 15 ms, 11 parameter defaults at boot, 12 comms watchdog fired, 13 closed loop active, 14 overcurrent latch (2.0.7) | 2.0.4 |
| 116 / 118 | setpoint L / R | 2.0.4; 2.0.7+: ERPM >> register 245 |
| 120 / 122 | measured speed L / R; 2.0.9 with `CL_FLAGS` bit 2: the held reading during a short blank | as 116 |
| 124 / 126 | effort L / R, duty −1000..1000 (open loop: ramp output) | 2.0.4 |
| 128 / 130 | integral L / R, duty | 2.0.4 |
| 132 | control-loop counter (+1 per 10 ms step) | 2.0.4 |
| 134 | longest loop interval, Timer4 ticks of 253 µs (40 = 10.1 ms) | 2.0.4 |
| 136 | flipper output, duty | 2.0.4 |
| 138 | save status: hi = save count, lo = last result (1 OK, 2 write error, 3 verify error) | 2.0.4 |
| 140 / 142 / 144 / 146 | selected parameter id / min / max / default (after cmd 241) | 2.0.4 |
| 148 | reset cause latched at boot (RCON bits 0–9, bit 13 trap, bit 14 illegal opcode) | 2.0.5 |
| 150 | abnormal resets (watchdog, trap, illegal opcode, configuration mismatch) since the last power-up | 2.0.5 |
| 152 | last trap: 0 none, 1 oscillator, 2 address, 3 stack, 4 math | 2.0.5 |
| 154 | boot stage: 1 start, 2 motor init, 3 bus up, 4 fan done, 5 parameters loaded, 0x00FF ready | 2.0.6 |
| 156 | flipper angle offset (parameter id 64) | 2.0.6 |
| 160 + 2·id | parameter values, ids 0–45 (160–250); 2.0.9: ids 0–47 (160–254) | 2.0.4 |

### I2C2, fan and battery overcurrent (since 2.0.7)

All of these are odd registers, so they never collide with a parameter readback.

| reg | Content |
|---|---|
| 201 | I2C2 status: hi = running job + 1 (1 TEMP1, 2 TEMP2, 3 FAN_DUTY, 4 BAT_A, 5 FAN_CTRL), lo = step; 0 idle |
| 203 | completed I2C2 transactions (wraps at 15 bit) |
| 205 / 207 / 209 / 211 / 213 | per job TEMP1 / TEMP2 / FAN_DUTY / BAT_A / FAN_CTRL: hi = timeouts, lo = NACK or collision errors |
| 215 | fan duty from the fan controller, 0..240 = 0..100 %; 0x00FF = no valid read |
| 217 / 219 | temperature input 1 / 2, °C; 0x00FF = no valid read |
| 221 | fan state: 0 chip automatic, 1 chip manual, 2/3 temperature 1/2 valid, 4 duty read valid, 5 host floor active, 6 motion floor active (2.0.9: applied), 7 (2.0.9) tracks moving but the motion floor held off because the robot is cool; bits 8–14 = manual duty / 2 |
| 223 | last overcurrent trip: lo = drive mode, bit 8 side A at or over the level, bit 9 side B |
| 225 | battery overcurrent trips since boot |
| 227 | time since the last trip, 0.1 s (0x7FFF = none yet) |
| 229 | loop counter (132) at the last trip |
| 231 / 233 | battery A / B current at the trip, ADC counts |
| 235 / 237 | effort L / R at the trip |
| 239 / 241 | peak battery A / B current since this register was last read (reading clears it) |
| 243 | back-off: lo = state (0 normal, 1 trip active, 2 hold-off, 3 latched, 4 ramp-back), hi = trips in the current window |
| 245 | shift of the speed registers 116–122 (2: value = ERPM / 4) |
| 247 | intervals averaged by the speed estimate in the last sample: lo = left, hi = right (2.0.8). 2.0.9: the count is bits 0–2 of each byte; bits 3–7 of each byte = speed plausibility rejections since boot (5 bit, wraps; `CL_FLAGS` bit 3 only) |

### Added in 2.0.9

All odd, so they never collide with a parameter readback; bit 15 is never set except in register 161, which never
reads 0x8000. On 2.0.8 and earlier each of them answers 0x8000. Counters marked "15 bit" wrap at 0x7FFF; "sat" means the field saturates.

**I2C2 health and the start-up battery record**

| reg | Content |
|---|---|
| 101 | I2C2 bus clears, every cause (15 bit) |
| 103 | I2C2 bus state: bit 0 SDA high, 1 SCL high (at the last START attempt); 2 SDA still low after the last clear; 3 SCL held low at the last clear; bits 4–7 failed transactions in a row (sat 15); 8 battery A read with a repeated START (0 = STOP + START); 9 fan controller lost (no successful transaction for 5 s); 10 a START was held off by a low line (latched); bits 11–14 battery A read-method switches (sat 15) |
| 105 | I2C2 errors (NACK + collision), all jobs (15 bit) |
| 107 | I2C2 step timeouts, all jobs (15 bit) |
| 109 | power bus at start-up: bits 0–3 path (0 not run, 1 already on, 2 warm reset: switched straight on, 3 BB-2590, 4 BT-70791B, 5 BT-70791C, 6 ROBOTEX, 7 pack not recognised: slow hybrid bring-up); bit 4 / 5 the name matched on bus A / B; bits 6–7 name-read rounds used (1–3); bits 8–10 last read status bus A, bits 12–14 bus B (0 OK, 1 NACK, 2 timeout, 3 collision, 4 a line held low, 7 not run) |
| 111–119 | the 10 bytes of the battery name read on bus A (I2C2): register 111 + 2k holds byte 2k (lo) and 2k + 1 (hi); byte 0 is the gauge's length byte |
| 121–129 | the same for bus B (I2C3) |

**Effort caps, fault pins, battery trip**

| reg | Content |
|---|---|
| 131 | low-voltage derate: bits 0–9 cap (duty), 10 enabled (`CL_FLAGS` bit 8), 11 derating (cap < 1000), 12 no valid section voltage, 13 effective voltage at or below the floor (12.4 V per section), 14 at or below the start (13.2 V) |
| 133 | thermal derate: bits 0–10 cap (duty), 11 enabled (`CL_FLAGS` bit 4), 12 derating (cap < 1000), 13 blind (no valid temperature for 10 s), 14 effective temperature ≥ 60 °C |
| 135 | motor driver fault pins, raw: bits 0–3 live (M1 FF1, M1 FF2, M2 FF1, M2 FF2; 1 = high), 4–7 the pattern at the first sample after start-up, 8–11 pins that ever left that pattern (latched), 12 first sample taken. Monitor only: the decoding is not confirmed |
| 137 | fault-pin pattern changes (15 bit) |
| 139 | thermal: lo = effective temperature, °C (0xFF none yet), hi = last hotter valid input, °C |
| 141 | battery soft limit: bits 0–10 cap (duty), 11 enabled (`CL_FLAGS` bit 5), 12 limiting now, 13 at or over the limit in the last sample |
| 143 | soft-limit engagements (15 bit) |
| 145 | battery trip counter: lo = highest count since the last read (reading clears it; sat 127), hi = count now. A count above 10 trips |
| 147 | overcurrent test hook: bit 0 unlocked, 1 injection pending, bits 2–7 injections since boot (sat 63), bits 8–14 seconds of unlock left |
| 149 | voltage-compensated feedforward: bits 0–11 scale × 1000, 12 enabled (`CL_FLAGS` bit 6), 13 scale clamped (0.90 or 1.25), 14 no valid voltage (scale 1.0) |

**Speed probe, flipper, loop rate, fan**

| reg | Content |
|---|---|
| 151 / 153 | tach interval probe L / R: one of the last up to 7 edge intervals per read; bits 12–14 index (0 = newest), bits 0–11 interval in 16 µs ticks (sat 4095 = 65 ms); 0x7FFF = fewer than 2 edges. After the last interval of a snapshot the next 10 ms loop takes a new one |
| 155 | open-loop flipper reversals sent to duty 0 first (15 bit) |
| 157 | lo byte: controller samples in the last ~1 s (100 = no lost ticks; 87–91 with both tracks driving unless `CL_FLAGS` bit 7). Bits 8–13: fan controller register 0x1C bits 0–5, read once after the start-up burst (meaning not confirmed); bit 14: that read was acknowledged |
| 159 | fan tach: bits 0–7 last tach value (0 = none yet or not measuring, 0xFF = stopped; a lower value is a faster fan), 8–11 seconds from the start of the start-up burst to the first rotation (15 = not seen), 12 rotation seen since start-up, 13 fan not spinning (duty ≥ 50 %, tach stopped for 10 s, after rotation was once seen; only in a build with `BH_FAN_STALL_ALARM`=1, off in the release because the tach does not read reliably on every board), 14 tach unavailable (no rotation ever seen at high duty; no alarm is raised) |
| 161 | no-progress report, telemetry only (the controller keeps pushing): bits 0–6 left episodes since start-up (sat 127), bit 7 left side not progressing under high effort now; bits 8–14 / 15 the same for the right side. An episode: the effort at or above max(150, feedforward + the learned running level + 75 duty) for at least 0.5 s while the net hall position has not advanced 4 steps (about 6 mm of track) in the commanded direction (longer below about 0.02 m/s) |

**Direction filter, kicks, fan start-up**

| reg | Content |
|---|---|
| 249 / 251 | left / right direction counters (lo 8 bit, hi 7 bit, wrap). `CL_FLAGS` bit 3 clear: lo = direction changes seen by the capture ISR (each blanks the speed for 5 edges), hi = 0. Bit 3 set: lo = back steps or reversals started, hi = back steps cancelled by a return step |
| 253 | break-away kicks (`CL_FLAGS` bit 2): lo = left (8 bit), hi = right (7 bit), wrap; a slow-stall kick is counted when it starts |
| 255 | fan start-up status (0 = not run yet): bit 0 ran, 1 fan controller answered, 2 burst ran, 3 profile written and read back, 4 failed (no answer, or a register could not be written), 5 a register read back different, 6 duty ≥ 200 seen during the burst, 7 rotation seen on the tach during the burst, 8–10 retries (sat 7), 11 late burst ran (power-on starts only), 12–14 wait for the fan controller in 100 ms (sat 7) |

## Units

| Quantity | Unit |
|---|---|
| Speed (controller) | ERPM = 1 250 000 / tach period in 16 µs ticks; 1 m/s of track speed = 14 085 ERPM |
| Effort | duty, 0..1000 = 0..100 % PWM; the sign is the direction |
| Track byte | 125 = 0; open loop: duty = 8 x (byte − 125); closed loop: setpoint = (byte − 125) x `SP_SCALE` / 10 ERPM |
| Battery-side current | ADC counts, about 34 counts per amp according to the code comments |
| Section voltage (registers 24/26) | ADC counts, about 17.1 mV per count (931 counts ≈ 16.05 V per section); the two sections run in parallel on one bus |
