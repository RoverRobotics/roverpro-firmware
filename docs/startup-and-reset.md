# Start-up, resets and the init gate

## Start-up sequence

`main()` → `MC_Ini()` and the board initialisation, then:

1. **Power bus bring-up** (`handle_power_bus`). After a real power-up or an MCLR reset the bus is switched on with a
   pulsed sequence (the battery packs pre-charge the bus); the timing depends on the detected battery. After a
   software, watchdog or trap reset (since 2.0.6) the bus is switched on directly, about 0.25 s after the reset.
2. **Fan start-up** (`FANCtrlIni`): a short full-speed burst, then the fan controller's automatic temperature profile
   (50 % at 40 °C, 100 % at 50 °C). 2.0.9 (draft) waits up to 1 s for the fan controller, checks every write and runs
   a burst of about 4.9 s instead of 2.4 s, so a start takes about 2.5 s longer; see
   [fan-and-i2c2.md](fan-and-i2c2.md#fan-start-up).
3. **Flipper offset** read from data EEPROM, **parameter table** loaded (`fwp_load`), controller initialised.
4. **Main loop.** On its first pass register 154 becomes 0x00FF (ready).

A cold start of 2.0.6 and later takes about 17 s to ready in simulation (with an unrecognised battery name, the
longest bus bring-up); a warm reset about 2.4 s. From 2.0.9 (draft) register 109 records which bring-up a start took
and whether the battery name read worked (registers 111–129 hold the bytes read).

## The init gate (2.0.6)

Register 154 reports the boot stage: 1 start, 2 motor init done, 3 bus up, 4 fan done, 5 parameters loaded,
**0x00FF ready**. Until it is ready, every register except 40, 72–92, 100 and 154 answers 0x8000, so a host cannot
mistake values from before the parameter load for data. A driver should poll register 154 after any reset (or treat
0x8000 from registers 104/132/160+ as "booting").

A reset by cmd 230 is executed by the main loop between passes (since 2.0.5), so it can never cut a parameter save or
a data-EEPROM pack. If it arrives during start-up it takes effect once start-up has finished.

## Reset diagnostics (2.0.5)

- Register 148: the reset cause (RCON) latched at boot, before the power-bus code clears it.
- Register 150: abnormal resets (watchdog, trap, illegal opcode, configuration mismatch) since the last power-up,
  MCLR or brown-out.
- Register 152: the last trap (1 oscillator, 2 address, 3 stack, 4 math).

## The "parameters read 0 after a reset" investigation (2.0.4 → 2.0.6)

On 2.0.4 a test robot read all parameters as 0, with register 104 = 0, for a while after a reset. The findings:

- **The stored table was intact.** The same robot loaded it correctly on the next boot, and the exact data-EEPROM
  image loaded correctly when the real 2.0.4 image ran in the simulator.
- **"All zero, status 0" can only exist before the parameter load.** `fwp_load()` writes the defaults into RAM before
  its first read and always sets a status bit, so that state is the zeroed RAM of C start-up. The board was still
  starting up (or restarting).
- **Why start-up was so long.** The power-on bit in RCON was never cleared, so every boot took the slow pulsed bus
  bring-up; with an unrecognised battery name that is its longest variant; then an 8 s full-speed fan burst. In total
  about 25 s from the first reply to a running loop, measured on the robot with 2.0.5.
- **Watchdog.** The watchdog (about 0.5 s) was cleared only between the long busy-waits of start-up. Interrupt load
  from a host polling at full rate stretches each busy-wait, so a watchdog reset during start-up was possible. This was
  not confirmed on hardware, but the fix is cheap.

Fixes:

| Build | Change |
|---|---|
| 2.0.5 | Watchdog cleared inside `block_ms()` and between the start-up steps; reset diagnostics; checked parameter load (retry, double read, DEE error flags, EE_FAIL) and a runtime guard; three fixes in the Microchip DEE emulation (pack a full page at init, pack and retry a write to a full page, erase the pack target first); cmd 230 executed by the main loop |
| 2.0.6 | RCON latched and cleared at boot (warm resets take the fast branch); fan burst 8 s → 1.6 s (2.4 s from 2.0.7); init gate (register 154) |

Simulated with the real image: warm reset 8.9 s → 2.4 s to the main loop, cold start with an unrecognised battery
23 s → 16.6 s.

Host tests (`test_boot.c`, `test_dee.c`): every reset cause with and without a stored table, 20 000 random
data-EEPROM images (never status 0, never a value out of range), and the real DEE code on a flash model with 3524
power-cut points during saves and packs (0 bad tables; the original DEE code left 12 of them unwritable).
