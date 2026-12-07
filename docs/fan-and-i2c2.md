# Fan controller and the I2C2 bus

I2C2 connects the fan controller (MAX6615 at address 0x18, two temperature inputs) and battery A (Smart Battery
System at 0x0B). Battery B is on I2C3.

## What was wrong up to 2.0.6

Running the extracted 2.0.6 code on a bus model (`tools/hosttest/test_i2c2.c`, which still runs it for comparison)
showed that I2C2 never worked at run time:

- The "stop" step of the `I2C2Update()` state machine never advanced (its `StepNumber++` was commented out), so the
  machine re-issued STOP forever. Every 25 ms the main loop then re-initialised the bus, driving SDA and SCL low.
- The temperature read sent no register pointer, so register 20 always read 102 (the last value the start-up code had
  written) and register 22 always 255.
- Battery A was never addressed, so its state of charge (register 34) stayed 255.
- The fan write sat inside a commented-out block, so cmd 20 and the "fan on while driving" rule had no effect. Only
  the start-up burst worked, because `FANCtrlIni` writes with blocking calls before the main loop.
- The 1 kHz tick toggled RF5 (SCL2) with a read-modify-write of PORTF, which also rewrites the flipper brake/coast
  latches. Removed.

## The job engine (2.0.7, `src/i2c2_jobs.c`)

Five independent jobs run round-robin, one started every 25 ms: temperature 1, temperature 2, fan duty, battery A,
and a fan control write when one is due. Each is one bounded transaction (write: START, address, register, data, STOP;
read: write the register pointer, STOP, then START and read). `i2c2j_poll()` runs on every main-loop pass and never
blocks. Every wait has a 25 ms deadline; on expiry the job is abandoned, the bus is recovered (module off, up to
9 clock pulses with SDA released, STOP, module on; pins are only pulled low or released) and the job's timeout counter
counts. A NACK or a bus collision ends the job and counts as an error. Counters are in registers 201–213.

On a test robot, battery A, both temperatures and the fan duty read correctly over about 2300 transactions with no
timeout or error.

## Fan control

The fan controller's own automatic profile stays in charge: start-up programs 50 % at `FAN_T_START` (40 °C) rising to
100 % at `FAN_T_FULL` (50 °C), both inputs, the higher wins. Run-time writes can only **raise** the duty:

- **No floor:** the chip stays automatic and is only read; its mode is re-asserted every 2 s and after a bus recovery.
- **Floor F > 0:** the chip is switched to manual with duty `max(F, the chip's last automatic duty, the profile duty
  of both temperatures)`, 240 (full) when no temperature is known. The duty is recomputed every round and re-written at
  least every second, so the fan still follows the profile upwards.
- **Floor sources:** host cmd 20 with val 0–240 (held 10 s after the last such frame; 0 releases), and
  `FAN_MOTION_MIN` (default 120 = 50 %) while the tracks move and for 5 s after.
- **Release:** back to automatic; the chip's own rate limit brings the duty back to its profile.

Registers 215–221 show the duty, both temperatures and the fan state; registers 20/22 are the two temperatures.

The start-up burst is 2.4 s in 2.0.7 and 2.0.8 (about 4.9 s in 2.0.9, below).

## 2.0.9

### I2C2 robustness

- **More causes for a bus clear.** 2.0.8 cleared the bus only after a step timeout. 2.0.9 also clears it after 4
  failed transactions in a row (any job; any success resets the run, so an absent battery A alone never causes a
  clear) and after a collision at a START or repeated START.
- **START only with both lines high.** A line held low ends in the 25 ms step timeout and a clear; register 103 bit 10
  latches that a START was held off.
- **The clear** waits (bounded, about 2 ms) for SCL before each of its 9 clocks, so a slave that stretches the clock is
  not clocked over, and reports whether SDA or SCL was still low afterwards (register 103 bits 2/3).
- **Start-up waits are bounded** on I2C2 and I2C3: the bus is cleared first, every wait has a limit, and no unbounded
  library call is left on a start-up path. A bus held low at start-up could otherwise hang the boot until a watchdog
  reset.
- **SMBus input levels** on I2C2 and I2C3. The bus clock stays at about 61 kHz.
- **Battery A** is read with a repeated START, as the SMBus Read Word protocol and the battery B read do. After 8
  failures in a row the engine switches to STOP + START (the 2.0.7 method) and back the same way, so whichever the
  gauge accepts wins (register 103 bit 8 and bits 11–14).
- **Fan controller lost:** register 103 bit 9 after 5 s without a successful fan-controller transaction. The chip keeps
  its own automatic profile without the bus, unless a floor had put it in manual mode.
- **Totals:** bus clears (101), errors (105) and timeouts (107), 15 bit, next to the per-job counts of 205–213.

### Battery name at start-up

After a power-on the board reads each pack's SBS DeviceName to pick the power-bus bring-up (a pulsed bring-up that
limits the inrush; its length depends on the pack type). 2.0.9 reads it with bounded transactions, clears a bus
whose read failed before the next round, and records the result: register 109 (path taken, which bus matched, rounds,
last status per bus) and registers 111–129 (the bytes read). A long first start with a recognised pack is the
deliberate pulsed bring-up; with an unrecognised pack it is the longer hybrid one. The record tells them apart.

### Fan start-up

- **Set-up.** The bus is cleared, the board waits up to 1 s for the fan controller to answer (polling every 20 ms),
  resets it, then writes manual mode and full duty. Every write is acknowledged, read back and retried up to 5 times
  with a bus clear between tries. After the burst the automatic profile of 2.0.8 is written and read back the same
  way. Register 255 records each step, the retries and the wait.
- **Burst** about 4.9 s (2.4 s in 2.0.8). If the chip never answers, the board does not wait for the burst; the job
  engine re-asserts the automatic mode at run time.
- **Why:** after a battery plug-in the burst was not heard, after a reset it was. 2.0.8 wrote the chip 20 ms after the
  power bus came on, without checking the acknowledgement.
- **Late burst.** On some robots the fan's 12 V supply is made on another board and comes up well after the power
  board starts, so the burst above can be silent at a cold start. After a power-on or brown-out start only, the main
  loop raises the fan floor to full duty from 12 s to 18 s after its first pass. It uses the normal floor path (the
  maximum with a host floor and the profile), never blocks start-up, and the chip returns to automatic afterwards.
  Register 255 bit 11 shows that it ran.

### Fan tach

The fan controller's tach register is read in the fan-duty slot of the job engine (duty and tach alternate, each about
every 0.25 s). The value is the count of a 1.95 kHz clock between tach pulses: higher is slower, 0xFF stopped, 0x00 not
measuring. Register 159:

- **rotation seen** once a valid value (1–0xF0) has been read;
- **not spinning** when, after rotation was seen once, the duty is at least 50 % and the tach reads 0xFF for 10 s.
  This alarm (bit 13) is off in the release build: on a test robot the tach read 0xFF and then a constant value while
  the fan was heard following the duty, so the reading does not tell a turning fan from a stopped one there. A build
  with `-DBH_FAN_STALL_ALARM=1` raises it; the raw tach and the other bits are always reported;
- **unavailable** when the tach reads 0xFF for 3 s at a duty of at least 50 % and rotation was never seen. A fan
  without a tach signal and a dead fan look the same, so no alarm is raised; a valid reading re-arms the monitor.

The start-up burst is never extended on the tach: it runs for about 4.9 s whatever the tach reads. The tach is
watched during the burst for information only (register 255 bit 7, register 159 bits 8–11). Development images
extended the burst by up to about 9.8 s while the tach read stopped; a tach that alternates between stopped and a
valid value then always cost the full extension.

### Motion floor only when warm

The 2.0.7 motion floor (`FAN_MOTION_MIN`, 50 %) ran the fan whenever the tracks moved, although the chip's own profile
starts at 40 °C and a robot driving at room temperature settled below that. In 2.0.9 it applies from
`FAN_T_START` − 5 °C (35 °C with the default) on the hotter valid input, is held off again 2 °C below that, and always
applies when no temperature is valid. Register 221 bit 6 = floor applied, bit 7 = tracks moving but floor held off.
The host floor (cmd 20) is not gated.
