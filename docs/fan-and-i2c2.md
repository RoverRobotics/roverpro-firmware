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

The start-up burst is 2.4 s in 2.0.7 and later.
