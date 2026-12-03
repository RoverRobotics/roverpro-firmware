# Battery overcurrent

## The trip (unchanged since 1.0.x)

The board measures the current of each battery pack (registers 42/44, about 34 ADC counts per amp according to the
code comments). When a pack is at or above `BAT_OC_TRIP` (default 512 counts) for more than 10 consecutive
milliseconds, the board switches the H-bridges off. They are released 100 ms after the current falls. The trip level
can only be lowered (`BAT_OC_TRIP`, range 200–512).

## What went wrong before 2.0.7

After each trip, the 2.0.6 closed loop came back with full effort at once: the controller was reset to setpoint 0 and
then stepped straight to the commanded speed, because the setpoint slews defaulted to off. The trip then repeated
every ~0.13 s until the battery pack's own protection cut the power. The host model reproduces this: 2.0.6 settings
with the trip lowered to 250 give 25 trips in 3 s.

## Back-off and latch (2.0.7)

In closed loop, after a trip clears:

1. **Hold-off:** the controllers stay reset (integrator and effort 0) for `OC_HOLDOFF_MS` (500 ms).
2. **Ramp-back:** the setpoint ramps from 0 at `SP_ACCEL`, and the effort rises at most at `OC_RAMP` (330 duty/s,
   never above `U_SLEW`).
3. **Latch:** `OC_LATCH_N` trips (3) within `OC_WINDOW_MS` (10 s) hold the effort at 0 and set register 112 bit 14
   until both drive commands are 0.

Also in 2.0.7, the setpoint slews are on by default (`SP_ACCEL` 20 000, `SP_DECEL` 28 000 ERPM/s; a zero command still
stops at once) and the effort may rise at most at `U_SLEW` (660 duty/s) above kS. The `SP_ACCEL` default matches the
open-loop ramp: the open-loop ramp runs about 86 duty ahead of the motor's back-EMF, and a closed loop does the same at
about 19 800 ERPM/s.

Open loop keeps its behaviour: its ramp already restarts from 0 after a trip.

Model results (`tools/hosttest/test_ctrl.c`): with the 2.0.7 defaults, no trip at level 250 or 512; with the back-off
alone, one trip and then the setpoint is reached without another; with the ramp-back made ineffective, exactly 3 trips
and then the latch. On a test robot on a jack no test reached even the lowest trip level, so the back-off and latch
have so far been exercised in the model only.

## Logging (2.0.7)

Registers 223–243 record the trips: count since boot, time since the last trip, which pack was over the level, the
drive mode, the pack currents and the drive efforts at the trip, the back-off state, and the peak pack currents since
the last read (reading clears them, so a host polls at a fixed rate and keeps the maximum). See
[registers.md](registers.md#i2c2-fan-and-battery-overcurrent-since-207).
