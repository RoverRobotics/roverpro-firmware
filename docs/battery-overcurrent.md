# Battery overcurrent

## The trip (unchanged since 1.0.x)

The board measures the current of each battery pack (registers 42/44, about 34 ADC counts per amp according to the
code comments). The 1 kHz battery check compares each pack's 4-sample mean with `BAT_OC_TRIP` (default 512 counts).
The board switches the H-bridges off when a counter passes 10, i.e. at the 11th counted millisecond. They are released
100 ms after the current falls. The trip level can only be lowered (`BAT_OC_TRIP`, range 200–512).

The counter is **not** "10 consecutive milliseconds", as earlier versions of this page said. In every build:

- it counts +1 in every millisecond in which a pack is at or over the level;
- it resets to 0 only in a millisecond in which both packs are under the level and one of them is at or below 2/3 of
  it (341 counts for 512);
- otherwise it holds.

So during a hard spin, while both packs stay above 2/3 of the level, separate short spikes over the level add up until
the 11th trips. The rule is kept as it is: a consecutive rule would trip later and loosen the protection. From 2.0.9
(draft) register 145 shows the count (hi = now, lo = highest since the last read).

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

## 2.0.9 (draft)

### Battery soft limit

`CL_FLAGS` bit 5 (off by default) folds the drive effort cap down while a pack is at or above `BAT_ILIM_PCT` % of
`BAT_OC_TRIP` (default 80 % of 512 = 410 counts), so a sustained hard spin is held below the trip instead of tripping.
It only lowers the effort; the trip, `BAT_OC_TRIP` and the back-off are unchanged, and a sudden spike within the
trip's few milliseconds can still trip. Details in [effort-limits.md](effort-limits.md).

### Test hook (cmds 236 / 235)

No jack test reaches the trip level, so the back-off and latch could only be tested in the model. 2.0.9 adds a hook
that triggers a real trip on request:

1. **Unlock:** 3 identical consecutive frames `cmd 236, val 0x3C` with `L = R = F = 125`. The hook stays unlocked for
   60 s, in RAM only (a reset locks it).
2. **Inject:** 3 identical consecutive frames `cmd 235, val 0xC3` while unlocked. The motor bytes may be anything, so
   the trip can happen while driving. The next 1 kHz battery check then trips through the normal path: the bridges go
   off, the trip is logged (registers 223–237), and the 100 ms recovery and the back-off and latch run exactly as
   after a real trip.

Each injection needs a different frame before the next one. A pending injection is dropped when the unlock expires.
An injected trip shows in register 223 with neither pack bit (8/9) set, because the currents were under the level.
Register 147 shows the hook state. A driver never sends these commands in normal operation.
