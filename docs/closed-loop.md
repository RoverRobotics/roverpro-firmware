# Closed-loop speed control

Firmware closed loop is entered with cmd 240 / val 1 (armed: 3 identical frames, motors neutral) and left with
val 0. Register 50 shows the request, register 110 the actual mode. The flipper always stays open loop.

## Speed measurement

Each drive motor gives a tach signal and a direction signal (DIRO) to the input-capture modules
(`closed_loop_control/core/InputCapture.c`). Timer5 counts in 16 µs ticks; every edge is captured (rising and
falling), and

```
ERPM = 1 250 000 / period            (period in 16 µs ticks between two edges)
1 m/s of track speed = 14 085 ERPM
```

- **Stale timeout** (`TACH_STALE_MS`, 250 ms): with no edge for that long the period is cleared. 2.0.2 held the last
  speed for about 5 s after a stop.
- **Direction filter:** when DIRO changes, the ISR reports no speed for the next 5 edges. A stalled motor can make the
  tach and DIRO lines oscillate, and this keeps such bursts from reading as a high speed.
- **Edge ring (2.0.8):** every accepted edge time goes into an 8-entry ring used by the estimate below.

### Multi-edge estimate (2.0.8, `sc_est`)

A single period is noisy at low speed (rise/fall asymmetry, edge jitter). The estimate averages up to `EST_EDGES`
intervals that end at the newest edge and span at most `EST_WIN_MS`:

- one interval while the ring holds exactly 2 edges, otherwise an even number of intervals (whole tach cycles, which
  cancels rise/fall asymmetry), at most `EST_EDGES`;
- fewer than 2 edges in the ring gives no reading;
- once no edge has arrived for `EST_DECAY`/100 mean periods, the reading decays as 1/(time since the last edge), so a
  stopping track reads its speed falling instead of holding the last value;
- integer arithmetic: one 32/16 hardware divide per side and sample.

`EST_EDGES = 0` selects the 2.0.7 single-period estimate.

## Controller (`closed_loop_control/speed_ctrl.c`)

Per drive side, every 10 ms (polled 1 kHz tick):

```
sp    = slew(sp, command)          SP_ACCEL / SP_DECEL; a sign change passes through 0
e     = |sp| - sign(sp) * v_meas
FF    = kS(side, direction) + kV_side * |sp|  [+ KA * d|sp|/dt] [+ KV_HI above V_KNEE]
u     = FF + Kp * e + I             (I integrates Ki * e, with conditional integration)
u     = clamp(u, 1, cap)            cap = min(U_MAX, current-limit foldback); rise limited by U_SLEW
out   = sign(sp) * u
```

- **The output never drives against the setpoint and is never 0 while the setpoint is not 0.** On this H-bridge,
  0 means brake.
- **A zero command stops at once** (same sample), as in open loop. The comms watchdog stops at once too.
- **kS** is the break-away effort per side and direction (from a 1-byte step sweep on a jack); since 2.0.8 a lower
  running-friction kS (`KS_RUN_*`) is used once the track moves, optionally blended below `V_BREAK`.
- **Tach fault:** when the effort is at or above `TACH_FAULT_U` and no tach data arrives for `TACH_FAULT_MS`, the side
  runs on feedforward only (I = 0) and register 112 bit 0/1 is set. A broken sensor and a stalled track look the
  same; both end at feedforward effort, without wind-up.
- **Current limit** (`ILIM_L/R`, off by default): the effort cap falls while the motor current is above the limit.
- **CL_FLAGS** (2.0.8): bit 0 keeps integrating while the effort is held by the U_SLEW rise limit, unless
  feedforward + I alone already reach it (2.0.7 stopped integrating there, which biased the integrator); bit 1 uses no
  P while the tach has no reading yet, and no I until two edges are overdue, so a start from rest is not driven by a
  missing reading.
- **Battery overcurrent:** see [battery-overcurrent.md](battery-overcurrent.md).

Telemetry: registers 110–136 and 247 ([registers.md](registers.md)).

## History

### 2.0.3 → 2.0.4: controller v2

The original closed loop (cmd 240 in 2.0.2/2.0.3) could not be used:

- targets below 25 byte steps were zeroed, and a "turn hack" forced ±500 for turns in place;
- one feedforward for both sides, about 3x off the measured motor;
- the error used the previous sample; gains were compiled in; no telemetry.

2.0.4 replaced it with the controller above (without the 2.0.8 terms) and the parameter table.

### 2.0.7 → 2.0.8: precision

On a plant model fitted to step responses of a test robot on a jack, 2.0.7 had a steady-state error of 3.8 % mean
(up to 16 % at 2–2.5 m/s), against 1.3 % for 2.0.6. Causes: the U_SLEW limit with conditional integration biased the
integrator; the single-period estimate was noisy, so filtering it added lag; the linear feedforward under-drove at
high speed. With the multi-edge estimate, running friction, KA, slew-aware integration and KP 250 the model gives:

| | 2.0.7 | 2.0.8 |
|---|---|---|
| steady-state error at ≥ 0.1 m/s, mean / max | 3.8 % / 15.9 % | 1.0 % / 3.7 % |
| creep (0.04 m/s), max | 3.0 % | 2.9 % |
| overshoot, mean / max | 15.9 % / 101 % | 8.0 % / 25 % |
| time to 90 % at 0.5 m/s | 0.37 s | 0.34 s |
| steady state at 2–2.5 m/s, worst | −15.9 % | −3.7 % |

### 2.0.8-rc1 → rc2: start-up spikes

On the jack, rc1 read 6 000–39 000 ERPM for about 0.2 s when a side started in the direction opposite to its last
motion. Two defects were needed together:

1. **Capture ISR (since 2.0.3).** On a DIRO change the 5-edge filter ran without updating `last_value`, so the first
   accepted edge was measured from the last edge before the stop, modulo the 16-bit Timer5 (which wraps every
   1.05 s). After about 2 s of rest that interval came out small, i.e. a very high speed.
2. **Estimate with fewer than 2 ring edges** fell back to the capture period with no decay bound, so the bogus value
   was held until the 250 ms stale timeout.

rc2 updates `last_value` and restarts the ring on every filtered edge (the first accepted edge measures a real
interval; this also fixes registers 2/4 and the `EST_EDGES = 0` path), and takes readings only from ring edges, as
described above. `tools/hosttest/test_est_start.c` runs the real ISR and estimate at 1 µs edge timing; it fails on
rc1 and passes on rc2. On the jack rc2 showed no spikes.

## Known limitation (2.0.8)

Turning in place slowly on the ground (about 0.06 m/s per side) makes a track rock back and forth on the spot. The
direction filter then blanks the speed for 5 edges after every rock, so the reading drops to 0, the controller adds
effort and the turn runs fast or jerky. A side can also stick at the start of such a turn. Turns of 0.6 rad/s or more
are not affected. 2.0.9 addresses this with `CL_FLAGS` bits 2 and 3 (below).

## Low speed on the ground (2.0.9, `CL_FLAGS` bits 2 and 3)

Both bits are on by default in 2.0.9 (`CL_FLAGS` 15; for a table saved by 2.0.8 see
[parameters.md](parameters.md#cl_flags)). With them clear, 2.0.9 reads speed as 2.0.8, and the controller differs only
in that a positive integral unwinds while the output sits at its floor. The values below are compile-time constants.

### What happens on the ground

The motor driver gives a tach edge for every hall transition and a direction (DIRO) for that transition. A loaded
motor that turns slowly rocks in the gearbox backlash: it steps back one hall state and forward again, a fraction of a
millisecond apart, on top of its regular progress edges. To the 2.0.8 capture ISR each back step is a direction
change, and each one blanks the speed for 5 edges. On concrete at 0.06 m/s per side the side running loaded in
reverse read 0 most of the time while it moved; the controller pushed through the blanks and the track lurched or
stuck. On the jack the same side rocks rarely, which is why the jack tests of 2.0.8 did not show it.

### Bit 3: net-step rule, plausibility, start cap

- **Net steps (capture ISR).** An edge against the measured direction is a step back and gives no interval. The next
  edges in the measured direction first cancel those steps, also without an interval. Only an edge that is real
  progress gives an interval, measured from the last progress edge, so an interval that spans a rock counts one net
  step and the average speed stays right.
- **Reversal.** Believed after 2 net steps back when the setpoint asks for the new direction, 3 with no setpoint and 6
  when the setpoint still asks for the old one (the main loop tells the ISR which direction the setpoint wants). The
  ring then restarts, and the next 3 progress edges only set the reference: the first steps after a reversal take up
  the gearbox lash and run faster than the track. The first interval therefore comes from about the same edge as with
  the 2.0.8 filter.
- **Plausibility.** A reading above 3 × max(|setpoint|, |last accepted reading|) + 1500 ERPM (about 0.11 m/s) is
  replaced by the last accepted reading, for at most 4 samples in a row; then it is accepted (a real jump, for example
  a push by hand). Rejections are counted in register 247.
- **Start cap.** For a command from 0.04 m/s up to 0.3 m/s (563–4225 ERPM), after a start from 0 or a sign change, an
  OK reading in the commanded direction is limited to 1.4 × |setpoint| for the first 15 OK readings, then the limit
  grows by 0.05 × |setpoint| per reading and is gone from the 47th (3.0 ×). It caps and does not hold, so P still
  sees a side that is faster than the setpoint. It is not used below 0.04 m/s, where the first reading comes late and
  a cap would hide real start surges.
- **A side that only rocks reads 0.** Rock edges do not count as progress, so the stale timeout (250 ms) also runs on
  the time since the last progress edge; the next progress edge then only restarts the interval.
- Registers 249/251 count back steps (lo) and cancelled steps (hi) per side.

### Bit 2: stick-slip handling

- **Reading hold.** With no reading but an edge within 3 expected edge intervals (at least 30 ms), the last OK reading
  is used for up to 0.25 s, bounded by the 1/t decay. Registers 120/122 show the held value.
- **Stuck rule.** No reading and no edge in that window: the integral rises at 1500 duty/s from just below the learned
  break-away effort. When edges return, the break-away effort is learned (per direction, kept until power-off) and,
  for 15 samples, P and I may not take the effort below the learned running level.
- **Slow stall and creep.** With the rocking cancelled, a stopped side reads a small decaying speed instead of 0, and
  a creeping side a flat one, so the stuck rule alone would not fire. A reading below 50 % of the setpoint with no net
  rise of more than 5 % of the setpoint over 0.1 s (0.5 s before the side first reached 50 % in this command) is a
  stall. Then the integral rises at 1500 duty/s; it may pass the `U_SLEW` rise limit only below 250 duty and never
  exceeds `TACH_FAULT_U`. At the first rise of the reading it keeps half of what it added and pauses; a reading at
  50 % ends the stall, at 60 % it ends the kick even without a rise, and a side still below 50 % after 50 ms is
  kicked on. Only for setpoints up to 0.3 m/s whose slew has finished.
- **Very low setpoints.** Below 0.04 m/s (command and setpoint) both kicks rise at 1500 × |setpoint| / 563 duty/s and a
  slow-stall kick that ends sets no floor, so P can cut the surge after a break-away at once. At these speeds a
  loaded track on concrete has no stable running point (its friction falls faster with speed than the speed term
  rises), so it still stick-slips, with smaller lurches.
- **Tach-fault guard.** Counts only a real absence of edges at an effort at or above `TACH_FAULT_U`, and releases a
  latched side up to 3 times (each after 1 s without edges, integral reset) before it stays on feedforward only. An OK
  reading ends the episode.
- Kicks are counted in register 253.

### Held and blocked tracks, releases (bit 2)

- **A stuck or blocked track keeps being pushed.** No rule gives up to feedforward only because a track does not
  travel; the only path to feedforward only is the tach-fault guard above, which needs a real absence of edges at
  `TACH_FAULT_U` or more (a dead sensor looks like that). While a kick runs, feedforward + integral stays at or below
  `TACH_FAULT_U`, so that is what a held track is pushed with (P on top); a load that needs more needs the parameter
  raised.
- **No-progress report (register 161).** The firmware counts a net hall position per side (a rocking rotor nets 0).
  An effort at or above max(150, feedforward + the learned running level + 75) for 0.5 s while the position has not
  advanced 4 steps (about 6 mm of track) in the commanded direction sets a flag and counts an episode. Telemetry
  only: it never changes the effort.
- **Overspeed rule after a kick.** For 0.5 s after a slow-stall kick (0.04 m/s and above), a reading above
  o1 = min(3 × |setpoint|, |setpoint| + 0.2 m/s) on 2 samples in a row drops the integral to its value before the kick
  and caps the effort at feedforward + that value; above o2 = min(4 × |setpoint|, |setpoint| + 0.3 m/s) the cap is
  feedforward. Below 0.04 m/s the same rule uses 6 × and 8 × the setpoint. It acts only on a track that already moves
  well above the setpoint, which is what a released track does.
- **Release after a push without progress.** After 0.2 s at the report level without progress, the same rule is armed
  for 0.5 s, from o2 only, back to the integral at the last progress. With `CL_FLAGS` bit 2 only.
- **Start phase.** From the start of a command (or a reversal) until 1 s after its first progress, and then until the
  side runs steadily (0.3 s within 25 % of the setpoint) or has pushed 0.4 s at the report level without progress, the
  two rules above do not act (0.04 m/s and above): a heavy track that breaks away from rest surges, and cutting that
  surge made it stall again in the model. A push from the start of the command that holds the kick at its bound
  (feedforward + integral at `TACH_FAULT_U`, or at `U_MAX` / the current limit if lower) for 70 ms counts as a held track, and the rules stay on.
- **Kick ceiling below 0.04 m/s.** While edges still arrive, what a kick adds stops at 250 duty, or at the learned
  break-away + 150 if lower. Above 0.04 m/s there is no ceiling besides `TACH_FAULT_U` (with one, heavy rocking
  break-aways stopped 2–3 × longer in the model).
- During a kick and for 0.5 s after it, the plausibility hold does not act, and a reading above max(o1, 1.9 ×
  |setpoint|) passes the start cap, so P and the overspeed rule see a release. A held reading counts as progress only
  when the net position has advanced; a back step alone no longer ends a kick. A slow-stall kick ends when the command
  leaves the 0.3 m/s band.
- In the model, a track held by hand or blocked for 1–5 s and then let go runs above 1.2 × the setpoint for about
  0.2 s (peak up to about 7 ×); without these rules it ran there for 2–3 s (peak up to about 22 ×). A hand that holds a
  track from the start of a command and lets go can still give a longer surge (up to about 3 s), as without the rules.

### Model and robot results

On a ground model with backlash, rocking and stick-slip fitted to test-robot data, bits 2 and 3 took the false zero
readings at 0.06–0.2 m/s from 12–54 % to 0 and the mean true speed at 0.06 m/s from 1.37 × to 1.0 × the setpoint;
stalls at 0.06–0.1 m/s fell from up to about 2 s to under 0.45 s. Development images of 2.0.9 were run on a test robot
on the jack and on concrete.

### Known limitations (2.0.9)

- After a real stall at 0.04–0.1 m/s the break-away still reads about 1.8 × the setpoint for about 0.3 s. It is the
  friction drop at break-away; every variant that bled the kick off faster made the track stall again in the model.
- Below 0.04 m/s per side a loaded track keeps stick-slipping (see above).
- The rocking and the gearbox lash are inferred from the edge pattern, the speed readings and the robot's yaw rate;
  the telemetry rate is too low to show single edges. Registers 151/153 (tach interval probe) show the last edge
  intervals for a closer look.
