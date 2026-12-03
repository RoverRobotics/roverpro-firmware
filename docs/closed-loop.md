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
are not affected. This is being addressed in the next build.
