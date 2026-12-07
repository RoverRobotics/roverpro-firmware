# How 2.0.9 was developed

This page tells the engineering history of power-board firmware 2.0.9, stage by stage: the problem each stage
addressed, what was changed, how it was checked and what was measured. What 2.0.9 does is described in
[closed-loop.md](closed-loop.md), [parameters.md](parameters.md#cl_flags), [fan-and-i2c2.md](fan-and-i2c2.md),
[effort-limits.md](effort-limits.md) and the [CHANGELOG](../CHANGELOG.md); how it compares with 2.0.0 is in
[compare-2.0.0-to-2.0.9.md](compare-2.0.0-to-2.0.9.md).

Development images were built with the same reproducible build as the releases. They all reported BuildNO 20009,
with other source hashes than the release. They are kept as history, not for use, in
[release/dev-2.0.9](../release/dev-2.0.9/README.md) as `dev.1` to `dev.14`, with their checksums and known problems;
they cannot be rebuilt from this repository (their development sources differ from every commit here). All robot tests were on one Rover Pro test
robot with 10" wheels, on a jack stand, on concrete and on a rubber mat.

Speeds are per side unless stated: an in-place turn at 0.2 rad/s asks each side for 0.06 m/s, at 0.1 rad/s for
0.02 m/s (the setpoint resolution is 0.02 m/s per side). "Flags" means the `CL_FLAGS` parameter: 3 is the 2.0.8
controller, 15 adds the 2.0.9 low-speed handling (bits 2 and 3) and is the 2.0.9 default.

## Methods used throughout

- **Ground and jack telemetry.** The ROS 2 driver logged the board's speed readings, efforts and fault bits at about
  5–20 Hz (later at 50 Hz with motor currents), with the robot's IMU yaw rate as an independent check of what the
  tracks really did.
- **Host models.** The firmware's own C code (capture interrupt routine, speed estimate, plausibility rules and
  controller) compiled with gcc and run against plant models fitted to the robot data: Stribeck friction with a
  random break-away, gear backlash with rocking, gear lash at reversals, creep, hand holds, rigid blocks, heavy
  payload starts. A model result was trusted only where it reproduced a robot failure first.
- **Reference builds.** Earlier stages were kept as reference builds in the test suite, so every later stage was
  judged row by row against the best stage proven on the robot ("never worse than the best proven build").
  Bit-for-bit equivalence checks proved that groups of cases a change was not meant to touch did not change.
- **Independent reviews.** Each larger stage was reviewed by reviewers who had not written it, with their own test
  harnesses, sanitizer runs and fuzzers.
- **Robot order.** Jack first, then the ground; every candidate was flashed with the previous image at hand to
  roll back.

## Stage 0: the starting point

Image: 2.0.8-rc2 (release, [notes](../release/notes/v2.0.8-rc2.md)).

2.0.8-rc2 was the best build. Its open item was a field report: during slow in-place turns the speed reading of one
side dropped to zero again and again, with spikes in between, and the turn ran jerky. On concrete at 0.2 rad/s
(0.06 m/s per side) the side running loaded in **reverse** showed:

| Setting | Readings at 0 on the loaded reverse side |
|---|---|
| 2.0.8, `TACH_FAULT_U` 150 | 45 % and 83 % in two runs; in one run the side latched feedforward-only after 6.9 s and stood still for the rest of the run |
| `TACH_FAULT_U` 400 | 37–58 % |
| 400, speeds 0.10 / 0.14 / 0.20 m/s | 38 / 20 / 7 % |

The other three side/direction combinations were smooth at every speed (standard deviation ≤ 0.010 m/s, never 0).
The key trace: at a 0.2 m/s setpoint the reading went −0.192 → 0 → −0.197 → 0 → −0.199 m/s, each zero lasting
0.15–0.45 s, while the effort barely moved. A loaded track cannot stop dead and restart within 0.15 s at constant
effort, so **these zeros were blanks in the measurement, not stops.** The only blank that fitted was the capture
routine's direction filter: every change of the motor driver's direction signal blanked the speed for 5 edges.
Pushed through the blanks, the true speed overshot. Real stiction was there too (break-away at 133–170 duty against
a running level of about 97 duty), but a friction model alone did not reproduce the logs; the blanks did.

## Stage 1: first measurements and first fixes

Images: [dev.1](../release/dev-2.0.9/firmware-20009-dev.1.manifest.txt) (first image, not run on the robot), [dev.2](../release/dev-2.0.9/firmware-20009-dev.2.manifest.txt) (the robot results below). Known problem of both: the one-edge rule, fixed in dev.4.

**Changes.** A stick-slip handling switch (`CL_FLAGS` bit 2): hold the last good reading through a short blank,
give a stuck side a bounded break-away kick, learn the break-away effort, and let the tach-fault guard count only a
real absence of edges, with 3 retries. A direction-glitch switch (bit 3): forgive a direction change that lasts one
edge. `TACH_FAULT_U` default 150 → 400 (at 150 a side that needed about 170 duty to break free latched
feedforward-only). A rewritten fan start-up (below). New counters for direction changes and kicks (registers
249–253), so the robot could confirm the cause.

**Robot result (concrete, 0.2 rad/s).** The counters confirmed the mechanism: the loaded reverse side logged 215
direction changes in a run against 23 on the other side (8 each on the jack). But the one-edge rule failed:

| Flags | Zeros on the loaded side | Reading peaks | IMU yaw (target about 0.21 rad/s) |
|---|---|---|---|
| 3 (2.0.8 filter) | 54–65 % | −0.16 m/s | 0.30–0.31 (over-driven) |
| 11 (one-edge rule) | 30–36 % | **−3.0 m/s** | 0.17–0.20 |
| 15 (rule + stick handling) | 2–8 % | **−3.5 m/s** | 0.13–0.18 (under-driven) |

**Diagnosis.** The direction signal comes from the motor driver, which decodes it from the hall sensors; the board
only sees the tach and the direction. A direction flip for one edge is therefore the **rotor stepping back one hall
state and forward again** in the gearbox backlash of a loaded, slowly turning motor, a fraction of a millisecond
apart, on top of the regular progress edges. Accepting both edges of such a pair as normal edges produced
sub-millisecond intervals, read as about 3 m/s; the controller then backed off. The first host model had flipped
the direction on regular edges, which is why the rule had passed on the laptop: the model was re-fitted to the
rocking pattern.

## Stage 2: protection and housekeeping (in parallel)

Images: [dev.1](../release/dev-2.0.9/firmware-20009-dev.1.manifest.txt) (first build of these items), [dev.2](../release/dev-2.0.9/firmware-20009-dev.2.manifest.txt) (low-voltage derate, fan tach), [dev.3](../release/dev-2.0.9/firmware-20009-dev.3.manifest.txt) (tach unavailable), [dev.5](../release/dev-2.0.9/firmware-20009-dev.5.manifest.txt) (second, time-based fan burst), [dev.10](../release/dev-2.0.9/firmware-20009-dev.10.manifest.txt) (fan alarm off).

Alongside the control work, the parts of 2.0.9 that do not touch the speed reading were built and tested on the
host models:

- **Fan start-up.** After a battery plug-in the start-up fan burst was not heard; after a reset it was. The fan
  controller is now set up with bounded, acknowledged writes that are read back and retried, after waiting up to
  1 s for the chip to answer; the burst was lengthened to about 4.9 s. Some robots bring up the fan's 12 V supply
  well after the board, so a second, time-based burst runs 12–18 s after a power-on start.
- **Fan tach.** The fan controller's tach is read at run time (register 159). On the test robot it alternated
  between "stalled" and valid values while the fan turned, so the "not spinning" alarm and a tach-based extension
  of the burst were both removed from the release behaviour; the raw value stays in the register.
- **I2C2 robustness**, a bounded and recorded battery name read at start-up, SMBus input levels and a repeated START
  for battery A.
- **Effort caps**, all off by default: thermal derate, battery soft limit, low-voltage derate. Their thresholds are
  placeholders until component and pack ratings are confirmed.
- **Battery over-current test hook**, so the back-off and latch of 2.0.7 could finally be exercised on real
  hardware (no jack test reaches the trip level).
- **Flipper reversal** in open loop goes to duty 0 first, so it no longer keeps pushing the old way for about 2 s.
- Voltage-compensated feedforward and a true 100 Hz loop on Timer4, both off.
- The image outgrew the small code model's call range; the files whose calls went out of range are compiled with
  `-mlarge-code` (listed in the trunk's `large_code.txt`). The link fails loudly, never silently.

## Stage 3: the net-step rule

Images: [dev.4](../release/dev-2.0.9/firmware-20009-dev.4.manifest.txt); [dev.5](../release/dev-2.0.9/firmware-20009-dev.5.manifest.txt) has the same control code (plus the late fan burst of stage 2) and gave the robot result below.

**Change (bit 3).** An edge against the measured direction is a step back and gives no interval; the following
edges in the travel direction first cancel those steps; only real progress gives an interval, measured from the
last progress edge. A reversal is believed after 2 net steps when the command asks for it, 3 with no command and 6
against the command. A plausibility hold keeps a reading far above the setpoint and the last reading out for at most
40 ms.

**Model (loaded reverse side, re-fitted rocking plant).**

| Rules | Zeros at 0.06 / 0.10 / 0.14 / 0.20 m/s | Highest reading | True mean speed at 0.06 m/s |
|---|---|---|---|
| 2.0.8 (flags 3) | 54 / 28 / 20 / 12 % | – | 1.37 × the setpoint (robot yaw about 1.4 ×) |
| one-edge rule (stage 1) | 28 % at 0.06 | 21.7 × | 0.71 × (under-driven) |
| net-step rule | 0 / 0 / 0 / 0 % | ≤ 1.47 × | 0.99–1.00 × |

**Robot result.** The zeros were gone, and the next problem showed: the loaded side stuck at the start of a turn,
and once halfway through, for up to about 2 s, while its reading sat at 2–16 mm/s. The kick never fired (kick counter 0
all day). With the rocking cancelled, every rock edge kept the reading alive as a slowly decaying value, so the
"no reading" condition of the stuck rule never came true, and only the slow integral (about 40 duty/s) raised the
effort until the track broke free at 117–226 duty.

## Stage 4: the slow stall

Image: [dev.6](../release/dev-2.0.9/firmware-20009-dev.6.manifest.txt).

**Change (bit 2).** A reading in the commanded direction below a fraction of the setpoint that does not rise for
0.15 s is a stall: the integral rises at 1500 duty/s, may pass the effort rise limit only up to 250 duty, never
exceeds `TACH_FAULT_U`, and keeps half of what it added at the first progress. Variants that ended the kick later,
kept all of it or dropped all of it were tried in the model: they surged or re-stalled.

**Model.** Longest / mean stop at 0.06 m/s: 1.96 / 0.74 s with the 2.0.8 rules → 0.31 / 0.20 s; at 0.10 m/s the
longest stop fell from 0.82 s to 0.25 s. No false kicks in 144 normal starts. Replayed offline on the day's robot
logs, the rule fired on the loaded-reverse stalls only, never on the jack or the other sides.

**Robot result.** Stalls were caught, but late (a creep at 23–37 % of the setpoint does not decay), the break-away
read −169 mm/s with a yaw jump to 0.32 rad/s (target 0.2), and **the first reading of a turn** was sometimes
0.11–0.15 m/s against a 0.06 m/s setpoint: in 12 of 104 starts with the net-step rule, in none of 16 with the 2.0.8
filter.

## Stage 5: gear lash at reversals, creep stalls

Image: [dev.7](../release/dev-2.0.9/firmware-20009-dev.7.manifest.txt).

**Cause of the start reading.** After a reversal the rotor first turns through the gearbox lash, so its first hall
steps come faster than the track moves. The 2.0.8 filter happened to skip them (it blanked 5 edges); the net-step
rule measured from the 2nd edge.

**Changes.** After a believed reversal the next 3 progress edges only set the reference (about 70 ms at 0.06 m/s).
A stall is now a reading below 50 % of the setpoint with no net rise over 0.1 s, so a creep counts too.

**Model.** Start artefacts 28 of 32 → 0 of 32; creep stalls at 0.06 m/s 2.0 s → 0.28 s, at 0.10 m/s 1.38 s →
0.29 s. The surge after a break-away did not improve: it is the friction falling from static to kinetic at the
break-away, and every variant that cut it (keeping less of the kick, bleeding it off, lower kick rates, cutting at
1.15–1.5 × the setpoint) made the track stall again.

**Robot result.** At 0.2 rad/s every reading, starts included, stayed at or below 0.086 m/s and every stall was
≤ 0.25 s; at 0.4 and 0.7 rad/s peaks were ≤ 1.22 × with no kicks. At **0.1 rad/s (0.02 m/s per side)** it was worse
than without the kick: readings up to 13.6 × the setpoint and yaw peaks of 0.43–0.56 rad/s against a target of
about 0.07.

## Stage 6: very low setpoints

Image: [dev.8](../release/dev-2.0.9/firmware-20009-dev.8.manifest.txt) (its robot result opens stage 7).

**Finding.** At 0.02 m/s a loaded track on concrete has no stable running point: its friction falls with speed
faster than the speed term of the effort rises, so it either stops or runs at about twice the setpoint, with a
reading only every 70 ms. No controller can hold it smoothly; the kick made each slip larger than it needs to be.

**Change.** Below 0.04 m/s both kicks rise in proportion to the setpoint and no floor holds the effort after a kick,
so P can cut the surge at once. Everything at 0.04 m/s and above stayed bit-for-bit identical (16 equivalence
groups).

**Model.** Regular surges (95th percentile) 12–53 % smaller, the largest 19–34 % smaller; time stopped the same or
lower. It does not make 0.02 m/s smooth; it makes each slip smaller.

## Stage 7: the start-reading cap

Image: [dev.9](../release/dev-2.0.9/firmware-20009-dev.9.manifest.txt) (not run on the robot; the reference build for the later stages).

**Robot finding.** At 0.2 rad/s, 2 readings in 32 side-starts still exceeded 0.09 m/s: one start artefact
(−0.113 m/s while the track was slow; a lash longer than 3 edges) and one break-away surge (about 0.11 m/s for
about 0.3 s after a real stall).

**Change.** For commands of 0.04–0.3 m/s, after a start or a reversal, a reading in the commanded direction is
capped at 1.4 × the setpoint for the first 15 readings, then the cap widens and is gone after about 0.5 s. It caps
and does not hold, so the controller still sees a side that is faster than the setpoint. It is not used below
0.04 m/s, where it hid real surges in the model.

**Model.** With a lash of 3–7 edges, start artefacts 7 of 32 → 0; with 6–7 edges, 27–28 of 32 → 0; the time to 50 %
of the setpoint unchanged. Replayed on the robot logs, the cap would have removed every artefact seen so far and
touched real readings only at 1.4–1.5 × by ≤ 0.005 m/s. A bleed of the kept kick after a stall (for the
break-away surge) was tried and dropped: the peak did not fall and the track re-stalled. This stage became the
reference "best proven" build for everything that followed.

## Stage 8: independent reviews

Image: [dev.10](../release/dev-2.0.9/firmware-20009-dev.10.manifest.txt) (the fixes below). Known problem: its progress guard stopped loaded tracks, see stage 9.

Three review rounds looked at the whole 2.0.9 tree with their own harnesses: models of hand holds and blocked
tracks, a property fuzzer for the speed controller, a fuzzer for the serial parser, strict sanitizers and a
mechanical check of every reject path. They found:

| Finding | Evidence | Fix |
|---|---|---|
| **Release lunge.** A track held by hand while the kick pushed, then let go, ran away | Model: up to 16 × the setpoint, above 1.2 × for about 2.2 s, at 0.06 m/s | Overspeed rules after a kick (stage 9 keeps them) |
| **Blocked-track regression.** With `TACH_FAULT_U` 400 a blocked track was pushed at 400+ duty much longer than on 2.0.8 | Model: feedforward-only after 7.0 s at 425 duty instead of 2.1 s at 175 | First a progress guard; replaced in stage 9 |
| **Phantom reading.** A side that only rocks kept its last reading alive | Model: readings for more than 0.3 s after the last progress edge | Stale timeout also on the time since the last progress edge |
| **Serial reject paths.** Only a bad frame disarmed the 3-frame commands; a framing error, an overrun flush, an inter-byte timeout or a stray byte did not | Fuzzer, 660 s: 1094 armed commands fired across a reject, 3833 parameter writes completed across one | Every reject path disarms and cancels a parameter write; 0 in later fuzz runs |
| **USB OUT parser** walked past its buffers (USB is not used on the serial build) | Sanitizer abort in the host test | Bounded by the buffer and the received length |
| **Fan alarm** false on the test robot | Tach alternated while the fan turned | Alarm off, no tach-based burst extension |

## Stage 9: keep pushing

Image: [dev.11](../release/dev-2.0.9/firmware-20009-dev.11.manifest.txt).

The first fix for the blocked track latched feedforward-only when a track made no progress under high effort for
0.5 s. In the model that bounded the release peak to about 1.02 × the setpoint, but it also **stopped real loads**:
a payload start needing 260–300 duty at 0.06–0.10 m/s, or a heavy break-away at 0.3–0.5 m/s, travelled 0 % of the
commanded distance.

**Decision.** A stuck or blocked track keeps being pushed. Nothing gives up to feedforward-only because a track does
not travel. Blocked-track detection is a **report only** (register 161, per side: a flag and an episode counter).
The only path to feedforward-only is the tach-fault guard, which needs a real absence of tach edges at
`TACH_FAULT_U` or more, as a **dead sensor** gives: without it, a free track with a broken sensor would be driven to
full speed by the integral.

**Changes.** The kick ceiling applies only to what the kick adds, not to P or the normal integral; overspeed
thresholds gained an absolute form (setpoint + 0.2 / 0.3 m/s), and the same overspeed rule arms after a push
without progress. The bound on a release is now its **duration**, not its peak.

**Model.** Payload and heavy starts travel again (for example 1.04 × the commanded distance at 0.06 m/s against a
350-duty break-away); a blocked track is pushed at 400 duty plus P for as long as the command stays; a dead sensor
still falls back in about 1 s after 3 retries; releases after 1–5 s holds at 0.06 m/s peaked at 6.6–7.2 × but were
above 1.2 × for at most 0.24 s (16 × for 2.2–2.7 s before).

## Stage 10: no regression against the best proven build

Images: [dev.12](../release/dev-2.0.9/firmware-20009-dev.12.manifest.txt) (round-3 fixes), [dev.13](../release/dev-2.0.9/firmware-20009-dev.13.manifest.txt) (start phase), [dev.14](../release/dev-2.0.9/firmware-20009-dev.14.manifest.txt) (final development image).

Two more review rounds judged every change against the stage 7 build, row by row, with the tests made permanent in
`tools/hosttest`:

- **Heavy rocking stick-slip.** The kick ceiling made heavy break-aways stop 2–3 × longer than stage 7; it was
  removed at 0.04 m/s and above. A rule that armed without the stick-slip switch re-stalled heavy loads with flags
  3; it now needs bit 2, and flags 3 is bit-for-bit the stage 7 behaviour on those plants.
- **One artefact reading** could cut an accumulated push: an integral drop now needs 2 readings in a row.
- **A lost frame start (0xFD) without a UART error** skipped a frame silently, so an armed command could fire and a
  parameter write splice across it: any stray byte between frames now disarms (and is counted in register 96).
- **A reading could linger** after `CL_FLAGS` was changed from 11 to 3: the change now resets both sides.
- **Heavy-stiction starts from rest with rocking.** A start phase that classified a hold too early made heavy starts
  re-stall at 0.10–0.20 m/s (25–49 of 192 starts, where stage 7 had 0–20 of 768). The classification now needs the
  kick to sit at its bound for 7 samples, and the start phase ends only when the side runs steadily or has pushed
  0.4 s without progress. Result over 768 starts per row: 8 of 12 rows equal to or better than stage 7 on every
  metric, the other 4 within +2.2 % of the starts and +4 ms mean.
- **Holds while running** (after the start phase): release at most 7.18 × the setpoint, 0.16 s above 1.2 × for 1–5 s
  holds (stage 7: 16.12 × for 2.49 s); rigid blocks and rocking holds from the command start: 0 of 84 rows worse.

**What could not be fixed.** A hand that holds a track from the very start of a command and lets go: 60 of 123 model
rows were worse than stage 7 (peak up to 3.8 × stage 7's). During the start of a command the controller sees only
effort, edges, net travel and time, and those do not separate a hand's give from a heavy track's partial slip or
gear lash. Every discriminator tried (six families) made a proven start case worse, so the release keeps this
residual and the test suite pins it so that it cannot grow.

**Verification of the final development image.** 699 host checks passed, also under strict sanitizers
(address, undefined, float-cast-overflow, float-divide-by-zero, no recovery). The speed-controller property fuzzer
ran 4 × 960 s on the previous round (about 4 600 simulated hours, 1.6 billion controller samples) and 2 × 300 s on
the final code (about 580 simulated hours, 207 million samples): 0 violations. The serial-parser fuzzer ran
2 × 300 s (259 million iterations, 4.1 GB of input): 0 armed commands or parameter writes across a reject.

## Stage 11: robot tests of the final development image

Image: [dev.14](../release/dev-2.0.9/firmware-20009-dev.14.manifest.txt).

The final development image has the same control code as the release (the release differs only in the
`CL_FLAGS` default, the migration rule and rewritten comments).

### Jack

- Speed steps at 0.06 / 0.2 / 0.6 m/s in both directions: worst error 2.5 %, no fault bits.
- 0.04 m/s: median readings within 2 % of the setpoint, 0–1 zero readings in 75.
- Battery over-current test hook: unlock, injected trips, the back-off and the latch, and its release by a zero
  command worked as designed.
- **Hand holds and releases** (flags 15): release peaks 2.4–6.4 × the setpoint, and above 1.2 × for 3–4.8 s after
  every release, holds while running included. The model had predicted about 0.2 s; on the robot the integral
  drains more slowly. The motor current separated the two situations clearly: free running 17–20 counts, held
  60–226 counts, collapsing to about 20 at once when the hand lets go. A current-based release detector is planned
  for a later release; 2.0.9 does not have one.

### Concrete, in-place turns (flags 15)

| Turn | Readings (setpoint 0.06 m/s at 0.2 rad/s, 0.02 at 0.1, 0.12 at 0.4) | Zero readings | Kicks per run |
|---|---|---|---|
| 0.2 rad/s, many starts, run 1 | max 0.078 m/s steady (1.3 ×); one start sample at 0.109 | 0 | 6 left, 3 right |
| 0.2 rad/s, many starts, run 2 | max 0.068 m/s; no start sample above 0.09 | 0 | 5 left |
| 0.1 rad/s, two runs | max 0.049 and 0.095 m/s (stage 6: 0.193 and 0.085) | 5 % and 2 % | 15–18 left, 7–9 right |
| 0.4 rad/s | max 0.131 m/s (1.09 ×) | 0 | none |

No fault bits. Against the stage 0 baseline (45–83 % zeros, a side latched for the rest of the run) the loaded
reverse side now tracks its setpoint.

### Rubber mat (high grip, flags 15)

| Turn | Result |
|---|---|
| 0.2 rad/s, many starts, two runs | 0 % zeros; loaded side max 0.106 / 0.113 m/s (1.8–1.9 ×), above 0.09 m/s in 1.0–1.2 % of the samples; other side max 0.078 / 0.081 m/s |
| 0.1 rad/s | zeros 10–11 %; max 0.083 and 0.169 m/s (one break-away at 8.5 ×) |
| 0.4 rad/s | 1.2–1.3 ×, clean |

Kicks were higher than on concrete (about 22 / 16 per 0.2 rad/s run). A current-logged run at 0.1 rad/s counted 28
break-aways above 3 × the setpoint (up to 9.9 ×); unlike a hand release, the current at a break-away stays at the
running level or above, which is what a later current-based detector would use.

### Tape tests

Concrete, firmware closed loop, flags 15, distances measured with a tape:

| Test | Result |
|---|---|
| Straight 3 m at 0.2 / 0.5 m/s, both directions | odometry +0.3 % to +1.6 % long (about +1.2 % on average); at 1.0 m/s −0.6 %, at 1.5 m/s −2.1 % (wheel slip under harder acceleration and braking) |
| Straightness over about 2.7–3 m | sideways ≤ 2 cm at 0.2 m/s, 1.5–6 cm at 0.5 m/s, about 10–11 cm and 4–5° at 1.0–1.5 m/s |
| Stopping distance | from 0.5 m/s about 0.12 m (zero command); from 1.0 m/s about 0.26 m (zero command), 0.11–0.13 m (e-stop), about 0.6 m (driver command timeout of 0.3 s plus the ramp); from 1.5 m/s about 0.7 m (about 1.7 m/s²) |
| 360° in place at 0.5 rad/s | about 380° real including about 10° of stop ramp; odometry 370.5° |

No faults; every stop path (zero command, e-stop, command timeout) worked.

## Stage 12: the release image

Image: the 2.0.9 release ([notes](../release/notes/v2.0.9.md)), source hash `0abbf2e6`.

- `CL_FLAGS` default 3 → 15, and the migration rule for a 2.0.8 table (bits 2 and 3 on, stored bits kept), so a
  board upgraded with its parameters gets the same behaviour as a fresh one.
- Source comments that named internal material were rewritten before the release build; the release image was
  compared with the development image to show that the machine code is unchanged apart from the two items above.
  The release rebuilds byte for byte (`./build.sh check`, `./build.sh verify-all` 8 of 8).
- **Robot check of the release image:** identity (BuildNO 20009, source hash `0abbf2e6`, layout 0x0130, `CL_FLAGS`
  15), fan burst heard, a clean power-cycle start to ready in 13.4 s with no fault bits; 0.2 rad/s many-starts on
  concrete: max 0.068 / 0.072 m/s, no reading above 0.09 m/s, no zero readings; teleoperation with the ROS 2 driver in
  firmware closed loop.

## Known limitations of 2.0.9

- **Releases after a hand hold.** On the jack, releases peaked at 2.4–6.4 × the setpoint and stayed above 1.2 × for
  3–4.8 s. The hardest case, a track held from the very start of a command, cannot be told apart from a heavy start
  with the signals the controller has (stage 10).
- **Break-away surges on high-grip surfaces.** About 1.8 × the setpoint at 0.06 m/s on a rubber mat; single
  break-aways up to 8.5 × at 0.02 m/s. On concrete after a real stall at 0.04–0.1 m/s, about 1.8 × for about 0.3 s.
- **Very slow turns.** Below about 0.04 m/s per side a loaded track still stick-slips on concrete; smaller lurches
  than 2.0.8, not smooth.
- **Setpoint quantisation.** 0.02 m/s per side per byte step: a 0.1 rad/s in-place turn is sent as 0.02 m/s per side
  instead of 0.03.
- **Fan tach.** Not reliable on this hardware; the "not spinning" alarm is off.
- **Derates and soft current limit off by default.** Thermal derate, low-voltage derate and battery soft limit wait
  for component and pack ratings; their thresholds are placeholders.
- **Flipper reversal** is verified in host tests only; it has not yet been run on a robot with a flipper motor.
- The 1 ms software timers run about 10 % slow while both sides drive in closed loop, as in 2.0.8.
