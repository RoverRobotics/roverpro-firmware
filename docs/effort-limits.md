# Drive effort limits (2.0.9 draft)

2.0.9 (BuildNO 20009, unreleased) adds three caps on the drive effort. Each is switched by a `CL_FLAGS` bit and is
**off by default**; 2.0.8 and earlier have none of them. With a bit clear its cap is 1000 and nothing changes.

| `CL_FLAGS` bit | Cap | Input | Register |
|---|---|---|---|
| 4 (0x010) | thermal derate | hotter valid fan-controller temperature input | 133, 139 |
| 5 (0x020) | battery soft limit | highest battery-side current (pack A or B) | 141, 143 |
| 8 (0x100) | low-voltage derate | lower valid section voltage | 131 |

## How the caps are applied

Every 10 ms the board takes the minimum of `U_MAX` and the three caps:

- **closed loop:** as the controller's effort limit, so the integrator sees it (the saturation bits in register 112
  are set instead of the integral winding up);
- **every drive PWM write**, which covers open loop as well.

Both drive sides share one cap. **The flipper is not limited.** A cap never raises the effort.

## Thermal derate (bit 4)

- Input: the hotter valid input of the fan controller (registers 217/219). The effective temperature follows a rise
  at once and a fall only once it is 3 °C lower.
- Cap: 1000 below 60 °C, linear to 500 at 70 °C, 500 above. With no valid temperature for 10 s (fan controller or bus
  lost: no cooling control and no reading) the cap is at most 750.
- The cap moves at most 100 duty/s either way.
- **The thresholds are placeholders**, not derived from component ratings.

## Battery soft limit (bit 5)

- Input: the highest battery-side 4-sample mean of pack A or B since the last sample (the value the trip uses).
- Limit: `BAT_OC_TRIP` × `BAT_ILIM_PCT` / 100, 410 counts with the defaults (512 × 80 %). It follows a lowered trip
  level; there is no separate absolute limit.
- At or over the limit the cap starts from the present drive effort and folds 40 duty per sample, down to a floor of
  150 so the robot can still creep away. Below 90 % of the limit it rises 6 duty per sample (600 duty/s, slower than
  the open-loop ramp and `U_SLEW`); between 90 % and 100 % it holds.
- It holds a sustained near-limit current below the trip. It cannot stop a trip from a sudden spike within a few
  milliseconds. In open loop the ramp keeps rising under the cap, and after a release the PWM follows the cap's
  600 duty/s.
- `BAT_ILIM_PCT` is parameter id 47 (50–95 %, default 80), a protection setting.

## Low-voltage derate (bit 8)

- Input: the lower of the two section voltages (registers 24/26, about 17.1 mV per count). A reading outside
  500–1100 counts (about 8.5–18.8 V) counts as "section absent" and is ignored; with no valid section there is no cap.
- Filter: first order, about 1 s, so the sag of a current spike does not derate (a 0.3 s sag to 12 V on a 15.5 V
  pack does not). The effective voltage follows a fall at once and a rise only once it is about 0.3 V higher.
- Cap: 1000 above 773 counts (13.2 V per section, 3.3 V per cell), linear to 400 at 726 counts (12.4 V per section,
  3.1 V per cell), 400 below. It moves at most 100 duty/s.
- Register 112 bit 9 (low voltage) is also set while it limits. `LOWV_WARN` (id 20) is a separate warning level with
  no action.
- **The thresholds are placeholders** until the pack's discharge limits under load are confirmed. A pack with a high
  internal resistance may derate under a sustained heavy load at mid charge. Do not enable it by default.
