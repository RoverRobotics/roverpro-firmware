# Upgrading to 2.0.9 from 1.0.9 or 2.0.0

For Rover Pro robots running one of the original public releases, **v1.0.9** or **v2.0.0**, that are moving to
2.0.9 (BuildNO 20009).

> [!NOTE]
> This guide is based on the firmware sources and the release images; not yet confirmed on a robot. The steps
> marked *not verified* are the least certain.

**In short:** a normal PICkit flash erases the flipper angle offset. Note the flipper's reference pose before
flashing, flash 2.0.9, then calibrate the flipper again. Nothing else has to be carried over.

## 1. Which build do you have?

Both old releases report **BuildNO 10009** (register 40), so the BuildNO does not tell them apart. Register 88 does,
read with the robot stationary: **211 = 2.0.0**, **65534 = 1.0.9**. With the ROS 2 driver for 2.0.9, the
`rover_pro: firmware` status in `/diagnostics` shows `10009 (1.0.9 family)` or `10009 (2.0.0 family, …)`.

## 2. What the old builds store

1.0.9 and 2.0.0 store **one thing only: the flipper angle offset** (data-EEPROM emulation in program flash). There
are no stored parameters or settings to migrate. The parameter table exists only from 2.0.4 on.

| | 1.0.9 | 2.0.0 | 2.0.9 |
|---|---|---|---|
| Flipper offset location (program memory) | 0x0C00–0x33FF | 0x2800–0x4FFF | 0x2800–0x4FFF (same format as 2.0.0) |
| Other stored data | none | none | parameter table (same area) |
| Offset readable as a register | no | no | register 156 (parameter id 64) |
| Bootloader in the hex | no | no | no |

## 3. What a normal PICkit flash does

A PICkit "Program" in MPLAB IPE or MPLAB X **erases the whole chip** before it writes the hex. The flash area that
holds the offset is erased with it. So, on **both** upgrade paths:

- **The flipper offset is lost.** On 2.0.9 register 156 reads 0x8000 ("never calibrated") and the flipper angle
  (register 46) is the uncalibrated angle. The driver shows `flipper offset not calibrated` in `rover_pro: flipper`.
- **2.0.9 starts on its own defaults.** Register 104 = 0x0022 (NO_TABLE | DIRTY): no table saved yet. This is
  expected, not a fault. `CL_FLAGS` (register 250) is **15**, so the 2.0.9 low-speed stall and stick-slip handling is
  on whenever the firmware closed loop is used (the board starts in open loop; the 2.0.9 driver switches it to
  closed loop with `control_mode: auto`). See the [release note](../release/notes/v2.0.9.md).
- Nothing else needs migrating.

**Why a 1.0.9 offset can never carry over:** 1.0.9 kept the offset at 0x0C00–0x33FF; 2.0.9 only looks at
0x2800–0x4FFF. No flashing method changes that. Coming from 1.0.9, always recalibrate.

## 4. Before upgrading

1. **Note the flipper's reference pose.** You cannot read the old offset from a register on 1.0.9 or 2.0.0. What
   matters is the physical pose that reads 0°: move the flipper until register 46 (driver: `angle_deg` in
   `rover_pro: flipper`, or `ros2 run roverrobotics_driver rover_pro_doctor`) reads about 0, and mark that pose (a
   tape mark, a photo, a gauge block). If the robot was never calibrated, pick the pose your software treats as 0°.
   Do not rely on copying the number across: the angle arithmetic differs between 1.0.9 and later builds.
2. **Update the ROS 2 driver** to one that knows 2.0.9 before flashing (see the README,
   [ROS 2 driver compatibility](../README.md#ros-2-driver-compatibility)).
3. Keep the old hex, so you can roll back.
4. Stop the robot software so nothing holds the serial port, and put the robot on a stand.

## 5. Flashing

Use a **PICkit** (procedure in the README, [Flashing](../README.md#flashing)): device PIC24FJ256GB106, board powered
by the robot, load `firmware-20009.hex`, Program, power-cycle.

- Neither old hex contains a bootloader, and a 1.0.9 board cannot have one (the 1.0.9 image overlaps the bootloader
  area). **Boards on 1.0.9 must be flashed with a PICkit.** Boards on 2.0.0 also use a PICkit as the documented method.
- A serial bootloader path is not documented in this repository, and whether it keeps the flipper offset is
  **not verified**. Do not count on it.

### Optional, 2.0.0 only: keep the offset (not verified)

Because 2.0.0 and 2.0.9 use the same location and format, the 2.0.0 offset survives if the programmer leaves the
data-EEPROM area untouched:

1. In MPLAB IPE (Advanced Mode) or MPLAB X (project properties of the programmer, *Memories to program*), enable
   **Preserve Program Memory** with the range **start 0x2800, end 0x4FFF**. The exact place and name of this option
   differ between tool versions.
2. Program `firmware-20009.hex` and power-cycle.
3. Check: register 156 must show the old offset (0–359) and register 46 must read about 0 at the reference pose.
   If register 156 reads 0x8000, the range was not kept: recalibrate as in section 6.

**Never use the preserve range when coming from 1.0.9.** On a 1.0.9 board that range holds 1.0.9 code, not an
offset. It would not harm 2.0.9, but it keeps nothing useful.

## 6. After upgrading: recalibrate the flipper

Wait until the board is ready (driver: `rover_pro: board` ready; raw: register 154 = 0x00FF), then put the flipper
in the reference pose and keep it still. The motors must be stopped.

### With the ROS 2 driver

The driver has no command for the board's own calibration (cmd 250). It writes the offset as the parameter
`fw.flipper_offset` (degrees 0–359, parameter id 64), which the board stores in flash at once.

1. Read `angle_deg` and `offset_deg` in the `rover_pro: flipper` status:
   ```bash
   ros2 run roverrobotics_driver rover_pro_doctor --all
   ```
2. Work out the offset. Right after a PICkit flash (`offset_deg` = `not calibrated`) it is simply `angle_deg`. If an
   offset is already stored, use `(angle_deg + offset_deg) mod 360`.
3. Write it, with the robot stopped:
   ```bash
   ros2 param set /roverrobotics_driver fw.flipper_offset <offset>
   ```
4. Leave `flipper_offset: -1` in `pro_config.yaml` (the driver then keeps the board's value). Set it there only if
   you want the driver to write this chassis's offset at every start.

### Raw serial (driver stopped)

UART 57600 8N1. Frames are `FD L R F cmd val cs` with `L = R = F = 125` (0x7D) and
`cs = 255 - (L + R + F + cmd + val) % 255`. Replies are `FD reg hi lo cs`, value = `hi * 256 + lo`.

- **Calibrate at the reference pose:** send **cmd 250, val 250 three times in a row**, identical, with nothing in
  between: `FD 7D 7D 7D FA FA 91` ×3. The board stores the current angle as the offset and keeps running.
- **Check the result:** register 98 (`FD 7D 7D 7D 0A 62 1B`): 1 = stored, **2 = refused** (both flipper pots out of
  range, registers 6/8 outside 33–990; check the pot wiring, or write the offset as below), 3 = flash write error.
- **Or write a known offset A** (parameter id 64), three frames back to back: cmd 241 val 64
  (`FD 7D 7D 7D F1 40 55`), cmd 242 val `A >> 8`, cmd 243 val `A & 0xFF`. Register 106 = 0x4001 means id 64 written
  OK. This needs no valid pot.

### Verify

1. At the reference pose, register 46 (`FD 7D 7D 7D 0A 2E 4F`; driver `angle_deg`) reads **about 0**.
2. Register 156 (`FD 7D 7D 7D 0A 9C E0`; driver `offset_deg`) shows the stored offset, no longer 0x8000 /
   `not calibrated`.
3. Power-cycle the robot and check both again: the offset must persist.

## 7. Rolling back

- **2.0.9 → 2.0.8-rc2:** safe; see the README, [Rolling back](../README.md#rolling-back).
- **2.0.9 → 2.0.0 or 1.0.9:** PICkit flash only (1.0.9 cannot be loaded any other way). The offset is erased again,
  so recalibrate on the old build: put the flipper in the reference pose and send `FD 7D 7D 7D FA FA 91` **once**.
  The old builds then stop their main loop until the next power cycle: power-cycle the robot afterwards. They also
  store an invalid angle without complaint, so check that register 46 reads about 0 after the power cycle. Never use
  a preserve range when rolling back to 1.0.9.
