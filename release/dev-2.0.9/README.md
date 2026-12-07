# 2.0.9 development images (history)

> **Not for normal use.** These are the development images built on the way to power-board firmware 2.0.9. They
> are kept as a record of how 2.0.9 was developed. Most of them have known problems, some of them serious (listed
> below). **Do not flash them on robots in service.** Use the release:
> [2.0.9](../notes/v2.0.9.md) (source hash `0abbf2e6`, md5 `93527f4bc6c87ca2cd999647c1b7922c`).

**Not reproducible from this repository.** The images were built with the same build container and toolchain as
the releases, but from the development tree, whose sources (and so source hashes, registers 76/78) differ from
every commit here. They are published as built, and their checksums can be checked, but they cannot be rebuilt from
this repository's history. The released 2.0.9 is the reproducible one (`./build.sh check`, `./build.sh verify-all`);
that is why these images are not in [release/builds.txt](../builds.txt).

How each stage came about, and the model and robot results behind it, is told in
[docs/development-2.0.9.md](../../docs/development-2.0.9.md); the stage numbers below are the ones used there.

## Identifying a board running one of them

All of them report BuildNO 20009 (register 40), version 2.0.9 (registers 72/74) and build date 2026-11-24
(registers 80/82; a fixed date of the development tree, not the day they were built). Only the source hash
(registers 76/78) tells them apart from each other and from the release (`0abbf2e6`). A board that reports BuildNO
20009 with any source hash other than `0abbf2e6` runs a development image: flash the release.

All of them use parameter layout 0x0130, the same as 2.0.9, and default to `CL_FLAGS` 3. A parameter table saved
under a development image is loaded unchanged by 2.0.9, including a stored `CL_FLAGS` 3, which leaves the 2.0.9
low-speed handling off. After moving such a board to 2.0.9, set `CL_FLAGS` to 15 (or restore defaults with cmd 245)
and save (cmd 244).

## Images

"Robot" says whether the image ran on the test robot (one Rover Pro with 10" wheels, on a jack stand, on concrete
and on a rubber mat). Flags 11 and 15 mean `CL_FLAGS` set by hand; the default in every development image is 3.

| Image | Built | Source hash | Stage | What changed | Result that led to the next image | Robot | Known problems |
|---|---|---|---|---|---|---|---|
| [dev.1](firmware-20009-dev.1.manifest.txt) | 2026-12-02 | `1b873a45` | 1 and 2 | First 2.0.9 image: stick-slip handling (bit 2), one-edge direction rule (bit 3), `TACH_FAULT_U` 400, fan start-up, I2C2 robustness, effort caps (off), battery-trip test hook, flipper reversal | Host models only; replaced the same day | no | **Phantom readings of about 3 m/s with flags 11/15**, fixed in dev.4; no late fan burst, fixed in dev.5 |
| [dev.2](firmware-20009-dev.2.manifest.txt) | 2026-12-02 | `d6ca56c0` | 1 and 2 | + low-voltage derate (off), fan tach, burst extended until rotation, fan alarms | Stage 1 robot results: the one-edge rule read −3.0 / −3.5 m/s; the fan tach did not measure, start-up took 24.6 s | yes | **Phantom readings of about 3 m/s with flags 11/15**, fixed in dev.4; stretched burst and false "never spun" alarm, fixed in dev.3 |
| [dev.3](firmware-20009-dev.3.manifest.txt) | 2026-12-02 | `e3c2c176` | 2 | Fan: "tach unavailable", burst ends at about 4.9 s, "never spun" removed | Host models; superseded the same evening | no | **Phantom readings of about 3 m/s with flags 11/15**, fixed in dev.4; no late fan burst, fixed in dev.5 |
| [dev.4](firmware-20009-dev.4.manifest.txt) | 2026-12-02 | `b3a29154` | 3 | Net-step rule (bit 3), plausibility hold | Zeros gone; start-up fan burst not heard after a power-on | yes | Slow stall not detected (loaded side stands up to about 2 s), fixed in dev.6; high first reading after a start, fixed in dev.7 |
| [dev.5](firmware-20009-dev.5.manifest.txt) | 2026-12-03 | `7e9f243e` | 2 (fan) and 3 | Second fan burst 12–18 s after a power-on; control code as dev.4 | Stage 3 robot results: loaded side stuck for up to about 2 s, kick never fired | yes | As dev.4 |
| [dev.6](firmware-20009-dev.6.manifest.txt) | 2026-12-03 | `8e52acfa` | 4 | Slow-stall rule | Stalls caught late, jerk after break-away, first reading 0.11–0.15 m/s in 12 of 104 starts | yes | Late stall detection on a creep; high first reading, fixed in dev.7 |
| [dev.7](firmware-20009-dev.7.manifest.txt) | 2026-12-03 | `4c85c0da` | 5 | Gear lash after a reversal (3 edges), creep counts as a stall | 0.2 rad/s good; at 0.1 rad/s readings up to 13.6 × and yaw peaks 0.43–0.56 rad/s | yes | Large surges at 0.02 m/s, reduced in dev.8; rare start artefact, fixed in dev.9 |
| [dev.8](firmware-20009-dev.8.manifest.txt) | 2026-12-03 | `928227c4` | 6 | Gentler kicks below 0.04 m/s | 2 readings above 0.09 m/s in 32 side-starts at 0.2 rad/s | yes | Rare start artefact, fixed in dev.9 |
| [dev.9](firmware-20009-dev.9.manifest.txt) | 2026-12-03 | `a5f7b543` | 7 | Start-reading cap | Reference ("best proven") build; reviews then found the stage 8 problems | no | Release lunge after a hand hold, long push of a blocked track, phantom reading of a rocking side, serial reject paths (all also in dev.1–dev.8), fixed in dev.10/dev.11 |
| [dev.10](firmware-20009-dev.10.manifest.txt) | 2026-12-04 | `97dfddb9` | 8 | Review fixes: overspeed after a kick, **progress guard**, stale timeout, serial reject paths, USB parser, fan alarm off | The guard stopped real loads in the model | no | **The progress guard stopped loaded tracks** (payload and heavy starts travelled 0 % in the model), fixed in dev.11 |
| [dev.11](firmware-20009-dev.11.manifest.txt) | 2026-12-04 | `4a8378bc` | 9 | Keep pushing: guard removed, register 161 report, kick ceiling on the kick only | Reviews found regressions against dev.9 | no | Heavy break-aways stopped 2–3 × longer, flags 3 re-stalls, stray-byte frame splice, and more; fixed in dev.12 |
| [dev.12](firmware-20009-dev.12.manifest.txt) | 2026-12-04 | `fac4e766` | 10 | First round of no-regression fixes | Heavy-stiction starts from rest re-stalled | no | Heavy starts from rest re-stall (40 starts at 0.10 m/s in the model), fixed in dev.13/dev.14 |
| [dev.13](firmware-20009-dev.13.manifest.txt) | 2026-12-04 | `59713246` | 10 | Start phase per command | Hold classified too early | no | Heavy rocking starts re-stall at 0.10–0.20 m/s (25–49 of 192), fixed in dev.14 |
| [dev.14](firmware-20009-dev.14.manifest.txt) | 2026-12-04 | `3ddafa99` | 10 and 11 | Final development image: hold needs the kick at its bound for 7 samples, start phase ends on steady running | Stage 11 robot tests passed; became 2.0.9 | yes | `CL_FLAGS` default 3 and no migration rule (2.0.9: 15, with migration); otherwise the 2.0.9 limitations |

dev.14 has the same control code as 2.0.9. The release differs only in the `CL_FLAGS` default (3 → 15), the
migration rule for a 2.0.8 parameter table, and rewritten source comments; the machine code was compared to show
that nothing else changed (stage 12).

## Checksums

The hex files have CRLF line endings, like the releases; the checksums are over the files as stored here.

| Image | md5 | sha256 |
|---|---|---|
| dev.1 | `171c2928e9836013cdca43f27164db23` | `622563b4b3adbc1956da885bfa1167d909c801c355bdcfd956927619360ce09e` |
| dev.2 | `4414d64a66bf501c3a1d5cefb7e39595` | `f1f3d215716e0f59727b47ec3bd3d305b1584ae33558d33dbcfa968f01aec19f` |
| dev.3 | `d76c84be2bb14d481d07a398e57cd2ce` | `4daf47b992a8d5c458c23bbcfac4cac606355970da212fbf6a752e55094b2f9e` |
| dev.4 | `5c2ca7d4ac0f0ae7fdde0b419c118754` | `93d5dafbe2c56a6e8706e37637f9b6ba542c1f4fdf09aa657e685430dfa62969` |
| dev.5 | `c290fd6d0f4940b42dff80da353f60fb` | `d7ed9caa843b214c969c6646af5431efbb4d8b0dde3ee8ebd1acd242cd5bd7c6` |
| dev.6 | `582f741d1483223f24d1a8b403758989` | `fca81dfa64844a27c6664374d4505b3adc7e8c633078a0c9a0acfad5208bee3e` |
| dev.7 | `4c3128954319926ebc3bb14238bbef22` | `c6d8f9e5442675821c15dd26bae8289a225e28f7cc1c3bb2a4e207abf6c5eee6` |
| dev.8 | `5531e1e2b53a860bcc010ce921b9bd9d` | `ea1ecbd33f4aad590a6cf721aa80b35e596e6d1761dff6f6671b4207489b1846` |
| dev.9 | `55ca92ad2be76022fb45fa1dffce896f` | `e61b3420f4ecdc1b3456f618c21bc4ae2a7111d93ba8afc1f32cee3a28066f2d` |
| dev.10 | `7d229d868d3603daa1694cedbca9be71` | `d1cf47d4b3a705c585ecf29f4608c9711a59b54a6811a12e8e52e24dc324a335` |
| dev.11 | `c95155c6a3136beea5513dbd3ea6f9b6` | `7e77d43982516ac13fe1d271dace1a348874b76be77ab54a9ddcf88ebaf9f5d3` |
| dev.12 | `8d1ef8d8b74a331a3d6d6b199e1470d9` | `3cae8bc12acfbe21c1b9c25c1e7be17aaaf4800b62ba952f337564ea46911161` |
| dev.13 | `2315fcea2da752a109c1986eecf89f4a` | `ebed553e84c4d3b0eabf7a1ec8be1152d44f72bcb92c3e438e316c2141cb017c` |
| dev.14 | `53c5830e6f93ded4b79dd4d0538a512c` | `ce448522f5a0c697979ef74df6c43f9981f63147f978815cd2a9bcb8b8a9da37` |

Each image has a manifest (`firmware-20009-dev.N.manifest.txt`) with its BuildNO, source hash, checksums, build
date, stage, robot use, status and the full list of its known problems.
