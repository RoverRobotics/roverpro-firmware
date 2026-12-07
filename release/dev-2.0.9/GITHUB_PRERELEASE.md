# Draft: GitHub pre-release "2.0.9 development images (history)"

Optional. To be created by hand, marked as a **pre-release** (never as "latest"), on its own tag so that it does
not touch `v2.0.9`. Suggested values:

- Tag: `v2.0.9-dev-history` on the commit that adds `release/dev-2.0.9/`
- Title: `2.0.9 development images (history)`
- Pre-release: yes. Set as the latest release: no.
- Assets: `firmware-20009-dev.1.hex` … `firmware-20009-dev.14.hex` and their `.manifest.txt` files from
  `release/dev-2.0.9/` (optional: the files are also in the repository).

Release text (paste below the line):

---

**History only. Do not flash these images on robots in service. Use the v2.0.9 release.**

These are the 14 development images built on the way to power-board firmware 2.0.9 (BuildNO 20009), published as a
record of how 2.0.9 was developed. They are superseded by the 2.0.9 release (source hash `0abbf2e6`, md5
`93527f4bc6c87ca2cd999647c1b7922c`).

- **Not reproducible from this repository.** They were built with the same build container and toolchain as the
  releases, but from the development tree, whose sources (source hashes, registers 76/78) differ from every commit
  here. The checksums can be checked; the images cannot be rebuilt. The released 2.0.9 rebuilds byte for byte
  (`./build.sh check`).
- **Known problems.** Several images have serious ones, among them about 3 m/s phantom speed readings with
  `CL_FLAGS` 11/15 (dev.1–dev.3) and a progress guard that stopped loaded tracks (dev.10). Every image's problems,
  and the image that fixed each one, are listed in `release/dev-2.0.9/README.md` and in its manifest.
- **Identification.** All report BuildNO 20009, version 2.0.9 and build date 2026-11-24; only the source hash tells
  them apart. A board with BuildNO 20009 and a source hash other than `0abbf2e6` runs a development image: flash
  2.0.9. They default to `CL_FLAGS` 3; a table saved under them keeps `CL_FLAGS` 3 on 2.0.9, so set it to 15 (or
  restore defaults, cmd 245) and save (cmd 244) after moving to 2.0.9.

| Image | Source hash | Stage | Summary | md5 |
|---|---|---|---|---|
| dev.1 | `1b873a45` | 1–2 | First 2.0.9 image (one-edge direction rule: phantom readings) | `171c2928e9836013cdca43f27164db23` |
| dev.2 | `d6ca56c0` | 1–2 | + low-voltage derate, fan tach; first robot image | `4414d64a66bf501c3a1d5cefb7e39595` |
| dev.3 | `e3c2c176` | 2 | Fan "tach unavailable" | `d76c84be2bb14d481d07a398e57cd2ce` |
| dev.4 | `b3a29154` | 3 | Net-step rule | `5c2ca7d4ac0f0ae7fdde0b419c118754` |
| dev.5 | `7e9f243e` | 2–3 | Second fan burst after a power-on | `c290fd6d0f4940b42dff80da353f60fb` |
| dev.6 | `8e52acfa` | 4 | Slow-stall rule | `582f741d1483223f24d1a8b403758989` |
| dev.7 | `4c85c0da` | 5 | Gear lash at reversals, creep stalls | `4c3128954319926ebc3bb14238bbef22` |
| dev.8 | `928227c4` | 6 | Gentler kicks below 0.04 m/s | `5531e1e2b53a860bcc010ce921b9bd9d` |
| dev.9 | `a5f7b543` | 7 | Start-reading cap (reference build) | `55ca92ad2be76022fb45fa1dffce896f` |
| dev.10 | `97dfddb9` | 8 | Review fixes (progress guard: stopped loaded tracks) | `7d229d868d3603daa1694cedbca9be71` |
| dev.11 | `4a8378bc` | 9 | Keep pushing, register 161 report | `c95155c6a3136beea5513dbd3ea6f9b6` |
| dev.12 | `fac4e766` | 10 | No-regression fixes, round 1 | `8d1ef8d8b74a331a3d6d6b199e1470d9` |
| dev.13 | `59713246` | 10 | Start phase | `2315fcea2da752a109c1986eecf89f4a` |
| dev.14 | `3ddafa99` | 10–11 | Final development image (2.0.9 control code, `CL_FLAGS` default 3) | `53c5830e6f93ded4b79dd4d0538a512c` |

The full history, stage by stage, is in `docs/development-2.0.9.md`; sha256 checksums are in
`release/dev-2.0.9/README.md`.
