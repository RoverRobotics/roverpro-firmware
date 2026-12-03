# How the reproducible build was established

The shipped 2.0.2 image was built on Windows with MPLAB 8. Before changing anything, the build was reproduced in
Docker until the untouched 2.0.2 source gave a hex **byte-identical** to the shipped `firmware-20002.hex`
(md5 `56f236bb433f12abd01354614fcde0b9`). Every later change is therefore measured against a known starting point:
the only differences between the shipped image and a new build are the source changes. `./build.sh repro` repeats
this check, and CI runs it on every pull request.

## Toolchain

| Pin | Value |
|---|---|
| Base image | `ubuntu:22.04` by digest |
| Compiler | MPLAB XC16 v1.24 for Linux, from Microchip's download URL, checked by sha256, installed in Free mode (no licence server). This is the version `firmware.mcp` names, and the last XC16 that bundles the legacy peripheral library the code uses |
| Linker script | `p24FJ256GB106_app.gld` from bootypic commit `cd7ba534` (the submodule commit of this repository) |
| Build | `docker/build_power_board.sh` follows `firmware.mcp` like MPLAB 8: the `[FILE_INFO]` sources in order, the `dir_inc` include paths, `-mcpu=24FJ256GB106 -omf=elf -g -Wall` with no `-O` (so `-O0`), `--heap=255 --stack=255` |

The tree was written on Windows: some includes differ in case from the file names, and some use backslashes. The build
copies the trunk to a staging directory and adds symlinks there (`docker/fix_include_case.py`); the source is never
modified.

## What it took to match the shipped hex

1. **Build time.** The USB string descriptor contains the build date and time, and `device_robot_motor.c` was compiled
   one second later than `usb_descriptors.c`. GCC 4.5 has no `SOURCE_DATE_EPOCH`, so `__DATE__`/`__TIME__` are pinned
   per file through an `-include` header.
2. **Peripheral library.** The shipped image contains an optimised build of 24 legacy-plib I2C functions
   (`IdleI2C1`, `MasterWriteI2C2`, …); XC16 v1.24 for Linux ships them built at `-O0`, and rebuilding the bundled
   source at `-O1` does not match either. The Windows machine had a different plib. `tools/shipped_plib_i2c_shim.s`
   contains exactly the shipped machine code of these 24 functions (position-independent), linked ahead of the
   library. Every build links it, so all releases run the field-proven I2C code.
3. **Line endings.** The shipped hex has CRLF line endings; the Linux build gives LF with identical content.

Without (1) and (2), 568 of 590 functions matched the shipped image (428 bit-exact, 140 identical apart from relocated
addresses), and the 22 that did not were exactly the plib I2C functions.

## Release identity

`build.sh build` generates `fw_version_gen.h`: BuildNO from the version (`a.bb.cc` → `a*10000 + bb*100 + cc`), the
source hash (sha256 over the trunk sources), and the build date. The date also pins `__DATE__`/`__TIME__`, so the same
source and date always give the same hex. `release/builds.txt` records each release; `./build.sh verify-all` finds the
commit with each recorded source hash and rebuilds it.

## Checking an image

- `./build.sh hexcheck`: record checksums; every word inside the reset vector, interrupt vector tables, program area
  or configuration words; BuildNO from the initialised data; the parameter layout word.
- `tools/branchscan.py`: the tightest PC-relative calls and branches (the small code model reaches ±32 K words; the
  link fails, never silently, beyond that).
- `tools/funcmatch.py`, `tools/disdiff.py`, `tools/hexalign.py`, `tools/hexdiff.py`, `tools/semdiff.py`: compare two
  images function by function, with relocated addresses masked.
