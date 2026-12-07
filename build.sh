#!/usr/bin/env bash
# Rover Pro power-board firmware: reproducible build (Docker, MPLAB XC16 v1.24).
#
#   ./build.sh image                 build the toolchain image (once; downloads XC16 v1.24 from Microchip)
#   ./build.sh build SEMVER [DATE]   build the Power_Board trunk of this working tree
#                                    -> out/firmware-<BuildNO>.hex (+ .elf .map .build.log .manifest.txt)
#   ./build.sh repro                 rebuild 2.0.2 (build 20002) from its commit and check the shipped md5
#   ./build.sh check                 build this tree as the release in release/builds.txt that has the same
#                                    source hash, and compare the hex md5 with the recorded one
#   ./build.sh verify-all            check every release in release/builds.txt from its commit
#   ./build.sh hexcheck HEX          host-side checks of a hex built here (needs its .elf next to it)
#
# The build never flashes anything and runs with --network none. The source hash in regs 76/78 is a
# sha256 over the trunk's .c/.h/.s files and firmware.mcp (not the git hash), so the same source gives
# the same hex from any checkout. DATE (YYYY-MM-DD, default today in UTC) is compiled into regs 80/82 and
# pins __DATE__/__TIME__, so a release is rebuilt with the date recorded for it.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
IMG=${ROVER_XC16_IMAGE:-roverpro-xc16:1.24}   # image tag; override to keep several images apart
T=Avatar_Micro_Robot/Robot_V2/Power_Board/trunk
SHIPPED_20002_MD5=56f236bb433f12abd01354614fcde0b9
BUILDS="$HERE/release/builds.txt"
OUT="$HERE/out"
WORK=$(mktemp -d); trap 'rm -rf "$WORK"' EXIT   # every temporary directory lives under here

die() { echo "error: $*" >&2; exit 1; }

image() { docker build -q -t "$IMG" "$HERE/docker" >/dev/null; }

have_image() { docker image inspect "$IMG" >/dev/null 2>&1 || image; }

# content hash of a trunk directory, as build_power_board.sh computes it
src_hash() {
  (cd "$1" && find . -type f \( -name '*.c' -o -name '*.h' -o -name '*.s' -o -name 'firmware.mcp' \) \
      -not -path './bin/*' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum | cut -c1-8)
}

# export the trunk of a commit ("" = working tree) to $1/trunk
export_trunk() {
  local dst=$1 rev=${2:-}
  mkdir -p "$dst"
  if [[ -z "$rev" ]]; then
    cp -a "$HERE/$T" "$dst/trunk"
  else
    git -C "$HERE" archive "$rev" "$T" | tar -x -C "$dst"
    mv "$dst/$T" "$dst/trunk"
  fi
  rm -rf "$dst/trunk/bin"
}

# run build_power_board.sh in the image: docker_build <src-dir with trunk/> <out-dir> <name> [docker -e args...]
docker_build() {
  local src=$1 out=$2 name=$3; shift 3
  mkdir -p "$out"
  docker run --rm --network none -u "$(id -u):$(id -g)" \
    -v "$src:/src:ro" -v "$out:/out" -v "$HERE/tools:/tools:ro" \
    -e EXTRA_LINK_SRCS=/tools/shipped_plib_i2c_shim.s "$@" \
    "$IMG" build_power_board.sh /src/trunk /out "$name" >/dev/null
}

crlf() { sed 's/$/\r/' "$1" > "$2"; }   # the shipped hex files are CRLF (built on Windows)

# the source files of a trunk that are compiled with -mlarge-code: LARGE_CODE_FILES if set, else the
# trunk's large_code.txt (one basename per line, # comments), else none
large_code() {
  if [[ -n "${LARGE_CODE_FILES:-}" ]]; then echo "$LARGE_CODE_FILES"
  elif [[ -f "$1/large_code.txt" ]]; then sed 's/#.*//' "$1/large_code.txt" | tr -s ' \t\r\n' ' ' | sed 's/^ //; s/ $//'
  fi
}

# build_release <src-dir> <semver> <date> <out-dir>: versioned build + manifest; prints the hex path
build_release() {
  local src=$1 semver=$2 date=$3 rel=$4 tmp lc
  [[ "$date" =~ ^[0-9]{4}-[0-9]{2}-[0-9]{2}$ ]] || die "date must be YYYY-MM-DD"
  tmp=$(mktemp -d -p "$WORK")
  lc=$(large_code "$src/trunk")
  docker_build "$src" "$tmp" fw -e FW_GEN_VERSION=1 -e FW_SEMVER="$semver" -e FW_BUILD_DATE="$date" \
      -e FW_PIN_DATE="$(LC_ALL=C date -u -d "$date" '+%b %e %Y')" -e FW_PIN_TIME=00:00:00 \
      -e LARGE_CODE_FILES="$lc"
  local id="$tmp/fw.identity.txt" build_no name
  build_no=$(sed -n 's/^build_no=//p' "$id")
  mkdir -p "$rel"
  name="firmware-$build_no"
  crlf "$tmp/fw.hex" "$rel/$name.hex"
  cp "$tmp/fw.elf" "$rel/$name.elf"; cp "$tmp/fw.map" "$rel/$name.map"; cp "$tmp/fw.build.log" "$rel/$name.build.log"
  local prog data
  prog=$(grep "Total program memory" "$tmp/fw.mem.txt" | tail -1 | grep -o '([0-9]*)' | tr -d '()')
  data=$(grep "Total data memory" "$tmp/fw.mem.txt" | tail -1 | grep -o '([0-9]*)' | tr -d '()')
  {
    echo "name=$name.hex"
    echo "build_no=$build_no"
    grep -E '^(semver|source_hash|build_date)=' "$id"
    echo "hex_md5=$(md5sum < "$rel/$name.hex" | cut -d' ' -f1)"
    echo "hex_sha256=$(sha256sum < "$rel/$name.hex" | cut -d' ' -f1)"
    echo "program_bytes=$prog"
    echo "data_bytes=$data"
    echo "warnings=$(grep -c 'warning:' "$tmp/fw.build.log" || true)"
    echo "toolchain=$(cat "$tmp/fw.toolchain.txt")"
    echo "plib_i2c=machine code of the shipped 20002 image (tools/shipped_plib_i2c_shim.s)"
    [[ -z "$lc" ]] || echo "large_code=$lc"
    echo "linker_script=bootypic cd7ba534 devices/pic24fj256gb106/p24FJ256GB106_app.gld"
  } > "$rel/$name.manifest.txt"
  rm -rf "$tmp"
  echo "$rel/$name.hex"
}

cmd_build() {
  local semver=${1:?usage: ./build.sh build SEMVER [YYYY-MM-DD]} date=${2:-$(date -u +%F)} tmp hex
  have_image
  tmp=$(mktemp -d -p "$WORK")
  export_trunk "$tmp"
  hex=$(build_release "$tmp" "$semver" "$date" "$OUT")
  cat "${hex%.hex}.manifest.txt"
}

repro_commit() {   # the commit that holds the 2.0.2 (build 20002) source
  git -C "$HERE" rev-parse -q --verify 'v2.0.2^{commit}' ||
    git -C "$HERE" log --format=%H --grep='^Power board: 2.0.2 (build 20002)' -1
}

cmd_repro() {
  local rev tmp got
  have_image
  rev=$(repro_commit); [[ -n "$rev" ]] || die "no 2.0.2 (build 20002) commit in this history"
  tmp=$(mktemp -d -p "$WORK")
  export_trunk "$tmp" "$rev"
  # the shipped image: built from this source on Windows on Nov 18 2026; device_robot_motor.c was compiled
  # one second after usb_descriptors.c
  docker_build "$tmp" "$tmp/out" fw -e FW_PIN_DATE="Nov 18 2026" -e FW_PIN_TIME="09:39:55" \
      -e FW_PIN_TIME_MAP="device_robot_motor.c=09:39:56"
  crlf "$tmp/out/fw.hex" "$tmp/out/fw.crlf.hex"
  got=$(md5sum < "$tmp/out/fw.crlf.hex" | cut -d' ' -f1)
  echo "2.0.2 (build 20002) from ${rev:0:7}: md5 $got (shipped $SHIPPED_20002_MD5)"
  if [[ "$got" == "$SHIPPED_20002_MD5" ]]; then echo "REPRO OK: byte-identical to the shipped firmware-20002.hex"
  else die "REPRO FAILED"; fi
}

# verify_one <src-dir> <hash>: build the release with that source hash, compare its md5
verify_one() {
  local src=$1 h=$2 line semver date md5 tmp hex got
  line=$(awk -v h="$h" '!/^#/ && $4 == h' "$BUILDS")
  [[ -n "$line" ]] || die "source hash $h is not a release in release/builds.txt"
  read -r _ semver date _ md5 _ <<< "$line"
  tmp=$(mktemp -d -p "$WORK")
  hex=$(build_release "$src" "$semver" "$date" "$tmp")
  got=$(md5sum < "$hex" | cut -d' ' -f1)
  rm -rf "$tmp"
  if [[ "$got" == "$md5" ]]; then echo "OK    $semver ($h, $date): md5 $got"
  else echo "FAIL  $semver ($h, $date): md5 $got, release/builds.txt says $md5"; return 1; fi
}

cmd_check() {
  local tmp h
  have_image
  tmp=$(mktemp -d -p "$WORK")
  export_trunk "$tmp"
  h=$(src_hash "$tmp/trunk")
  verify_one "$tmp" "$h"
}

cmd_verify_all() {
  local fails=0 found tmp h c
  have_image
  declare -A seen=()
  # every commit that touched the trunk, newest first; a release is checked from the first commit with its source
  # tags too: release/2.1 was squash-merged, the per-build commits are reachable through the release tags
  for c in $(git -C "$HERE" rev-list HEAD --tags -- "$T"); do
    git -C "$HERE" cat-file -e "$c:$T" 2>/dev/null || continue   # a commit without the trunk (older layout)
    tmp=$(mktemp -d -p "$WORK")
    export_trunk "$tmp" "$c"
    h=$(src_hash "$tmp/trunk")
    if [[ -z "${seen[$h]:-}" ]] && awk -v h="$h" '!/^#/ && $4 == h {f=1} END {exit !f}' "$BUILDS"; then
      seen[$h]=1
      verify_one "$tmp" "$h" || fails=$((fails + 1))
    fi
    rm -rf "$tmp"
    [[ ${#seen[@]} -lt $(grep -vc '^#' "$BUILDS") ]] || break   # every release found
  done
  while read -r _ semver _ h _; do
    [[ -n "${seen[$h]:-}" ]] || { echo "MISSING $semver ($h): no commit with this source"; fails=$((fails + 1)); }
  done < <(grep -v '^#' "$BUILDS")
  found=${#seen[@]}
  echo "$found release(s) checked, $fails problem(s)"
  [[ $fails -eq 0 ]]
}

cmd_hexcheck() {
  local hex=${1:?usage: ./build.sh hexcheck out/firmware-NNNNN.hex} elf no tmp layout
  elf="${hex%.hex}.elf"; [[ -f "$elf" ]] || die "$elf not found"
  no=$(basename "$hex" .hex); no=${no#firmware-}
  case "$no" in   # the parameter layout word (register 102) of each BuildNO
    20007) layout=0x0120;; 20008) layout=0x012E;; 20009) layout=0x0130;; *) layout=0x012E;;
  esac
  tmp=$(mktemp -d -p "$WORK")
  cp "$elf" "$tmp/fw.elf"
  docker run --rm --network none -u "$(id -u):$(id -g)" -v "$tmp:/w" "$IMG" sh -c 'xc16-nm -n -S /w/fw.elf > /w/fw.nmS'
  HEXCHECK_LAYOUT=${HEXCHECK_LAYOUT:-$layout} python3 -I "$HERE/tools/hexcheck.py" "$hex" "$tmp/fw.nmS" "$no"
}

case "${1:-}" in
  image) image;;
  build) shift; cmd_build "$@";;
  repro) cmd_repro;;
  check) cmd_check;;
  verify-all) cmd_verify_all;;
  hexcheck) shift; cmd_hexcheck "$@";;
  *) sed -n '2,10p' "$0" | sed 's/^# \{0,1\}//'; exit 2;;
esac
