#!/usr/bin/env bash
# Native tests of the real Power_Board firmware code, built with the host gcc (ASan + UBSan).
# The firmware sources are compiled as they are, or the functions under test are extracted from
# them by the extract_*.py scripts, so the tests always run against the code in the trunk.
#
#   tools/hosttest/run_tests.sh            the trunk of this working tree
#   TRUNK=path/to/trunk run_tests.sh       another tree: 2.0.3, or 2.0.7 and later (the suites follow the
#                                          current code; 2.0.4-2.0.6 need the suite versions of their time)
#
# Suites run according to what the tree contains:
#   2.0.3+  test_link (frame parser, armed commands), test_tach (input-capture timeouts)
#   2.0.4+  test_ctrl (speed controller on a motor model), test_params, test_link_v2 (parameter protocol)
#   2.0.5+  test_boot (reset causes, parameter load, guard), test_dee (DEE emulation with power cuts)
#   2.0.7+  test_i2c2 (I2C2 jobs on a bus model, 2.0.6 code for comparison), test_ol (current registers,
#           open-loop ramp), test_ocrec (battery-overcurrent log)
#   2.0.8+  test_cl20008 (multi-edge estimate, controller additions), test_est_start (start from rest and
#           reversal through the real capture ISR)
# ref/20006/ holds code extracted from the 2.0.6 tree; the I2C2 and current-register tests run it to show the
# defects that 2.0.7 fixed.
set -euo pipefail
cd "$(dirname "$0")"
W=${TRUNK:-../../Avatar_Micro_Robot/Robot_V2/Power_Board/trunk}
[[ -f "$W/src/device_robot_motor.c" ]] || { echo "no Power_Board trunk at $W"; exit 2; }
CF=(-std=gnu11 -O1 "-fsanitize=address,undefined")
B=$(mktemp -d); trap 'rm -rf "$B" link_extracted.c tach_extracted.c' EXIT

# --- 2.0.3: frame parser F1-F3, tach F4 ------------------------------------------------------------
python3 -I extract.py "$W/src/device_robot_motor.c" link_extracted.c
python3 -I extract_tach.py "$W/closed_loop_control/core/InputCapture.c" tach_extracted.c
extra=()
[[ -f "$W/src/fw_params.c" ]] && extra=(-I"$W/src" -include fw_params.h "$W/src/fw_params.c" fwp_host_ee.c)
gcc "${CF[@]}" -o "$B/test_link" test_link.c "${extra[@]}"
tx=()   # 2.0.8: the capture ISRs also feed the speed_ctrl.c edge ring
grep -q sc_ring_push "$W/closed_loop_control/core/InputCapture.c" && \
  tx=(-I"$W/closed_loop_control" -include speed_ctrl.h "$W/closed_loop_control/speed_ctrl.c")
gcc "${CF[@]}" -o "$B/test_tach" test_tach.c "${tx[@]}"
echo "== frame parser and armed commands"; "$B/test_link"
echo "== tach timeouts"; "$B/test_tach"

if [[ -f "$W/closed_loop_control/speed_ctrl.c" ]]; then
  # --- 2.0.4: controller, parameter table, parameter protocol ---------------------------------------
  gcc "${CF[@]}" -Wall -Wextra -I"$W/src" -I"$W/closed_loop_control" -o "$B/test_ctrl" test_ctrl.c \
      "$W/closed_loop_control/speed_ctrl.c" "$W/src/fw_params.c" fwp_host_ee.c -lm
  gcc "${CF[@]}" -Wall -Wextra -I"$W/src" -o "$B/test_params" test_params.c "$W/src/fw_params.c" fwp_host_ee.c
  gcc "${CF[@]}" -I"$W/src" -o "$B/test_link_v2" test_link_v2.c "$W/src/fw_params.c" fwp_host_ee.c
  echo "== speed controller"; "$B/test_ctrl"
  echo "== parameter table"; "$B/test_params"
  echo "== parameter protocol"; "$B/test_link_v2"
fi

if grep -qs sc_est "$W/closed_loop_control/speed_ctrl.h"; then
  # --- 2.0.8: estimate and controller additions; start from rest / reversal -------------------------
  gcc "${CF[@]}" -Wall -Wextra -I"$W/src" -I"$W/closed_loop_control" -o "$B/test_cl20008" test_cl20008.c \
      "$W/closed_loop_control/speed_ctrl.c" "$W/src/fw_params.c" fwp_host_ee.c -lm
  gcc "${CF[@]}" -Wall -I"$W/closed_loop_control" -o "$B/test_est_start" test_est_start.c \
      "$W/closed_loop_control/speed_ctrl.c" -lm
  echo "== 2.0.8: estimate and controller additions"; "$B/test_cl20008"
  echo "== 2.0.8: estimate at a start from rest and a reversal"
  if grep -q SC_EST_RC2 "$W/closed_loop_control/speed_ctrl.h"; then "$B/test_est_start"
  else "$B/test_est_start" || echo "   (expected on the 2.0.8 first candidate: the start-up glitch this suite was written for)"; fi
fi

if [[ -f "$W/src/boot_diag.h" ]]; then
  # --- 2.0.5: boot paths, guard, the real DEE code with power cuts -----------------------------------
  gcc "${CF[@]}" -Wall -Wextra -I"$W/src" -o "$B/test_boot" test_boot.c "$W/src/fw_params.c" fwp_host_ee.c
  gcc "${CF[@]}" -Wno-attributes -D__PIC24F__ -D__C30_VERSION__=324 -Ishim -I"$W/src" -o "$B/test_dee" \
      test_dee.c dee_flash_sim.c "$W/src/DEE Emulation 16-bit.c" "$W/src/fw_params.c" 2> >(grep -v '#warning' >&2)
  echo "== boot and parameter guard"; "$B/test_boot"
  echo "== DEE emulation with power cuts"; "$B/test_dee"
fi

if [[ -f "$W/src/i2c2_jobs.c" ]]; then
  # --- 2.0.7: I2C2 jobs (+ the 2.0.6 I2C2Update on the same bus model), current regs, ramp, OC log --
  gcc "${CF[@]}" -Wall -Wextra -I. -I"$W/src" -o "$B/test_i2c2" test_i2c2.c i2c2_sim.c "$W/src/i2c2_jobs.c" \
      -x c ref/20006/old_i2c2.c -Wno-unused-but-set-variable -Wno-sign-compare 2> >(grep -v 'old_i2c2.c' >&2)
  python3 -I extract_ol.py "$W/src/device_robot_motor.c" "$B/ol_20007.c"
  gcc "${CF[@]}" -Wall -I. -DTREE_20006 -o "$B/test_ol_20006" test_ol.c ref/20006/ol_20006.c -lm
  gcc "${CF[@]}" -Wall -I. -DTREE_20007 -o "$B/test_ol_20007" test_ol.c "$B/ol_20007.c" -lm
  python3 -I extract_bat.py "$W/src/device_robot_motor.c" "$B/bat.c"
  gcc "${CF[@]}" -Wall -I. -I"$W/closed_loop_control" -o "$B/test_ocrec" test_ocrec.c "$B/bat.c" "$W/closed_loop_control/speed_ctrl.c"
  echo "== I2C2 jobs / fan"; "$B/test_i2c2"
  echo "== motor current regs (2.0.6 code: the defect shown)"; "$B/test_ol_20006"
  echo "== motor current regs + open-loop ramp"; "$B/test_ol_20007"
  echo "== battery-overcurrent log"; "$B/test_ocrec"
fi
echo "== all suites passed"
