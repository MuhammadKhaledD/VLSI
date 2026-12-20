#!/bin/sh
# Compute unit tests (Member A):  sh tb/compute/run.sh
set -eu
cd "$(dirname "$0")/../.."
OUT=${OUT:-sim/out}
mkdir -p "$OUT"

run() {
    name=$1; verdict=$2; shift 2
    iverilog -g2005 -Wall -Wno-timescale -I rtl -o "$OUT/$name" "$@"
    vvp -n "$OUT/$name" > "$OUT/$name.log"
    grep -E "^$verdict (PASS|FAIL|WATCHDOG)" "$OUT/$name.log" || true
    if ! grep -q "^$verdict PASS" "$OUT/$name.log" || grep -qE "ERROR|FAIL|TIMEOUT" "$OUT/$name.log"; then
        grep -E "ERROR|FAIL|TIMEOUT" "$OUT/$name.log" | head -10
        echo "FAILED: $name (see $OUT/$name.log)"
        exit 1
    fi
}

run tb_rescale         TB_RESCALE         tb/tb_rescale.v rtl/rescale.v
run tb_sys_array       TB_SYS_ARRAY       tb/tb_sys_array.v rtl/pe.v rtl/sys_array.v
run tb_rescale_corners TB_RESCALE_CORNERS tb/compute/tb_rescale_corners.v rtl/rescale.v
run tb_array_reset     TB_ARRAY_RESET     tb/compute/tb_array_reset.v rtl/pe.v rtl/sys_array.v rtl/rescale.v
