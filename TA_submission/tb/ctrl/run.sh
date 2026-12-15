#!/bin/sh
# Control & output unit + system tests (Member C):  sh tb/ctrl/run.sh
set -eu
cd "$(dirname "$0")/../.."
OUT=sim/out
mkdir -p "$OUT"

PDK=${PDK:-$(ls -d "$HOME"/.ciel/ciel/sky130/versions/*/sky130A 2>/dev/null | head -1)}
STUB=tb/models/sky130_sram_stub.v
if [ "${SRAM:-pdk}" != stub ] && [ -n "$PDK" ] && [ -d "$PDK/libs.ref/sky130_sram_macros/verilog" ]; then
    mkdir -p "$OUT/models"
    MODELS=""
    for m in sky130_sram_1kbyte_1rw1r_32x256_8 sky130_sram_2kbyte_1rw1r_32x512_8; do
        sed 's/parameter VERBOSE = 1 ;/parameter VERBOSE = 0 ;/' \
            "$PDK/libs.ref/sky130_sram_macros/verilog/$m.v" > "$OUT/models/$m.v"
        MODELS="$MODELS $OUT/models/$m.v"
    done
    echo "SRAM models: PDK macros"
else
    MODELS=$STUB
    echo "SRAM models: behavioural stub"
fi

RTL=$(tr -d '\r' < rtl/files.f)

run() {
    name=$1; verdict=$2; shift 2
    rm -f "$OUT/$name" "$OUT/$name.log"
    iverilog -g2005 -Wall -Wno-timescale -I rtl -o "$OUT/$name" "$@"
    vvp -n "$OUT/$name" > "$OUT/$name.log"
    grep -E "^$verdict (PASS|FAIL|WATCHDOG)" "$OUT/$name.log" || true
    if ! grep -q "^$verdict PASS" "$OUT/$name.log" || grep -qE "ERROR|FAIL|TIMEOUT" "$OUT/$name.log"; then
        grep -E "ERROR|FAIL|TIMEOUT" "$OUT/$name.log" | head -10
        echo "FAILED: $name (see $OUT/$name.log)"
        exit 1
    fi
}

run tb_ctrl_unit TB_CTRL_UNIT tb/ctrl/tb_ctrl_unit.v rtl/ctrl_job.v rtl/out_buf.v rtl/out_pack.v $MODELS
run tb_ctrl_sys  TB_CTRL_SYS  -s tb_ctrl_sys tb/ctrl/tb_ctrl_sys.v $RTL $MODELS
