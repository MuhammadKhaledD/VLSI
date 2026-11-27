#!/bin/sh
set -e
cd "$(dirname "$0")/.."
mkdir -p sim/out

STUB=rtl/sky130_sram_stub.v
[ -f "$STUB" ] || STUB=tb/models/sky130_sram_stub.v

run() {
    name=$1; shift
    iverilog -g2005 -Wall -I rtl -o "sim/out/$name" "$@"
    vvp "sim/out/$name" > "sim/out/$name.log"
    tail -n 3 "sim/out/$name.log"
    if ! grep -q " PASS" "sim/out/$name.log"; then
        echo "FAILED: $name  (see sim/out/$name.log)"
        exit 1
    fi
}

run tb_rescale    tb/tb_rescale.v   rtl/rescale.v
run tb_in_unpack  tb/tb_in_unpack.v rtl/in_unpack.v
run tb_out_pack   tb/tb_out_pack.v  rtl/out_pack.v
run tb_sys_array  tb/tb_sys_array.v rtl/pe.v rtl/sys_array.v
run tb_mem        tb/tb_mem.v       rtl/in_unpack.v rtl/kern_mem.v rtl/img_mem.v "$STUB"
run tb_conv_accel tb/tb_conv_accel.v $(cat rtl/files.f) "$STUB"

iverilog -g2005 -Wall -I rtl -o sim/out/top_compile $(cat rtl/files.f) "$STUB"
echo "top-level compile OK"
echo "ALL BASELINE TESTS PASSED"