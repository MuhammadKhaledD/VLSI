#!/bin/sh
# Full regression, run from anywhere:  sh sim/run_all.sh
#   FULL=1      also test every image size 16..64 at the top level (slower)
#   STRESS=1    also run the hardening tests of tb/gen_tests.py --stress (about 2 hours)
#   SRAM=stub   use tb/models/sky130_sram_stub.v even if the PDK is installed
#   PDK=<dir>   sky130A directory (default: the ciel installation)
#   JOBS=<n>    top-level tests simulated in parallel (default: all cores)
#   FILES=rtl/files_overlapped.f   test the overlapped-jobs version (output in sim/out_overlapped/)
# Icarus simulates the full chip slowly (a few hundred cycles per second), so
# the large top-level tests take many minutes.
# Everything is written under sim/out/; tests/ is not modified.
set -eu
cd "$(dirname "$0")/.."
FILES=${FILES:-rtl/files.f}       # rtl/files_overlapped.f: overlapped-jobs version (bonus)
case "$FILES" in *overlapped*) DEFS=-DOVERLAPPED; OUT=${OUT:-sim/out_overlapped} ;; *) DEFS=; OUT=${OUT:-sim/out} ;; esac
mkdir -p "$OUT"

fail() { echo "FAILED: $*"; exit 1; }

# ---- SRAM models: the PDK macro models (what the grader uses), else the stub ----
PDK=${PDK:-$(ls -d "$HOME"/.ciel/ciel/sky130/versions/*/sky130A 2>/dev/null | head -1)}
STUB=tb/models/sky130_sram_stub.v
if [ "${SRAM:-pdk}" != stub ] && [ -n "$PDK" ] && [ -d "$PDK/libs.ref/sky130_sram_macros/verilog" ]; then
    # compile copies of the PDK models with their per-access prints switched off
    # (only the VERBOSE parameter changes; warnings still print)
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
    echo "SRAM models: behavioural stub (NOT the PDK macros)"
fi

# the file list is the single source list
RTL=$(tr -d '\r' < "$FILES")
echo "file list: $FILES"

# ---- the file list compiles as the kit uses it: no -I, no extra options ----
iverilog -g2005 -tnull -s conv_accel -c "$FILES" $MODELS || fail "file list compile"
echo "file list compile OK"

# ---- unit testbenches ----
run() {
    name=$1; verdict=$2; shift 2
    rm -f "$OUT/$name" "$OUT/$name.log"
    iverilog -g2005 -Wall -Wno-timescale $DEFS -I rtl -o "$OUT/$name" "$@" || fail "$name (compile)"
    vvp -n "$OUT/$name" > "$OUT/$name.log" || fail "$name (simulation)"
    grep -E "^$verdict (PASS|FAIL|WATCHDOG)" "$OUT/$name.log" || true
    if ! grep -q "^$verdict PASS" "$OUT/$name.log" || grep -qE "ERROR|FAIL|TIMEOUT" "$OUT/$name.log"; then
        grep -E "ERROR|FAIL|TIMEOUT" "$OUT/$name.log" | head -10
        fail "$name  (see $OUT/$name.log)"
    fi
}

run tb_rescale   TB_RESCALE   tb/tb_rescale.v   rtl/rescale.v
run tb_in_unpack TB_IN_UNPACK tb/tb_in_unpack.v rtl/in_unpack.v
run tb_out_pack  TB_OUT_PACK  tb/tb_out_pack.v  rtl/out_pack.v
run tb_sys_array TB_SYS_ARRAY tb/tb_sys_array.v rtl/pe.v rtl/sys_array.v
run tb_mem       TB_MEM       tb/tb_mem.v rtl/shared_mem.v rtl/in_unpack.v rtl/kern_mem.v rtl/img_mem.v $MODELS
run tb_protocol  TB_PROTOCOL  -s tb_protocol tb/tb_protocol.v $RTL $MODELS

# ---- control / output-overlap unit and system tests (tb/ctrl) ----
SRAM=${SRAM:-pdk} PDK="$PDK" FILES="$FILES" OUT="$OUT" sh tb/ctrl/run.sh || fail "tb/ctrl/run.sh"

# ---- course testbench: public tests, own tests, generated corner tests ----
REG=$OUT/regress
rm -rf "$REG"                       # never check a stale .out
mkdir -p "$REG"
for t in p1 p2 p3 p4 p5 p6; do
    [ -f tests/public/$t.in ] && [ -f tests/public/$t.exp ] || fail "public test $t is missing"
done
cp tests/public/*.in tests/public/*.exp "$REG"/
for f in tests/mine/*.in; do
    [ -f "$f" ] || continue
    b=$(basename "$f" .in)
    cp "$f" "$REG/mine_$b.in"
    cp "tests/mine/$b.exp" "$REG/mine_$b.exp"
done
python3 tb/gen_tests.py "$REG" ${FULL:+--full} ${STRESS:+--stress} > /dev/null || fail "test generation"

iverilog -g2005 -Wall -Wno-timescale \
    -s tb_conv_accel -o "$OUT/tb_conv_accel" -c "$FILES" tb/tb_conv_accel.v $MODELS \
    || fail "tb_conv_accel (compile)"
JOBS=${JOBS:-$(nproc)}
echo "running $(ls "$REG"/*.in | wc -l) top-level tests, $JOBS at a time"
ls "$REG"/*.in | sed 's/\.in$//' | xargs -P "$JOBS" -I{} sh -c \
    'vvp -n "$1" +test="$2" > "$2.log" && echo "  finished ${2##*/}"' sh "$OUT/tb_conv_accel" {} \
    || fail "top-level simulation"
cat "$REG"/*.log > "$OUT/tb_conv_accel.log"
if grep -q "WARNING" "$OUT/tb_conv_accel.log"; then
    grep "WARNING" "$OUT/tb_conv_accel.log" | head -5
    fail "SRAM model warning"
fi
python3 scripts/check.py "$REG" > "$OUT/check.log" || { grep -E "FAIL|interface" "$OUT/check.log" | head -20; fail "output check (see $OUT/check.log)"; }
grep -E "^$REG/p[1-6] job|tests passed" "$OUT/check.log"

echo "ALL TESTS PASSED ($FILES)"
