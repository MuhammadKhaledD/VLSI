#!/bin/sh
# Extra verification beyond sim/run_all.sh, run from anywhere:  sh sim/run_extra.sh
#   FILES=rtl/files_overlapped.f   the overlapped-jobs version (output in sim/out_overlapped/extra/)
#   JOBS=<n>                       scenarios simulated in parallel (default: all cores)
# Runs
#   tb/compute/run.sh   array + rescale unit tests (reset / X, rescale corners)
#   tb/tb_edge.v        forced feeder stalls (also while a drain overlaps the next tile),
#                       mid-job resets, every image read checked against its bounds
#   tb/tb_abc_critical.v  every scenario of tb/gen_abc_critical.py (expected output from
#                       model/gold.py): bursty / slow input, long output stalls, resets
# Everything is written under $OUT/extra; tests/ is not modified.
set -eu
cd "$(dirname "$0")/.."
FILES=${FILES:-rtl/files.f}
case "$FILES" in *overlapped*) DEFS=-DOVERLAPPED; OUT=${OUT:-sim/out_overlapped} ;; *) DEFS=; OUT=${OUT:-sim/out} ;; esac
X=$OUT/extra
mkdir -p "$X"

fail() { echo "FAILED: $*"; exit 1; }

PDK=${PDK:-$(ls -d "$HOME"/.ciel/ciel/sky130/versions/*/sky130A 2>/dev/null | head -1)}
[ -n "$PDK" ] && [ -d "$PDK/libs.ref/sky130_sram_macros/verilog" ] || fail "sky130A PDK not found (set PDK=)"
mkdir -p "$X/models"
MODELS=""
for m in sky130_sram_1kbyte_1rw1r_32x256_8 sky130_sram_2kbyte_1rw1r_32x512_8; do
    sed 's/parameter VERBOSE = 1 ;/parameter VERBOSE = 0 ;/' \
        "$PDK/libs.ref/sky130_sram_macros/verilog/$m.v" > "$X/models/$m.v"
    MODELS="$MODELS $X/models/$m.v"
done
echo "file list: $FILES"

check() {        # check <name> <verdict> <log>
    grep -E "^$2 (PASS|FAIL|WATCHDOG)" "$3" || true
    if ! grep -q "^$2 PASS" "$3" || grep -qE "ERROR|FAIL|TIMEOUT|WARNING" "$3"; then
        grep -E "ERROR|FAIL|TIMEOUT|WARNING" "$3" | head -10
        fail "$1 (see $3)"
    fi
}

# ---- array + rescale unit tests ----
OUT="$X" sh tb/compute/run.sh || fail "tb/compute/run.sh"

# ---- tb_edge ----
iverilog -g2005 -Wall -Wno-timescale $DEFS -s tb_edge -o "$X/tb_edge" -c "$FILES" tb/tb_edge.v $MODELS \
    || fail "tb_edge (compile)"
vvp -n "$X/tb_edge" > "$X/tb_edge.log" || fail "tb_edge (simulation)"
check tb_edge TB_EDGE "$X/tb_edge.log"
grep "coverage" "$X/tb_edge.log" || true

# ---- tb_abc_critical: every scenario ----
python3 tb/gen_abc_critical.py "$X/abc" > /dev/null || fail "scenario generation"
iverilog -g2005 -Wall -Wno-timescale $DEFS -s tb_abc_critical -o "$X/tb_abc_critical" -c "$FILES" \
    tb/tb_abc_critical.v $MODELS || fail "tb_abc_critical (compile)"
JOBS=${JOBS:-$(nproc)}
tr -d '\r' < "$X/abc/scenarios.txt" | xargs -P "$JOBS" -I{} sh -c \
    'vvp -n "$1" +sc="$2/{}.dat" > "$2/{}.log"' sh "$X/tb_abc_critical" "$X/abc" \
    || fail "tb_abc_critical (simulation)"
for sc in $(tr -d '\r' < "$X/abc/scenarios.txt"); do
    check "tb_abc_critical $sc" TB_ABC "$X/abc/$sc.log"
done

echo "ALL EXTRA TESTS PASSED ($FILES)"
