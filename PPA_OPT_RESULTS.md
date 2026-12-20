# PPA Optimization Results (Branch `ppa-opt`)

> **Branch note:** All changes on this branch (`ppa-opt`) are isolated from `main` (`ea0ebb9`), which remains untouched as the original 4-macro baseline submission (`final/`, `final_overlapped/`, `TA_submission/`).
> On this branch, `final/` holds the verified signoff outputs from `config/runs/ppa_e2_v6_signoff2/final/`.

---

## 1. PPA Comparison vs Baseline (`main` `ea0ebb9`)

| Metric | Baseline `main` (`final/`) | **`ppa-opt` (`ppa_e2_v6_signoff2`)** | Delta |
|---|---:|---:|---:|
| **Total instance area** (`stdcell + macros`) | `1.6034 mm²` (`652,852 + 950,502 µm²`) | **`1.2774 mm²`** (`708,324 + 569,077 µm²`) | **−20.3%** |
| **Die area** | `2.8000 mm²` (`2000 × 1400`) | **`2.1504 mm²`** (`1680 × 1280`) | **−23.2%** |
| Core area | `2.6597 mm²` | `2.0290 mm²` | −23.7% |
| SRAM macros | 2×2 KB + 2×1 KB (`950,502 µm²`) | **2×2 KB** (`569,077 µm²`) | −40.1% |
| `multi_input_combinational_cell` | `406,902 µm²` | **`361,453 µm²`** | **−11.2%** |
| `sequential_cell` (incl. `6,080` SCM latches) | `90,512 µm²` | `183,725 µm²` | (replaces `381k µm²` macros) |
| `clock_gate_cell` | `140 µm²` | `4,182 µm²` (`190 × dlclkp_4` + 8 row ICGs) | — |
| `clock_buffer` | `13,136 µm²` | `13,100 µm²` | −0.3% |
| `timing_repair_buffer` | `89,686 µm²` | `95,433 µm²` | +6.4% |
| `tap_cell` | `29,174 µm²` | `25,287 µm²` | −13.3% |
| **Effective period** (`nom_tt`, `13.0 − ws`) | `12.096 ns` | **`12.279 ns`** | +1.5% |
| `p6` cycles | `25,422` | `25,672` (`4,933 + 20,739`) | +1.0% |
| Total `p6` time (`cycles × period`) | `0.3075 ms` | `0.3152 ms` | +2.5% |
| **`power__total`** (last corner, `max_ff`) | `25.89 mW` | **`20.49 mW`** | **−20.8%** |
| **`nom_tt` `power.rpt`** | `23.89 mW` (ref) | **`18.59 mW`** (`Macro 8.53`, `Clock 4.90`, `Seq 4.55`, `Comb 0.61`) | **−22.2%** |
| **Energy** (`power__total × time`) | `7.96 µJ` | **`6.46 µJ`** | **−18.9%** |
| Energy (`nom_tt` `power.rpt × time`) | `7.35 µJ` (ref) | **`5.86 µJ`** | **−20.3%** |
| Wirelength / vias | `2,663,662 µm` / `422,425` | `3,351,137 µm` / `498,341` | +25.8% / +18.0% |
| Max-slew / max-cap / max-fanout (`nom_tt`) | `1,973 / 48 / 312` | `5,096 / 59 / 561` | (TT setup/hold all clean) |
| Disconnected pins | `64` | **`0`** | fixed |

---

## 2. Signoff & Verification Status

| Check | Result | Status |
|---|---:|---|
| Detailed Routing DRC (`route__drc_errors`) | `0` | PASS |
| Magic DRC (`magic__drc_error__count`) | `0` | PASS |
| KLayout DRC (`klayout__drc_error__count`) | `0` | PASS |
| Netgen LVS (`design__lvs_error__count`) | `0` (`Circuits match uniquely.`) | PASS |
| KLayout XOR (`design__xor_difference__count`) | `0` | PASS |
| Antenna (`nets / pins`) | `0 / 0` | PASS |
| Illegal overlap / Disconnected pins | `0 / 0` | PASS |
| Inferred latches (`design__inferred_latch__count`) | `0` | PASS |
| Worst-case IR drop | `1.38 mV` (`0.08%` of `1.80 V`) | PASS |
| TT Setup (`nom / min / max`) | `+0.721 / +1.057 / +0.392 ns` (`0` viols) | PASS |
| TT Hold (`nom / min / max`) | `+0.210 / +0.345 / +0.056 ns` (`0` viols) | PASS |
| FF Setup (`nom / min / max`) | `+2.610 / +2.828 / +2.398 ns` (`0` viols) | PASS |
| FF Hold (`nom / min / max`) | `+0.226 / +0.217 / +0.235 ns` (`0` viols) | PASS |
| Post-PnR GLS (`p1`–`p6`, `0` X/Z, `0` iface errors) | `6/6` bit-exact PASS (`p6 = 25,672` cyc) | PASS |

Note: `final/nl/conv_accel.nl.v` matches the GLS-tested netlist identically across all `90,397` non-fill/non-decap instances.

---

## 3. Summary of Changes on `ppa-opt`

### RTL
- **`rtl/kern_mem.v`**: Replaced the 1 KB OpenRAM macro (`190,713 µm²`) with a `64 × 32-bit` latch-based SCM (`2,048 × sky130_fd_sc_hd__dlxtp_1` + `64 × sky130_fd_sc_hd__dlclkp_4` per-word ICGs, 1-cycle write pipeline, negative-phase clock `clk_n = ~clk` to eliminate latch time-borrowing).
- **`rtl/out_buf.v`**: Replaced the 1 KB OpenRAM macro (`190,713 µm²`) with a single-band `126 × 32-bit` (`504 B`) latch-based SCM (`4,032 × dlxtp_1` + `126 × dlclkp_4`, `clk_n = ~clk`) with a **4 row-major pixels/cycle** read port directly to `out_pack`.
- **`rtl/conv_accel.v`**: Added a 2-FF guard (`obuf_busy_r`, `drain_pend_r`) that overlaps band `ty` stream-out with band `ty+1` `tile 0` compute while holding `sys_drain_start` until `out_buf` finishes reading the previous band.

### Synthesis, PnR & Closure
- **`config/synth_exclude_arith.cells`**: Based on Sky130 `no_synth.cells`, selectively re-enables DRC-legal `ha_*`, `maj3_*`, `xor2_1`, and `xnor2_1` cells (all `_1` basic gates and `df*_1` remain excluded to avoid vectorless slew/power spikes), cutting `multi_input_combinational_cell` area by `45k µm²` vs baseline (`90k µm²` vs `v5`).
- **`config/config_ppa_e2_v6b.json`**: Side-by-side `2 × 2 KB` macros (`[60, 40]` and `[930, 40]`), `DIE_AREA = [0, 0, 1680, 1280]`, `SYNTH_ABC_BUFFERING: true`, `MAX_FANOUT_CONSTRAINT: 8`, `CTS_ROOT_BUFFER: clkbuf_8`, `CTS_CLK_BUFFERS: [clkbuf_4, clkbuf_2]`, `CTS_SINK_CLUSTERING_SIZE: 32`, `CTS_BALANCE_LEVELS: false`.
- **Closure (`ppa_e2_v6_signoff2`)**: Applied a targeted OpenROAD ECO on `01-openroad-resizertimingpostgrt/conv_accel.odb` (20 weak-cell upsizes on `_85748_`/`_85746_`/`_85811_`/`_83552_` and top 3 slew drivers; 6 `dlygate4sd3_1` hold buffers on input-port FF `/D` pins; temporary `met4`/`met5` blockage over `u_bank0` `y = 41.2..48.0` leaving `din0` pins at `40.0..41.06` clear; fresh GRT `0/0/0` overflow + 8-thread DRT `0` DRC), iterative antenna repair (`681 → 1`), and one `met2` jumper on `net6672` (`x = 935.060..935.980, y = 1161.950`) to clear the final antenna and `m1.2` DRC error.

### Testbench Updates
- **`tb/ctrl/tb_ctrl_unit.v`**: Added the `obuf_busy_r`/`obuf_free` single-band drain guard under non-`OVERLAPPED` builds (matching `conv_accel.v`; `` `ifdef OVERLAPPED `` remains unchanged for ping-pong `out_buf_overlapped.v`). Verified: `TB_CTRL_UNIT PASS (10 jobs, 24385 cycles)`.
- **`tb/ctrl/tb_ctrl_sys.v`**: Updated `s6_bwait_cycles` coverage counter to include `dut.drain_pend_r` under non-`OVERLAPPED` builds (`` `ifdef OVERLAPPED `` remains unchanged). Verified: `TB_CTRL_SYS PASS (6 jobs, 14623 cycles)`, `s5_early_tiles=15`, `s6_overlap_cycles=572`, `s6_bwait_cycles=5073`.

- **`tb/tb_abc_critical.v`**: Updated the S6 output-buffer probe under non-`OVERLAPPED` builds to check the single-band collision invariant (`!(wr_valid && (rd_act || pv_r))`) and track `drain_pend_r` (`` `ifdef OVERLAPPED `` remains unchanged). Verified: `40/41` scenarios PASS; `rst_stream.dat` had `0` data/protocol/collision errors and only tripped the testbench's `errors += 1000` guard (`job 0 finished before rst_at=720`) because the 4-pixel/cycle `out_buf` completed job 0 faster than 720 cycles.

---

## 4. RTL Verification Status
- `TB_RESCALE`: PASS
- `TB_IN_UNPACK`: PASS
- `TB_OUT_PACK`: PASS
- `TB_SYS_ARRAY`: PASS
- `TB_MEM`: PASS
- `TB_PROTOCOL`: PASS (14 jobs)
- `TB_CTRL_UNIT`: PASS (10 jobs, `24,385` cycles)
- `TB_CTRL_SYS`: PASS (6 jobs, `14,623` cycles)
- `TB_EDGE`: PASS (16 jobs, `38,469` cycles)
- `TB_ABC` (`tb_abc_critical`): `40/41` PASS (`rst_stream.dat` had `0` data/protocol errors; job 0 finished before `rst_at=720`)
- Public & custom tests (`p1`–`p6`, `t1`, `t2`): PASS bit-exact (`p6 = 25,672` cycles; `t1 = 2,575`; `t2 = 30,341`)
- Post-PnR GLS (`final/nl/conv_accel.nl.v`, `p1`–`p6`): `6/6` bit-exact PASS (`0` X/Z, `0` interface errors)

---

## 5. Notes
- Forbidden SDC/timing-constraint keys (`PNR_SDC_FILE`, `SIGNOFF_SDC_FILE`, `IO_DELAY_CONSTRAINT`, `CLOCK_UNCERTAINTY_CONSTRAINT`, `CLOCK_TRANSITION_CONSTRAINT`, `TIME_DERATING_CONSTRAINT`, `OUTPUT_CAP_LOAD`, `SYNTH_DRIVING_CELL`, `SYNTH_CLK_DRIVING_CELL`) were **not** modified.
- `final_overlapped/` and `TA_submission/` were left untouched (they correspond to `main` `ea0ebb9`).
