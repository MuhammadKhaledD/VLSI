# revision.md: final audit and optimization pass of `conv_accel`

Running log, updated after every step. Newest state is always in **Resume Point** at the bottom.

- Started: 2026-12-07. Repo HEAD at start: `d7b2ff9` (`main`), working tree clean except untracked `syn_results/`.
- Baseline = teammate's full run in `syn_results/` (LibreLane 3.0.14, tag `full`, `CLOCK_PERIOD` 13.0, overrides
  `MAX_TRANSITION_CONSTRAINT=0.8`, `GRT_ALLOW_CONGESTION=true`).
- Rules for this pass: RTL sims and partial runs only (`--to` a mid-PnR STA step, run folders in `/mnt/d/vlsi_runs/`,
  `-j 2` at most). No full PnR, detailed routing or signoff. Nothing is pushed to `main` before review.

---

## 1. Phase 1: audit findings

### 1.1 Grading rules (from `project.pdf`, pages 29-31)

| Item | Exact rule |
|---|---|
| Correctness (10) | GLS (no delays) of `final/nl/conv_accel.nl.v` with the kit testbench, public + hidden tests. Marks = 10 × passed / all |
| PPA (4) | Passes all tests **and clean flow**: 1 + time + area + energy. Fails a public test **or no clean flow: 0** |
| Each PPA axis | vs the best fully correct design: ≤1.25× → 1, ≤2× → 0.75, ≤4× → 0.5, beyond → 0.25 (step function) |
| Time | cycles × (`CLOCK_PERIOD` − `timing__setup__ws__corner:nom_tt_025C_1v80`); cycles of 2 jobs, N=64/K=3 + N=64/K=16 (= p6) |
| Area | `design__instance__area__stdcell` + `design__instance__area__macros` (die area not counted) |
| Energy | `power__total` × Time |
| Quality (2) | Missing critical file (RTL, files.f, config, `final/`, `docs/design.md`): −2; format problem / absolute path: −1 each |
| Flow | LibreLane 3.0.14; every check run (Magic + KLayout DRC, LVS, antenna, XOR); each waiver justified in `docs/design.md`; timing at TT only |

Consequences that matter for decisions below:
- The score is **not** a product A×T×P. Each axis is a separate step function against the (unknown) best team; energy already contains time.
- `power__total` is a vectorless estimate **at the constraint clock** (`CLOCK_PERIOD`), while Time uses the *achieved* period
  `CLOCK_PERIOD − ws`. Lowering `CLOCK_PERIOD` without shortening the critical path does **not** improve Time (ws shrinks by the same
  amount) but raises reported power ∝ 1/`CLOCK_PERIOD`, so Energy gets *worse*. The teammate's suggestion "lower to ~11.5 ns for a
  better Time score" would cost about +13 % energy for ~0 % time unless the paths themselves get faster.
- The worst path can be a **half-cycle** path (SRAM read data, see 1.4). For such a path, graded period = `CLOCK_PERIOD`/2 + d.

### 1.2 Spec compliance checklist

| Requirement | Status | Evidence |
|---|---|---|
| Top `conv_accel`, exact port names/widths | OK | `rtl/conv_accel.v` |
| Async active-low reset; `ready`/`done`/`in_ready`/`out_valid` = 0 in reset | OK | `ready_r`, `st`, `active`, `ow_valid` all async-reset to 0 |
| Base design: `ready` only while idle | OK | `ctrl_job.v` `next_idle` |
| Valid/ready streams, `done` 1 cycle after last word | OK | `out_pack.v`, `ctrl_job.v` (`pack_done_q` guard) |
| 8×8 identical PEs, neighbour-only, 1 hop/cycle, all MACs in array | OK | `sys_array.v`, `pe.v` (`keep` on `w_out` regs so rows are not merged) |
| SRAM ≤ 8 KB, PDK macros, PDK models in sim | OK | 2×1 KB + 2×2 KB = 6 KB |
| `.lib` max_transition fix (0.5 on addr/wmask) in `config/lib/`, config points to it | OK | lines 188/225/427 of both `.lib` copies |
| Relative paths in `config/config.json` | OK | only `dir::` / `pdk_dir::` |
| `rtl/files.f` compiles in kit order | OK | `sim/run_all.sh` checks it |
| Kit testbench unchanged | OK (one harmless diff) | `tb/tb_conv_accel.v` only adds an early stop after 1,000 interface errors |
| `docs/design.md` | **MISSING** | −2 Quality if not added before submission |
| `final/` folder (copy of the submitted run's `final/`) | **MISSING** | −2 Quality if not added; must come from a run of the submitted RTL+config |
| Clean flow | **FAIL** (baseline) | TT hold −0.034 ns (nom_tt) and −0.097 ns (max_tt); flow exited with `ERROR` (deferred: Magic DRC + hold). See 1.6 |
| `config.json` reproduces the run | **NO** | the run needed `MAX_TRANSITION_CONSTRAINT=0.8` + `GRT_ALLOW_CONGESTION=true` on the command line, plus manual KLayout-DRC/GDS handling |

Status after this pass: `config.json` now holds every flow setting (C-FINAL); the TT hold violation is addressed with margin
(C-FINAL, P-FINAL: +0.245 ns after global routing); the ss/ff hold "violations" are no longer checked (`HOLD_VIOLATION_CORNERS`).
Still open, see §4: Magic DRC inside the macros, KLayout GDS handling, `docs/design.md`, `final/`.

### 1.3 Baseline (teammate's full run, `syn_results/`)

| Metric | Value |
|---|---|
| Flow | 79/79 steps, but final status `ERROR` (deferred errors: 15,963,402 Magic DRC; hold violations) |
| GLS | 6/6 pass, 0 X/Z, 0 interface errors |
| p6 cycles | 29,002 (job 0 K=3: 5,078; job 1 K=16: 23,924) |
| TT setup ws / r2r | +1.942 ns / +1.942 ns → graded period 11.058 ns |
| TT hold ws | −0.0337 ns, 1 path (nom_tt); max_tt −0.0966 ns; min_tt +0.0228 ns |
| Area | 1.5707 mm² = stdcell 620,197 + macros 950,502 µm² |
| Power | 27.48 mW (internal 22.69, switching 4.73, leakage 0.06) |
| Time / Energy | 0.3207 ms / 8.81 µJ |
| Signoff | LVS 0, antenna 0, KLayout DRC 0, XOR 0, Magic DRC 15.96 M (all inside the 4 SRAM macros) |
| TT DRV | 1,331 max-slew, 193 max-cap, 228 max-fanout violations (checkers only warn for these) |

Stdcell area breakdown (µm²): combinational 400,995 · sequential 90,449 (4,070 FFs) · timing-repair buffers 63,212 (6,806 cells)
· tap cells 29,174 (23,317) · clock buffers 15,072 · buffers 12,560 · inverters 3,473 · clock inverters 2,668 · antenna 2,455 · ICG 140.

Power breakdown (`power.rpt`, TT): **Macro 14.45 mW (56.8 %)** · Clock 5.87 mW (23.1 %) · Sequential 4.25 mW (16.7 %) · Combinational 0.86 mW (3.4 %).

### 1.4 Critical paths at TT (`max.rpt`, 1,748 endpoints reported)

Slack distribution: 25 endpoints < 2.2 ns, 70 in 2.2-2.5, 179 in 2.5-3, 378 in 3-4, 1,096 ≥ 4. Three path classes make up the top 25:

| # | Path | Type | Slack | Data path | Notes |
|---|---|---|---|---|---|
| A | `u_img_mem` write column `wx`/`lane0` (`_85128_`) → split/shift logic → `din0` of bank1/bank0 | full cycle | +1.942 | 9.70 ns | 3 `clkdlybuf4s25_1` **delay cells used as fanout buffers** = 2.4 ns; long wire to the macro 0.74 ns |
| B | `u_img_mem.u_bank1/dout1` → capture registers `cap_r` (`_848xx_`, `_849xx_`) | **half cycle** (`dout` is `falling_edge` in the `.lib`) | +1.950 | 4.31 ns from `clk1` | wire buffers 1.4 ns + 2 delay-cell fanout buffers 1.84 ns; true min period for this path ≈ 9.1 ns |
| C | feeder weight-queue reg (`_83252_`, dfrtp) → `w_pv`/`w_clr` logic → 192 PE clear-mux selects → `acc_r` | full cycle | +1.967 | 10.4 ns | ~7 delay-cell fanout buffers (`clkdlybuf4s25_1`, `dlymetal6s4s_1`) ≈ 4.8 ns of the path |

Common cause: the resizer's `repair_design` builds fanout trees from `clkdlybuf4s*`/`dlymetal6s*` delay cells (0.5-1.0 ns each).
These cells are in the PDK's `no_synth.cells` (not used by synthesis) but only `clkdlybuf4s15_1`/`clkdlybuf4s18_1` are in
`drc_exclude.cells`, so PnR may use the rest.

### 1.5 Hold violation

- Path `_84396_/Q → _84244_/D`: PE row 0 → PE row 1 (vertical hop, dfrtp → dfrtp = a valid bit), already one `dlygate4sd3_1` (hold5148).
- Root cause: each PE row has its own ICG and CTS builds a separate tree per gated net. Launch latency (row 0) 2.62 ns, capture
  latency (row 1) 3.45 ns: ~0.8 ns inter-row skew on a path with no logic. The same skew explains most of the **1,878 hold buffers**
  (vertical hops: 8×8×(8 + 1 + 24) = 2,112 FF→FF paths cross row clocks).
- Why the default flow missed it: the only hold repair is `ResizerTimingPostCTS` with `PL_RESIZER_HOLD_SLACK_MARGIN` = 0.1 ns on
  placement-estimated parasitics. **`RUN_POST_GRT_RESIZER_TIMING` defaults to false in LibreLane 3.0.14**, so
  `GRT_RESIZER_HOLD_SLACK_MARGIN` alone has no effect. Post-route the path lost ~0.13 ns (nom_tt) / ~0.2 ns (max_tt).

### 1.6 Flow / config findings

1. `MAX_TRANSITION_CONSTRAINT` 0.5 makes `RepairDesignPostGPL` loop (teammate, ~25 GiB); 0.8 works. Not in `config.json`. (PDK default 0.75.)
2. `GRT_ALLOW_CONGESTION` needed (2 overflow edges, met2/met3); detailed routing then had 0 DRC. Not in `config.json`.
3. Resizer corners: `ResizerStep` uses `RSZ_CORNERS or STA_CORNERS` = all 9 corners. Post-CTS it found **1,511 setup endpoints, all at
   the ss corners**, upsized 4,276 gates, inserted 240 buffers, never met timing ("Unable to repair all setup") and took 27 min.
   Hold repair also targets ff corners. The spec judges timing at TT only, and the SRAM `.lib` is TT-only at every corner.
4. `Checker.HoldViolations` checks **all 9 corners** (`corner_override = ["*"]`), while setup checks `*tt*` only. The ss/ff hold
   "violations" (TT SRAM model at every corner) therefore give a deferred `ERROR` even when TT is clean. `HOLD_VIOLATION_CORNERS` sets it.
5. Magic DRC: 15,963,402 errors, all inside the OpenRAM macros; KLayout DRC 0. Needs a waiver in `docs/design.md` (or
   `MAGIC_DRC_USE_GDS: false`, which checks macros as LEF abstracts; this is a decision for the team, not applied here).
6. KLayout DRC could not read Magic's GDS (25 top cells); the teammate used the KLayout GDS manually. `PRIMARY_GDSII_STREAMOUT_TOOL:
   "klayout"` would make this the flow's own behaviour (not testable here: signoff steps are off-limits in this pass).

### 1.7 Power findings

- The SRAM `.lib` charges clock-pin internal energy on **every** edge whatever `csb` is (`when: csb` and `when: !csb` have the same
  value): 13.81 pJ per edge per pin (2 KB macro), 9.59 pJ (1 KB macro). 8 clock pins → 14.4 mW at 13 ns = 53 % of `power__total`,
  independent of how often the memories are used.
- A port whose clock is tied off costs nothing in this model (and physically saves the port's precharge/decoder power).
  `kern_mem` reads (feeder) and writes (load) never overlap: weights are read only after `kern_loaded`, and the next job's kernel is
  written only after `done`. Moving the reads to port 0 and tying `clk1` would save 2 × 9.59 pJ × 2 edges / 13 ns ≈ **1.48 mW (−5.4 %)**.
- The `img_mem` banks' `clk1` (≈4.25 mW together) could be removed only by sharing port 0 between load writes and reads (costs cycles
  during load). `out_buf` needs both ports for S6.
- Clock gating is not credited by vectorless power (a gated clock is still `clk` at full activity), so the per-row ICGs mainly save
  area (no enable muxes) and cost hold buffers (1.5).

### 1.8 Area findings

- Macros are 60.5 % of the scored area. Removing a macro (plan S8-A) is the only large lever and conflicts with S6. Not attempted here.
- Tap cells 29.2k µm² (4.7 % of stdcell) scale with the free core area (2000×1400 die, stdcell utilisation 36 %).
- Timing-repair buffers 63.2k µm² + hold buffers (1,878) are partly caused by the ss-corner repair and the inter-row clock skew.

### 1.9 Cycle findings

- Job 0 (K=3, 5,078 cycles): output streaming is 1 pixel/cycle (`out_buf` reads one byte per access, column-major storage), so 3,844
  output pixels need ≥ 3,844 cycles: output-bound.
- Job 1 (K=16, 23,924 cycles): 49 tiles × 488 cycles; ideal feed + drain = 375 + 16 = 391 → ~97 cycles/tile of stalls. Pixel feed needs
  6 words per column per kernel row (L = 23 cycles) = 48 words / 23 cycles > 2 words/cycle (one read port per bank).
  Image port 0 is idle after load (~96 % of job 1).

### 1.10 Ranked opportunities (before experiments)

| ID | Change | Axis | Est. gain | Risk |
|---|---|---|---|---|
| C1 | Mandatory config: `MAX_TRANSITION_CONSTRAINT` 0.8, `GRT_ALLOW_CONGESTION`, hold margins + `RUN_POST_GRT_RESIZER_TIMING` | clean flow | removes PPA = 0 risk | low |
| C2 | `RSZ_CORNERS` = TT variants; `HOLD_VIOLATION_CORNERS` = `*tt*` | area, power, runtime, clean exit | fewer upsized gates / hold buffers | low |
| R1 | `kern_mem`: reads on port 0, `clk1` tied off | power, energy | −1.48 mW (−5.4 %) | low-med |
| R2 | Critical paths A/B/C (register `img_mem` write split, simplify `w_pv`/`w_clr`) | time | ≤ −4 % unless all three classes go | med |
| R3 | `img_mem` reads on port 0 after load (more read bandwidth) | cycles (K=16) | needs stall counters first | med-high |
| R4 | One ICG for the whole array instead of 8 (inter-row skew) | hold buffers, area | needs a run to measure | med |

Outcome: C1 + C2 → C-FINAL (kept, with setup margins added after P-C2); R1 kept; R2 not needed (excluding the delay cells removed
most of the A/B/C path delay, and the remaining three path classes are within 0.18 ns of each other); R3 kept (with the R3t
timing rewrite); R4 reverted.

---

## 2. Experiment log

Scratch simulation folders named below (`sim/out_r1/`, `sim/out_r4/`, `sim/out_stall/`, `sim/out_gls_syn/`, `sim/out_r3t/`)
were deleted at 22:45 after their results were logged here; partial-run reports stay in `/mnt/d/vlsi_runs/p_*`.

| # | Date/time | Change (files / lines / params) | RTL sim | Partial PnR (step) | Clock / ws / hold | Area (µm²) | Power | Time / Energy | Verdict |
|---|---|---|---|---|---|---|---|---|---|
| B0 | 12-07 | Baseline, teammate full run (`syn_results/`) | GLS 6/6, 29,002 | full flow | 13.0 / +1.942 / −0.034 | 620,197 + 950,502 | 27.48 mW | 0.3207 ms / 8.81 µJ | reference |
| S0 | 12-07 18:45 | Setup: branch `audit/final-pass` from `d7b2ff9`; symlink `config/runs -> /mnt/d/vlsi_runs` (in `.git/info/exclude`) | – | – | – | – | – | – | infra |
| B0-sim | 12-07 18:50 | RTL regression of HEAD (`JOBS=2 sh sim/run_all.sh`, log `sim/out/regress_B0.log`, 50.6 min) | **ALL PASS**: unit TBs 8/8 (TB_MEM 78,006 cyc, TB_SYS_ARRAY 5,849); top level 19/19 (p1 404, p2 815, p3 2,983, p4 383/4,189/404, p5 1,526, p6 5,078 + 23,924 = 29,002) | – | – | – | – | – | reference |
| P-B0 | 12-07 18:50 | Same-step reference: HEAD config + `-c MAX_TRANSITION_CONSTRAINT=0.8 -c GRT_ALLOW_CONGESTION=true`, `--to OpenROAD.STAMidPNR-2` (STA after `ResizerTimingPostCTS`, placement parasitics, nom_tt only), tag `p_B0`, 61 min | – | STAMidPNR-2 | 13.0 / **+3.434** / hold **+0.277** (graded 9.566 at this step; final run 11.058 → mid-PnR is ~1.5 ns optimistic, compare same steps only) | 611,164 + 950,502; hold buffers 1,515, setup buffers 197, timing-repair 6,370 cells / 58,866 µm² | 23.71 mW | (step-only) | reference. Resizer post-CTS took **52.7 min**: 9 corners, 4,782 cells upsized, "Unable to repair all setup violations" (ss). Top paths at this step: B (`dout1` → `cap_r`, half cycle) with 0.88 ns of `clkdlybuf4s25_1` per path |
| R1 | 12-07 19:05 | `rtl/kern_mem.v`: kernel reads moved to macro port 0 (`addr0 = wr_en ? waddr : rd_idx[7:2]`, `csb0 = ~(wr_en\|rd_req)`, `web0 = ~wr_en`), port 1 off (`clk1 = 1'b0`, `csb1 = 1`, `addr1 = 0`), `rd_wgt` from `dout0`; sim-only check that read and write never coincide | quick check in `sim/out_r1/`: `files.f` compiles; TB_MEM PASS (78,006 cyc, = B0); p1-p5 PASS (p1 404, p2 815, p3 2,983, p4 383/4,189/404, p5 1,526), 0 ERROR lines | measured in P-RTL / P-FINAL | | | −1.26 mW at the same step (estimate was −1.48) | | **KEEP** (no cycle change; the read/write-overlap check never fired in any regression) |
| P-C2 | 12-07 19:53 | HEAD RTL (wt_base) + `config/exp_c2.json` (see C2-cfg below), `--to OpenROAD.STAMidPNR-3`, tag `p_C2`, **20.5 min** total (post-CTS resizer 57 s instead of 52.7 min) | – | STAMidPNR-2 (post-CTS rsz) / STAMidPNR-3 (post-GRT rsz) | 13.0 / **+0.748** / +0.199 → post-GRT **+0.418** / +0.137 | 593,219 → 594,165; hold buffers **406** (B0: 1,515); timing-repair 4,593 cells / 45,096 µm² | 23.73 → 23.94 mW | (step-only) | **REVERTED as a whole.** Hold: fixed with margin (good). Area: −18k µm² vs P-B0 at the same step. But setup ws **−2.69 ns** vs P-B0 at the same step: a TT-only resizer stops once TT slack ≥ 0.05, while B0's all-corner resizer (chasing ss) upsized 4,782 cells that also sped up TT. Worst path: feeder `_85307_` → PE with 8 × `clkdlybuf4s25_1` = 4.18 ns. Post-GRT resizer ran (2.6 min) and found nothing to fix. 150 nom_tt max-slew warnings post-GRT (B0 post-CTS: 11) |
| P-C3a | 12-07 20:15 | HEAD RTL (wt_base) + `config/exp_c3.json` = C2 + `EXTRA_EXCLUDED_CELLS` [`clkdlybuf4s*`, `dlymetal6s*`], to `STAMidPNR-3`, tag `p_C3a` | – | STAMidPNR-1 / -2 (post-CTS rsz) | 13.0 / +1.885 → **+1.889** / hold +0.200 | 567,051 → **571,676** (−39.5k vs P-B0 same step, −21.5k vs C2); timing-repair 4,864 cells / **23,504 µm²** (C2 45,096); hold buffers 462 | 23.78 mW; post-GRT 23.99 mW | (step-only) | **Post-GRT (STAMidPNR-3): setup +1.596, hold +0.098, stdcell 572,544** (2 hold buffers added post-GRT; the GRT hold margin 0.1 is just met, so it gives no post-route reserve). KEEP the exclusion (area −39.5k at the same step, no delay cells in any path); setup still needs a margin (C3b). Delay cells gone from all paths. Worst path still feeder `_85307_` (weight-queue head) → mux select → PE multiplier → `acc_r`: 12 buffer stages (`buf_1` / `clkbuf_4` chain, 4.6 ns) because the TT-only resizer does nothing once slack > 0.05. Slack histogram at this step: 35 endpoints < 3 ns, 98 < 3.5, 274 < 4 (P-B0: 6 < 3.5, 114 < 4) |
| C3b-cfg | 12-07 20:28 | `config/exp_c3b.json` = C3 + `PL_RESIZER_SETUP_SLACK_MARGIN` 4.0 + `GRT_RESIZER_SETUP_SLACK_MARGIN` 3.5 (TT-only resizer told to optimise TT setup to 4.0 / 3.5 ns slack, i.e. a 9.0 / 9.5 ns period, without changing `CLOCK_PERIOD` and so without changing the power normalisation) | – | – | | | | | config |
| P-C3b | 12-07 20:37 | HEAD RTL (wt_base) + `config/exp_c3b.json`, to `STAMidPNR-3`, tag `p_C3b`, 28 min | – | STAMidPNR-2 / STAMidPNR-3 | 13.0 / **+3.910** / +0.200 → post-GRT **+3.623** / +0.116 (graded 9.377 at this step) | **572,150** → 573,311 (vs P-B0 611,164 at STAMidPNR-2: **−39.0k**); hold buffers 462; timing-repair 4,872 cells / 23,653 µm² | 23.78 → 23.99 mW (P-B0 23.71) | (step-only) | **KEEP.** Post-CTS resizer: 213 cells upsized, 8 buffers, 11 pin swaps (B0: 4,782 upsized, 197 buffers, 52.7 min); stops at 3.91 ("unable to repair all", fine). Post-GRT resizer: no setup endpoint below 3.5, no hold below 0.1. Worst paths now the half-cycle `dout1` → `cap_r` reads (2.45 ns data path, no delay cells); one PE row-to-row setup path carries a 0.72 ns `dlygate4sd3_1` hold buffer (R4 targets those) |
| C2-cfg | 12-07 19:10 | Prepared `config/exp_c2.json` (git-excluded) = `config.json` + `MAX_TRANSITION_CONSTRAINT` 0.8, `GRT_ALLOW_CONGESTION` true, `RSZ_CORNERS` = [nom/min/max_tt_025C_1v80], `HOLD_VIOLATION_CORNERS` ["*tt*"], `PL_RESIZER_HOLD_SLACK_MARGIN` 0.2, `RUN_POST_GRT_RESIZER_TIMING` true, `GRT_RESIZER_HOLD_SLACK_MARGIN` 0.1. Checked in LibreLane 3.0.14 source: `RSZ_CORNERS` takes full corner names (no wildcards); `HOLD_VIOLATION_CORNERS` takes wildcards | – | used by P-C2 | | | | | config (P-C2 reverted; hold parts kept in C-FINAL) |
| R4 | 12-07 19:25 | `rtl/sys_array.v`: the 8 per-row `dlclkp_1` gates (all with the same enable `cg_en`) replaced by **one** gate `u_icg` → `arr_clk` for all 64 PEs; header comment updated; `rtl/pe.v` comments "row clock" → "array clock". Why: 8 gated nets = 8 separate CTS trees, ~0.8 ns row-to-row skew; the 7 row boundaries × 8 columns × 33 bits (pixel 8 + valid 1 + acc 24) = 1,848 row-to-row paths ≈ the 1,878 hold buffers of B0 | quick check in `sim/out_r4/` (R1+R4): TB_SYS_ARRAY PASS (5,849 cyc, = B0), TB_MEM PASS, p1-p5 PASS, same cycles as R1 | P-RTL | | hold buffers 462 → 210, but see P-RTL | | | | **REVERTED** (21:35, see P-RTL and R4-rev) |
| A1 | 12-07 19:20 | Analysis of B0 `max.rpt` (scratchpad `paths.py`): delay cells in the top paths. A (`lane0` → `din0`): 10.07 ns data path, 2.41 ns in 3 × `clkdlybuf4s25_1`. B (`dout1` → `cap_r`, half cycle): 4.31 ns, 1.84 ns in 2 × `clkdlybuf4s25_1`; the macro's own clk→dout is only 0.38-0.53 ns (`.lib`). C (`_83252_` feeder → PE clear mux): 10.85 ns, **5.86 ns** in 8 `clkdlybuf4s*` + 1 `dlymetal6s4s_1`. Estimate without delay cells: A ≈ 8.2, B ≈ 2.8 (graded 6.5 + ~3.05), C ≈ 5.5 ns → graded period ≈ 9.5 ns at `CLOCK_PERIOD` 13 (B-limited) | – | – | – | – | – | – | analysis |
| A2 | 12-07 19:31 | p6 stall measurement (R1+R4 RTL, sim-only monitor `stall_mon.v` as a second top, nothing in `rtl/` changed): job 0 (K=3) 5,078 cyc = 2,368 compute (64 tiles × 37) + 754 pixel stall + 1,892 feeder idle (output-bound: 3,844 pixels at 1/cycle) + 64; job 1 (K=16) 23,924 cyc = 18,375 compute (49 × 375) + **3,977 pixel stall (81/tile)** + 1,523 idle + 49; weight stalls 0. Image read requests in job 1: 52,224 request-cycles, 39,158 granted (25 % refused: one read port per bank). p6 PASS, 29,002 cycles (= B0) | p6 PASS 5,078 + 23,924 | – | – | – | – | R3 could save up to ~3,900 cyc (−13 %) | analysis |
| R3 | 12-07 19:45 | **Developed in a separate tree** `/home/eladl/vlsi/wt_r3` (= project tree with R1+R4). `rtl/img_mem.v`: once `loaded_r` = 1 (no write accepted or pending until the next `job_start`), macro **port 0 of each bank also serves reads**: second winner per bank = same rule (urgent first, lowest channel) among the bank's other requests; `web0 = loaded_r`, `csb0`/`addr0` muxed by `loaded_r`; grant registers `hq_v*/hq_c*`; `rq_ready` includes port-0 grants; `cap_r` loads through an AND-OR select of the 4 read ports (at most one select per channel); sim-only checks (port 0 read+write in one cycle, channel granted twice). `tb/tb_mem.v` arbitration check updated to the new contract (grants per bank ≤ 1 while loading, ≤ 2 once loaded; a bank uses min(requests, ports)) | quick: TB_MEM PASS (69,727 cyc vs 78,006), TB_SYS_ARRAY PASS, p1 384 (404), p2 772 (815), p3 2,913 (2,983), p4 383→381 / 4,189→**3,535** / 404→384, p5 1,520 (1,526), all PASS. **Full regression (`wt_r3/sim/out/regress_R3.log`, 52 min): ALL PASS**, unit TBs 8/8, top level 19/19; **p6 = 4,646 + 20,776 = 25,422 cycles (−3,580, −12.3 % vs 29,002)** | P-RTL (timing issue) → R3t → P-FINAL | | | | | **KEEP** (with the R3t timing rewrite) |
| P-RTL | 12-07 21:05 | Project tree (R1+R3+R4) + `config/exp_c3b.json`, to `STAMidPNR-3`, tag `p_RTL`, 27 min | (RTL sims above) | STAMidPNR-2 / STAMidPNR-3 | 13.0 / +3.872 / +0.200 → post-GRT **+2.706** / (hold ≥ 0.1, 29 post-GRT hold buffers) | 569,305 → 570,935; hold buffers **210** (C3b 462); clock buffers 800 (C3b 933) | 22.4 → **22.73 mW** (C3b 23.99: −1.26 mW = R1) | (step-only) | **R4 REVERTED, R3 needs a timing fix.** (1) With one array clock, Yosys merged the identical weight-pipeline flops (`w_out`, `w_valid_out`, `w_clr_out`) of rows 1-7 into row 0 (synthesis: `dfrtp` 747→637, `dfxtp` 3,322→2,880, −552 flops): one flop then drives 8 rows, which breaks the neighbour-only per-PE pipeline the team protected with `keep` (the per-row clocks were what kept them apart; `keep` on the reg/wire does not stop `opt_merge`), and slowed the MAC paths (8× fanout). Functionally equal, so every sim passed: only the netlist shows it. (2) New worst path post-GRT: feeder `n_q` → `rq_valid` → first pick → mask → **second pick → 3-bit index → 8:1 address mux** → `addr0` of bank 1 (9.3 ns) |
| S-RTL | 12-07 20:40 | Synthesis-only run of the project tree (R1+R3+R4, `config/config.json`, `--to Yosys.Synthesis`, tag `p_syn_rtl`) | Verilator lint 0 errors / 47 warnings (= HEAD: power-pin `PINMISSING` on instantiated cells); synth check errors 0 | synthesis | – | synth cell area **490,731** (HEAD 498,880, −8.1k); 47,857 instances (HEAD 47,615) | – | – | OK. **Post-synthesis gate-level sim** (kit TB, `-DFUNCTIONAL -DUNIT_DELAY=#1`, sky130 cell models, PDK SRAM models, as in HANDOFF step 2; `sim/out_gls_syn/`): **p1, p2, p4, p5 PASS (4/4)**, cycles identical to RTL (384, 772, 381/3,535/384, 1,520), 0 interface errors, 0 X/Z output words |
| C3-cfg | 12-07 19:22 | Prepared `config/exp_c3.json` = C2 + `EXTRA_EXCLUDED_CELLS` ["sky130_fd_sc_hd__clkdlybuf4s*", "sky130_fd_sc_hd__dlymetal6s*"] (PnR `set_dont_use`; synthesis already excludes them via the PDK `no_synth.cells`, so the netlist is unchanged). `dlygate4sd*` stay available for hold repair | – | used by P-C3a | | | | | config (kept in C-FINAL) |
| R4-rev | 12-07 21:35 | `git checkout HEAD -- rtl/sys_array.v rtl/pe.v`: the 8 per-row ICGs of HEAD are back. Project tree = R1 + R3 (+ `tb/tb_mem.v`). Lesson for later: a single array clock is only safe if the weight-pipeline flops are instantiated cells or carry an attribute that `opt_merge` honours; not worth the risk now | (re-checked with R3t below) | – | – | – | – | – | reverted |
| R3t | 12-07 21:40 | `rtl/img_mem.v` read arbitration rewritten for timing, **same policy**: both winners per bank computed in parallel as one-hot vectors (`win1`/`win2` from `low1`: U = urgent requests, N = the others; first = lowest of U if U ≠ 0 else lowest of N; second = 2nd-lowest of U if \|U\| ≥ 2, lowest of N if \|U\| = 1, else 2nd-lowest of N); both read addresses as AND-OR selects over the one-hot vector (`raddr`), no 3-bit index on the address path; `enc8` only feeds the grant registers; `rq_ready[i] = f_b0[i] \| f_b1[i] \| loaded_r & (s_b0[i] \| s_b1[i])`; old `pick` function removed. **Exhaustive equivalence check** (scratchpad `eq_arb.v`, new `img_mem` vs the previous R3 file renamed, stub SRAMs, `loaded_r` forced 0/1): all 256 × 256 (`rq_valid`, `rq_urgent`) pairs × 4 bank splits × random addresses = **524,288 vectors, 0 mismatches** on `rq_ready`, every macro `csb`/`web`, `addr` when selected, and the next grant-register values; one-hot and no-overlap properties hold; a mutated `win2` is caught at the first vector (TB is sensitive) | quick sims (`sim/out_r3t/`, R1+R3+R3t, HEAD `sys_array`/`pe`): TB_MEM PASS (69,727 cyc, = R3), TB_SYS_ARRAY PASS (5,849, = B0); p1 384, p2 772, p3 2,913, p4 381/3,535/384, p5 1,520: **5/5 PASS, cycles identical to R3**, 0 ERROR lines. Full regression: see REG-FINAL | P-FINAL | | | | | **KEEP** |
| C-FINAL | 12-07 21:50 | **`config/config.json` finalised** (was: `MAX_TRANSITION_CONSTRAINT` 0.5, nothing else below): `MAX_TRANSITION_CONSTRAINT` **0.8**; `GRT_ALLOW_CONGESTION` **true**; `RSZ_CORNERS` [nom/min/max_tt_025C_1v80]; `HOLD_VIOLATION_CORNERS` ["\*tt\*"]; `EXTRA_EXCLUDED_CELLS` [`clkdlybuf4s*`, `dlymetal6s*`]; `PL_RESIZER_SETUP_SLACK_MARGIN` 4.0; `PL_RESIZER_HOLD_SLACK_MARGIN` **0.3**; `RUN_POST_GRT_RESIZER_TIMING` **true**; `GRT_RESIZER_SETUP_SLACK_MARGIN` 3.5; `GRT_RESIZER_HOLD_SLACK_MARGIN` **0.25**. Hold margins above C3b's 0.2 / 0.1 because B0's violating path lost ~0.13 ns (nom_tt) / ~0.2 ns (max_tt) between post-CTS and post-route (1.5); with ≥ 0.25 after GRT the expected sign-off TT hold is ≥ ~+0.1 (nom) / ≥ ~+0.05 (max). Valid JSON, 30 keys | – | P-FINAL started 21:52 (`p_FINAL`, project tree, `config/config.json`, to `STAMidPNR-3`, `-j 2`); `p_RTL` design views of steps < 43 deleted (reports, logs, metrics kept) | | | | | config |
| P-FINAL | 12-07 22:09 | **Final candidate:** project tree (R1 + R3 + R3t, HEAD `sys_array`/`pe`) + final `config/config.json` (C-FINAL), `--to OpenROAD.STAMidPNR-3`, tag `p_FINAL`, 17 min | (quick sims PASS; regression running) | STAMidPNR-2 / STAMidPNR-3 | 13.0 / **+3.846** / hold **+0.299** → post-GRT **+3.565** / hold **+0.245** (nom_tt; graded 9.435 at this step) | synth 508,127 (HEAD 498,880: +9.2k = R1+R3+R3t); 595,382 → **596,566**; post-CTS: 1,567 upsized, 73 buffers, **1,487 hold buffers** (C3b 462); post-GRT: 2 hold buffers; timing-repair 6,381 cells / 37,815 µm² (C3b 23,653) | 22.54 → **22.78 mW** | (step-only, see §3) | **KEEP (final).** Same step vs P-B0 (STAMidPNR-2): setup +0.41 ns, hold +0.299 vs +0.277 but now at all TT corners with post-GRT repair, stdcell **−15.8k**, power **−1.17 mW**. vs P-C3b (HEAD RTL): +23k stdcell = +9.2k RTL (synthesis) + ~+12k hold buffers from the 0.3 / 0.25 margins; accepted, because a TT hold violation at signoff zeroes PPA. Worst paths post-GRT: (1) feeder `u_tile_feeder.whead` → weight mux select → fanout tree → PE multiply-add → accumulator, 8.89 ns full cycle (+3.565); (2) R3 arbitration → `addr` of bank 1, 8.54 ns (+3.70; was the worst at +2.706 in P-RTL, R3t fixed it); (3) half-cycle `dout1` → `cap_r` (+3.74). Three classes within 0.18 ns: no single cheap fix left. No delay cells in any path. TT DRV: 261 max-slew, 5 max-cap, 239 max-fanout warnings (B0 final: 1,331 / 193 / 228) |
| L1 | 12-07 22:17 | Lint review of P-FINAL: 0 errors, 45 warnings (HEAD: 47); one **new** warning from R3t: `VARHIDDEN` `img_mem.v:309` (input `wx` of function `raddr` hides the module's write-column reg `wx`). Fixed by renaming the function inputs `y`/`wx` → `ys`/`wxs` (no logic change). Re-checked: LibreLane lint-only run (`p_lint2`, `--to Checker.LintWarnings`): **0 errors, 44 warnings**, classes = HEAD's minus 2 `PINCONNECTEMPTY` and 1 `UNUSEDSIGNAL` (img_mem port 0 now used); exhaustive equivalence check on the renamed file: 524,288 vectors, **0 mismatches** | (the regression started 21:50 had already compiled the pre-rename file; the rename is a no-op, see the equivalence check; full regression re-run on the final files: REG-FINAL2) | lint only | – | – | – | – | KEEP |
| V1 | 12-07 22:25 | Review of the whole RTL/TB diff vs HEAD (`kern_mem.v`, `img_mem.v`, `tb_mem.v`). One gap found in the R3 sim-only check: with `loaded_r` = 1, port 0's `csb`/`addr` come only from the read side, so a write still requested then would be **dropped silently**, while the check only fired if a read happened in the same cycle. By construction no write can be pending once loaded (`wr_ready = ~c_pend & ~loaded_r`; `loaded_r` is set only when the last write, held write C included, completes), so the check is now exactly that invariant: ERROR if `loaded_r && (!csb0_0 \|\| !csb0_1)` (covers the old check). Sim-only (`ifndef SYNTHESIS`), netlist unchanged | covered by REG-FINAL2 | – | – | – | – | – | KEEP |
| REG-FINAL | 12-07 22:35 | Full RTL regression of the final RTL (R1 + R3 + R3t, HEAD `sys_array`/`pe`), `JOBS=2 sh sim/run_all.sh`, 21:50-22:35 (45.5 min), log `sim/out/regress_FINAL.log`. Compiled before the L1 rename and the V1 check (both proven no-ops for the design; re-run below) | **ALL PASS**: unit TBs 8/8 (TB_RESCALE, TB_IN_UNPACK, TB_OUT_PACK, TB_SYS_ARRAY 5,849, TB_MEM 69,727, TB_PROTOCOL, TB_CTRL_UNIT, TB_CTRL_SYS); top level **19/19** (p1 384, p2 772, p3 2,913, p4 381/3,535/384, p5 1,520, **p6 4,646 + 20,776 = 25,422**, 12 `gen_*`/`mine_*` tests); 0 ERROR lines | – | – | – | – | – | PASS |
| REG-FINAL2 | 12-07 23:33 | Full RTL regression **on the exact files committed** (after L1 + V1), `JOBS=2 sh sim/run_all.sh`, 22:36-23:33 (57 min, shared the CPU with GLS-FINAL p6), log `sim/out/regress_FINAL2.log` | **ALL PASS**: unit TBs 8/8 (TB_MEM 69,727 with the V1 check, TB_SYS_ARRAY 5,849); top level **19/19**; p1 384, p2 772, p3 2,913, p4 381/3,535/384, p5 1,520, **p6 4,646 + 20,776 = 25,422**; **0 ERROR lines** in all logs | – | – | – | – | – | **PASS** |
| GLS-FINAL | 12-07 22:38 | Gate-level sim of P-FINAL's **post-GRT netlist** (`43-openroad-resizertimingpostgrt/conv_accel.nl.v`: synthesized + resized + 1,489 hold buffers), kit TB, `-DFUNCTIONAL -DUNIT_DELAY=#1`, sky130 cell models, PDK SRAM models (HANDOFF step 2 recipe), `/tmp/gls_final/` | **p1, p2, p4, p5: 4/4 PASS**, cycles identical to RTL (384, 772, 381/3,535/384, 1,520), 0 X/Z output words, "0 interface errors" in every log; then p3 and p6 (22:38-22:50): **6/6 PASS**, p3 2,913, **p6 4,646 + 20,776 = 25,422 cycles = RTL**, 0 X/Z output words, 0 interface errors in all six logs | – | – | – | – | – | **PASS (6/6)** |
| G1 | 12-07 23:45 | **Wrap-up request.** `config/config.json`: `"PRIMARY_GDSII_STREAMOUT_TOOL": "klayout"` added (`CLOCK_PERIOD` stays 13.0). Checked in LibreLane 3.0.14 source: a PDK variable (default `magic`) the design config may override; with `klayout`, `KLayout.StreamOut` writes the primary GDS (Magic's stays as `MAG_GDS`); `KLayout.DRC` and `Magic.DRC` read the primary GDS, `KLayout.XOR` compares `MAG_GDS` with `KLAYOUT_GDS` (unchanged). This automates what the teammate did by hand in the baseline (KLayout DRC on the KLayout GDS, because Magic's GDS has 25 top cells). Config load check (`p_lint3`, lint steps only, deleted afterwards): resolved `PRIMARY_GDSII_STREAMOUT_TOOL = klayout`, lint 0 errors / 44 warnings; the only config warning is the old one for `PL_RESIZER_DESIGN_OPTIMIZATIONS` (deprecated alias of `RUN_POST_GPL_DESIGN_REPAIR`, same behaviour, left as is). `HANDOFF_RUN.md`: pre-flight grep includes the new key; Step 1 explains the KLayout primary GDS; **new Step 4** streams `drc.magic.rpt` (several GB) once and counts error boxes outside the 4 macro boxes (placement from `config.json`, sizes from the PDK LEFs: 479.78 × 397.5 µm and 683.1 × 416.54 µm), tested verbatim on a synthetic report (5 boxes, the 2 outside found); checklist and deliverables updated; the pre-flight `git log` line now expects the wrap-up commit on top (23:58). Untestable here: the streamout/DRC steps themselves (signoff) | – | config load only | – | – | – | – | KEEP |
| H1 | 12-07 21:58 | `HANDOFF_RUN.md` brought in line with this pass: run on `main` after the audit merge (top commit `Audit pass: ...`) instead of `d086b1a`; pre-flight grep of the 5 key config values; "no `-c` overrides, all settings in `config.json`"; Step 3 also prints min_tt / max_tt hold ws; checklist: hold ≥ 0 at the three TT corners, ss/ff violations expected and unchecked, KLayout DRC 0 and Magic DRC ≈ 15.96 M inside the macros (was "all 0"), p6 **25,422** (4,646 + 20,776) instead of 29,002 (confirmed by REG-FINAL); the "lower `CLOCK_PERIOD`" advice replaced by "do not lower it" with the reason | – | – | – | – | – | – | docs |
| D1 | 12-07 23:56 | **`docs/design.md` (new)**, written against the spec's list: architecture (dataflow, mapping, tiling, large kernels, 6 KB memory, controller) with the numbers behind each choice; optimisations kept (R1, R3 + R3t, C-FINAL, KLayout GDS) and reverted (R4); flip-flops per block (hierarchical Yosys run of the final RTL: total 4,164; LibreLane's flattened synthesis 4,078 + 8 ICGs); Baseline vs P-FINAL table (§3 of this file); submitted-run table with `[TBD after full signoff run]` placeholders; waivers (Magic DRC inside the 4 OpenRAM macros with the baseline evidence, hold checked at TT only, slew/cap/fanout warnings); the `.lib` side effect (tables indexed to 0.04 ns, checked in `config/lib/`); team and bonus marked `[TBD by the team]`. Every claim checked against the RTL headers, this file and the spec text; fixed while checking: post-CTS resizer time 52.7 min (P-B0), the equivalence vectors (65,536 pairs × 4 bank splits × loaded/not loaded), the 39k µm² saving (TT-only resizer + exclusion; exclusion alone 21.5k). Found, not changed: the header comment of `rtl/img_mem.v` (lines 30-31) still describes one read port per bank (S1); the R3 behaviour is documented in the body (line 254) | – | – | – | – | – | – | docs |

---

## 3. Baseline vs optimized (filled at the end)

Full PnR / signoff was off-limits in this pass, so the comparison has three parts: exact cycle counts (RTL simulation),
measured partial-PnR numbers at the **same step** for baseline and final, and a projection to signoff that is labelled as such.

**3.A Cycles (exact, RTL simulation; must match GLS)**

| Test | Baseline (B0) | Final | Change |
|---|---|---|---|
| p6 job 0 (N=64, K=3) | 5,078 | 4,646 | −8.5 % |
| p6 job 1 (N=64, K=16) | 23,924 | 20,776 | −13.2 % |
| **p6 total (graded)** | **29,002** | **25,422** | **−12.3 %** |
| p1 / p2 / p3 / p5 | 404 / 815 / 2,983 / 1,526 | 384 / 772 / 2,913 / 1,520 | −5.0 / −5.3 / −2.3 / −0.4 % |
| p4 (3 jobs) | 383 / 4,189 / 404 | 381 / 3,535 / 384 | |

**3.B Same step, measured** (`STAMidPNR-2` = STA after the post-CTS resizer, placement parasitics, nom_tt; same LibreLane
version and machine; baseline = P-B0 = HEAD RTL + HEAD config + the two command-line overrides of the teammate's run)

| Metric | Baseline (P-B0) | Final (P-FINAL) | Change |
|---|---|---|---|
| Setup ws | +3.434 ns | +3.846 ns | +0.41 ns |
| Hold ws | +0.277 ns (repaired at all 9 corners, no post-GRT repair) | +0.299 ns (TT corners) → **+0.245 post-GRT** | hold now repaired after global routing too |
| Stdcell area | 611,164 µm² | 595,382 µm² | −15.8k (−2.6 %) |
| Area (stdcell + macros 950,502) | 1.5617 mm² | 1.5459 mm² | −1.0 % |
| Power (`power__total`) | 23.71 mW | 22.54 mW | −4.9 % |
| Post-CTS resizer | 52.7 min, 4,782 upsized, never meets ss | 1,567 upsized, 1,487 hold buffers, minutes | flow ≈ 1 h shorter |
| Worst-path content | delay cells used as fanout buffers (up to 5.9 ns per path) | no delay cells | |

**3.C Projection to signoff (estimate, not measured).** Area and power: P-FINAL's step values × B0's own step→signoff ratios
(stdcell ×1.0148, power ×1.159). Setup: range between P-FINAL's post-GRT ws (lower end of the period) and P-FINAL's
STAMidPNR-2 ws minus B0's step→signoff loss of 1.49 ns (upper end; pessimistic, because B0's loss was inflated by the
load-sensitive delay cells and it had no post-GRT repair).

| Metric | Baseline (B0 signoff, measured) | Final (projected) | Change |
|---|---|---|---|
| `CLOCK_PERIOD` | 13.0 ns | 13.0 ns | – |
| Setup ws (nom_tt) | +1.942 ns | +2.35 … +3.57 ns | |
| Graded period | 11.058 ns | 9.44 … 10.65 ns | −4 … −15 % |
| Hold ws (nom_tt / max_tt) | −0.034 / −0.097 ns (**flow not clean**) | ≥ +0.1 expected (+0.245 post-GRT, margin 0.25 at all TT corners) | violation removed |
| Cycles (p6) | 29,002 | 25,422 (exact) | −12.3 % |
| **Time** | 0.3207 ms | **0.240 … 0.271 ms** | **−16 … −25 %** |
| **Area** | 1.5707 mm² | **≈ 1.555 mm²** | **≈ −1.0 %** |
| **Power** | 27.48 mW | **≈ 26.1 mW** | **≈ −5 %** |
| **Energy** | 8.81 µJ | **6.27 … 7.07 µJ** | **−20 … −29 %** |

### 3.1 What changed (kept)

| ID | Change | Files | Effect |
|---|---|---|---|
| R1 | Kernel reads on SRAM port 0, port 1 clock tied off | `rtl/kern_mem.v` | −1.26 mW at the same step (vectorless model charges every clocked port) |
| R3 + R3t | Image banks serve a second read on port 0 once loaded; arbitration computed one-hot in parallel | `rtl/img_mem.v`, `tb/tb_mem.v` | p6 29,002 → **25,422 cycles (−12.3 %)**, same policy as before (exhaustive equivalence check) |
| C-FINAL | Flow config: mandatory fixes + TT-only resizer/hold checks + setup/hold margins + post-GRT repair + no delay cells as buffers | `config/config.json` | hold repaired with margin at all TT corners (also after global routing); no delay cells as fanout buffers (−39k µm² at the same step on HEAD RTL, of which the larger hold margins take back ~12k); resizer minutes instead of ~1 h |
| H1 | Handoff instructions match the new RTL/config | `HANDOFF_RUN.md` | correct expectations for the teammate's run |

Reverted: C2 as a whole (TT-only resizer without a setup margin lost 2.7 ns of slack), R4 (one array clock let Yosys merge the
per-row weight-pipeline flops).

---

## 4. Decisions left to the team (not applied in this pass)

1. **Magic DRC (15.96 M errors, all inside the OpenRAM macros).** Either justify a waiver in `docs/design.md` and accept the
   deferred error, or set `MAGIC_DRC_USE_GDS: false` (Magic then checks the macros as LEF abstracts; KLayout DRC still checks the
   full GDS). Signoff steps could not be run in this pass, so neither option is tested here. Recommendation: the config option plus
   a sentence in `docs/design.md`, because a flow that ends in `ERROR` risks the "clean flow" condition.
   **Decided at wrap-up (user): the waiver.** It is in `docs/design.md` §6 with the baseline evidence; `HANDOFF_RUN.md` Step 4
   produces the evidence for the submitted run. `MAGIC_DRC_USE_GDS` keeps its default, so the run is expected to end with this one
   deferred error (the only one the HANDOFF checklist allows).
2. **GDS for KLayout DRC.** Last run KLayout could not read Magic's GDS (25 top cells) and the KLayout GDS was used by hand.
   `PRIMARY_GDSII_STREAMOUT_TOOL: "klayout"` makes that the flow's own behaviour. Untested here (signoff).
   **Applied at wrap-up (G1).**
3. **`CLOCK_PERIOD`.** Kept at 13.0. The worst paths are the half-cycle SRAM reads (`dout` → `cap_r`), for which the graded period is
   `CLOCK_PERIOD/2 + d` (d ≈ 2.9 ns). Lowering the constraint would shorten Time by half the reduction while `power__total` grows as
   1/`CLOCK_PERIOD`: e.g. 11.0 ns → Time ≈ −10 %, power ≈ +18 %, energy ≈ +7 % (full-cycle paths ≈ 8.5 ns would then limit). Not a
   clear win against unknown competitors, so not done; it is a one-line change if the team wants it, but needs a new run.
4. **Missing deliverables (−2 Quality each):** `docs/design.md` (must also hold the waivers: Magic DRC, `HOLD_VIOLATION_CORNERS` =
   TT only because the SRAM `.lib` is TT-only at every corner and timing is graded at TT) and `final/` (copy of the teammate's
   final run of this commit). **`docs/design.md` drafted at wrap-up (D1)**; its `[TBD ...]` placeholders and `final/` come from
   the full run.
5. **Single array clock (R4) as a later option:** saves ~250 hold buffers, but only with the weight-pipeline flops protected from
   `opt_merge` (e.g. instantiated `dfrtp` cells). Not worth the risk before submission.

---

## 5. Second pass (2026-12-14): diagnosis of the teammate's full run (`results/`)

Run under review: LibreLane 3.0.14, tag `full`, `origin/main` `6fb8745` (merge of `audit/final-pass`; no content diff vs
`b8ff710`), `CLOCK_PERIOD` 13.0, no `-c` overrides. 12:53 → 14:24 (91 min). Files: `results/` (git-ignored; only TT STA
reports, signoff reports, `final/{def,gds,lef,nl,metrics.*}`, `full_run.log`, GLS p6 + `check.log`).

### 5.0 Phase 0 (repo and rules)

- `.gitignore`: `/results/`, `/results_final/`, `/strict_rules/` added (local only, never committed).
- Binding rules re-read in full: `strict_rules/project.pdf` (same file as `project.pdf`), `strict_rules/Project FAQ.docx`
  (parsed from `word/document.xml`). New since pass 1 (FAQ): clean flow = DRC (Magic and KLayout), LVS, antenna, XOR, each
  passing or **waived with written evidence**; max slew/cap are warnings but must be **listed and reduced where possible**;
  no `PNR_SDC_FILE`/`SIGNOFF_SDC_FILE`, and `IO_DELAY_CONSTRAINT`, `CLOCK_UNCERTAINTY_CONSTRAINT`,
  `CLOCK_TRANSITION_CONSTRAINT`, `TIME_DERATING_CONSTRAINT`, `OUTPUT_CAP_LOAD`, `SYNTH_DRIVING_CELL`,
  `SYNTH_CLK_DRIVING_CELL` must not change (PPA 0 otherwise; `CLOCK_PERIOD` is free); `final/` submitted without `odb/`,
  `mag/`, `mag_gds/`, `klayout_gds/`, GDS as `final/gds/conv_accel.gds.gz` (`gzip -n --best`), any other file > 100 MB
  gzipped; grading Icarus = `/usr/bin/iverilog` 12.0 (not the nix-shell 13); public tests stay in `tests/public/`.
  Checked: `config/config.json` sets none of the forbidden keys.

### 5.1 Results of the run

| Metric | Value | Status |
|---|---|---|
| Flow | 76 steps; ends `ERROR`: deferred **Magic DRC 15,963,402** and **hold violations at nom/min/max_tt** | not clean |
| GLS (teammate) | 6/6 PASS, p6 4,646 + 20,776 = **25,422** (= RTL), 0 interface errors | PASS |
| Setup TT | ws **+1.445** (r2r +1.445); min_tt +1.921, max_tt +1.141 → graded period **11.555 ns** | PASS |
| Hold TT | nom **−0.243** (16 paths), min −0.097 (13), max −0.398 (33); r2r +0.156 / +0.185 / +0.143 | **FAIL** |
| Area | 1.5500 mm² = stdcell 599,504 + macros 950,502 µm² | vs B0 −1.3 % |
| Power (`power__total`) | **25.63 mW** (nom_tt `power.rpt`: 23.69 mW; macro 54.8 %, clock 24.6 %, seq 18.1 %) | vs B0 −6.7 % |
| Time / Energy | 25,422 × 11.555 = **0.2938 ms** / **7.53 µJ** | vs B0 −8.4 % / −14.5 % |
| LVS / antenna / XOR / KLayout DRC | 0 / 0 nets 0 pins / 0 / 0 | PASS |
| Magic DRC | 15,963,402, **0 outside the 4 SRAM macros** (`magic_drc_outside.txt`) | waiver (decided 12-07) |
| TT DRV (nom_tt, pins) | **3,564 max-slew**, 193 max-cap (P-FINAL at post-GRT: 261 slew, 5 cap) | warnings, must be reduced |

### 5.2 Root causes (verified in the reports)

**D1. TT hold: input-port paths, caused by clock-root latency that only appears after detailed routing.** All 16 nom_tt
violators are `[hold in-reg]`: `cfg_scale[*]`/`cfg_shift[*]` → job-config flops (`_85703_`..`_85715_`) and
`in_data[0,21,29]` → `u_kern_mem.u_sram/din0`. Data path ≈ 0.28 ns (input buffer, mux, buffer) after the SDC input delay
of 2.6 ns (20 % of 13 ns, same for min and max), so hold needs a register clock latency below ≈ 2.6 ns. Register latency
at signoff is **2.90 ns**:
- `clk` port net: 0.603 ns (0.181 pF, slew **0.819 ns**, itself a max-slew violation). The `clk` pin is at the die's
  top-left corner (0.3, 1292.3 µm); the tree root `clkbuf_0_clk` is at (719, 778), ≈ 1,235 µm of unbuffered root wire,
  plus an antenna diode (`ANTENNA_795`) on it. `CTS_CLK_MAX_WIRE_LENGTH` = 0 (default), so `repair_clock_nets` never
  buffers it.
- **CTS latency balancing**: `delaybuf_27_clk` + `delaybuf_28_clk` (0.56 ns) in front of the plain-register tree
  (`clk_regs`), `delaybuf_26_clk` (0.14 ns) in front of the macro/ICG tree. Inserted because `CTS_DELAY_BUFFER_DERATE_PCT`
  is unset (OpenROAD default 1.0 = full macro/register balancing).
- Same path in P-FINAL post-GRT: `clk` net 0.118 pF / 0.359 ns, latency after `delaybuf_28` 0.785 ns (signoff 1.166 ns),
  `cfg_scale[6]` hold slack **+0.459** → signoff **−0.243** (−0.70 ns). The post-GRT hold repair (margin 0.25) therefore
  saw nothing to fix (it found 2 endpoints). Reg-to-reg hold is unaffected because both ends share the root.
**D2. Worst setup path (+1.445), full cycle:** `u_tile_feeder.whead` (`_85616_`) → `arr_w_in = {8{whead ? wdata_q1 :
  wdata_q0}}` (`mux2_4`, then a **serial chain of 10 synthesis buffers**, 3.0 ns, built by `SYNTH_ABC_BUFFERING` for
  `MAX_FANOUT_CONSTRAINT` 8) → PE(7,0) multiplier → accumulator `_85011_`. Launch latency 2.64 ns (register tree with the
  delay buffers), capture 2.32 ns (row-7 ICG tree): −0.33 ns of skew against the path.
**D3. Second setup class (+1.504):** `u_tile_feeder.k_q[2]` (`_85635_`) → R3 read arbitration → `addr` of
  `u_img_mem.u_bank1/0` (reg → macro). Third class: half-cycle macro reads (`dout` → `cap_r`) at **+3.19** (no longer
  limiting); input-port setup +4.21; output ports not in the top 1,750.
**D4. Slew/cap explosion after routing:** 3,564 slew pins (874 < 0.05 ns over, 630 > 0.5 ns over). Worst: the ICG enable
  net `_73247_` → 8 × `u_icg/GATE` at **3.77 ns** (0.33 pF on a weak driver), then `drain_active` (≈1,600 loads,
  `GRT-0281`), `fanout*` trees and macro `addr`/`din` pins. Causes: `RUN_POST_GRT_DESIGN_REPAIR` = false (step "Repair Design
  (Post-Global Routing)" skipped), `DESIGN_REPAIR_MAX_WIRE_LENGTH` = 0 (no long-wire buffering on a 2000 × 1400 die with
  35 % stdcell utilisation), and real RC after detailed routing.
**D5. Magic DRC:** count identical to B0, all inside the macros (layer 33/42 "Unknown layer/datatype" on the OpenRAM GDS);
  KLayout DRC 0. Covered by the waiver in `docs/design.md` (FAQ: a waiver with written evidence keeps the flow clean).
**D6. Not graded, recorded:** ss setup −10.4 ns and ff r2r hold −0.039 ns (12 paths): the SRAM `.lib` is TT-only and the
  spec grades TT only (`HOLD_VIOLATION_CORNERS` = `*tt*`).
**D7. Power metric:** `power__total` (25.63 mW) ≠ nom_tt `power.rpt` (23.69 mW); to be traced in our own run (graded
  value is the metric). 85 % internal power, macros 13.0 mW (clock-pin energy per edge, see 1.7).

### 5.3 Plan (validated before any full run)

| ID | Change | Fixes | Check |
|---|---|---|---|
| F1 | `CTS_DELAY_BUFFER_DERATE_PCT` 0 (no latency-balancing delay buffers) | D1 (−0.5…0.7 ns register latency), D2 (+~0.4 ns skew in favour), D3 | partial run to `OpenROAD.STAPostPNR` (real RCX) |
| F2 | `CTS_CLK_MAX_WIRE_LENGTH` (buffer the pad → root wire) | D1 (estimate error, clk slew) | same |
| F3 | `RUN_POST_GRT_DESIGN_REPAIR` true, `DESIGN_REPAIR_MAX_WIRE_LENGTH` / `GRT_DESIGN_REPAIR_MAX_WIRE_LENGTH` set | D4, signoff correlation | same |
| F4 | `PL_RESIZER_DESIGN_OPTIMIZATIONS` → `RUN_POST_GPL_DESIGN_REPAIR` (deprecated alias, same value) | log warning | config load |
| R5 | (optional, RTL) register the weight-queue head so `arr_w_in`/`arr_w_clr` leave a flop: pure retiming, 0 cycles changed | D2 | RTL regression, equivalence vs current RTL, GLS on partial netlist |
| CP | `CLOCK_PERIOD` choice (team decision, see report) | energy | partial runs |

**Decision (user, 12-14): `CLOCK_PERIOD` stays 13.0 ns.** Raising it would lower the graded energy (power is reported
at `CLOCK_PERIOD`, Time uses the achieved period) without a faster or more efficient circuit: not done.

### 5.4 Experiment log (second pass)

Partial runs go to `OpenROAD.STAPostPNR` (detailed routing + RCX + multi-corner STA, i.e. signoff-accurate timing, no
DRC/LVS), `-j 2`, `DRT_THREADS` 6 (7.6 GiB RAM in WSL; experiment configs only). Run folders: `config/runs` →
`/home/eladl/vlsi_runs` (WSL disk; `/mnt/d` is 97 % full).

| # | Date/time | Change | Post-GRT (STAMidPNR-3) | Signoff STA, TT (nom / min / max) | Stdcell / power | Verdict |
|---|---|---|---|---|---|---|
| P2-F | 12-14 17:12-18:19 (67 min) | `config/exp_f.json` = config + F1 `CTS_DELAY_BUFFER_DERATE_PCT` 0, F2 `CTS_CLK_MAX_WIRE_LENGTH` 400, F3 `RUN_POST_GRT_DESIGN_REPAIR` + `DESIGN_REPAIR_MAX_WIRE_LENGTH` / `GRT_DESIGN_REPAIR_MAX_WIRE_LENGTH` 800, F4 `RUN_POST_GPL_DESIGN_REPAIR` (alias rename) | setup +3.493 (3 classes within 0.012: macro reads, reg→macro arbitration, `whead`→PE); hold +0.254; input-port hold ≥ +0.66 (`rst_n`) | setup **+1.046** / +1.561 / +0.671 (full run: +1.445); hold **−0.074 / +0.035 / −0.179** (6 / 0 / 17 paths, all input→reg; r2r +0.036 / +0.056 / +0.049); slew pins 2,024 (3,564), cap 54 (193), fanout 326; route DRC 0 | 606,420 (+6.9k vs full run); nom_tt 23.88 mW, `power__total` 25.87 mW | **Partly kept.** F2 + F3: slew −43 %, cap −72 %, hold −0.17…−0.22 better. F1: **no effect** (29 delay buffers in both runs: they come from TritonCTS's latency balancer for the 8 PE-row ICG trees, CTS-0033, which `-delay_buffer_derate` does not control) → dropped. Setup worse by 0.4 ns |
| A3 | 12-14 18:25 | Post-GRT vs signoff on the same paths (re-ran `STAMidPNR-3` with `STA_EXTRA_CORNER_TCL_FILE`; `grt::have_routes` = 1, so the estimate is global-route parasitics) | `in_valid`→`_87554_`: register latency 2.363, slack +0.453 | latency **2.934** (+0.571: root 1.225→1.512, tree below `clkbuf_regs_0` 1.138→1.422), slack −0.074; `_85656_`→`bank1/addr0`: data path 8.15 → **10.37 ns** (weak `buf_1`/`or4_2`/`a21boi` cells on long wires +0.3…0.6 ns each), slack +3.602 → +1.046 | – | **Root cause of D1/D2 after F2/F3:** global-route RC under-estimates long wires by ~25 % on clock and data nets alike, and placement is spread over the whole die (`PL_TARGET_DENSITY_PCT` 40, stdcell utilisation 35 %). Hold margins of 0.25 cannot absorb a ~0.53 ns (input) / ~0.22 ns (r2r) estimate error |
| PW | 12-14 18:20 | Trace of `power__total` (D7) | – | `power__total` = **25.870 mW = `max_ff_n40C_1v95/power.rpt` total** (nom_tt 23.883, max_tt 24.059) | – | LibreLane 3.0.14 `MultiCornerSTA.run` merges the per-corner metric dicts in `STA_CORNERS` order (`openroad.py:809`); `corner.tcl:139-142` writes `power__*__total` **without** a corner suffix, so the last corner (`max_ff_n40C_1v95`, 1.95 V, −40 °C) wins. The graded power is therefore the ff-corner estimate. Not changed (reordering `STA_CORNERS` would only move the metric); stated in `docs/design.md` |
| R5 | 12-14 18:30 | Decision on the optional RTL retiming of the weight-queue head | – | – | – | **Not done.** After F2/F3 the three post-GRT setup classes are within 0.012 ns of each other (macro reads, reg→macro arbitration, `whead`→PE), so registering `whead` alone cannot move the worst slack; the signoff loss is the GR-vs-RCX estimate error (A3), not the weight path |
| P3-G | 12-14 18:40-22:42 (**killed**) | `config/exp_g.json` = exp_f − F1 + `PL_TARGET_DENSITY_PCT` 60, `GRT_RESIZER_HOLD_SLACK_MARGIN` 0.65, `PL_RESIZER_HOLD_SLACK_MARGIN` 0.4 | GRT: total wirelength **3.501 m (P2-F 3.485 m: no gain)**, **54 overflow edges** (P2-F 0) | – | – | **Rejected.** Denser placement does not shorten the wiring (it is dominated by the macro ↔ array nets) and creates congestion. Every incremental re-route inside the post-GRT repairs then runs the 50 congestion iterations: `ResizerTimingPostGRT` sat 2 h at 100 % CPU on one thread (4 h total vs 67 min for P2-F). Killed |
| A4 | 12-14 22:50 | Hold slack histogram after global routing (P2-F state, `STAMidPNR-3` re-run with a `report_checks -path_delay min -format end -slack_max 1.0` hook), and full clock path of the worst signoff hold violator | endpoints with hold slack < 0.45: 2,120; < 0.55: 2,565; < 0.65: 2,970; < 0.85: 3,960 (of 4,117 below 1.0) | `cfg_scale[6]`→`_85709_` at max_tt: register clock latency **3.35 ns** = `clk` port + 2 wire buffers 0.60, latency-balancing `delaybuf_27/28` + wires 0.80, `clk_regs` tree 7 levels 1.95; data arrives at 2.60 (input delay) + 0.79 (already one `dlygate4sd3_1` hold buffer 0.50) | – | The ~0.8 ns of balancing delay is TritonCTS's ICG latency balancer, which LibreLane 3.0.14 exposes no switch for; removing it would also skew the register ↔ PE-row paths. Fixing the input paths with hold buffers is the standard remedy; the margin must cover the GR-vs-RCX error (input ≈ 0.53-0.60 ns, r2r ≈ 0.22 ns). A margin of 0.75 ns costs roughly 3,500 extra delay cells (~+2.5 % area) but leaves ≥ ~0.15 ns at signoff on the input paths. Per-endpoint margins and calibrated `LAYERS_RC` were considered and not used (no per-group margin in the flow; re-calibrating the layer RC is a larger, untested change) |
| H | 12-14 22:48-23:57 (70 min) | **Final candidate, written into `config/config.json`** (no experiment file): F2 + F3 + F4 from P2-F, `DRT_THREADS` 6, `GRT_RESIZER_HOLD_SLACK_MARGIN` **0.75**; density 40 % | GRT 0 overflow, wirelength 3.485 m | setup **+0.904 / +1.478 / +0.516**; hold **+0.315 / +0.410 / +0.228** (r2r +0.493 / +0.528 / +0.471), 0 TT violations; route DRC 0 (iter 3), antenna 0; slew 1,973 (3,564), cap 48 (193), fanout 312 | 652,852 (+46.4k vs P2-F: 11,558 repair buffers vs 6,905); nom_tt 23.89 mW, `power__total` 25.89 mW | **Gate passed** → same run continued with `--from OpenROAD.IRDropReport`. Worst setup now `_85656_` (img arbitration) → `bank1` addr (+0.904); weight path `_85616_`→PE +1.266; worst hold `in_valid`→`_83481_` +0.315 |
| H-S1 | 12-14 23:58-12-15 00:45 | Signoff continuation of `final_h` | – | XOR 0; Magic DRC wrote its complete report (**15,963,402**, = B0 and the teammate's run) after 36 min, then **WSL crashed** while saving the DRC view: Magic at 7.3 GB RSS + 1.9 GB swap, and the WSL swap file and the Windows pagefile filled **C: to 0 MB** | – | Machine limit, not a design issue (FAQ asks for 12 GB RAM + 8 GB swap; WSL here has 7.6 + 2). Changing `.wslconfig` was not allowed in autonomous mode. Resumed with `--from Magic.DRC` (same tag) after the WSL restart (C: back to 5 GB free), with a watchdog that stops Magic before C: < 1.2 GB or RAM+swap < 150 MB |
| H-S2 | 12-15 00:47-01:22 | Second `--from Magic.DRC` (step 66) | – | Magic finished (report again **15,963,402**, complete, 0 outside the macros), but LibreLane's post-processing (`DRCObject.from_magic`: one Python object with four `Decimal`s per box) then sat at 7.3 GB RSS in disk-wait | – | Cannot finish on 7.6 GiB. Killed (our own process). The complete full-GDS report and log were copied to `~/vlsi_runs/evidence_fullgds_magic_drc/` (waiver evidence, packaged in `results_final/`) |
| H-S3 | 12-15 01:23-02:20 | **`MAGIC_DRC_MAGLEFS`** = the PDK's `maglef` views of the two SRAM macros (added to `config/config.json`, `pdk_dir::` paths); `--from Magic.DRC` (step 67) to the end | – | Magic DRC **0** (macros as black boxes, everything we placed and routed checked; 1.8 GB, 26 min); KLayout DRC 0; LVS 0 (circuits match uniquely); XOR 0; illegal overlaps 0; antenna 0; **"Flow complete"** (warnings only: setup/hold at the ungraded ss corners, max slew/cap) | stdcell 652,852 µm² | **Kept = submitted run.** The waiver is now evidenced by both checks on the same GDS (full: 15,963,402 boxes, 0 outside; abstract: 0). Same practice as the Caravel precheck for SRAM macros |

### 5.5 Submitted run `final_h`: signoff and comparison

GLS of `final/nl/conv_accel.nl.v` with `/usr/bin/iverilog` 12.0 (`-DFUNCTIONAL -DUNIT_DELAY=#1`, PDK cell and SRAM
models): **6/6 PASS**, p6 4,646 + 20,776 = **25,422** cycles (= RTL), **0 X/Z** words, 0 interface errors.

| Metric | Baseline (`d7b2ff9`) | `results/` (first full run) | **Final (`final_h`)** |
|---|---|---|---|
| Clean flow | no (hold, Magic DRC error) | no (TT hold −0.243/−0.097/−0.398) | **yes ("Flow complete")** |
| TT setup ws nom / min / max | +1.942 | +1.445 / +1.921 / +1.141 | **+0.904 / +1.478 / +0.516** |
| TT hold ws nom / min / max | −0.034 / +0.023 / −0.097 | −0.243 / −0.097 / −0.398 | **+0.315 / +0.410 / +0.228** |
| Period / p6 cycles / Time | 11.058 / 29,002 / 0.3207 ms | 11.555 / 25,422 / 0.2938 ms | **12.096 / 25,422 / 0.3075 ms** |
| Area (stdcell) | 1.5707 mm² (620,197) | 1.5500 mm² (599,504) | **1.6034 mm² (652,852)** |
| `power__total` / Energy | 27.48 mW / 8.81 µJ | 25.63 mW / 7.53 µJ | **25.89 mW / 7.96 µJ** |
| LVS / KLayout DRC / XOR / antenna | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 | **0 / 0 / 0 / 0** |
| Magic DRC full GDS (outside macros) | 15,963,402 (0) | 15,963,402 (0) | **15,963,402 (0)**; flow step with maglefs **0** |
| nom_tt slew / cap / fanout pins | 1,331 / 193 / 228 | 3,564 / 193 / 228 | **1,973 / 48 / 312** |

Deliverables: `final/` (FAQ format: no `odb/ mag/ mag_gds/ klayout_gds/`, `gds/conv_accel.gds.gz` via `gzip -n --best`,
no other file > 100 MB; byte-identical to the run), `results_final/` (git-ignored; same layout as `results/`, plus the
full-GDS Magic DRC evidence), `TA_submission/` (Table 2 layout + kit files, checked: kit compile command OK, `final/`
identical to the run, relative paths only, no forbidden config keys). Base batch total cycles (bonus reference, kit job
sequence): p6 25,423, p4 4,302.

## 6. Bonus: overlapped jobs (2026-12-15, branch `bonus-overlapped-jobs`)

Rules (project.pdf, Bonus: Overlapped Jobs): 1 mark = public tests pass with jobs overlapping; 2 = every test;
3 = full clean RTL-to-GDS flow with area, power and batch total cycles beside the base. Given only if the base passes
all tests with a clean flow; the base is graded for correctness and PPA. The FAQ said nothing about the bonus at this point (see section 7).

| ID | Hypothesis / change | Result | Verdict |
|---|---|---|---|
| B1 | `ctrl_job`: return to IDLE after the last band's BSTART (compute side done), `done` = `pack_done`; WPACK removed | prototype in `~/vlsi_runs/bonus_proto`; base-only testbenches fail on their single-job assumptions | kept |
| B2 | `out_buf` read wrap used the live `cfg_o_r`, which the next job overwrites while the last band streams | latched as `oc_q` at `band_start` | kept (bug of B1 alone) |
| B3 | `out_pack` counts one job at a time: a job accepted while it still packs needs its O kept | top-level one-entry queue (`pack_busy`, `pack_pend_r`, `o_pend`), `ready` low while a job is queued | kept |
| B4 | `tb_protocol`, `tb_ctrl_sys` made overlap-aware (per-slot references, `ready` only after the newest job's input) | PASS (14 jobs; 6 jobs) | kept |
| B5 | New tests `gen_overlap_mix/small/slowin` (own RNG, existing tests unchanged); batch TB counts overlapped accepts | 10/11, 11/12, 4/5 jobs overlap; base RTL passes them too (0 overlap) | kept |
| B6 | Full regression (Icarus 12.0) | unit TBs PASS, 22/22 top-level tests PASS | pass |
| B7 | Full flow `bonus_h` (same config) | clean: TT setup +1.078/+1.591/+0.641, hold +0.263/+0.325/+0.175 ns; DRC/LVS/XOR/antenna 0; Magic flow step 0, 0 outside macros | pass |
| B8 | GLS of `bonus_h` `final/nl` | kit TB p1–p6 6/6, 0 X/Z; batch TB on the netlist: batch cycles = RTL | pass |

Batch total cycles base → overlapped: p6 25,423 → 25,047 (−1.5 %), p4 4,302 → 4,120, mix 20,399 → 19,095,
slowin 5,812 → 5,358, small 10,560 → 6,751 (−36 %). Area 1.6034 → 1.6068 mm², `power__total` 25.89 → 26.45 mW,
period 12.096 → 11.922 ns. Details: `docs/design.md` section 9. Packaged: repo `final/` (this branch) and
`results_final_bonus/` (git-ignored); `results_final/` keeps the base run.

## 7. Unified submission on `main` (2026-12-15)

**New FAQ entry** (added 15 Dec, the only change in the new `Project FAQ.docx`): the overlapped version lives in the same
repository and branch as the base, with the suffix `_overlapped`: `rtl/files_overlapped.f`,
`config/config_overlapped.json`, `final_overlapped/`. Both versions keep top module `conv_accel` and its ports. The
testbench, tests, `config/lib/` and `docs/design.md` are shared. This replaces the separate-branch layout of section 6;
the branches `final-base-submission` and `bonus-overlapped-jobs` stay as history.

| ID | Change | Result |
|---|---|---|
| U1 | `rtl/{conv_accel,ctrl_job,out_buf}_overlapped.v` = the RTL of section 6 (header comments only differ); module names unchanged | both file lists compile with the kit command |
| U2 | `config/config_overlapped.json` = `config/config.json` with the three file names changed | same constraints, `CLOCK_PERIOD` 13.0 |
| U3 | `sim/run_all.sh` takes `FILES=` and `STRESS=1`; shared testbenches take `OVERLAPPED` and otherwise also check the base rule "`ready` low while a job runs" | both versions pass |
| U4 | 10 stress tests (`tb/gen_tests.py --stress`, design.md 9.1) | 32/32 top-level tests and all unit testbenches on both versions |
| U5 | Incident: the Windows drive that holds the WSL disk image filled up during the first `ovl_h`; the run and both regressions died | space freed, old partial runs deleted, work checked for damage, everything rerun from scratch |
| U6 | Full flow `ovl_h` with `config/config_overlapped.json` | clean; netlist and DEF byte-identical to `bonus_h`, so the result is reproducible |
| U7 | Gate-level simulation, batch testbench | overlapped netlist 9/9 (p4, p6, 3 overlap, 4 stress tests), base netlist 8/8; 0 X/Z, one `done` per job; `stress_chain` 106,579 → 106,265 cycles with 9 of 10 jobs overlapped |
| U8 | `TA_submission/` rebuilt with both versions and tested from a copy in `/tmp/test_sub` with the README commands (RTL and gate level, p1–p6) | 6/6 in all four combinations, 0 X/Z, 0 interface errors; all files of both `final` folders match their runs |

## Resume Point

- **2026-12-15 — unified submission on `main`** (section 7): base in `rtl/files.f`, `config/config.json`, `final/`
  (run `final_h`); overlapped version in `rtl/files_overlapped.f`, `config/config_overlapped.json`, `final_overlapped/`
  (run `ovl_h`). Hand in `TA_submission/`. Left for the team: the contribution table in `docs/design.md` section 8.

- **2026-12-15 (second pass, autonomous) — base submission complete.** Submitted run `final_h` is clean (§5.5);
  committed on `audit/final-pass` and branched as `final-base-submission`. Next: bonus (overlapped jobs) on branch
  `bonus-overlapped-jobs` (prototype in `~/vlsi_runs/bonus_proto`, see §6).

Pass 1 (2026-12-07), kept for history:

- **Branch:** `audit/final-pass` (from `d7b2ff9`), two commits: `5719609` `Audit pass: dual-port image reads, kernel port 0,
  final flow config`, then the wrap-up commit `Wrap-up: KLayout primary GDS, Magic DRC evidence step, design document`
  (G1 + D1). **Wrap-up (user request, 12-07 23:45-23:59): the branch is pushed to `origin/audit/final-pass`; `main` is
  untouched** (merge only after the user's review). `config/runs` is a symlink to `/mnt/d/vlsi_runs` and
  `config/exp_c2.json`, `exp_c3.json`, `exp_c3b.json` are experiment configs (all git-excluded, not committed).
- **Applied (final candidate = P-FINAL):** `rtl/kern_mem.v` (R1), `rtl/img_mem.v` (R3 + R3t + L1 + V1),
  `tb/tb_mem.v` (R3 contract), `config/config.json` (C-FINAL + G1), `HANDOFF_RUN.md` (H1 + G1), `revision.md`,
  `docs/design.md` (D1). `rtl/sys_array.v`, `rtl/pe.v` = HEAD (R4 reverted). Scratch `sim/out_*` folders deleted.
- **Verified:** REG-FINAL2 full regression of the committed files ALL PASS (19/19 + 8/8 unit TBs, p6 25,422, 0 ERROR lines);
  GLS-FINAL 6/6 PASS on P-FINAL's post-GRT netlist (p6 25,422 = RTL, 0 X/Z); lint 0 errors / 44 warnings; exhaustive
  arbitration equivalence (0 mismatches); P-FINAL partial PnR (§3).
- **Outside the repo:** `/home/eladl/vlsi/wt_base` (HEAD + exp configs) and `/home/eladl/vlsi/wt_r3` (R1 + R4 + serial R3,
  reference of the equivalence check, holds `regress_R3.log`) can be deleted after review; partial runs in `/mnt/d/vlsi_runs/p_*`.
- **Nothing is running.** This pass, including the wrap-up, is complete.
- **Next action (team):** review this file, `docs/design.md` and the two commits; after the user's OK, merge
  `audit/final-pass` into `main` and run `HANDOFF_RUN.md` (full flow + GLS + Step 4) on the teammate's machine. Expect setup
  ws ≥ 0 with margin, hold ≥ 0 at the three TT corners, p6 25,422 in GLS, KLayout DRC 0 and Magic DRC errors only inside the
  macros. Then fill the `[TBD ...]` entries of `docs/design.md` (§5.2, §6, §8, §9) and add `final/`. Optional, comment only:
  update the stale read-port sentence in the header of `rtl/img_mem.v` (D1).
