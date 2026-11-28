# conv_accel PPA roadmap

## Context
The baseline passes the public tests and has a clean physical flow. The goal is the best PPA the handout rewards, without risking correctness.
Updated 2026-11-28 after the correctness and testbench audit: the simulation part of S0 is done (see S0). The audit changed include guards in the RTL, testbenches and `sim/run_all.sh`; no config file was changed.

Basis: `project.pdf`, every file in `rtl/` and `tb/`, `sim/run_all.sh`, the kit README, simulation runs in WSL, and the TT register-to-register setup slack in 1.3. Not read: any timing path report, `runs/`, `config/lib/`. All impact figures are estimates unless marked **measured**.

> [!IMPORTANT] For tomorrow's meeting
> 1. **Assign the four roles** in Section 3 (A: compute and timing, B: feeder and memory, C: control and output, D: integration, physical and docs).
> 2. **Simulation is green.** `sh sim/run_all.sh` passes. Gate-level simulation and the baseline archive are still open (S0).
> 3. **Confirm the scored timing number.** The +1.316 ns on record is register-to-register only (see 1.3).
> 4. **Agree the shared interfaces** in 3.1 before anyone writes RTL.
> 5. **S6 can hang a job** if `band_done` or the `ctrl_job` wait is delayed (see S6).

## 1. Specification and baseline audit

### 1.1 How marks work
| Item | Marks | Rule |
|---|---|---|
| Correctness | 10 | Gate-level sim of `final/` netlist, public + hidden tests |
| PPA | 4 | 1 base + time, area, energy (each relative to the best correct design: ≤1.25× = 1, ≤2× = 0.75, ≤4× = 0.5) |
| Discussion / Quality | 4 / 2 | Numbers-backed `docs/design.md`; exact repo layout |
| Bonus | 3 | Overlapped jobs, only after a fully correct base |

- **Time** = cycles × (CLOCK_PERIOD − `timing__setup__ws__corner:nom_tt_025C_1v80`)
- **Area** = `design__instance__area__stdcell` + `design__instance__area__macros` (die area not counted)
- **Energy** = `power__total` × Time
- Cycles are for two jobs: N=64/K=3 and N=64/K=16.
- Timing is judged at **TT only**.

**Consequences for our goals**
1. The `ss` WNS of −12.97 ns costs no marks. "0 violations at all corners" is a stretch goal; do not pay area or power for it.
2. Cycle count counts as much as clock period, and improves time and energy together.
3. Leakage in sky130 HD is negligible. Do not spend effort on it.

### 1.2 Hard constraints
Exactly 8×8 identical PEs, neighbour-only links, one hop per cycle, all MACs in the array. Registers hold the working set only (**no flip-flop line buffers**). SRAM ≤ 8 KB. `.lib` max_transition fix. Verilog-2005. LibreLane 3.0.14, all checks run. Async active-low reset; `ready`, `done`, `in_ready`, `out_valid` are 0 during reset. Base design: `ready` only when idle.

### 1.3 Current baseline
| Metric | Value |
|---|---|
| Cycles, N=64/K=3 | **12,730** (measured, `tests/public/p6.out`) |
| Cycles, N=64/K=16 | **55,812** (measured) |
| Reference total | **68,542** |
| Public tests | 6/6 pass on fresh RTL simulation with PDK SRAM models (**measured**) |
| SRAM | 6 KB: 2×1 KB + 2×2 KB |
| Area | stdcell 0.542 + macros ≈0.952 (handout dimensions) = **≈1.49 mm²** |
| Power | 24.79 mW at 22 ns |
| CLOCK_PERIOD | 22 ns |
| TT worst slack | **+1.316 ns** (`timing__setup_r2r__ws__corner:nom_tt_025C_1v80` = +1.316064 ns) |
| Effective achieved period | **20.684 ns** (22 − 1.316064) |
| Time, two jobs (provisional) | ≈1.418 ms (68,542 × 20.684 ns) |
| Energy, two jobs (provisional) | ≈35.1 µJ (24.79 mW × 1.418 ms) |

> [!WARNING] Register-to-register slack is not the scored metric
> The score in 1.1 uses `timing__setup__ws__corner:nom_tt_025C_1v80`, which also covers input and output paths. The recorded value is the `setup_r2r` variant. If the overall slack is smaller than +1.316 ns, the scored period is longer than 20.684 ns and Time and Energy above are optimistic. Member D reads both values from `metrics.json` in S0.

### 1.4 Root causes
**Cycles (largest lever).** Array utilisation is 4.2 % (K=3) and 17 % (K=16).

| Per tile | K=3 | K=16 |
|---|---|---|
| Actual, approx. (job minus I/O words, ÷ tiles) | 168 | 1105 |
| Ideal feed, K(K+7)+7 | 37 | 375 |
| Drain | 16 | 16 |

- `tile_feeder.v`: weight read needs 2 cycles each (`w_issue` requires `!w_infl`).
- `tile_feeder.v`: each column requests a pixel word only when it already needs it. Any one column missing stalls the whole array through `en`.
- `ctrl_job.v`: compute waits for the full image (`S_WLOAD`), and the array idles while each band streams out (`S_BWAIT`).

**Timing (candidates; confirm from the TT path report).**
- `tile_feeder` → `en`: 9/11-bit compares and subtracts per column, 8-way AND, then fanout to about 2,700 PE flip-flops.
- `pe.v`: 8×8 multiply + 24-bit add + clear mux in one cycle.
- SRAM `dout` paths: these macros usually launch read data on the falling edge, leaving half a period. Check the `.lib` arc.
- `rescale.v`: already three pipeline stages (24×8 multiply; rounding add; shift and saturate). A candidate only if one stage, most likely the multiply, shows in the report.
- `rst_n`: recovery and input-delay paths.

**Area.** Macros are 64 %. The 1 KB kernel macro holds at most 256 B. A 2000×1400 die adds tap cells over empty core, which count as stdcell area.

**Power.** Enables are probably built as feedback muxes with a free-running clock on every flip-flop.

**Reset.** `acc_r`, `w_valid_out`, `w_clr_out`, `p_valid_out` give 27 reset flops × 64 PEs = 1,728 of the ~2,000 loads.

## 2. Optimisation steps (in execution order)

Impact ranking: **S3 > S4 > S5 > S7 > S6 > S2 > S8 > the rest.** S0 to S2 come first because they are prerequisites or cheap.

### Roadmap at a glance
| Step | What | Owner | Estimated impact |
|---|---|---|---|
| S0 | Lock the baseline (simulation done) | D (all help) | Gate-level sim and archive still open |
| S1 | Config and floorplan sweep | D | Area −3 to −8 %, power −5 to −10 %, TT delay ±10 % |
| S2 | Cut the reset load | A | rst fanout ~2,000 → ~450; area −10k to −20k µm² |
| S3 | Pixel prefetch | B | Per tile 168 → ~65 (K=3), 1105 → ~650 (K=16) |
| S4 | One weight per cycle | B | About −11.8k cycles at K=16 |
| S5 | Compute during image load | C | Up to −1,000 cycles per job |
| S6 | Overlap band output | C | About −900 (K=3), −550 (K=16) cycles |
| S7 | Shorten TT critical path | A and B | Period 20.7 ns → 11–14 ns target |
| S8 | Share a macro | C (lead) | Area −0.191 mm² (13 %); excludes S6 |
| S9 | Clock gating | A | Area −20k to −35k µm²; dynamic power −15 to −30 % |
| S10 | Operand isolation | A | Experiment only |
| S11 | Compliance and submission | D | Protects correctness and quality marks |

### S0. Lock the baseline (simulation done, flow items open)
**Done and verified (2026-11-28, Icarus 12 in WSL Ubuntu-24.04, PDK SRAM models)**

| Item | Result |
|---|---|
| Full regression `sh sim/run_all.sh` | `ALL BASELINE TESTS PASSED`; 19 of 19 top-level tests |
| RTL audit (review and simulation) | No functional, arithmetic, reset or protocol bug found |
| File list compile without `-I` | Fixed: guarded includes; `rtl/files.f` lists `accel_defs.vh` first |
| `sim/run_all.sh` | Rewritten: LF endings, `+test=` arguments, PDK models, fresh outputs checked, parallel top-level tests |
| Testbenches | Added `X`, asynchronous reset, stall, boundary and size checks; new `tb/tb_protocol.v` |
| Corner regression | `tb/gen_tests.py` (uses `gold.py`) |
| Simulation-only SRAM stub | Moved to `tb/models/` |

The compile command needs the SRAM macro models added (as the kit README does) or `-i`, because `files.f` must not list them.

**Still open**
- [x] `git init` or clone the team repo and commit the current files.
- [ ] Rerun the LibreLane flow: the include change has not been through synthesis.
- [ ] Gate-level simulation of the netlist (there is no `final/` folder yet).
- [ ] Archive `metrics.json` and the TT `max.rpt` top 20 paths.
- [ ] `scoreboard` script printing cycles, period, T, A, E from `metrics.json` and p6.
- [ ] Random regression: `gen_tests.py` covers chosen corners, not random fuzzing.
- [ ] `FULL=1 sh sim/run_all.sh` (every image size at the top level) has not been run.

### S1. Config and floorplan sweep (no RTL)
- **What (`config/config.json`):** shrink `DIE_AREA` stepwise (start about 1700×1250) and re-place the macros; sweep `PL_TARGET_DENSITY_PCT` 40→65; sweep `SYNTH_STRATEGY` (AREA 0–3, DELAY 0–4); set a fanout limit; turn `RUN_LINTER` on. Sweep `CLOCK_PERIOD` after RTL freezes.
- **Why:** a smaller core means fewer tap cells, shorter wires, less wire capacitance and a smaller clock tree. Synthesis strategy changes adder and multiplier structure. The handout asks for every check to run.
- **Impact:** area −3 to −8 %, power −5 to −10 %, TT delay ±10 %. Watch routing congestion and DRC.
- Keep CLOCK_PERIOD close to the achieved delay. `power__total` is computed at the constraint clock while time uses CLOCK_PERIOD − slack, so a loose constraint makes energy look better than it is.

### S2. Cut the reset load
- **What:** in `pe.v`, move `acc_r` into the unreset `always @(posedge clk)` block. Keep reset on the three valid/clear bits. Do the same for any other pure data registers.
- **Why:** the first tap carries `w_clr` and overwrites the sum, and drain happens only after MACs, so reset on `acc_r` is redundant. About 1,536 loads leave `rst_n`: shallower buffer tree, better slew, less routing, smaller flip-flop cell.
- **Impact:** rst fanout ~2,000 → ~450; area −10k to −20k µm²; shorter routing runtime; large `ss` improvement.
- **Check:** gate-level sim for X propagation, including the first job after reset.
- **Only if reset is still critical:** add a synchroniser (async assert, sync release) in new `rtl/rst_sync.v`. `ready` and `in_ready` must then also be gated by the synchronised reset, or a job can be accepted while the core is still in reset.
- An SDC false path on `rst_n` is a last resort and must be justified in the design document.

### S3. Pixel prefetch (largest cycle win)
- **What (`tile_feeder.v`, `img_mem.v`):** add a second word register per column and request the next word before the current one runs out. Then, as `img_mem` allows: serve all columns asking for the same (y, wx) with one read, and use port 0 for reads after loading.
- **Why:** each miss freezes all 64 PEs. A tile needs about 8·K·ceil((K+7)/4) word reads: 72 (K=3) and 768 (K=16). Two read ports can deliver these in about the feed time (36 and 384 cycles), if they are requested early.
- **Impact:** per tile 168 → ~65 (K=3), 1105 → ~650 (K=16) with this step alone. Area +256 flip-flops (~+8k µm²).
- **Rule:** stop at two words per column. Deeper buffering risks being judged a flip-flop line buffer.
- **First task:** add stall counters in simulation (pixel miss vs weight miss vs drain) to confirm the split.

### S4. One weight per cycle
- **What (`tile_feeder.v` weight engine; `kern_mem.v` if needed):** allow a new read while one is in flight, with a one-entry skid register so a stall loses nothing. Alternative: read a 32-bit word and serialise four weights.
- **Why:** about one stall per weight today.
- **Impact:** about −11.8k cycles at K=16 (~21 %), a few hundred at K=3. About +30 flip-flops. Small change, best gain per hour.

### S5. Start compute during image load
- **What (`ctrl_job.v`, `conv_accel.v`):** replace the `mem_loaded` wait with `kern_loaded && rows_avail ≥ min(N, oy0 + K + 7)` per band. `img_mem` already outputs `rows_avail`, unused at top level.
- **Why:** hides most of the ~1,024 image-input cycles per job.
- **Impact:** up to −1,000 cycles per job; area negligible.
- **Risk:** read and write port conflicts with S3 on port 0; correctness under `in_valid` gaps.

### S6. Overlap band output with the next band
- **What (`out_buf.v`, `ctrl_job.v`):** use the 1 KB macro as two band halves (a band is ≤504 B) in ping-pong.
- **Why:** the array currently idles during all output streaming.
- **Impact:** about −900 cycles (K=3), −550 (K=16); area ≈ 0.
- **Conflicts with the macro sharing in S8: choose one by measurement.**

> [!WARNING] band_done timing can hang a job
> `ctrl_job` sees `done` only if the one-cycle `pack_done` pulse arrives while it is in `S_WPACK`. Today the earliest `pack_done` falls in the **first** cycle of that state (when the pixel count is a multiple of 4 and `out_ready` is high), so there is no spare cycle. Delaying `band_done` by one cycle, or entering `S_WPACK` later, loses the pulse and the job never finishes. Found by reading the code, not by injecting the delay. Before changing this path, latch `pack_done` in `ctrl_job` (clear it on `accept`) or keep the timing and test it.

**Cycle target after S3–S6:** K=3 ~6k, K=16 ~23k, total **~29k vs 68.5k (2.3×)**. That is about −55 % time and a similar energy reduction if period and power hold.

### S7. Shorten the TT critical path (driven by the report)
- **What, pick by report:**
  - `en` path (`tile_feeder.v`): replace `tc`/`match` arithmetic with per-column counters and registered flags; precompute next-cycle readiness; duplicate `en` per row or column group.
  - PE path (`pe.v`): register the product before the adder. Add one flush cycle before `drain_start` (`t == kl_q + 7`) and carry the valid/clear bits with the product.
  - Rescale: already pipelined in three stages. Split the multiplier only if it limits; `rescale_in_ready` and `wr_done` must stay correct.
  - SRAM `dout`: capture into a flip-flop before any logic.
- **Why:** period = longest register-to-register delay. A pipeline register halves logic depth; registered flags remove carry chains from a high-fanout net. Isolated glitches also stop propagating.
- **Impact:** the measured register-to-register delay is 20.684 ns, so a target of 11–14 ns gives −32 to −47 % period. PE pipelining costs ~1,150 flip-flops (+25k to +35k µm²) and some power: do it only if the PE is the limiter.

### S8. Macro area
| Option | Saves | Cost |
|---|---|---|
| A. Kernel and output band share one 1 KB macro (64 + 128 words of 256) | 0.191 mm² (**13 %**) | Port mux; excludes S6. In the base schedule kernel reads and band streaming never overlap |
| B. Rolling-row image buffer in one 2 KB macro | 0.285 mm² (19 %) | Halves read bandwidth, fights S3. Not recommended |

- **Why:** macros dominate area; no stdcell tweak approaches this.
- **Decision rule:** compare T×(score band) with and without. Option A wins if S6 gains under ~5 % of cycles.

### S9. Clock gating
- **What:** new `rtl/clk_gate.v` instantiating `sky130_fd_sc_hd__dlclkp_1` under `` `ifdef SYNTHESIS `` with a behavioural latch model otherwise. Gate the array on `pe_en` (one gate per row), then feeder and rescale data registers. Check whether LibreLane 3.0.14 offers automatic insertion first.
- **Why:** stops clock-pin and internal flip-flop switching (αCV²f with α=1 on the clock) when idle or stalled, and removes the enable feedback muxes.
- **Impact:** area −20k to −35k µm²; real dynamic power −15 to −30 %. **Reported** power may differ: `power__total` is probably a vectorless estimate. A/B compare.
- **Risk:** the enable must settle before the gate closes (half-cycle path), and `en` is already a long path. Do after S7. S3 reduces stalls and so reduces the benefit.

### S10. Operand isolation: experiment only
- **What:** AND `w_in`/`p_in` with `mac` ahead of the multiplier in `pe.v`.
- **Why:** reduces real multiplier toggling when idle.
- **Impact:** adds ~1,000 AND gates (~+5k µm²) and delay. A vectorless estimate will likely not credit it. Keep only if `metrics.json` improves.

### S11. Compliance and submission
- **FF audit:** all 8 rows receive the same weight, so synthesis may merge identical `w_out` registers across rows, turning the netlist into a broadcast. Check the synthesis flip-flop count (expect 64×8 weight bits). If merged, add `(* keep *)`; this raises area but protects the neighbour-only rule.
- Add `docs/design.md` and `final/`; only relative paths. (The SRAM stub is already in `tb/models/`.)
- **Bonus** (overlapped jobs): only after everything above passes.

## 3. Team plan: four members, split and verification guide

| Member | Role | Owns (summary) | Steps | Headline target |
|---|---|---|---|---|
| **A** | Compute and timing | PE, array, rescale, clock and reset cells | S2, S7, S9, S10 | TT period 11–14 ns |
| **B** | Feeder and memory | Feeder, image and kernel memories | S4, S3, S7 | Largest cycle reduction |
| **C** | Control FSM and output overlap | Job FSM, output buffer, pack and unpack | S5, S6 or S8-A | Up to ~1,500–1,900 cycles per job |
| **D** | Integration, physical design and docs | Top level, config, scripts, sim, docs | S0, S1, S11 | Clean flow and submission |

### 3.1 Rules for everyone

#### Exclusive file ownership
Only the owner edits a file. Anyone else sends the owner a written change request. Test folders `tb/compute/`, `tb/mem/` and `tb/ctrl/` are proposed here so that unit tests never collide.

| Owner | Files |
|---|---|
| A | `rtl/pe.v`, `rtl/sys_array.v`, `rtl/rescale.v`, `rtl/clk_gate.v` (new), `rtl/rst_sync.v` (new), `tb/compute/` |
| B | `rtl/tile_feeder.v`, `rtl/img_mem.v`, `rtl/kern_mem.v`, `tb/mem/` |
| C | `rtl/ctrl_job.v`, `rtl/out_buf.v`, `rtl/out_pack.v`, `rtl/in_unpack.v`, `tb/ctrl/` |
| D | `rtl/conv_accel.v`, `rtl/accel_defs.vh`, `rtl/files.f`, `tb/models/`, `.gitattributes`, `config/`, `*.sdc`, `scripts/`, `sim/`, rest of `tb/`, `tests/mine/`, `docs/`, `final/`, `plan.md` |

#### Interfaces to agree before coding
| Between | Agreement needed |
|---|---|
| A and B | When `drain_start` fires if the PE gains a pipeline stage; B makes the feeder-side change |
| A and B | Clock-gate cell ports for S9; B instantiates it inside `tile_feeder.v` for feeder registers |
| B and C | Meaning of `rows_avail`, and who owns `img_mem` port 0 during load |
| C and D | S6: `band_done`, `pack_done` and `done` timing (see the S6 warning); D reviews with `tb/tb_protocol.v` |
| B, C and D | If S8-A is chosen: C leads, B changes `kern_mem.v`, D rewires the top level |
| A, B, C to D | Any `conv_accel.v`, `accel_defs.vh` or `files.f` change goes to D as a written wiring request |

#### Common merge checks (every branch)
These are referenced as G1 to G4 in the checklists below. G1 runs G3 and the compile part of G4 itself.

| Check | Command or action | Pass condition |
|---|---|---|
| G1 Full regression | `sh sim/run_all.sh` (unit, protocol, public, own and corner tests on PDK SRAM models) | Ends with `ALL BASELINE TESTS PASSED` |
| G2 Every image size | `FULL=1 sh sim/run_all.sh`, before an integration merge | Same |
| G3 Corner tests | `tb/gen_tests.py` against `gold.py`, checked by `scripts/check.py` | No mismatch, no interface error |
| G4 Compile and lint | `iverilog -g2005 -tnull -i -s conv_accel -c rtl/files.f`; Verilator lint where it is installed | No errors; no new warnings |

> [!NOTE] Where to run
> Windows has no Icarus, but WSL Ubuntu-24.04 has Icarus 12 and the sky130A PDK. Full-chip simulation is slow (a few hundred cycles per second), so a full run takes tens of minutes. No Verilator or Yosys was found on the WSL path.

> [!TIP] Merge rule
> Correctness checks are **hard gates**. PPA numbers are estimates to aim at: merge a change only if the scoreboard shows it is a net gain, even when it misses the estimate.

### 3.2 Member A: Compute and timing

#### Exclusive files
`rtl/pe.v`, `rtl/sys_array.v`, `rtl/rescale.v`, `rtl/clk_gate.v` (new), `rtl/rst_sync.v` (new), `tb/compute/`.

#### Ordered tasks
| Order | Task | Signals and modules | PPA impact (estimate) |
|---|---|---|---|
| 1 | S2: remove data reset | Move `acc_r` to the unreset `always @(posedge clk)` block; keep reset on `w_valid_out`, `w_clr_out`, `p_valid_out` | rst fanout ~2,000 → ~450; area −10k to −20k µm² |
| 2 | TT path analysis | Top 20 paths of TT `max.rpt` (from D); classify each as `en`, PE, rescale, SRAM `dout` or reset; send B their share | Decides S7 order |
| 3 | S7: PE pipeline, only if PE limits | Register product before adder in `pe.v`; carry valid/clear with it; agree `drain_start` timing with B | Shorter period; +~1,150 flip-flops (+25k to +35k µm²) |
| 4 | S7: rescale, only if it limits | `rescale.v` already has three stages; split the 24×8 multiply; keep `rescale_in_ready` and `wr_done` correct | Shorter period |
| 5 | S9: clock gating, after S7 | `clk_gate.v` with `sky130_fd_sc_hd__dlclkp_1`; one gate per row on `pe_en`; then rescale data registers | Area −20k to −35k µm²; dynamic power −15 to −30 % |
| 6 | S10: operand isolation experiment | AND `w_in`/`p_in` with `mac` in `pe.v` | ~+5k µm²; keep only if metrics improve |
| Optional | Reset synchroniser, only if reset is still critical | `rst_sync.v`; `ready` and `in_ready` gated by the synchronised reset | Timing on `rst_n` |

#### How to verify your work is correct
**Simulation**
- [ ] G1 to G4 pass.
- [ ] PE and array unit tests plus top sim pass: `sh sim/run_all.sh`.
- [ ] Arithmetic corners: M∈{1,255}, s∈{0,31}, most negative and most positive pixel and weight values, K=16 for the largest sum; rescale rounding and saturation both ways.
- [ ] Stalls: `en` dropped on random cycles, including the cycle before `drain_start`, with identical results.
- [ ] Reset: assert `rst_n` between and during jobs; `ready`, `done`, `in_ready`, `out_valid` are 0 during reset; the next job is correct.

**Netlist and constraints**
- [ ] Gate-level sim of the netlist passes with no X on outputs, including the first job after reset.
- [ ] Resettable flip-flops drop by about 1,536 after S2 (64 PEs × 24 bits). Count with `grep -c "sky130_fd_sc_hd__dfrtp" final/nl/conv_accel.nl.v` before and after.
- [ ] 8×8 identical PEs, neighbour-only links, one hop per cycle still hold.
- [ ] S9: `grep -c "sky130_fd_sc_hd__dlclkp" final/nl/conv_accel.nl.v` matches the intended gate count; behavioural model used when `SYNTHESIS` is undefined; no clock-gating timing violation at TT.
- [ ] No new false path or multicycle path in the SDC without a written justification.

**Required before merging**
| Change | Must hold | Target |
|---|---|---|
| S2 | Same cycle count; gate-level sim clean | rst fanout ~450; area down |
| S7 | TT setup slack ≥ 0, no hold violations; cycle cost recorded | Period 11–14 ns (with B); T lower than before |
| S9 / S10 | A/B run of the same RTL with and without | Keep only if area or `power__total` improves |

### 3.3 Member B: Feeder and memory

#### Exclusive files
`rtl/tile_feeder.v`, `rtl/img_mem.v`, `rtl/kern_mem.v`, `tb/mem/`.

#### Ordered tasks
| Order | Task | Signals and modules | PPA impact (estimate) |
|---|---|---|---|
| 1 | Stall breakdown | Simulation-only counters: pixel miss, weight miss, drain | Confirms the root cause |
| 2 | S4: one weight per cycle | Remove the `!w_infl` restriction on `w_issue`; one-entry skid register; or 32-bit read serialising four weights | About −11.8k cycles at K=16 (~21 %); a few hundred at K=3; ~+30 flip-flops |
| 3 | S3: pixel prefetch | Second word register per column; request early; share one read for the same (y, wx); use port 0 after load | Per tile 168 → ~65 (K=3), 1105 → ~650 (K=16); ~+8k µm² |
| 4 | S7: `en` path | Per-column counters and registered flags replace `tc`/`match` arithmetic; precompute readiness; duplicate `en` per group | Shorter period |
| 5 | S7: SRAM capture | Flip-flop on `dout` before any logic; check the `.lib` timing arc | Removes half-period paths; may add a cycle of latency |
| Support | S9 in the feeder | Instantiate A's clock gate for feeder data registers | Lower dynamic power |

> [!WARNING] Line-buffer rule
> Stop at two pixel words per column. Deeper buffering risks being judged a flip-flop line buffer, which breaks a hard constraint.

#### How to verify your work is correct
**Simulation**
- [ ] G1 to G4 pass.
- [ ] `tb_mem` passes; p1 to p6 pass.
- [ ] Corners: N∈{16,17,63,64} × K∈{2,3,15,16}, covering image edges and partial last tiles.
- [ ] Stalls: random `in_valid` gaps and output backpressure give identical outputs.
- [ ] Skid register: force a stall on the cycle read data returns; no weight lost or duplicated.
- [ ] Shared reads: every column asking for the same (y, wx) receives the data; prefetch never reads a row not yet written.
- [ ] Back-to-back jobs with different N and K: no stale prefetched word or weight.

**Netlist and constraints**
- [ ] Added flip-flops are close to expectation: ~+30 (S4), ~+256 (S3).
- [ ] At most two pixel words per column.
- [ ] SRAM total stays ≤ 8 KB; macro port use matches the table agreed with C.
- [ ] Gate-level sim passes (SRAM models, no X).

**Required before merging**
| Change | Must hold | Target |
|---|---|---|
| S4 | Outputs bit-exact; p6 cycles lower | K=16 about 44k (from 55,812) |
| S3 | Outputs bit-exact; stall counters show pixel misses down | Per tile ~65 (K=3), ~650 (K=16) |
| S7 | TT setup slack not worse; no cycle regression unless T improves | Period 11–14 ns (with A) |

### 3.4 Member C: Control FSM and output overlap

#### Exclusive files
`rtl/ctrl_job.v`, `rtl/out_buf.v`, `rtl/out_pack.v`, `rtl/in_unpack.v`, `tb/ctrl/`.

#### Ordered tasks
| Order | Task | Signals and modules | PPA impact (estimate) |
|---|---|---|---|
| 1 | Document the current FSM | State diagram including `S_WLOAD` and `S_BWAIT`; port-conflict table | Needed for review and `design.md` |
| 2 | S5: compute during load | Replace the `mem_loaded` wait with `kern_loaded && rows_avail ≥ min(N, oy0 + K + 7)`; D wires `rows_avail` in `conv_accel.v` | Up to −1,000 cycles per job |
| 3 | Measure the overlap gain | Cycles spent in `S_BWAIT` for p6 | Decides S6 or S8-A |
| 4a | S6: ping-pong output | First make `pack_done` safe (latch it); then two band halves (≤504 B each) in the 1 KB macro | About −900 (K=3), −550 (K=16) cycles; area ≈ 0 |
| 4b | S8-A: share the macro instead | Kernel (64 words) and output band (128 words) in one 1 KB macro | −0.191 mm² (13 %) |
| Later | Bonus: overlapped jobs | Only after the base design passes every gate | 3 bonus marks |

> [!IMPORTANT] Choose S6 or S8-A, not both
> Both use the 1 KB macro. Measure first: S8-A wins if S6 gains under ~5 % of cycles. Re-measure after S3 and S4, because a shorter job makes the same saving a larger share.

#### How to verify your work is correct
**Simulation**
- [ ] G1 to G4 pass.
- [ ] Corner sweep: N∈{16,17,63,64} × K∈{2,3,15,16}, including the last, partial band.
- [ ] Input gaps: long and random `in_valid` gaps, so compute catches up with load and must wait on `rows_avail`.
- [ ] Output stalls: long backpressure, so the next band finishes before the previous one has streamed out; no overwrite.
- [ ] Back-to-back jobs, including large followed by small N; `ready` only when idle; `done` once per job.
- [ ] Reset mid-job, then a correct next job; `ready`, `done`, `in_ready`, `out_valid` are 0 during reset.
- [ ] No deadlock: every random run finishes inside the watchdog.
- [ ] S6: `done` still pulses for output sizes that are a multiple of 4 pixels with `out_ready` high (the zero-slack case), and for sizes that are not.

**Netlist and constraints**
- [ ] No cycle with two accesses on one SRAM port (add a simulation assertion).
- [ ] No unintended latches in the synthesis report.
- [ ] S8-A: macro count in the netlist drops by one and `design__instance__area__macros` drops accordingly.
- [ ] Gate-level sim passes.

**Required before merging**
| Change | Must hold | Target |
|---|---|---|
| S5 | Bit-exact under random input gaps | Up to −1,000 cycles per job |
| S6 | Bit-exact under output stalls; area ≈ unchanged | −900 (K=3), −550 (K=16) cycles |
| S8-A | Cycle cost within the decision rule | −0.191 mm² |

### 3.5 Member D: Integration, physical design and docs

#### Exclusive files
`rtl/conv_accel.v`, `rtl/accel_defs.vh`, `rtl/files.f`, `tb/models/`, `.gitattributes`, `config/`, `*.sdc`, `scripts/`, `sim/`, the rest of `tb/`, `tests/mine/`, `docs/`, `final/`, `plan.md`.

#### Ordered tasks
| Order | Task | Signals and modules | PPA impact (estimate) |
|---|---|---|---|
| 1 | S0: repository | Done: repository set up and audited files pushed to main | Needed before parallel work |
| 2 | S0: flow baseline | Rerun LibreLane; archive `metrics.json` and TT `max.rpt`; record both `setup` and `setup_r2r` slack; run gate-level sim | Reference for every comparison |
| 3 | S0: tooling | `scoreboard` script (cycles, period, T, A, E); add random jobs to the corner regression | Enables the merge gates |
| 4 | S1: floorplan and config sweep | `DIE_AREA` from about 1700×1250; `PL_TARGET_DENSITY_PCT` 40→65; `SYNTH_STRATEGY`; fanout limit; `RUN_LINTER` | Area −3 to −8 %, power −5 to −10 %, TT delay ±10 % |
| 5 | Integration | Apply wiring requests (for example `rows_avail`); merge in the agreed order; run gates after each | Keeps main green |
| 6 | S11: compliance | Weight-register audit (64×8 bits; add `(* keep *)` with A if merged); repo layout; relative paths | Protects correctness marks |
| 7 | Clock sweep and submission | `CLOCK_PERIOD` after RTL freeze; final run; `final/`; `docs/design.md` | Time and energy score |

#### How to verify your work is correct
**Commands** (gate-level lines are from the kit README; flow and metrics lines are templates)

```
# Physical flow
librelane config/config.json

# Scored and sign-off metrics
grep -E "timing__(setup|hold|setup_r2r)__ws__corner:nom_tt|design__instance__area__(stdcell|macros)|power__total|drc_error|lvs_error|antenna|xor|max_slew" runs/<tag>/final/metrics.json

# Gate-level simulation, from the repository root
PDK=$(ls -d ~/.ciel/ciel/sky130/versions/*/sky130A | head -1)
MACROS="$PDK/libs.ref/sky130_sram_macros/verilog/*.v"
CELLS="$PDK/libs.ref/sky130_fd_sc_hd/verilog"
iverilog -g2012 -DFUNCTIONAL -DUNIT_DELAY=#1 -s tb_conv_accel -o gls.vvp tb/tb_conv_accel.v final/nl/conv_accel.nl.v $CELLS/primitives.v $CELLS/sky130_fd_sc_hd.v $MACROS
for t in tests/public/*.in; do vvp -n gls.vvp +test=${t%.in}; done | grep -Ev " (Reading|Writing) "
python3 scripts/check.py tests/public
```

**Flow and netlist**
- [ ] Magic and KLayout DRC, LVS, antenna and XOR all clean; every check runs.
- [ ] `timing__setup__ws__corner:nom_tt_025C_1v80` ≥ 0 and no hold violations.
- [ ] max_transition: the `.lib` fix is in place and no TT slew violation remains.
- [ ] CLOCK_PERIOD is close to the achieved delay, so reported energy is honest.
- [ ] Any SDC exception is justified in `docs/design.md`.
- [ ] Weight flip-flops: 64×8 bits present after synthesis.
- [ ] Gate-level sim of `final/nl/conv_accel.nl.v` passes public and own tests.

**Repository and documents**
- [ ] A fresh clone passes G1 to G4 using only relative paths.
- [ ] Verilog-2005 only in RTL; LibreLane 3.0.14.
- [ ] `docs/design.md` backs each decision with before and after numbers.

**Required before merging**
| Change | Must hold | Target |
|---|---|---|
| S0 | Regression green (done); flow rerun, gate-level sim and archive (open) | Both TT slack values recorded |
| S1 | Clean DRC, LVS, antenna; TT slack ≥ 0 | Area −3 to −8 %, power −5 to −10 % |
| Final | All of Section 4 | Scoreboard better than baseline in T, A and E |

### 3.6 Schedule and fallback
| Phase | A | B | C | D |
|---|---|---|---|---|
| 1. Finish S0 | Read TT paths | Stall counters | FSM diagram | Open S0 items |
| 2. Parallel | S2 | S4 | S5 | S1 |
| 3. Merge order | S2 first | S4 second | S5 third | S1 last; run gates after each |
| 4. Parallel | S7 | S3 | S6 vs S8-A | Integration, S11 audit |
| 5. Later session | S9, S10 | Support S9 | Bonus, if base is correct | Clock sweep, final run, document |

With three members, merge C into D (control) and B, and reassign C's files to one of them so ownership stays exclusive.

## 4. Verification gates

**Per branch, before merge**

| Gate | Requirement |
|---|---|
| 1 | `sh sim/run_all.sh` ends with `ALL BASELINE TESTS PASSED` (PDK SRAM models) |
| 2 | `FULL=1` regression before an integration merge |
| 3 | Random regression, once added (S0 open item) |
| 4 | p6 cycle count not worse unless the change buys period or area |

**After each integration (post-PnR)**

| Gate | Requirement |
|---|---|
| Timing | `timing__setup__ws__corner:nom_tt_025C_1v80` ≥ 0 and no hold violations |
| Physical | Magic and KLayout DRC, LVS, antenna, XOR all clean |
| Netlist | Gate-level sim of `final/nl/conv_accel.nl.v` passes |
| Scoreboard | Record cycles, period, T, area, power, E, flip-flops per block. Keep a change only if the scoreboard supports it |
| Information | Report `ss` slack |
