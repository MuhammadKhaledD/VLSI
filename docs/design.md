# conv_accel: design document

**Team T13** — CMPG307 convolution accelerator, sky130A, LibreLane 3.0.14, `CLOCK_PERIOD` = 13.0 ns.
Repository: <https://github.com/MuhammadKhaledD/VLSI>

The repository holds two versions, both with top module `conv_accel` and the same ports:

| Version | File list | LibreLane config | Run output | Run tag |
|---|---|---|---|---|
| **Base** (graded for correctness and PPA) | `rtl/files.f` | `config/config.json` | `final/` | `final_h` |
| **Overlapped jobs** (bonus) | `rtl/files_overlapped.f` | `config/config_overlapped.json` | `final_overlapped/` | `ovl_h` |

Sections 1–8 describe the base version, and their signoff numbers come from `final/`. Section 9 describes the
overlapped version and sets its results beside the base's.

## 1. Function and interface

One job convolves an N×N 8-bit image (N = 16..64) with a K×K 8-bit kernel (K = 2..16), valid positions only,
so the output is O×O with O = N − K + 1. Each output is `min(round_half_up(acc · M / 2^s), 255)` with the
job's scale M (1..255) and shift s (0..31).

- **Input:** kernel, then image, on a 32-bit valid/ready stream, 4 bytes per word, little-endian.
- **Output:** a 32-bit valid/ready stream in row-major order.
- **Job start:** a job is accepted in the cycle where `start` and `ready` are both high. The configuration inputs
  (`cfg_image_size`, `cfg_kernel_size`, `cfg_scale`, `cfg_shift`) are latched in that cycle.
- **`done`** pulses once the last output word has been accepted.
- **Reset** (`rst_n`) is asynchronous, active low.

## 2. Architecture

### 2.1 Dataflow

```
                    in_data (32-bit stream)
                               |
                           in_unpack
                         /           \
           kern_mem (1 KB)           img_mem (2 x 2 KB)
          1 weight / cycle           8 pixel channels
                         \           /
                          tile_feeder
                               |      weights enter at the left edge, pixels at the top
            sys_array: 8 x 8 pe, output-stationary
                               |      drain east: 16 beats of 4 accumulators (24 b),
                               |      during the next tile's compute
                  rescale (4 lanes, 3 stages)
                               |
          out_buf (1 KB, two band halves, row-major words)
                               |
                           out_pack
                               |
                   out_data (32-bit stream)

ctrl_job: job FSM; starts bands and tiles; drives ready and done
```

| Block | Role |
|---|---|
| `in_unpack` | Sends the first ⌈K²/4⌉ input words to `kern_mem` and the next ⌈N²/4⌉ to `img_mem`. It zeroes the unused bytes of a block's last word and gives that word a byte enable. Pure pass-through, no added latency. |
| `kern_mem` | Kernel store: one 1 KB macro. It takes the writes during load and one weight read per cycle afterwards, both on macro port 0. |
| `img_mem` | Image store: two 2 KB banks. It splits each stream word into byte-masked writes of image rows and serves 8 read channels, one per array column, with per-bank arbitration. |
| `tile_feeder` | Schedules one 8×8 output tile: one weight stream for all rows and one pixel stream per column. The weights pass a 2-entry shift-register queue whose head is copied into one 8-bit register per array row. The next image word is requested speculatively. The array advances (`en`) only when every input it needs is present, so memory latency only stalls it; `en` is a register, computed one cycle ahead from the next state. |
| `sys_array`, `pe` | 8×8 output-stationary systolic array. Weights hop west→east and pixels north→south, one register per hop. Each PE holds a 24-bit accumulator. After the last MAC the accumulators shift east and leave at the right edge in 16 beats of 4, each beat 4 consecutive pixels of one output row. The drain runs while the next tile computes. |
| `rescale` | 4-lane, 3-stage pipeline: `acc·M`, then + rounding constant, then `>> s` with saturation to 255. |
| `out_buf` | One 1 KB macro used as two 128-word halves (ping-pong). One band writes its tiles into one half while the previous band streams out of the other. Each drain beat is written as one row-major word of 4 pixels, and the reader sends one word (up to 4 pixels) per cycle. |
| `out_pack` | Merges the 1–4-pixel beats into continuous 32-bit words, zero-pads the last word and pulses `pack_done`. |
| `ctrl_job` | Job FSM (IDLE, WLOAD, TSTART, TWAIT, TLAST, BWAIT, BSTART, WPACK): band and tile sequencing, compute during load, tile overlap, band output overlap. |

### 2.2 Mapping and tiling

- **Mapping.** PE(r, c) accumulates output pixel (oy0 + c, ox0 + r) of an 8×8 output tile. A **band** is 8 output
  rows. Its ⌈O/8⌉ tiles run left to right, then the next band starts.
- **Feed.** For kernel row kr, column c streams image row oy0 + c + kr, L = K + 7 pixels (8 outputs plus the
  K − 1 halo). One weight stream feeds all rows.
- **Tile time.** A tile takes **K·(K + 7) + 7 array steps**. MAC utilisation is K/(K + 7): 30 % at K = 3,
  70 % at K = 16.
- **Tile overlap.** The 16-beat drain of a tile runs during the next tile of the band: the next tile starts as
  soon as the last tap is done (`drain_start`). Column c is read for the last time at drain beat 2c + 1, before the
  next tile's first tap reaches it (beat ≥ 8 + c), so no sum is overwritten. Only the last drain of a band is
  waited for (TLAST, 2.5).
- **p6 (graded).** Both jobs use N = 64:
  - job 0 (K = 3): 64 tiles × 37 steps;
  - job 1 (K = 16): 49 tiles × 375 steps.
- **Compute during load.** A band starts once the kernel and the band's rows (up to oy0 + K + 7) are in memory.
- **Output overlap.** A finished band streams out of one `out_buf` half while the next band computes into the other.
- **Output rate.** `out_buf` sends one word of up to 4 pixels per cycle: job 0 of p6 (3,844 output pixels) needs
  992 read beats against 2,368 compute steps, so the output side no longer limits it.

### 2.3 Large kernels

K = 16 needs no special mode: each kernel row is simply a longer phase (L = 23 cycles).

- **Accumulator.** 24 bits hold the worst case, 256 · 255 · 255 = 16,646,400 < 2²⁴.
- **Kernel store.** The kernel (K² ≤ 256 bytes = 64 words) fits in a quarter of `kern_mem`.
- **Pixel bandwidth.** This, not the MACs, is the limit at K = 16. Each column needs 6 words per 23-cycle phase,
  so the 8 columns need 48 words per 23 cycles. Two banks with one read port each deliver only 46. This is why the
  banks read on both ports once the image is loaded (3.2).

### 2.4 Memory: 6 KB in 4 macros

| Instance | Macro | Words × bits | Capacity | Ports used | Size (µm) | Area (µm²) |
|---|---|---|---|---|---|---|
| `u_kern_mem.u_sram` | `sky130_sram_1kbyte_1rw1r_32x256_8` | 256 × 32 | 1 KB | port 0 (write, then read); port 1 off | 479.78 × 397.5 | 190,713 |
| `u_out_buf.u_sram` | `sky130_sram_1kbyte_1rw1r_32x256_8` | 256 × 32 | 1 KB | port 0 write, port 1 read | 479.78 × 397.5 | 190,713 |
| `u_img_mem.u_bank0` | `sky130_sram_2kbyte_1rw1r_32x512_8` | 512 × 32 | 2 KB | port 0 write, then read; port 1 read | 683.1 × 416.54 | 284,538 |
| `u_img_mem.u_bank1` | `sky130_sram_2kbyte_1rw1r_32x512_8` | 512 × 32 | 2 KB | as bank 0 | 683.1 × 416.54 | 284,538 |
| **Total** | | | **6 KB** (8 KB allowed) | | | **950,502** |

- **Sizing.** The PDK offers only 1 KB and 2 KB macros, all `1rw1r`.
  - The kernel needs at most 256 B, so it gets the smallest macro.
  - A 64×64 image needs 4 KB, so it gets two 2 KB banks. That gives 2 independent read ports during load and 4 after.
  - Each `out_buf` half holds one band: 8 rows × at most 63 outputs = 126 of its 128 words.
  - The macros are 60.5 % of the total area (baseline run).
- **Image layout.** Word w of row y holds pixels 4w..4w+3. It is stored in bank y[0] ⊕ w[0] at address {y, w[3:1]}.
  Neighbouring words of a row, and the same word of neighbouring rows, are in different banks, so the columns'
  reads spread over both banks.
- **Writes.** The input stream has no per-row padding. When N is not a multiple of 4, one input word can need up to
  three byte-masked writes: two words of row y and word 0 of row y + 1.
  - Two go to the two banks in the accept cycle.
  - The third goes in the same cycle if its bank is free, otherwise one cycle later from a holding register.
- **Read arbitration.** Each bank grants urgent (demand) requests before speculative ones, lowest channel first within
  each class. Port 1 serves the first winner. Once the image is loaded, port 0 serves the second (3.2).

### 2.5 Controller

`ctrl_job` accepts a job only in IDLE: `ready` is 1 only there (base version; section 9 describes the overlapped
version). For each band:

1. **WLOAD:** wait for the kernel and the band's rows.
2. **TSTART, TWAIT:** pulse `tile_start` for each tile and wait for its last tap (`drain_start`); its drain then
   runs during the next tile.
3. **TLAST:** after the band's last tile, wait until every drain of the band is written to `out_buf` (drains
   started minus `wr_done` pulses = 0).
4. **BWAIT:** wait if the previous band is still streaming out.
5. **BSTART:** pulse `band_start` for the `out_buf` reader.

After the last band, WPACK waits for the last output word and pulses `done`.

## 3. Optimisations kept in the submitted version

IDs (R1, R3, P-FINAL, …) are the labels of the team's experiment log. "Same step" means the same LibreLane step, on the same machine
and LibreLane version, at nom_tt:
- `STAMidPNR-2` is the STA after the post-CTS resizer;
- `STAMidPNR-3` is the STA after the post-GRT resizer.

1. **Single-port `kern_mem` with port 1's clock tied off (R1).**
   - **Why.** In the SRAM `.lib`, a port's clock pin draws internal energy on every edge, selected or not:
     13.8 pJ per edge for the 2 KB macro, 9.6 pJ for the 1 KB one.
   - **Change.** Kernel writes (load) and kernel reads (compute) never overlap, so both now use port 0 and port 1's
     clock is tied low. It never toggles.
   - **Measured.** −1.26 mW at the same step, no cycle change.
2. **Second read port in `img_mem`, with parallel one-hot arbitration (R3, R3t).**
   - **Change.** After load nothing writes the image banks, so port 0 of each bank also serves reads: 4 read ports
     instead of 2. The two winners per bank (urgent first, then lowest channel) are computed in parallel as one-hot
     vectors. The SRAM addresses are AND-OR selects over them, so the address path has no index decode.
   - **Cycles.** p6 drops from **29,002 to 25,422 (−12.3 %)**; job 1 (K = 16) from 23,924 to 20,776.
   - **Timing.** A first, serial version became the worst path (+2.706 ns post-GRT). The one-hot version is no
     longer the worst (+3.70 ns).
   - **Equivalence.** Checked against the serial version on all 256 × 256 (request, urgency) pairs, each with
     4 bank splits, with the image loaded and not loaded: 524,288 vectors, 0 mismatches.
3. **TT-focused physical-design configuration** (`config/config.json`):
   - **Timing corners.** The resizer (`RSZ_CORNERS`) and the hold checker (`HOLD_VIOLATION_CORNERS`) use the three
     TT corners only, because the SRAM `.lib` is TT-only and timing is graded at TT. With all nine corners
     (baseline), the post-CTS resizer took 52.7 min and upsized 4,782 gates for ss-corner paths it never fixed.
   - **Setup margins.** `PL_RESIZER_SETUP_SLACK_MARGIN` 4.0 and `GRT_RESIZER_SETUP_SLACK_MARGIN` 3.5 make the
     TT-only resizer improve TT paths well beyond zero slack. `CLOCK_PERIOD` is unchanged, so the power
     normalisation is too. Without the margins, setup slack was 2.7 ns worse at the same step.
   - **No delay cells as fanout buffers.** `clkdlybuf4s*` and `dlymetal6s*` are excluded.
     - In the baseline, the resizer built fanout trees from them, adding up to 5.9 ns to a single critical path.
       They are now in no path.
     - With the TT-only resizer, this saved 39k µm² of stdcell area at the same step; the exclusion alone saved 21.5k.
   - **Hold repair with margin.** The margins are 0.3 ns after CTS and **0.75 ns after global routing**, with the
     post-GRT resizer enabled (`RUN_POST_GRT_RESIZER_TIMING`).
     - First problem (baseline, −0.034 ns): about 0.8 ns of clock skew between the per-row gated clocks; the path
       lost a further 0.13 ns after routing.
     - Second problem (the first full run of this configuration with a 0.25 ns margin: −0.243 / −0.097 / −0.398 ns
       at nom / min / max TT). All violators were **input port → register** paths (`cfg_scale`, `cfg_shift`,
       `in_valid`, `in_data` → config flops and `kern_mem` `din0`). The SDC input delay is 2.6 ns (20 % of the
       period), but the register clock latency at signoff is about 3.3 ns: the `clk` pad wire, two latency-balancing
       buffers that TritonCTS adds to match the eight gated PE-row trees, and a 7-level tree over the 2 × 1.4 mm die.
     - The resizer works on global-route parasitics, which under-estimate long wires by about 25 % against the
       final extraction (RCX). On these paths that is a 0.53–0.60 ns loss of hold slack between the post-GRT repair and
       signoff (0.22 ns on register-to-register paths), so a 0.25 ns margin cannot cover it. The flow has no
       per-path-group margin, so the global post-GRT margin is 0.75 ns. Measured after global routing: 2,120 hold
       endpoints had less than 0.45 ns of slack, 2,970 less than 0.65 ns and 3,960 less than 0.85 ns, so 0.75 ns
       was the smallest margin that leaves the input paths about 0.15 ns at signoff.
     - Cost: about 4,650 more delay cells than with 0.25 ns, +46.6k µm² of stdcell area (+3.0 % of the total area),
       about +0.1 % power. We accept it, because a hold violation at signoff fails the flow.
   - **Long-wire buffering and post-routing design repair.** `CTS_CLK_MAX_WIRE_LENGTH` 400 µm buffers the long
     `clk` pad → tree-root wire, `DESIGN_REPAIR_MAX_WIRE_LENGTH` / `GRT_DESIGN_REPAIR_MAX_WIRE_LENGTH` 800 µm buffer
     long signal wires, and `RUN_POST_GRT_DESIGN_REPAIR` re-runs slew/cap repair on global-route parasitics. At signoff
     (nom_tt) this cut the max-slew warnings from 3,564 to 1,973 pins and max-cap from 193 to 48.
   - **Mandatory settings.** Both were command-line overrides in the baseline run and are now in `config.json`:
     - `MAX_TRANSITION_CONSTRAINT` 0.8: at 0.5, the post-placement repair step looped and used about 25 GiB.
     - `GRT_ALLOW_CONGESTION`: the baseline's global routing had 2 overflow edges on met2/met3, and detailed
       routing then finished with 0 DRC errors.
   - **KLayout as primary GDS.** `PRIMARY_GDSII_STREAMOUT_TOOL` = `klayout`.
     - Why: KLayout DRC needs a GDS with one top cell, and Magic's GDS has 25. The baseline run fixed this by hand.
     - Now the flow's GDS, KLayout DRC, Magic DRC and `final/gds` all use the KLayout GDS. Magic still writes its
       own GDS for the XOR check.
4. **Kept from earlier work: per-row clock gates.** Each row of the array has an integrated clock gate, so the
   64 PEs need no enable muxes.
   - A single gate for the whole array was tried and reverted. With one clock, synthesis merged the identical
     weight-pipeline flip-flops of rows 1–7 into row 0.
   - One flop then drove 8 rows: that broke the neighbour-only pipeline and slowed the MAC paths.
5. **Tile overlap: east drain during the next tile, row-major `out_buf` (run `n1` and later).**
   - **Before.** The accumulators drained down to the bottom edge, and the next tile waited for the 16 drain
     beats. `out_buf` turned the column-major beats into row-major order and read out one pixel per cycle, so
     small-K jobs were output-bound (p6 job 0: 3,844 pixels, 2,368 compute cycles).
   - **Change.** The sums shift east and leave at column 7; beat b = 2s + h carries the 4 pixels
     (oy0 + 7 − s, ox0 + 4h .. 4h + 3), one row-major word. The drain advances with the array clock (every `en`
     cycle while the next tile runs, every cycle while the feeder is idle), so the next tile starts right after
     the last tap (2.2). `out_buf` writes each beat as one word at {half, row, ox/4} and reads one word per cycle;
     `out_pack` merges the 1–4-pixel beats. The controller waits for drains only at the end of a band (TLAST).
   - **Measured (RTL, the same cycles at gate level, 5.2).** p6 **25,422 → 23,159 cycles (−8.9 %)**: job 0
     4,646 → 3,254, job 1 20,776 → 19,905. p1 384 → 284, p2 772 → 640, p3 2,913 → 2,733, p4 381/3,535/384 →
     244/3,091/284, p5 1,520 → 996.
   - **Same step (`STAMidPNR-2`, 2000 × 1400 die), against the previous submission's RTL:** setup ws
     +3.738 → +3.773 ns, stdcell 600,641 → 598,408 µm², 22.66 → 22.75 mW.
6. **Shorter control paths into the array and the image banks (run `n4` and later).** They target the three worst
   signoff paths of the previous submission: feeder `en` → `img_mem` arbitration → bank address (+0.904 ns),
   weight-queue head select → 14-buffer broadcast → row-7 MAC (+1.266 ns), and `in_unpack` word counter →
   last-word detect → bank write mask (+2.197 ns).
   - **Registered `en`.** `en` was a wide AND of `run`, the eight column-ready flags and the weight-ready flag.
     It is now a flip-flop loaded with the same AND of the next-state values, so it leaves a register. Simulation
     checks it against the combinational form every cycle.
   - **Weight queue.** The 2-entry queue is a shift register (head always in entry 0, no head pointer). Its next
     head value is loaded into **one 8-bit register per array row**, so each row's left-edge input comes from its
     own register instead of a broadcast tree. The 64 flops are `sky130_fd_sc_hd__dfxtp_1` instances with
     `keep`, because synthesis would merge eight identical registers into one; simulation uses a behavioural
     register and checks it against the queue head.
   - **Registered last-word flag** in `in_unpack` (`last_q` = remaining words == 0, updated with the counter).
   - **Measured.** p1–p6 cycles unchanged. Same step as `n1`: `STAMidPNR-1` setup ws +2.704 → +3.062 ns,
     `STAMidPNR-2` +3.773 → +3.806 ns, stdcell 598,408 → 591,371 µm², power 22.75 → 23.36 mW (clock network
     4.88 → 5.29 mW), flip-flops after synthesis 4,136 → 4,193.
   - **Not kept:** a request bound that does not wait for `en` (shorter request path): p6 25,550 cycles, +10.3 %.
7. **Wider die, 2600 × 1400 µm (run `n6` and later).** The graded area is standard cells plus macros, so the die
   size itself is not graded. The macros keep their places on the left; the array gets 600 µm more width.
   - With the new RTL on the 2000 × 1400 die, global routing did not converge: `n1` and `n4` still had overflow
     after 50 extra iterations and went on to repeated rounds with the clock non-default rules disabled (`n4`:
     6 rounds in over an hour); both were stopped.
     A soft placement obstruction in the channel between the macros (`n5`) still left 2,122 overflow edges after 50
     iterations.
   - At 2600 × 1400, global routing converged after 21 extra iterations (1 min 54 s), with a lower placement
     congestion estimate (`GPL` routability 1.094 and 26.3 % overflowed tiles against 1.148 and 34.6 % for `n4`).
     Same step as `n4`: `STAMidPNR-2` setup ws +3.821 ns (+3.806), hold +0.295 ns.
8. **Not kept, other:** the 1 KB macro `sram_1rw1r_32_256_8_sky130` (smaller, 168,000 µm²) draws 19.03 pJ per clock
   edge against 9.59 pJ for `sky130_sram_1kbyte_1rw1r_32x256_8`.

Worst paths after global routing (partial run P-FINAL), all within 0.18 ns of each other:
1. Feeder weight-queue select → PE multiply-add → accumulator: 8.89 ns, full cycle (+3.565 ns).
2. `img_mem` arbitration → SRAM address: 8.54 ns (+3.70 ns).
3. SRAM read data → capture register: a half-cycle path, because the `.lib` launches `dout` at the falling edge
   (+3.74 ns).

At signoff (after detailed routing and RCX) the order changes: the long `img_mem` → `u_bank1` address routes lose
the most against the global-route estimate (section 5.2).

## 4. Flip-flops per block

These counts come from a Yosys synthesis (`synth -noabc`) of the submitted RTL with the hierarchy kept. LibreLane
flattens the design, after which cross-block optimisation leaves **4,193 flip-flops** (746 `dfrtp`, 2 `dfstp`,
3,381 `dfxtp_2` and the 64 instantiated `dfxtp_1`) plus 8 clock-gate cells (`dlclkp`). That is the LibreLane
synthesis report of the submitted run.

| Block | Flip-flops | What they store |
|---|---|---|
| `conv_accel` (top) | 31 | latched job configuration: N 7, K 5, M 8, s 5, O 6 bits |
| `ctrl_job` | 25 | FSM state (one-hot after Yosys FSM recoding), band/tile position (ty, tx), rows needed, pending-drain counter, output-busy and done flags, `ready` |
| `in_unpack` | 29 | stream phase (kernel/image), remaining-word counter and its last-word flag, block sizes |
| `kern_mem` | 12 | write address, `loaded`, read valid, byte select |
| `img_mem` | 352 | 8 × 32-bit read-capture registers and their valids; the held third write (data, address, mask); write position and rows-loaded counters; read-grant registers |
| `tile_feeder` | 573 | per-column pixel pin, valid, word address and request state; 2-entry weight queue and the 8 × 8-bit per-row weight registers; registered `en`; phase/schedule counters; latched tile origin and job size |
| `sys_array` (control) | 6 | drain sequencer |
| `pe` × 64 | 43 each, **2,752** | weight pipeline (8 bits + valid + clear), pixel pipeline (8 bits + valid), 24-bit accumulator |
| `rescale` | 305 | 3 pipeline stages × 4 lanes (32-bit products, 33-bit sums, 8-bit pixels), shift and valid bits |
| `out_buf` | 117 | drain-beat counter, tile word column, ping-pong bank bits, latched O and band rows, read-out counters, 2-entry word queue (2 × 32 bits + pixel counts) |
| `out_pack` | 75 | 32-bit output word, 24-bit residual, word counter and flags |
| **Total (hierarchical)** | **4,277** | 4,193 after flattening |

## 5. PPA

Grading:
- Time = p6 cycles × (`CLOCK_PERIOD` − TT setup ws);
- Area = stdcell + macros;
- Energy = `power__total` × Time.

### 5.1 Baseline vs P-FINAL (measured)

- **Baseline** = commit `d7b2ff9`, the previous full run.
- **P-FINAL** = the submitted RTL with the earlier configuration (post-GRT hold margin 0.25 ns, section 3), in a
  partial run up to `STAMidPNR-3` (after global routing). The submitted run's signoff numbers are in 5.2.
- **Same-step baseline numbers** come from P-B0: a partial run of `d7b2ff9` with the baseline run's two command-line
  overrides, on the same machine.
- **Verification.** On the submitted files, the full RTL regression passes: 8 unit testbenches and 32 top-level tests,
  10 of them stress tests (section 9.1).

| Metric | Baseline | P-FINAL | Change |
|---|---|---|---|
| p6 cycles (RTL = gate-level sim) | 29,002 (5,078 + 23,924) | **25,422 (4,646 + 20,776)** | −12.3 % |
| Setup ws, same step (`STAMidPNR-2`) | +3.434 ns | +3.846 ns | +0.41 ns |
| Hold ws, same step | +0.277 ns (all 9 corners) | +0.299 ns (TT corners) | |
| Stdcell area, same step | 611,164 µm² | 595,382 µm² | −2.6 % |
| Total area (with macros 950,502 µm²), same step | 1.5617 mm² | 1.5459 mm² | −1.0 % |
| Power, same step | 23.71 mW | 22.54 mW | −4.9 % |
| After global routing (`STAMidPNR-3`) | – | setup ws +3.565 ns, hold ws +0.245 ns, stdcell 596,566 µm², 22.78 mW | |
| Gate-level sim, p1–p6 | 6/6 (final netlist) | 6/6 on the post-GRT netlist, p6 25,422 cycles, 0 X/Z | |

### 5.2 Submitted run (signoff)

Three full LibreLane 3.0.14 runs, all with `CLOCK_PERIOD` 13.0 ns:
- **Baseline**: commit `d7b2ff9`, before the optimisations of section 3;
- **First full run** of the optimised RTL with the earlier configuration (post-GRT hold margin 0.25 ns, no long-wire
  buffering, no post-GRT design repair): not clean (TT hold);
- **Submitted run**: run tag `final_h`, exactly `config/config.json` and the RTL of this repository; its `final/` is
  the submitted `final/`.

| Metric | Baseline | First full run | **Submitted run** |
|---|---|---|---|
| TT setup ws (nom_tt, graded) | +1.942 ns | +1.445 ns | **+0.904 ns** (min_tt +1.478, max_tt +0.516) |
| TT hold ws (nom / min / max) | −0.034 / +0.023 / −0.097 ns | −0.243 / −0.097 / −0.398 ns | **+0.315 / +0.410 / +0.228 ns** |
| Achieved period (`CLOCK_PERIOD` − ws) | 11.058 ns | 11.555 ns | **12.096 ns** |
| p6 cycles (gate-level sim of `final/nl`) | 29,002 | 25,422 | **25,422** (4,646 + 20,776) |
| Time | 0.3207 ms | 0.2938 ms | **0.3075 ms** |
| Total area (stdcell + macros 950,502 µm²) | 1.5707 mm² (620,197) | 1.5500 mm² (599,504) | **1.6034 mm²** (652,852) |
| `power__total` | 27.48 mW | 25.63 mW | **25.89 mW** |
| Energy | 8.81 µJ | 7.53 µJ | **7.96 µJ** |
| Gate-level sim, public tests p1–p6 | 6/6 | 6/6 | **6/6, 0 X/Z, 0 interface errors** |
| LVS | 0 errors | 0 errors | **0 errors (circuits match uniquely)** |
| KLayout DRC / XOR | 0 / 0 | 0 / 0 | **0 / 0** |
| Magic DRC, full GDS (total / outside the macros) | 15,963,402 / 0 | 15,963,402 / 0 | **15,963,402 / 0** (waiver, section 6) |
| Magic DRC, flow step (`magic__drc_error__count`) | 15,963,402 | 15,963,402 | **0** (SRAM macros as abstract views) |
| Antenna violating nets / pins | 0 / 0 | 0 / 0 | **0 / 0** |
| Detailed-routing DRC / illegal overlaps | 0 / 0 | 0 / 0 | **0 / 0** |
| Max slew / cap / fanout warnings (nom_tt pins) | 1,331 / 193 / 228 | 3,564 / 193 / 228 | **1,973 / 48 / 312** |
| Flow end status | `ERROR` (hold, Magic DRC) | `ERROR` (hold, Magic DRC) | **Flow complete** (warnings only, section 6) |

- **Why the submitted run is slower than the first full run.** The first run is not a valid result: it failed TT hold
  at all three corners, which fails the flow. Fixing hold with a 0.75 ns post-GRT margin adds about 4,650 delay
  cells (+46k µm²), and the clean run's worst setup path (`img_mem` arbitration register → `u_bank1` address, a
  long macro-pin route) is 0.54 ns slower than the first run's worst path. Against the clean baseline, the
  submitted run is **4.1 % faster in Time and 9.6 % lower in energy** (12.3 % fewer cycles), for 2.1 % more area.
- **`power__total`** is the value of the **last** STA corner, `max_ff_n40C_1v95` (LibreLane 3.0.14 merges the
  per-corner power metrics in `STA_CORNERS` order without a corner suffix). The TT reports of the same run give
  nom_tt 23.89 mW, min_tt 23.67 mW, max_tt 24.07 mW. We did not reorder the corners to change the metric.
- **Worst setup paths at signoff (nom_tt):** `img_mem` arbitration (`_85656_`) → `u_bank1` `addr` +0.904 ns (the
  first 9 of 12 reported paths), then feeder weight-queue select (`_85616_`) → PE row 7 accumulator +1.266 ns.
- **Worst hold paths:** input ports (`in_valid`, `cfg_image_size`, `start`, `cfg_kernel_size`) → configuration
  and handshake flops, +0.315 ns at nom_tt.

## 6. Flow checks and waivers

Every check runs: Magic and KLayout DRC, LVS, antenna, XOR. The following are waived or limited.

1. **Magic DRC inside the OpenRAM SRAM macros: waived.**
   - **Reason.** The four `sky130_sram_*` macros are the vendor's hard macros, used unchanged from the PDK's
     `sky130_sram_macros` folder as the project specifies.
     - Their bitcell arrays are drawn to the foundry's SRAM rules, which are tighter than the logic rules in
       Magic's deck, so Magic flags their internal shapes. We cannot change these layouts.
     - The waiver covers only error boxes inside the macro outlines. Any error outside them is a real error and is
       not waived.
   - **Evidence, baseline run.** 15,963,402 Magic DRC errors, **all inside the 4 macros, 0 outside**.
     - All are bitcell rules such as `diff/tap.9`, `li.1`, `licon.8` and `poly.8`.
     - The rest of the layout was clean: KLayout DRC 0, detailed routing 0 DRC errors, XOR 0, LVS 0.
   - **Evidence, submitted run (two Magic DRC runs on the same final GDS).**
     - *Full GDS, macros flattened in:* **15,963,402 error boxes, 0 outside the four macro outlines** (outlines from
       the placements in `config.json` and the sizes in the PDK LEFs). Same count as the baseline. All are bitcell
       rules: `diff/tap.9` 1,737,486, `li.1` 1,310,466, `licon.8` 1,064,797, `poly.8` 1,056,446, `diff/tap.1`,
       `licon.5a`, `licon.14`, `via.1a`, …
     - *Flow step, macros as abstract views:* **0 errors.** `MAGIC_DRC_MAGLEFS` loads the PDK's own `maglef`
       views of the two SRAM macros before the GDS, so Magic treats the macros as black boxes (pins and
       obstructions only) and checks everything we placed and routed: standard cells, routing, PDN, and the
       connections to the macro pins. This is the value in `final/metrics.json` (`magic__drc_error__count` 0).
     - Why both: LibreLane turns each Magic error box into a Python object. With 16 million boxes inside the vendor
       macros, that conversion alone needs more than the 7.6 GiB of RAM the WSL machine has. The full-GDS
       check itself completed (its 670 MB report is kept by the team and can be shown at the discussion), and its
       outside-macro count is the evidence for this waiver. The abstract-view check is the flow's own pass/fail on our layout.
2. **Hold checked at the TT corners only.**
   - LibreLane checks setup at `*tt*` but, by default, hold at all nine corners. We set `HOLD_VIOLATION_CORNERS`
     to `*tt*`, as for setup.
   - The SRAM `.lib` files exist only for the typical corner, and the flow uses that same model at every corner,
     so ss/ff hold numbers are not meaningful. With the default, they alone end the flow in an error even when TT
     is clean.
   - The project judges timing at the typical corner only, "because the SRAM macros have typical-corner .lib files
     only".
3. **Max slew, capacitance and fanout.** LibreLane reports these as warnings; they do not stop the flow. The FAQ
   asks for them to be listed and reduced where possible.
   - Submitted run, nom_tt (pins): **1,973 max-slew, 48 max-cap, 312 max-fanout**. All TT corners: slew warnings at
     max_tt 2,680 / min_tt 1,244, cap 57 / 41.
   - ss and ff corners (not graded, item 4; `final/metrics.json`): worst is max_ss with **22,510 max-slew, 187 max-cap**,
     which are also the corner-less totals `design__max_slew_violation__count` / `design__max_cap_violation__count`;
     nom_ss 19,485 / 139, min_ss 15,641 / 90, ff corners 120–401 / 41–55. Max-fanout is 312 at every corner.
   - Reduced from the first full run (3,564 slew, 193 cap at nom_tt) by long-wire buffering
     (`DESIGN_REPAIR_MAX_WIRE_LENGTH` / `GRT_DESIGN_REPAIR_MAX_WIRE_LENGTH` 800 µm, `CTS_CLK_MAX_WIRE_LENGTH`
     400 µm) and by re-running design repair after global routing (`RUN_POST_GRT_DESIGN_REPAIR`).
   - What remains: high-fanout control nets that span the 2 × 1.4 mm die (the array drain and clock-gate enables,
     feeder broadcast nets), the SRAM `addr`/`din` pins (their `.lib` limit is the fixed 0.5 ns, section 7), and nets
     whose slew only exceeds the limit after RCX. Timing is met at all TT corners with these slews (the STA uses
     them).
4. **Setup and hold at the ss/ff corners.** Reported as warnings by the checkers (ss setup −10.5 ns, ss hold
   −1.1 ns). Not graded: the SRAM `.lib` is TT-only and is used unchanged at every corner, and the project
   grades timing at the typical corner. `SETUP_VIOLATION_CORNERS` keeps LibreLane's default; the flow still ends
   with "Flow complete" because these checks only warn.

## 7. The SRAM `.lib` side effect

- **Problem.** The shipped SRAM `.lib` files give `addr0`, `addr1` and `wmask0` a `max_transition` of 0.04 ns.
  No sky130 cell can drive that, and the flow stops with RSZ-0090.
- **Fix.** Copies in `config/lib/` set the value to 0.5 ns (lines 188, 225 and 427 of both files, and
  `default_max_transition` at line 33). `config.json` points to the copies.
- **Side effect.** The `.lib` timing tables are indexed only up to 0.04 ns input transition
  (`index_1` = 0.00125, 0.005, 0.04).
  - Every real edge on these pins is slower, so STA extrapolates the SRAM setup, hold and delay values for them.
  - This applies to the address paths in section 3, for example `img_mem` arbitration → `addr`.

## 8. Team

**Team ID:** `T13` ([GitHub repository](https://github.com/MuhammadKhaledD/VLSI))

| Member | ID | GitHub | Contribution |
|---|---|---|---|
| Muhammad Khaled | 91240653 | [@MuhammadKhaledD](https://github.com/MuhammadKhaledD) | Repository setup; Part C (`S5` early compute start and `S6` ping-pong band output across `ctrl_job.v`, `out_buf.v`, `img_mem.v`, `conv_accel.v`), `tb/ctrl/` unit and system tests, verification and documentation updates |
| Mohamed Hosny | 9230757 | [@MSH-20](https://github.com/MSH-20) | Final testing and verification reviewer across RTL and gate-level suites, corner/stress test review, and pre-submission compliance audit |
| Adham Mansour | 91240144 | [@adham-19](https://github.com/adham-19) | Feeder read optimizations (`rtl/tile_feeder.v`): `S4` two-entry weight read queue and `S3` two-word pixel prefetch |
| Hassan Ahmed Eladl | 91240265 | [@Hassan7Eladl](https://github.com/Hassan7Eladl) | Baseline PnR/LVS flow, compute/reset/clock-gating/memory optimizations (`S1`, `S2`, `S9`, `R3` dual-port image reads, `en` fanout/speculative prefetch), LibreLane tuning, verification harnesses (`tb/compute/`, `tb_edge.v`, `tb_abc_critical.v`, `tb_protocol.v`, `tb_conv_accel_batch.v`), overlapped-jobs bonus RTL and full signoff runs (`final/`, `final_overlapped/`, `TA_submission/`), and `docs/design.md` |

## 9. Bonus (overlapped jobs)

**What overlaps.** The base version accepts a job only after the previous job's `done`. The overlapped version raises
`ready` as soon as the compute side has finished a job, right after the `band_start` of its last band. The next job's
kernel and image then load, and its first band computes, while the previous job's last band (up to 8 output rows)
still streams out. Outputs leave in job order, and `done` pulses once per job, after its last word. At most two jobs
are in flight: one streaming out, one loading or computing.

**RTL.** Two files differ from the base; the other modules are shared. The module names are unchanged, so each file
list compiles exactly one version and the same testbenches run on both.

| Overlapped file | Replaces | Change |
|---|---|---|
| `rtl/ctrl_job_overlapped.v` | `rtl/ctrl_job.v` | The WPACK state is gone: after the last band's BSTART the FSM returns to IDLE. `done` is `out_pack`'s `pack_done`. BWAIT still keeps the bands in job order. |
| `rtl/conv_accel_overlapped.v` | `rtl/conv_accel.v` | One-entry queue for `out_pack`: a job accepted while the previous job's words are still being sent keeps its O (`o_pend`) and starts `out_pack` in the cycle of the previous `pack_done`. `ready` stays low while a job waits there. |

The shared `out_buf` samples O and the band size at `band_start`, because with overlapped jobs the top-level O
register may already hold the next job's value while the last band streams out; the base version uses the same file.
The pixels of the next job cannot reach `out_pack` early, because `out_buf` streams the bands in order. `rescale` and
`tile_feeder` need no change: all tiles of the last band are rescaled and written before BSTART (TLAST waits for
the last drain). The design adds 6 flip-flops in the RTL (top +8, `ctrl_job` −2; 4,283 against 4,277 with the
hierarchy kept, FO_FF_FLAT against 4,193 after flattening) and no memory.

**Verification** (Icarus 12.0; `FILES=rtl/files_overlapped.f sh sim/run_all.sh`, add `STRESS=1` for the stress tests):

- All 8 unit testbenches and all 32 top-level tests pass on both versions: p1–p6, `tests/mine`, the corner, stall and
  overlap tests, and the 10 stress tests of `tb/gen_tests.py --stress` (section 9.1).
- `tb/tb_protocol.v` and `tb/ctrl/tb_ctrl_sys.v` check that no more than two jobs are in flight and that outputs and
  `done` belong to the oldest job. For the base version they also check that `ready` stays low while a job runs.
- `tb/tb_conv_accel_batch.v` (the kit testbench plus batch counters) confirms the overlap: 1 of 2 jobs in p6, 2 of 3 in
  p4, and 10 of 11, 11 of 12 and 4 of 5 in the three overlap tests are accepted before the previous job's `done`.
- Gate-level simulation of `final_overlapped/nl/conv_accel.nl.v` with the kit testbench: p1–p6 6/6, 0 X/Z.
- The batch testbench on the same netlist passes p4, p6, the three overlap tests, `stress_o1`, `stress_sat_round`,
  `stress_long_stall_b` and `stress_chain`: 0 X/Z, one `done` per job. For p4, p6 and the overlap tests the batch cycles
  equal RTL. The base netlist passes the same tests.

**Batch total cycles** (first acceptance to last `done`, same test files and stalls for both versions):

| Test | Jobs | Base | Overlapped | Change |
|---|---|---|---|---|
| p6 (N = 64, K = 3 then K = 16) | 2 | 25,423 | **25,047** | −1.5 % |
| p4 | 3 | 4,302 | **4,120** | −4.2 % |
| `gen_overlap_mix` | 11 | 20,399 | **19,095** | −6.4 % |
| `gen_overlap_slowin` | 5 | 5,812 | **5,358** | −7.8 % |
| `gen_overlap_small` | 12 | 10,560 | **6,751** | −36.1 % |
| `stress_chain` (gate level) | 10 | 106,579 | **106,265** | −0.3 % |
| `stress_long_stall_b` (gate level) | 4 | 78,883 | **70,210** | −11.0 % |

The gain per job boundary is the streaming time of the previous job's last band. It is small in p6, where the K = 16 job
dominates, and large for many short jobs behind a slow output side.

**Area, power and timing** (both full LibreLane 3.0.14 runs, `CLOCK_PERIOD` 13.0 ns; the two configs differ only in the
three RTL file names):

| Metric | Base (`final/`) | Overlapped (`final_overlapped/`) | Change |
|---|---|---|---|
| Total area | 1.6034 mm² | **1.6068 mm²** | +0.2 % |
| – standard cells / macros | 652,852 / 950,502 µm² | 656,302 / 950,502 µm² | |
| `power__total` | 25.89 mW | **26.45 mW** | +2.2 % |
| p6 batch total cycles | 25,423 | **25,047** | −1.5 % |
| Achieved period | 12.096 ns | **11.922 ns** | −1.4 % |
| p6 batch time (cycles × achieved period) | 0.3075 ms | **0.2986 ms** | −2.9 % |
| p6 batch energy (`power__total` × time) | 7.96 µJ | **7.90 µJ** | −0.8 % |
| TT setup ws nom / min / max | +0.904 / +1.478 / +0.516 ns | +1.078 / +1.591 / +0.641 ns | |
| TT hold ws nom / min / max | +0.315 / +0.410 / +0.228 ns | +0.263 / +0.325 / +0.175 ns | |
| Flip-flops after flattening | 4,078 | 4,090 | +12 |
| LVS / KLayout DRC / Magic DRC / XOR | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 | |
| Antenna nets / pins, routing DRC | 0 / 0, 0 | 0 / 0, 0 | |
| Max slew / cap / fanout warnings (nom_tt pins) | 1,973 / 48 / 312 | 1,863 / 51 / 318 | |

The batch cycles are the architectural gain. The shorter period and the area and power differences also include
placement variation between the two runs: the worst path of the overlapped run is the latched image size in
`tile_feeder` (`n_q`) → `u_img_mem.u_bank1` address, logic that the overlap does not change. Magic DRC runs with the
SRAM macros as abstract views in both configs (section 6.1).

### 9.1 Stress tests

`python3 tb/gen_tests.py <dir> --stress` writes 10 tests with expected outputs from `model/gold.py`:

| Test | What it covers |
|---|---|
| `stress_allk_k2_7`, `_k8_12`, `_k13_16` | every K from 2 to 16 with an odd and an even N, stalls on both sides |
| `stress_o1` | 10 jobs with N = K = 16 (O = 1) and extreme M and s |
| `stress_sat_round` | results that saturate at 255, and sums that land exactly on one half before rounding |
| `stress_random_0`, `_1` | 10 random jobs each, with random input gaps and output stalls |
| `stress_long_stall_a`, `_b` | output stalls of up to 900 cycles with heavy input gaps (up to 40 cycles) |
| `stress_chain` | 10 back-to-back jobs alternating N = 64, K = 16 with O = 1 |

K = 1 is outside the legal range (2..16), so it is not tested.
