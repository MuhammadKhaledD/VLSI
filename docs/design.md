# conv_accel: design document

**Team T13** — CMPG307 convolution accelerator, sky130A, LibreLane 3.0.14, `CLOCK_PERIOD` = 13.0 ns.
Repository: <https://github.com/MuhammadKhaledD/VLSI>

The repository holds two versions, both with top module `conv_accel` and the same ports:

| Version | File list | LibreLane config | Run output | Run tag |
|---|---|---|---|---|
| **Base** (graded for correctness and PPA) | `rtl/files.f` | `config/config.json` | `final/` | `fg` |
| **Overlapped jobs** (bonus) | `rtl/files_overlapped.f` | `config/config_overlapped.json` | `final_overlapped/` | `fgo` |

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
| `img_mem` | Image store: two 2 KB banks. It splits each stream word into byte-masked writes of image rows and serves 8 read channels, one per array column, with per-bank arbitration. Each channel has two capture registers, one per lane of its column (main and shadow, 2.2). |
| `tile_feeder` | Schedules one 8×8 output tile: one weight stream for all rows and one pixel stream per column. The weights pass a 2-entry shift-register queue whose head is copied into one 8-bit register per array row. The next image word is requested speculatively. The array advances (`en`) only when every input it needs is present, so memory latency only stalls it; `en` is a register, computed one cycle ahead from the next state. For K ≥ 8 a second (shadow) lane per column preloads the next kernel row's 7 fill pixels (fast schedule, 2.2). |
| `sys_array`, `pe` | 8×8 output-stationary systolic array. Weights hop west→east and pixels north→south, one register per hop. Each PE holds a 24-bit accumulator and a shadow pixel register: the shadow registers of a column form a second north→south chain with a per-column shift enable, and a swap flag that moves east with the weights loads every pixel register from its shadow register. After the last MAC the accumulators shift east and leave at the right edge in 16 beats of 4, each beat 4 consecutive pixels of one output row. The drain runs while the next tile computes. |
| `rescale` | 4-lane, 3-stage pipeline: `acc·M`, then + rounding constant, then `>> s` with saturation to 255. |
| `out_buf` | One 1 KB macro used as two 128-word halves (ping-pong). One band writes its tiles into one half while the previous band streams out of the other. Each drain beat is written as one row-major word of 4 pixels, and the reader sends one word (up to 4 pixels) per cycle. |
| `out_pack` | Merges the 1–4-pixel beats into continuous 32-bit words, zero-pads the last word and pulses `pack_done`. |
| `ctrl_job` | Job FSM (IDLE, WLOAD, TSTART, TWAIT, TLAST, BWAIT, BSTART, WPACK): band and tile sequencing, compute during load, tile overlap, band output overlap. |

### 2.2 Mapping and tiling

- **Mapping.** PE(r, c) accumulates output pixel (oy0 + c, ox0 + r) of an 8×8 output tile. A **band** is 8 output
  rows. Its ⌈O/8⌉ tiles run left to right, then the next band starts.
- **Feed.** For kernel row kr, column c streams image row oy0 + c + kr, L = K + 7 pixels (8 outputs plus the
  K − 1 halo). One weight stream feeds all rows.
- **Packed last band.** When the last band has at most 4 output rows (O mod 8 = 1–4), column c computes row
  c mod rows of x-segment c / rows: one tile covers 2, 4 or 8 segments of 8 output columns (rows ≤ 4, ≤ 2, 1).
  p6 job 1 (O = 49) ends with a 1-row band: 1 tile instead of 7.
- **Fast schedule (K ≥ 8).** Kernel row 0 is fed as above (L = K + 7 steps, the first 7 only fill the pixel
  chain). During kernel row kr the feeder also shifts the 7 fill pixels of row kr + 1 (x = ox0 + K + 6 … ox0 + K)
  into the column's shadow chain, on any steps where its shadow lane has a pixel. The last tap of row kr carries
  the swap flag, so row kr + 1 starts directly with its first tap and the main lane streams only x = ox0 + K − 1
  … ox0 (K pixels). A step runs only with a shadow pixel once the pixels still missing equal the steps left before
  the column's swap, so the chain is always complete at the swap; a slow lane stalls the array, it cannot
  deadlock it. The two lanes of a column share its `img_mem` channel: the main lane goes first while it moves,
  the shadow lane is urgent only when a step waits for it.
- **Tile time.** A tile takes **K·(K + 7) + 7 array steps** for K < 8 and **K² + 14** with the fast schedule.
  MAC utilisation is K/(K + 7) (30 % at K = 3) and K²/(K² + 14) for K ≥ 8 (95 % at K = 16; 70 % before).
- **Tile overlap.** The 16-beat drain of a tile runs during the next tile of the band: the next tile starts as
  soon as the last tap is done (`drain_start`). Column c is read for the last time at drain beat 2c + 1, before the
  next tile's first tap reaches it (beat ≥ 8 + c), so no sum is overwritten. Only the last drain of a band is
  waited for (TLAST, 2.5).
- **p6 (graded).** Both jobs use N = 64:
  - job 0 (K = 3): 64 tiles × 37 steps;
  - job 1 (K = 16): 43 tiles (6 bands × 7, plus 1 packed tile for the 1-row band) × 270 steps.
- **Compute during load.** A band starts once the kernel and the band's rows (up to oy0 + K + 7) are in memory.
- **Output overlap.** A finished band streams out of one `out_buf` half while the next band computes into the other.
- **Output rate.** `out_buf` sends one word of up to 4 pixels per cycle: job 0 of p6 (3,844 output pixels) needs
  992 read beats against 2,368 compute steps, so the output side no longer limits it.

### 2.3 Large kernels

K = 16 runs the fast schedule (2.2): kernel row 0 takes 23 steps, rows 1–15 take 16.

- **Accumulator.** 24 bits hold the worst case, 256 · 255 · 255 = 16,646,400 < 2²⁴.
- **Kernel store.** The kernel (K² ≤ 256 bytes = 64 words) fits in a quarter of `kern_mem`.
- **Pixel bandwidth.** This, not the MACs, is the limit at K = 16. With the fast schedule each column needs 6 words
  per 16-step row (4 main, 2 shadow), so the 8 columns need 48 words per 16 cycles: 75 % of the 4 read ports the
  two banks have once the image is loaded (3.2). Measured (RTL, p6 job 1): 41 of the 43 tiles stall for at most
  3 cycles; the first two (320 and 32 cycles) run while the image is still loading and port 0 still writes.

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
- **Port clock gates.** Each port's clock pin is driven by a `dlclkp` clock gate that is enabled only in cycles
  that access the port (enable = `!csb`), and `kern_mem` port 1's clock is tied low. The access timing is unchanged
  (section 3, item 10).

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
   - **No clock non-default rule.** `CTS_APPLY_NDR` = `none` (LibreLane default `half`: 2× spacing on the upper
     half of the clock-tree levels). With the larger RTL of items 9–11, global routing did not converge in 50
     iterations. It then removed the rule from one clock net per round, at about 12 minutes per round. With
     `half` we stopped run `fe` after 3 rounds; with `root_only` the gated clock trees each have their own root,
     and we stopped it after 2 more (all with the earlier macro arrangement, item 7; not re-tested after the
     move). The rule only changes spacing; the flow's STA has no crosstalk analysis, so
     only the extracted clock-net capacitance changes.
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
   - **Measured (RTL).** p6 **25,422 → 23,159 cycles (−8.9 %)**: job 0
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
   - **Macros on both sides (run `fe`).** With the RTL of items 8–11 the left-hand macro columns no longer routed.
     Port 0 of each image bank also serves reads after loading, and its address, clock and select pins are on the
     bank's left edge, away from the logic. The feeder of items 9–11 has twice the read lanes, and the `kern_mem` and
     `out_buf` traffic also had to pass the image banks.
     - Measured with a global route of the placed design without extra iterations: 30,276 overflow, 23,005 of it over
       the image banks and 6,164 in the channel between them. 34 % of the cells were outside the logic region. The
       flow's global routing still had 16,773 overflow after its 50 extra iterations.
     - Pins kept off the left edge and density 50 % (from 40 %) alone did not help: 38,798 overflow on the same probe.
     - Now the image banks sit at the left edge (x = 80, port 1 facing the logic), and `kern_mem` and `out_buf` at the
       right edge (x = 2040, port 0 facing the logic). The logic is in the middle, and the I/O pins are on the top
       and bottom edges between x = 820 and 2000 (`IO_EXCLUDE_PIN_REGION`). Density stays 50 %.
     - Same probe: 10,694 overflow before the extra iterations and **0 after them**; 88 % of the cells are in the
       middle region.
8. **Packed last band (RTL only).** `ctrl_job` picks the packing from the last band's row count; the feeder keeps
   one origin per column (`c_ox0`) and `out_buf` maps the beats of column c to its row and segment.
   - **Measured (RTL).** p6 **23,159 → 20,827 cycles (−10.1 %)**: job 1 19,905 → 17,573 (7 → 1 tile in the last
     band). p2 640 → 530, p3 2,733 → 2,461, p4 job 1 3,091 → 2,761; p1, p5 and p6 job 0 unchanged (no band of
     ≤ 4 rows).
9. **Fast schedule with a shadow pixel chain, K ≥ 8 (RTL only).** Removes the 7 fill steps of kernel rows
   1 … K − 1 (2.2).
   - **Hardware.** Per PE one 8-bit shadow register with shift enable and the swap flag in the weight pipeline
     (64 × 9 flip-flops); per `img_mem` channel a second 32-bit capture register; per feeder column a shadow lane
     (address chain, pixel pin, item count) and a steps-to-swap counter. Flip-flops (hierarchy kept, same count
     as section 4): 4,277 → 5,795.
   - **Measured (RTL).** p6 **20,827 → 16,011 cycles (−23.1 %)**: job 1 17,573 → 12,757. p3 2,461 → 2,170;
     p1, p2, p4, p5 and p6 job 0 unchanged (K < 8).
   - **Not kept (same RTL otherwise):** the shadow items loaded in a fixed window, the last 7 steps before the
     swap. Every shadow word was then needed with zero slack and lost its channel to the main lane: p3 2,430
     cycles with 659 pixel-miss cycles, against 2,170 and 399 now.
10. **SRAM port clock gates (run `fe`).** Extends R1 (item 1) to every port and every idle cycle.
   - **Change.** Each SRAM port clock goes through a `sky130_fd_sc_hd__dlclkp_1` whose enable is the port's
     access (`!csb`): 7 gates (4 in `img_mem`, 1 in `kern_mem`, 2 in `out_buf`). The address and data timing is
     unchanged: the gated edge is the clk edge of the access cycle.
   - **Port activity, p6, RTL (16,017 cycles).** `img_mem` port 0 / port 1: 42.7 % / 79.4 % (bank 0),
     42.5 % / 78.8 % (bank 1); `kern_mem` 72.7 %; `out_buf` write 10.7 %, read 10.2 %.
   - **Real saving.** With the `.lib` energy per edge and this activity, the macro clock pins draw about 6.6 mW
     instead of 13.0 mW at p6 (−49 %).
   - **Reported saving.** The flow's power analysis is vectorless: OpenSTA gives a gated clock the clock's
     activity scaled by the static probability it propagates for the enable (0.5 for a primary input, checked
     with a two-flop test netlist). For these enables, products of several request terms, that probability is
     close to 0, as for the row gates of item 4. So `power__total` drops by almost the whole 13.0 mW macro clock
     power, about twice the real saving. Signoff, `max_ff` (the `power__total` corner, section 5.2): the `Macro` group
     of the power report is 12.98 mW in run `fb` and 0.05 mW (leakage only) in run `fe`.
   - **Measured.** p1–p6 cycles unchanged in both versions.
11. **Registered image-size compares (timing, run `fe`).** Run `fb` failed setup at max_tt (−0.179 ns; nom_tt
   +0.263 ns) on `n_q` → `px`/`py` < N → `can_load` → request → `img_mem` arbitration → `u_bank1.addr1`. Every
   address path under 1.2 ns of slack at max_tt started at `n_q`, which fans out to all 16 feeder lanes.
   - **Change.** px < N and py < N, and the same for the shadow lane, are registers. They are loaded from the
     next px and py, so the compares leave the request path. A simulation check asserts in every cycle that
     they equal the direct compares. Cost: 32 flip-flops (4 per column; 5,795 → 5,827).
   - **Measured.** p1–p6 cycles unchanged in both versions, no check error. Signoff of run `fe` (with the
     floorplan of item 7): max_tt setup +0.933 ns, nom_tt +1.290 ns. None of the reported worst paths (2,000
     endpoints at nom_tt, slack up to 9.9 ns) passes through `n_q`. The worst paths now start at the latched K (`k_q` → `img_mem` arbitration → `u_bank1` port-0
     address, +1.290 ns) and at the tile origin (`tile_oy0` → a lane's next word index, +1.338 ns).
12. **Clock gates on data registers, and timing-driven placement (runs `fg`, `fgo`).** These registers loaded
   through a load-enable mux. Now each group of them gets its clock through a `sky130_fd_sc_hd__dlclkp_1` and
   loads only when it takes new data. That adds 27 gates, 42 `dlclkp` in all:
   - **`img_mem` capture registers.** The 2 × 8 × 32-bit capture registers (main lane and shadow lane per channel)
     load only when a word arrives for their lane: 16 gates (`u_cgc`, `u_cgc2`).
   - **`tile_feeder` per-tile constants.** The 8 × 46 bits of column geometry change once per tile. One gate per
     column (`u_cgt`, enable `tile_start`): 8 gates.
   - **`rescale` stages.** The shift, product, sum and pixel registers loaded on every ready cycle, so they toggled
     while the pipeline was idle. Each stage now loads only when a valid beat moves into it (`r1 & in_valid`,
     `r2 & v1`, `r3 & v2`): 3 gates (`u_cg1`..`u_cg3`). The valid bits keep their reset and enables.
   - **Placement.** `PL_TIMING_DRIVEN` is true in both configs. The first run of this RTL without it failed
     max_tt setup (−0.673 ns; nom_tt −0.187 ns) on `tile_oy0` → feeder column 6 paths.
   - **Behaviour.** Unchanged. p1–p6 cycles are the same in RTL and at gate level, and the fuzz suite of section 5.3
     passes on both versions.
   - **Measured enable duty (p6, RTL).** Capture 21 %, shadow capture 6.9 %, `tile_start` 0.67 %, rescale stages
     10.7 %.
   - **Signoff, Base (`fe` → `fg`).**
     - Power: `power__total` 20.12 → 13.18 mW (−34.5 %).
     - Standard-cell area: 777,588 → 766,705 µm² (−1.4 %).
     - Setup: nom_tt ws +1.290 → +1.213 ns.
     - Energy: 3.77 → 2.49 µJ (−34.1 %).
   - **Caveat on the reported power.** As for item 10, the vectorless analysis scales each gated clock by the
     static probability of its enable, which is near 0 for these product enables. The measured duties above are
     higher, so part of the reported saving is an artefact of the vectorless method. The data registers do toggle
     less: they no longer load on idle cycles.
13. **Not kept, other:** the 1 KB macro `sram_1rw1r_32_256_8_sky130` (smaller, 168,000 µm²) draws 19.03 pJ per clock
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
flattens the design, after which cross-block optimisation leaves **5,752 flip-flops** (1,186 `dfrtp`, 42 `dfstp`,
4,460 `dfxtp_2` and the 64 instantiated `dfxtp_1`) plus 42 clock-gate cells (`dlclkp`: 8 PE-row gates, 7 SRAM-port
gates, 16 `img_mem` capture gates, 8 feeder tile gates, 3 rescale gates). That is the LibreLane synthesis report of
the submitted Base run (`fg`); the Overlapped run (`fgo`) has 5,758 (4,466 `dfxtp_2`, section 9). The table below
counts the RTL before item 12 (hierarchy kept). Item 12 changes how registers are clocked, not what they store. After
flattening, the count rose from 5,680 (run `fe`, without the item-12 gates) to 5,752; we did not re-measure the
per-block counts.

| Block | Flip-flops | What they store |
|---|---|---|
| `conv_accel` (top) | 31 | latched job configuration: N 7, K 5, M 8, s 5, O 6 bits |
| `ctrl_job` | 25 | FSM state (one-hot after Yosys FSM recoding), band/tile position (ty, tx), rows needed, pending-drain counter, output-busy and done flags, `ready` |
| `in_unpack` | 29 | stream phase (kernel/image), remaining-word counter and its last-word flag, block sizes |
| `kern_mem` | 12 | write address, `loaded`, read valid, byte select |
| `img_mem` | 608 | 8 × 32-bit read-capture registers for the feeder's main lane and 8 more for its shadow lane, with their valids; the held third write (data, address, mask); write position and rows-loaded counters; read-grant registers |
| `tile_feeder` | 1,289 | per column: main and shadow pixel position, pixel pin, valid, word address and request state, the column's window bounds (first column, last row, shadow end) and the registered image-size compares; 2-entry weight queue (with clear and swap flags) and the 8 × 8-bit per-row weight registers; registered `en`; phase/schedule counters and the fast schedule's per-column swap counters (`srem`); latched tile origin and job size |
| `sys_array` (control) | 6 | drain sequencer |
| `pe` × 64 | 52 each, **3,328** | weight pipeline (8 bits + valid + clear + swap flag), pixel pipeline (8 bits + valid), shadow pixel (8 bits), 24-bit accumulator |
| `rescale` | 305 | 3 pipeline stages × 4 lanes (32-bit products, 33-bit sums, 8-bit pixels), shift and valid bits |
| `out_buf` | 119 | drain-beat counter, tile word column, ping-pong bank bits, latched O, band rows and tile packing (2 bits), read-out counters, 2-entry word queue (2 × 32 bits + pixel counts) |
| `out_pack` | 75 | 32-bit output word, 24-bit residual, word counter and flags |
| **Total (hierarchical)** | **5,827** | 5,680 after flattening |

## 5. PPA

Grading:
- Time = p6 cycles × (`CLOCK_PERIOD` − TT setup ws);
- Area = stdcell + macros;
- Energy = `power__total` × Time.

### 5.1 Baseline vs P-FINAL (measured)

- **Baseline** = commit `d7b2ff9`, the previous full run.
- **P-FINAL** = the RTL of the previous submission with the earlier configuration (post-GRT hold margin 0.25 ns,
  section 3), in a partial run up to `STAMidPNR-3` (after global routing). The signoff numbers are in 5.2.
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

Full LibreLane 3.0.14 runs, all with `CLOCK_PERIOD` 13.0 ns:
- **Baseline**: commit `d7b2ff9`, before the optimisations of section 3;
- **Previous submission**: run `final_h`, items 1–4 of section 3;
- **Run `fb`**: items 1–7 (the wide die), before the packed band and the fast schedule; not clean (max_tt setup);
- **Run `fe`**: items 1–11, the previous candidate (before item 12);
- **Submitted run**: run tag `fg`, exactly `config/config.json` and the RTL of this repository (items 1–12); its
  `final/` is the submitted `final/`.

| Metric | Baseline | Previous submission | Run `fb` | Run `fe` | **Submitted run (`fg`)** |
|---|---|---|---|---|---|
| TT setup ws (nom_tt, graded) | +1.942 ns | +0.904 ns | +0.263 ns | +1.290 ns (min_tt +1.827, max_tt +0.933) | **+1.213 ns** (min_tt +1.742, max_tt +0.876) |
| TT setup violations (nom / min / max) | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / **1** (max_tt −0.179 ns) | 0 / 0 / 0 | **0 / 0 / 0** |
| TT hold ws (nom / min / max) | −0.034 / +0.023 / −0.097 ns | +0.315 / +0.410 / +0.228 ns | +0.297 / +0.371 / +0.155 ns | +0.204 / +0.326 / +0.099 ns | **+0.214 / +0.344 / +0.101 ns** |
| Achieved period (`CLOCK_PERIOD` − ws) | 11.058 ns | 12.096 ns | 12.737 ns | 11.710 ns | **11.787 ns** |
| p6 cycles | 29,002 | 25,422 | 23,159 (RTL) | 16,011 | **16,011** (3,254 + 12,757; RTL = gate level) |
| Gate-level sim of `final/nl` (section 5.3) | – | – | – | 32/32, 9/9, protocol: pass | **32/32 kit tests, 9/9 batch tests, protocol: pass; 0 X/Z** |
| Time | 0.3207 ms | 0.3075 ms | 0.2950 ms | 0.1875 ms | **0.1887 ms** |
| Total area (stdcell + macros 950,502 µm²) | 1.5707 mm² (620,197) | 1.6034 mm² (652,852) | 1.6077 mm² (657,245) | 1.7281 mm² (777,588) | **1.7172 mm²** (766,705) |
| `power__total` | 27.48 mW | 25.89 mW | 26.69 mW | 20.12 mW | **13.18 mW** |
| Energy | 8.81 µJ | 7.96 µJ | 7.87 µJ | 3.77 µJ | **2.49 µJ** |
| LVS | 0 errors | 0 errors | 0 errors | 0 errors | **0 errors** |
| KLayout DRC / XOR | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | **0 / 0** |
| Magic DRC, full GDS (total / outside the macros) | 15,963,402 / 0 | 15,963,402 / 0 | – | not completed (out of memory) | not run (section 6, item 1) |
| Magic DRC, flow step (`magic__drc_error__count`) | 15,963,402 | 0 | 0 | 0 | **0** (SRAM macros as abstract views) |
| Antenna violating nets / pins | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | **0 / 0** |
| Detailed-routing DRC / illegal overlaps | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | **0 / 0** |
| Max slew / cap / fanout warnings (nom_tt pins) | 1,331 / 193 / 228 | 1,973 / 48 / 312 | 2,173 / 49 / 316 | 1,950 / 52 / 561 | **756 / 67 / 403** |
| Flow end status | `ERROR` (hold, Magic DRC) | Flow complete | `ERROR` (max_tt setup) | Flow complete | **Flow complete** (warnings only, section 6) |

- **Against the previous submission:** Time **−38.6 %** (cycles −37.0 %, period −2.6 %), energy **−68.8 %**, area
  **+7.1 %**. Against run `fe`: Time +0.66 %, area −0.63 %, energy −34.1 % (item 12).
  - Cycles: the packed last band (item 8) and the fast schedule (item 9).
  - Power: mostly the SRAM port clock gates (item 10) and the data-register clock gates (item 12). The reported
    value has no macro clock power at all; the real saving is smaller (items 10 and 12).
  - Area, run `fe` against run `fb` (+120,343 µm² of standard cells): combinational cells +47,162, flip-flops +34,031
    (4,193 → 5,680), timing-repair and hold buffers +27,851, other buffers +6,824, clock buffers +2,187, antenna
    diodes +1,369 µm².
- **`power__total`** is the value of the **last** STA corner, `max_ff_n40C_1v95` (LibreLane 3.0.14 merges the
  per-corner power metrics in `STA_CORNERS` order without a corner suffix). The TT reports of run `fg` give
  nom_tt 11.13 mW, min_tt 10.91 mW, max_tt 11.33 mW (run `fe`: 17.01 / 16.68 / 17.29 mW). We did not reorder the corners to change the metric.
- **Worst setup path of run `fg` (nom_tt):** a flip-flop → `img_mem` arbitration → `u_bank1` address, +1.213 ns.
- **Worst setup paths of run `fe` (nom_tt):** latched K (`u_tile_feeder.k_q`) → `img_mem` port-0 arbitration →
  `u_bank1` `addr0` +1.290 ns (17 of the 2,000 reported endpoints). Then the tile origin (`tile_oy0`) → each lane's
  next word index (`rwx`, `srwx`) +1.338 ns, and a lane's request state → `u_bank0` +1.580 ns. K and the tile origin
  change at most once per tile, so registering values derived from them would raise the worst slack only to the
  +1.58 ns of the request paths (about 2.5 % of Time). We did not make that change.
- **Worst hold paths (run `fe`; run `fg`: +0.214 ns at nom_tt, +0.101 ns at max_tt):** input ports (`in_data` → `img_mem` held write data and `u_bank0` `din0`, `cfg_image_size`,
  `cfg_kernel_size`, `in_valid`) → their first flops: +0.204 ns at nom_tt, +0.099 ns at max_tt. Register-to-register
  paths are all above them, which is why the post-GRT hold margin stays 0.75 ns (section 3, item 3).

### 5.3 Verification of the submitted RTL and netlists

- **RTL** (Icarus 12.0), both file lists (`rtl/files.f`, `rtl/files_overlapped.f`):
  - `STRESS=1 sh sim/run_all.sh`: all 8 unit testbenches and all 32 top-level tests pass (p1–p6, `tests/mine`, the
    corner, stall and overlap tests, and the 10 stress tests of section 9.1).
  - `sh sim/run_extra.sh`: also passes. It runs the array and rescale unit tests (reset, X, rescale corners),
    `tb/tb_edge.v` (16 jobs with forced feeder stalls, mid-job resets, every image read checked against the
    feeder's window) and all 41 scenarios of `tb/tb_abc_critical.v`.
  - Randomized and corner-case suite (generated with `model/gold.py`; the generator is not in the repository):
    105 tests, 664 jobs, under 9 stall profiles (input gaps up to 1,500 cycles, output stalls up to 60 cycles at
    99 % probability, start delays up to 5,000 cycles). It covers:
    - every O mod 8 for K = 2..16, and N from K to 64;
    - corner and centre impulses, and N = 16..20, 31, 33 and 61..64;
    - M/s extremes, exact halves, the 255/256 boundary and 32-bit rounding overflow;
    - back-to-back runs of up to 64 tiny jobs, and long idle gaps.

    Results: kit and batch testbenches, both versions, the RTL of items 1–12 (plus p6): **all pass**, 0 X/Z,
    0 interface errors. The same suite on the RTL without item 12 also passes. A 36-test subset (155,082 job cycles)
    also passes at gate level on the netlists of runs `fe` and `feo`.
- **Gate level** on `final/nl/conv_accel.nl.v` (run `fg`) and `final_overlapped/nl/conv_accel.nl.v` (run `fgo`).
  - Setup: Icarus with `-DFUNCTIONAL -DUNIT_DELAY=#1`, i.e. zero-delay combinational cells and 1 ns
    clock-to-Q on flops and latches, no SDF. The PDK's SRAM models are used.
  - Kit testbench, all 32 tests: **32/32**, 0 X/Z output words, 0 `ERROR` lines. Base p6: 3,254 + 12,757 =
    16,011 cycles, the same as RTL.
  - Batch testbench (back-to-back jobs, section 9): p4, p6, the three overlap tests, `stress_o1`,
    `stress_sat_round`, `stress_long_stall_b` and `stress_chain`: **9/9**, 0 interface errors, batch cycles equal
    to RTL.
  - `tb/tb_protocol.v`: **passes** (14 jobs, 11,752 cycles, as in RTL) with the flop delay set to 0.1 ns. It
    checks the control outputs 1 ns after an asynchronous reset. With the 1 ns flop delay, that sample and the
    flops' reset fall in the same time step, and the test reports 4 race errors at those points.
  - Overlapped netlist: the same results. Kit 32/32 with 0 X/Z (p6 3,254 + 12,757 cycles: the kit testbench
    starts a job only after the previous `done`); batch 9/9 with 0 interface errors and the RTL batch cycles
    (section 9). `tb_protocol` passes when compiled with `-DOVERLAPPED`, as `sim/run_all.sh` does for this file
    list (14 jobs, 9,744 cycles, as in RTL). Without the define it applies the base design's
    "`ready` stays low while a job runs" check.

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
   - **Evidence, previous submission (run `final_h`, the same four macros at other positions).** Two Magic DRC
     runs on its final GDS:
     - *Full GDS, macros flattened in:* **15,963,402 error boxes, 0 outside the four macro outlines** (outlines from
       the placements in its `config.json` and the sizes in the PDK LEFs). Same count as the baseline. All are
       bitcell rules: `diff/tap.9` 1,737,486, `li.1` 1,310,466, `licon.8` 1,064,797, `poly.8` 1,056,446,
       `diff/tap.1`, `licon.5a`, `licon.14`, `via.1a`, …
     - *Flow step, macros as abstract views:* 0 errors.
   - **Evidence, submitted run (`fe`).**
     - *Flow step, macros as abstract views:* **0 errors.** `MAGIC_DRC_MAGLEFS` loads the PDK's own `maglef`
       views of the two SRAM macros before the GDS, so Magic treats the macros as black boxes (pins and
       obstructions only) and checks everything we placed and routed: standard cells, routing, PDN, and the
       connections to the macro pins. This is the value in `final/metrics.json` (`magic__drc_error__count` 0).
     - *Full GDS, macros flattened in:* **not completed.** We ran the same full-GDS check on `fe`'s final GDS. The
       kernel's out-of-memory killer stopped Magic after 2 h 40 min at 7.5 GB resident (the WSL machine has
       7.6 GiB). This layout is larger than the previous submission's (2.6 × 1.4 mm die, 578,193 instances), and
       the run produced no report. So for `fe` we have no full-GDS count. The macros are the same PDK cells as in
       `final_h`, so their internal errors are the same kind.
   - **Evidence, submitted run (`fg`).** Flow step with abstract views: **0 errors** (`final/metrics.json`). We did not
     run the full-GDS check: on `fe`, a layout of the same size, it ran out of memory. The macros and their outlines
     are the same as in `fe`.
     - Why two checks: LibreLane turns each Magic error box into a Python object. With 16 million boxes inside the
       vendor macros, that conversion alone needs more than the machine's RAM, so the flow step uses the abstract
       views. The abstract-view check is the flow's own pass/fail on our layout.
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
   - Submitted run (`fg`), nom_tt (pins): **756 max-slew, 67 max-cap, 403 max-fanout**. Other TT corners: slew
     warnings at max_tt 964 / min_tt 455, cap 80 / 47. Run `fe`: 1,950 / 52 / 561 at nom_tt.
   - ss and ff corners (not graded, item 4; `final/metrics.json`): the corner-less totals
     `design__max_slew_violation__count` / `design__max_cap_violation__count` (the worst corner) are **13,140 / 121**
     (run `fe`: 21,866 / 177, at max_ss). Max-fanout is 403.
   - Reduced from the first full run (3,564 slew, 193 cap at nom_tt) by long-wire buffering
     (`DESIGN_REPAIR_MAX_WIRE_LENGTH` / `GRT_DESIGN_REPAIR_MAX_WIRE_LENGTH` 800 µm, `CTS_CLK_MAX_WIRE_LENGTH`
     400 µm) and by re-running design repair after global routing (`RUN_POST_GRT_DESIGN_REPAIR`).
   - Max-fanout: mostly clock-tree leaf buffers. TritonCTS puts up to 14 flip-flops on one leaf buffer, above the
     limit of 8 (run `fe`: 369 of the 470 violating pins in the nom_tt report were such leaves). The previous
     submission had 312 warnings with 4,193 flip-flops; this design has 5,752.
   - What remains: high-fanout control nets that span the 2.6 × 1.4 mm die (the array drain and clock-gate enables,
     feeder broadcast nets), the SRAM `addr`/`din` pins (their `.lib` limit is the fixed 0.5 ns, section 7), and nets
     whose slew only exceeds the limit after RCX. Timing is met at all TT corners with these slews (the STA uses
     them).
4. **Setup and hold at the ss/ff corners.** Reported as warnings by the checkers (run `fg`: ss setup −9.25 ns, ss hold
   −1.6 ns). Not graded: the SRAM `.lib` is TT-only and is used unchanged at every corner, and the project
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
| Muhammad Khaled | 91240653 | [@MuhammadKhaledD](https://github.com/MuhammadKhaledD) | Repository setup; control and output buffering (`ctrl_job.v`, `out_buf.v`, `conv_accel.v`): early compute start (`S5`, the next band's compute begins before the previous band has finished draining), ping-pong band output (`S6`, two output banks, so one band streams out while the next is written) and the packed last band; `tb/ctrl/` unit tests; overlapped-jobs bonus RTL (`ctrl_job_overlapped.v`, `conv_accel_overlapped.v`) |
| Mohamed Hosny | 9230757 | [@MSH-20](https://github.com/MSH-20) | Output stage, stream packing and verification (`rescale.v`, `in_unpack.v`, `out_pack.v`): 4-lane, 3-stage rescale pipeline, input/output stream packing and byte masking; verification harnesses (`tb/compute/`, `tb_edge.v`, `tb_abc_critical.v`, `tb_protocol.v`, `tb_conv_accel_batch.v`), the 106-test randomized fuzz suite, and the final RTL and gate-level compliance audit |
| Adham Mansour | 91240144 | [@adham-19](https://github.com/adham-19) | Feeder and memory-bandwidth optimizations (`rtl/tile_feeder.v`, `rtl/img_mem.v`): two-entry weight read queue (`S4`), two-word pixel prefetch (`S3`), second `img_mem` read port with parallel arbitration (`R3`), and the K ≥ 8 fast schedule with a shadow pixel chain |
| Hassan Ahmed Eladl | 91240265 | [@Hassan7Eladl](https://github.com/Hassan7Eladl) | Compute core (`pe.v`, `sys_array.v`): 8×8 output-stationary systolic array design, no async reset on the PE accumulator (`S2`), east-drain architecture, per-row/SRAM-port/data-register clock gating (`S9` and later); LibreLane flow integration, final signoff runs (`final/`, `final_overlapped/`, runs `fg`/`fgo`), `TA_submission/`, and `docs/design.md` |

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
the last drain). The design adds 6 flip-flops in the RTL (top +8, `ctrl_job` −2; 5,833 against 5,827 with the
hierarchy kept, 5,686 against 5,680 after flattening) and no memory.

**Verification** (Icarus 12.0; `FILES=rtl/files_overlapped.f sh sim/run_all.sh`, add `STRESS=1` for the stress tests):

- All 8 unit testbenches and all 32 top-level tests pass on both versions: p1–p6, `tests/mine`, the corner, stall and
  overlap tests, and the 10 stress tests of `tb/gen_tests.py --stress` (section 9.1).
- `tb/tb_protocol.v` and `tb/ctrl/tb_ctrl_sys.v` check that no more than two jobs are in flight and that outputs and
  `done` belong to the oldest job. For the base version they also check that `ready` stays low while a job runs.
- `tb/tb_conv_accel_batch.v` (the kit testbench plus batch counters) confirms the overlap: 1 of 2 jobs in p6, 2 of 3 in
  p4, and 10 of 11, 11 of 12 and 4 of 5 in the three overlap tests are accepted before the previous job's `done`.
- `sh sim/run_extra.sh` (edge, reset and stall scenarios, section 5.3) passes on both versions.
- Gate level (section 5.3), `final_overlapped/nl/conv_accel.nl.v`:
  - Kit testbench: all 32 tests pass, 0 X/Z.
  - Batch testbench: p4, p6, the three overlap tests, `stress_o1`, `stress_sat_round`, `stress_long_stall_b` and
    `stress_chain` pass with 0 X/Z, 0 interface errors and one `done` per job. The same jobs are accepted early as
    in RTL (also 9 of 10 in `stress_o1` and 13 of 14 in `stress_sat_round`).
  - `tb_protocol` passes.
  - The base netlist passes the same tests.

**Batch total cycles** (first acceptance to last `done`, same test files and stalls for both versions). These are RTL
counts; the gate-level runs of section 5.3 give the same counts, and the last two rows were run at gate level only:

| Test | Jobs | Base | Overlapped | Change |
|---|---|---|---|---|
| p6 (N = 64, K = 3 then K = 16) | 2 | 16,012 | **15,912** | −0.6 % |
| p4 | 3 | 3,291 | **3,236** | −1.7 % |
| `gen_overlap_mix` | 11 | 13,100 | **12,732** | −2.8 % |
| `gen_overlap_slowin` | 5 | 4,960 | **4,785** | −3.5 % |
| `gen_overlap_small` | 12 | 8,005 | **5,191** | −35.2 % |
| `stress_chain` | 10 | 65,971 | **65,825** | −0.2 % |
| `stress_long_stall_b` | 4 | 28,303 | **27,408** | −3.2 % |
| `stress_o1` (gate level) | 10 | 6,186 | **6,101** | −1.4 % |
| `stress_sat_round` (gate level) | 14 | 11,446 | **10,956** | −4.3 % |

The gain per job boundary is the streaming time of the previous job's last band. It is small in p6, where the K = 16 job
dominates, and large for many short jobs behind a slow output side.

**Area, power and timing** (both full LibreLane 3.0.14 runs, `CLOCK_PERIOD` 13.0 ns). The two configs differ in the two
RTL file names and in one antenna setting:
- `config_overlapped.json` sets `GRT_ANTENNA_REPAIR_DIODE_ONLY` to true.
- With the default repair (jumpers, then diodes), the Overlapped run's antenna step (`OpenROAD.RepairAntennas`)
  stopped with an OpenROAD global-router error: `GRT-0183`, heap underflow during 3D maze routing on the clock net
  `clknet_leaf_236_clk_regs`, while re-routing after the repair. It failed the same way with the ratio margin raised
  from 10 to 15.
- Diode-only repair passed: in run `feo`, 770 → 213 → 24 violations over its three iterations, 2,338 diodes. Run
  `fgo` (same setting, RTL of item 12) ends with 667 diodes and 0 antenna violations.

| Metric | Base (`final/`, run `fg`) | Overlapped (`final_overlapped/`, run `fgo`) | Change |
|---|---|---|---|
| Total area | 1.7172 mm² | **1.7183 mm²** | +0.06 % |
| – standard cells / macros | 766,705 / 950,502 µm² | 767,819 / 950,502 µm² | |
| `power__total` | 13.18 mW | **13.82 mW** | +4.9 % |
| p6 batch total cycles | 16,012 | **15,912** | −0.6 % |
| Achieved period | 11.787 ns | **10.759 ns** | −8.7 % |
| p6 batch time (cycles × achieved period) | 0.1887 ms | **0.1712 ms** | −9.3 % |
| p6 batch energy (`power__total` × time) | 2.49 µJ | **2.37 µJ** | −4.9 % |
| TT setup ws nom / min / max | +1.213 / +1.742 / +0.876 ns | +2.241 / +2.576 / +1.983 ns | |
| TT hold ws nom / min / max | +0.214 / +0.344 / +0.101 ns | +0.369 / +0.456 / +0.274 ns | |
| Flip-flops after flattening | 5,752 | 5,758 | +6 |
| LVS / KLayout DRC / Magic DRC / XOR | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 | |
| Antenna nets / pins, routing DRC | 0 / 0, 0 | 0 / 0, 0 | |
| Max slew / cap / fanout warnings (nom_tt pins) | 756 / 67 / 403 | 996 / 43 / 520 | |

The batch cycles are the architectural gain. The period, area and power differences come from the two place-and-route
runs, not from the overlap logic:
- The worst path of the overlapped run ends at `u_bank0` through the `img_mem` port arbitration (+2.241 ns); the
  base run's ends at `u_bank1` through the same arbitration (+1.213 ns, section 5.2). The overlap does not change
  that logic.
- In the previous pair of runs (`fe` / `feo`, without item 12), the order was reversed: +1.290 / +1.041 ns.

On p6 the overlap saves 100 cycles (0.6 %); with its shorter period, the overlapped run's batch time is 9.3 % and its
batch energy 4.9 % below the base run's. On the batch tests with many short jobs, the
overlap saves up to 35 % of the cycles (table above). Magic DRC runs with the SRAM macros as abstract views in both
configs (section 6.1).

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
