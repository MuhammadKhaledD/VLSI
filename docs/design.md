# conv_accel: design document

CMPG307 convolution accelerator, sky130A, LibreLane 3.0.14, `CLOCK_PERIOD` = 13.0 ns.
Numbers marked **[TBD after full signoff run]** are filled in from the submitted run's `final/` folder.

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
                               |      drain: 16 beats of 4 accumulators (24 b)
                  rescale (4 lanes, 3 stages)
                               |
                out_buf (1 KB, two band halves)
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
| `tile_feeder` | Schedules one 8×8 output tile: one weight stream for all rows (2-entry elastic queue) and one pixel stream per column. The next image word is requested speculatively. The array advances (`en`) only when every input it needs is present, so memory latency only stalls it. |
| `sys_array`, `pe` | 8×8 output-stationary systolic array. Weights hop west→east and pixels north→south, one register per hop. Each PE holds a 24-bit accumulator. After the last MAC the accumulators shift down and leave at the bottom edge, 4 per beat, in 16 beats. |
| `rescale` | 4-lane, 3-stage pipeline: `acc·M`, then + rounding constant, then `>> s` with saturation to 255. |
| `out_buf` | One 1 KB macro used as two 128-word halves (ping-pong). One band writes its tiles into one half while the previous band streams out of the other. Converts the drain's column-major order to row-major. |
| `out_pack` | Packs pixels into 32-bit words, zero-pads the last word and pulses `pack_done`. |
| `ctrl_job` | Job FSM (IDLE, WLOAD, TSTART, TWAIT, BWAIT, BSTART, WPACK): band and tile sequencing, compute during load, band output overlap. |

### 2.2 Mapping and tiling

- **Mapping.** PE(r, c) accumulates output pixel (oy0 + c, ox0 + r) of an 8×8 output tile. A **band** is 8 output
  rows. Its ⌈O/8⌉ tiles run left to right, then the next band starts.
- **Feed.** For kernel row kr, column c streams image row oy0 + c + kr, L = K + 7 pixels (8 outputs plus the
  K − 1 halo). One weight stream feeds all rows.
- **Tile time.** A tile takes **K·(K + 7) + 7 compute cycles**, then a 16-beat drain. MAC utilisation is
  K/(K + 7): 30 % at K = 3, 70 % at K = 16.
- **p6 (graded).** Both jobs use N = 64:
  - job 0 (K = 3): 64 tiles × 37 cycles;
  - job 1 (K = 16): 49 tiles × 375 cycles.
- **Compute during load.** A band starts once the kernel and the band's rows (up to oy0 + K + 7) are in memory.
- **Output overlap.** A finished band streams out of one `out_buf` half while the next band computes into the other.
- **Output bound.** `out_buf` reads one pixel per cycle. Job 0 has 3,844 output pixels but only 2,368 compute
  cycles, so it is output-bound.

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

`ctrl_job` accepts a job only in IDLE: `ready` is 1 only there (base design, no job overlap). For each band:

1. **WLOAD:** wait for the kernel and the band's rows.
2. **TSTART, TWAIT:** pulse `tile_start` for each tile and wait for its 16 drain beats.
3. **BWAIT:** wait if the previous band is still streaming out.
4. **BSTART:** pulse `band_start` for the `out_buf` reader.

After the last band, WPACK waits for the last output word and pulses `done`.

## 3. Optimisations kept in the submitted version

IDs refer to the experiment log in `revision.md`. "Same step" means the same LibreLane step, on the same machine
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
   - **Hold repair with margin.** The margins are 0.3 ns after CTS and 0.25 ns after global routing, with the
     post-GRT resizer enabled (`RUN_POST_GRT_RESIZER_TIMING`).
     - This fixes the baseline's TT hold violation (−0.034 ns). It came from about 0.8 ns of clock skew between the
       per-row gated clocks, and the path lost a further 0.13 ns after routing.
     - The extra hold buffers cost about 12k µm². We accept that, because a hold violation at signoff fails the flow.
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

Worst paths now, after global routing, all within 0.18 ns of each other:
1. Feeder weight-queue select → PE multiply-add → accumulator: 8.89 ns, full cycle (+3.565 ns).
2. `img_mem` arbitration → SRAM address: 8.54 ns (+3.70 ns).
3. SRAM read data → capture register: a half-cycle path, because the `.lib` launches `dout` at the falling edge
   (+3.74 ns).

## 4. Flip-flops per block

These counts come from a Yosys synthesis of the submitted RTL with the hierarchy kept. LibreLane flattens the design,
after which cross-block optimisation leaves **4,078 flip-flops** (749 `dfrtp`, 1 `dfstp`, 3,328 `dfxtp`) plus
8 clock-gate cells (`dlclkp`). That is the LibreLane synthesis report of the final configuration.

| Block | Flip-flops | What they store |
|---|---|---|
| `conv_accel` (top) | 31 | latched job configuration: N 7, K 5, M 8, s 5, O 6 bits |
| `ctrl_job` | 22 | FSM state, band/tile position (ty, tx), rows needed, output-busy and done flags, `ready` |
| `in_unpack` | 28 | stream phase (kernel/image), remaining-word counter, block sizes |
| `kern_mem` | 12 | write address, `loaded`, read valid, byte select |
| `img_mem` | 352 | 8 × 32-bit read-capture registers and their valids; the held third write (data, address, mask); write position and rows-loaded counters; read-grant registers |
| `tile_feeder` | 517 | per-column pixel pin, valid, word address and request state; 2-entry weight queue; phase/schedule counters; latched tile origin and job size |
| `sys_array` (control) | 6 | drain sequencer |
| `pe` × 64 | 43 each, **2,752** | weight pipeline (8 bits + valid + clear), pixel pipeline (8 bits + valid), 24-bit accumulator |
| `rescale` | 305 | 3 pipeline stages × 4 lanes (32-bit products, 33-bit sums, 8-bit pixels), shift and valid bits |
| `out_buf` | 64 | drain-beat counter, tile origin, ping-pong bank bits, read-out counters, 2-entry pixel queue |
| `out_pack` | 75 | 32-bit output word, 24-bit residual, word counter and flags |
| **Total (hierarchical)** | **4,164** | 4,078 after flattening |

## 5. PPA

Grading:
- Time = p6 cycles × (`CLOCK_PERIOD` − TT setup ws);
- Area = stdcell + macros;
- Energy = `power__total` × Time.

### 5.1 Baseline vs P-FINAL (measured)

- **Baseline** = commit `d7b2ff9`, the previous full run.
- **P-FINAL** = the submitted RTL and configuration, in a partial run up to `STAMidPNR-3` (after global routing).
- **Same-step baseline numbers** come from P-B0: a partial run of `d7b2ff9` with the baseline run's two command-line
  overrides, on the same machine.
- **Verification.** On the submitted files, the full RTL regression passes: 19 top-level tests and 8 unit testbenches.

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

| Metric | Baseline (signoff) | Submitted run |
|---|---|---|
| `CLOCK_PERIOD` | 13.0 ns | 13.0 ns |
| TT setup ws | +1.942 ns | [TBD after full signoff run] |
| TT hold ws (nom / min / max) | −0.034 / +0.023 / −0.097 ns | [TBD after full signoff run] |
| Achieved period (`CLOCK_PERIOD` − ws) | 11.058 ns | [TBD after full signoff run] |
| p6 cycles (final gate-level sim) | 29,002 | [TBD after full signoff run] (expected 25,422) |
| Time | 0.3207 ms | [TBD after full signoff run] |
| Total area (stdcell + macros) | 1.5707 mm² (620,197 + 950,502 µm²) | [TBD after full signoff run] |
| `power__total` | 27.48 mW | [TBD after full signoff run] |
| Energy | 8.81 µJ | [TBD after full signoff run] |
| Gate-level sim, public tests | 6/6 | [TBD after full signoff run] |
| LVS errors | 0 | [TBD after full signoff run] |
| KLayout DRC errors | 0 | [TBD after full signoff run] |
| Magic DRC (total / outside the macros) | 15,963,402 / 0 | [TBD after full signoff run] |
| Antenna violating nets / XOR differences | 0 / 0 | [TBD after full signoff run] |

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
   - **Evidence, submitted run.** [TBD after full signoff run]
     - Step 4 of `HANDOFF_RUN.md` reads `drc.magic.rpt` and counts the error boxes outside the macro outlines
       (placements from `config.json`, sizes from the PDK LEFs).
     - The expected result is 0 outside the macros.
2. **Hold checked at the TT corners only.**
   - LibreLane checks setup at `*tt*` but, by default, hold at all nine corners. We set `HOLD_VIOLATION_CORNERS`
     to `*tt*`, as for setup.
   - The SRAM `.lib` files exist only for the typical corner, and the flow uses that same model at every corner,
     so ss/ff hold numbers are not meaningful. With the default, they alone end the flow in an error even when TT
     is clean.
   - The project judges timing at the typical corner only, "because the SRAM macros have typical-corner .lib files
     only".
3. **Max slew, capacitance and fanout.** LibreLane reports these as warnings; they do not stop the flow.
   - After global routing, at nom_tt: 261 slew, 5 capacitance and 239 fanout warnings.
   - Baseline signoff: 1,331 / 193 / 228.
   - Submitted run: [TBD after full signoff run].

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

| Member | Contribution |
|---|---|
| [TBD by the team] | [TBD by the team] |

## 9. Bonus (overlapped jobs)

[TBD by the team]. The RTL described here is the base design: `ready` is high only in IDLE, so jobs do not overlap.
