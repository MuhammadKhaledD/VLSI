// ============================================================================
// tile_feeder.v  --  feeds one 8x8 output tile into sys_array (Verilog-2005)
//
// For a tile with origin (oy0, ox0) (both multiples of 8) the array computes
//   PE(r,c) = sum_{kr,kc} I[oy0+c+kr][ox0+r+kc] * W[kr][kc]
// (column c = output row offset, row r = output column offset).
//
// Feed schedule ("v2", checked against a Python model of the PE array):
//   L = K+7, KL = K*L, global compute index t counts `en` cycles.
//   WEIGHTS: ONE stream, presented to all 8 left-edge lanes in the same cycle
//     (no per-row skew, so a single kern_mem read per cycle suffices).
//     phase kr = t / L, s = t % L; weight valid for 7 <= s <= K+6, taps in
//     DESCENDING order kc = K+6-s, W[kr][kc]; w_clr on the first one (kr=0, s=7).
//   PIXELS: column c, own index u = t - c (0 <= u < KL), kr = u / L, tau = u % L,
//     pixel I[oy0+c+kr][ox0 + x] with x = L-1-tau (descending), 0 outside the
//     image.  (Column c is delayed c cycles; the array adds the row skew.)
//   The array consumes index t on every `en` cycle; the last MAC is at t = KL+6,
//   after that drain_start is pulsed (1 cycle) and run falls.  While run = 0 all
//   valids are 0, so drain steps that happen then flush the array pipeline.
//
// No compute index t is kept.  The control state is
//   ts, ts_lo, ph : position inside the phase (t mod L), "ts < 7", phase number
//   rng[c]        : column c is inside its own window 0 <= t-c < KL; rng[0] is
//                   t < KL and rng shifts one column per `en` cycle
//   so   virt  (no weight this cycle)   = ts_lo | ~rng[0]
//        col_ready[c]                   = ~rng[c] | pv[c]
// Items are loaded in order and consumed only on `en`, so a valid pixel pin of a
// column whose window is open always holds the item for the current t, and the
// head of the weight queue is always the weight for the next non-virtual cycle.
// Neither needs a tag compare.  Tags and a shadow t exist in simulation only, to
// check this.
//
// Elastic operation: en = 1 only when the weight pin and every column pin
//   hold the item for the current t (or need none).  Memory latencies simply
//   stall the array.  The drain of the previous tile does not stop the feeder:
//   the next tile may start while the array still drains (sys_array.v, Overlap);
//   `run` tells the array when a stalled `en` must also stall its drain.
//
// Per column c: one 8-bit pixel pin register, the img_mem capture register
//   (word of 4 pixels, the only word buffer) and its tag.  Items are loaded in
//   order; the next word is read speculatively while lane 1 / lane 0 of the
//   current word loads and lands in cap_r exactly when lane 0 leaves it (rsp_take).
//   Request (grant at E0, capture at E1, no rsp_valid needed): rq_valid is a pure
//   function of registers, then infl for one cycle, then capv = 1.
// Weights: two-entry elastic queue. kern_mem accepts one read each cycle;
//   the response is queued so an array stall cannot lose a weight.
//
// Packed bands (tile_pk = 1, 2, 3: a band of at most 4, 2 or 1 output rows):
//   column c computes output row oy0 + (c mod rows) of x-segment c / rows, so a
//   tile covers 2, 4 or 8 segments of 8 output columns (per-column origin c_ox0).
//
// Fast schedule (K >= 8, fast_q): phase 0 is as above (L = K+7 steps); phases
//   1..K-1 are only the K taps.  The 7 fill pixels of kernel row kr+1 (x = ox0+K+6
//   .. ox0+K of row oy0+c+kr+1) come from the shadow chain: a second pixel
//   register per PE, shifted north->south only when the column's shadow lane has a
//   pixel (arr_s_en).  The last tap of rows 0..K-2 carries a swap flag (arr_w_sw,
//   moving east with the weights) that loads every pixel register of the column
//   from its shadow register.  The main lane then streams x = ox0+K-1 .. ox0 only.
//   Tile: K*K + 14 steps instead of K*(K+7) + 7 (K = 16: 270 instead of 375).
//   srem[c] = steps before column c's next swap, scnt = shadow items loaded: a step
//   runs only with a shadow pixel when 7 - scnt = srem (no slack), so the chain is
//   always complete at the swap and a slow lane only stalls, never deadlocks.
//   The shadow lane has img_mem's second capture register (rsp_take2/rsp_data2)
//   and shares the column's request channel: the main lane goes first while it
//   moves; the shadow lane is urgent only when a step waits for it.
//
// tile_start (pulse) latches the job size and starts the tile.
// busy is one register bit: 1 from the cycle after tile_start through the
// drain_start pulse (C6).
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module tile_feeder (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 tile_start,
    input  wire [5:0]           tile_oy0,
    input  wire [5:0]           tile_ox0,
    input  wire [1:0]           tile_pk,         // packed band (ctrl_job.v), 0 = normal
    input  wire [`N_W-1:0]      cfg_n,
    input  wire [`K_W-1:0]      cfg_k,
    // kern_mem read port
    output wire                 rd_req,
    output wire [7:0]           rd_idx,
    input  wire [`WGT_W-1:0]    rd_wgt,
    // img_mem read channels
    output wire [7:0]           rq_valid,
    output wire [8*6-1:0]       rq_y,
    output wire [8*4-1:0]       rq_wx,
    output wire [7:0]           rq_urgent,
    output wire [7:0]           rsp_take,
    output wire [7:0]           rsp_take2,       // capture enable of the shadow lane's register
    input  wire [7:0]           rq_ready,
    input  wire [8*`WORD_W-1:0] rsp_data,
    input  wire [8*`WORD_W-1:0] rsp_data2,
    // sys_array edges
    output wire                 arr_en,
    output wire [8*`WGT_W-1:0]  arr_w_in,
    output wire [7:0]           arr_w_valid,
    output wire [7:0]           arr_w_clr,
    output wire [7:0]           arr_w_sw,
    output wire [8*`PIX_W-1:0]  arr_p_in,
    output wire [7:0]           arr_p_valid,
    output wire [8*`PIX_W-1:0]  arr_s_in,
    output wire [7:0]           arr_s_en,
    output wire                 drain_start,
    output wire                 arr_run,         // a tile is being fed (sys_array drain pacing)
    output wire                 busy
);

    // ---- tile parameters and global control ------------------------------------------
    reg        run;
    reg [4:0]  ts;               // position inside the phase, t mod L
    reg        ts_lo;            // ts < 7: no weight in this cycle
    reg [4:0]  ph;               // phase (kernel row) number
    reg [7:0]  rng;              // column windows, see header
    reg        busy_r;
    reg [4:0]  l_q;              // L = K + 7
    reg [6:0]  n_q;
    reg        ds_r;
    reg        fast_q;           // fast schedule (K >= 8): kernel rows 1.. need no window fill
    reg  [8*5-1:0] srem;         // fast schedule, per column: steps before its next swap (31: none)
    wire [8*3-1:0] scnt_d;       // next value of each column's shadow item count

    // ---- weight engine -----------------------------------------------------------------
    reg [7:0]  wdata_q0, wdata_q1;
    reg        wclr_q0, wclr_q1;
    reg        wsw_q0, wsw_q1;
    reg [1:0]  wcount;
    reg        wreq_pending, wreq_clr, wreq_sw;
    reg [7:0]  waddr;            // kernel index of the next real weight to read
    reg [4:0]  wkc;              // its tap column
    reg [8:0]  w_left;           // real weights still to read
    reg        w_first;
    reg [4:0]  k_q;

    wire [7:0] col_ready;
    wire [7:0] pv_d;             // next value of each column's pin-valid bit
    wire [7:0] spv_d;            // next value of each column's shadow-pin-valid bit


    // ------------------------------------------------------------------
    // Simulation-only checks and stall counters
    // ------------------------------------------------------------------
    `ifndef SYNTHESIS
        integer sim_pixel_miss_cycles;
        integer sim_weight_miss_cycles;
        integer sim_feed_cycles;
        integer sim_refused [0:7];

        // shadow of the removed compute index and of the weight tags
        reg [8:0] sh_t;
        reg [8:0] sh_wl_t;
        reg [8:0] sh_wreq_tag;
        reg [8:0] sh_wtag_q0, sh_wtag_q1;

        always @(posedge clk) begin
            if (!rst_n) begin
                sim_pixel_miss_cycles  <= 0;
                sim_weight_miss_cycles <= 0;
                sim_feed_cycles        <= 0;
            end else if (tile_start) begin
                sim_pixel_miss_cycles  <= 0;
                sim_weight_miss_cycles <= 0;
                sim_feed_cycles        <= 0;
            end else if (run) begin
                if (!( &col_ready))
                    sim_pixel_miss_cycles <= sim_pixel_miss_cycles + 1;

                else if (!w_rdy)
                    sim_weight_miss_cycles <= sim_weight_miss_cycles + 1;

                else if (en)
                    sim_feed_cycles <= sim_feed_cycles + 1;
            end
        end

        always @(posedge clk) begin
            if (!rst_n || tile_start) sh_t <= 9'd0;
            else if (en)              sh_t <= sh_t + 9'd1;
        end

        always @(posedge clk) begin
            if (rst_n) begin
                if (ds_r)
                    $display(
                        "[FEEDER] pixel_miss=%0d weight_miss=%0d feed=%0d refused=%0d",
                        sim_pixel_miss_cycles,
                        sim_weight_miss_cycles,
                        sim_feed_cycles,
                        sim_refused[0] + sim_refused[1] + sim_refused[2] + sim_refused[3] +
                        sim_refused[4] + sim_refused[5] + sim_refused[6] + sim_refused[7]
                    );
                // the queue head is the weight of the current t
                if (cons_w && sh_wtag_q0 !== sh_t)
                    $display("ERROR t=%0t: tile_feeder weight tag %0d at t=%0d", $time,
                             sh_wtag_q0, sh_t);
                // the virtual-cycle / window state matches the shadow t
                if (run && (virt !== (fast_q ? (sh_t < 7 || sh_t >= k_q * k_q + 7)
                                             : ((sh_t % l_q) < 7 || sh_t >= k_q * l_q))))
                    $display("ERROR t=%0t: tile_feeder virt state wrong at t=%0d", $time, sh_t);
                if (run && (rng[0] !== (fast_q ? (sh_t < k_q * k_q + 7) : (sh_t < k_q * l_q))))
                    $display("ERROR t=%0t: tile_feeder window state wrong at t=%0d", $time, sh_t);
            end
        end
    `endif

    wire virt  = ts_lo | ~rng[0];
    wire w_hit = ~virt & (wcount != 2'd0);
    wire w_rdy = virt | (wcount != 2'd0);
    // en (the array advances) is a register: en_q is computed one cycle ahead from the
    // next-state values of the terms run & (&col_ready) & w_rdy, so the wide en net starts
    // at a flip-flop instead of an AND over all columns (timing; no cycle changes).
    reg  en_q;
    wire en    = en_q;
    wire cons_w = en & ~virt;
    // Reserve queue space for the response arriving now, then account for
    // the item consumed now. A new request is allowed only if its next-cycle
    // response will still have a free slot.
    wire [2:0] w_reserved = {1'b0, wcount} + wreq_pending - cons_w;
    wire w_issue = run && (w_left != 9'd0) && (w_reserved < 3'd2);

    assign rd_req = w_issue;
    assign rd_idx = waddr;

    wire w_pv = run & w_hit;
    assign arr_en      = en;
    // Left-edge weight registers: one copy of the queue head (q0) per array row.  Each
    // copy drives only its row's PE(r,0) multiplier instead of one net for all 8 rows
    // (timing).  They load exactly when q0 does, with the value q0 receives.
    wire       wh_load = rst_n & ~tile_start &
                         (cons_w | (wreq_pending & (wcount == 2'd0)));
    wire [7:0] wh_next = (cons_w & ~(wreq_pending & (wcount == 2'd1))) ? wdata_q1 : rd_wgt;
    genvar r;
    generate
        for (r = 0; r < 8; r = r + 1) begin : g_wedge
            wire [7:0] wh_q;
            wire [7:0] wh_d = wh_load ? wh_next : wh_q;
`ifdef SYNTHESIS
            // library flops: inferred registers with identical inputs would be merged
            genvar b;
            for (b = 0; b < 8; b = b + 1) begin : g_bit
                (* keep *) sky130_fd_sc_hd__dfxtp_1 u_wh (.CLK(clk), .D(wh_d[b]), .Q(wh_q[b]));
            end
`else
            reg [7:0] wh_r;
            always @(posedge clk) wh_r <= wh_d;
            assign wh_q = wh_r;
            // the copy always equals the queue head while the head is used
            always @(posedge clk)
                if (rst_n && run && w_hit && (wh_r !== wdata_q0))
                    $display("ERROR t=%0t: tile_feeder edge copy %0d = %h, head = %h",
                             $time, r, wh_r, wdata_q0);
`endif
            assign arr_w_in[8*r +: 8] = wh_q;
        end
    endgenerate
    assign arr_w_valid = {8{w_pv}};
    assign arr_w_clr   = {8{w_pv & wclr_q0}};
    assign arr_w_sw    = {8{w_pv & wsw_q0}};
    assign drain_start = ds_r;
    assign arr_run     = run;
    assign busy        = busy_r;

    // Phase length: L = K + 7 in the normal schedule and in phase 0 of the fast one;
    // K in phases 1.. of the fast schedule, whose window comes from the shadow chain.
    wire ts_last = (fast_q && (ph != 5'd0)) ? (ts == k_q - 5'd1) : (ts == l_q - 5'd1);
    // the next cycle is a window-fill cycle (no weight): ts < 7 in a phase with fill
    wire ts_lo_n = ts_last ? ~fast_q : ((ts < 5'd6) & (~fast_q | (ph == 5'd0)));
    // Steps before column 0's next swap (last tap of phases 0..K-2, fast schedule), for
    // the next step; column c follows c steps later (srem shifts east).  A column shifts
    // the 7 items of its next kernel row into the shadow chain on any steps before its
    // swap (s_en); once the items still missing equal the steps left, a step runs only
    // with a shadow item (no slack), so the chain is always full at the swap.
    wire [4:0] ts_n    = ts_last ? 5'd0 : ts + 5'd1;
    wire [4:0] ph_n    = ts_last ? ph + 5'd1 : ph;
    wire [4:0] last_n  = (fast_q && (ph_n != 5'd0)) ? (k_q - 5'd1) : (l_q - 5'd1);
    wire       sw_ph_n = fast_q & (ph_n < k_q - 5'd1);
    wire [4:0] rem0_n  = sw_ph_n ? (last_n - ts_n) : 5'd31;
    // tile start: column c swaps first at step L-1+c
    wire       fast_n  = (cfg_k >= 5'd8);
    wire [8*5-1:0] srem_init = fast_n ? {cfg_k + 5'd13, cfg_k + 5'd12, cfg_k + 5'd11, cfg_k + 5'd10,
                                         cfg_k + 5'd9,  cfg_k + 5'd8,  cfg_k + 5'd7,  cfg_k + 5'd6} : {8{5'd31}};

    // next-state values of the en terms (same updates as the registers below)
    wire       adv      = run & en;
    wire       run_d    = tile_start | (run & ~(adv & rng[7] & ~rng[6]));
    wire [7:0] rng_d    = tile_start ? 8'h01 :
                          adv ? {rng[6:0], rng[0] & ~(ts_last & (ph == k_q - 5'd1))} : rng;
    wire       ts_lo_d  = tile_start ? 1'b1 : adv ? ts_lo_n : ts_lo;
    wire [8*5-1:0] srem_d = tile_start ? srem_init : adv ? {srem[7*5-1:0], rem0_n} : srem;
    wire [7:0] sok_d;            // per column: the next step may run (shadow slack or item)
    wire [1:0] wcount_d = tile_start ? 2'd0 :
                          ({wreq_pending, cons_w} == 2'b10) ? wcount + 2'd1 :
                          ({wreq_pending, cons_w} == 2'b01) ? wcount - 2'd1 : wcount;
    wire       en_d     = run_d & (&((~rng_d | pv_d) & sok_d)) &
                          (ts_lo_d | ~rng_d[0] | (wcount_d != 2'd0));

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) en_q <= 1'b0;
        else        en_q <= en_d;
    end

`ifndef SYNTHESIS
    // en_q must equal en of the current state, run & (&col_ready) & w_rdy, in every cycle.
    // Advancing without every input ready is always an error.  tb_edge injects stalls by
    // forcing en_q to 0 and sets sim_stall_ok, which allows only the other direction.
    reg sim_stall_ok;
    initial sim_stall_ok = 1'b0;
    reg sim_n_ok;                        // n_q loaded since the last reset (pxl/pyl checks)
    initial sim_n_ok = 1'b0;
    always @(posedge clk) sim_n_ok <= rst_n && (sim_n_ok || tile_start);
    always @(posedge clk)
        if (rst_n && (en_q !== (run & (&col_ready) & w_rdy)) &&
            !(sim_stall_ok && en_q === 1'b0))
            $display("ERROR t=%0t: tile_feeder en_q=%b but en of the state=%b", $time,
                     en_q, run & (&col_ready) & w_rdy);
`endif

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            run    <= 1'b0;
            ts     <= 5'd0;
            ts_lo  <= 1'b0;
            ph     <= 5'd0;
            rng    <= 8'd0;
            srem   <= {8{5'd31}};
            busy_r <= 1'b0;
            ds_r   <= 1'b0;
            w_left <= 9'd0;
        end else begin
            ds_r <= 1'b0;
            if (tile_start) begin
                run    <= 1'b1;
                ts     <= 5'd0;
                ts_lo  <= 1'b1;
                ph     <= 5'd0;
                rng    <= 8'h01;
                srem   <= srem_init;
                busy_r <= 1'b1;
                w_left <= cfg_k * cfg_k;
            end else begin
                if (ds_r) busy_r <= 1'b0;
                if (run && en) begin
                    ts    <= ts_last ? 5'd0 : ts + 5'd1;
                    ts_lo <= ts_lo_n;
                    srem  <= {srem[7*5-1:0], rem0_n};
                    if (ts_last) ph <= ph + 5'd1;
                    // window of column 0 closes after t = KL-1 (last tap, last phase)
                    rng   <= {rng[6:0], rng[0] & ~(ts_last & (ph == k_q - 5'd1))};
                    // last MAC (t = KL+6): column 7 is in its last cycle
                    if (rng[7] & ~rng[6]) begin
                        run  <= 1'b0;
                        ds_r <= 1'b1;
                    end
                end
                if (w_issue) w_left <= w_left - 9'd1;
            end
        end
    end

    // weight pointers and two-entry response queue
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            wcount       <= 2'd0;
            wreq_pending <= 1'b0;
            waddr        <= 8'd0;
            wkc          <= 5'd0;
            w_first      <= 1'b0;
        end else if (tile_start) begin
            wcount       <= 2'd0;
            wreq_pending <= 1'b0;
            k_q     <= cfg_k;
            n_q     <= cfg_n;
            l_q     <= cfg_k + 5'd7;
            fast_q  <= (cfg_k >= 5'd8);
            waddr   <= {3'b000, cfg_k} - 8'd1;
            wkc     <= cfg_k - 5'd1;
            w_first <= 1'b1;
        end else begin
            wreq_pending <= w_issue;
            if (w_issue) begin
                wreq_clr <= w_first;
                // swap with the last tap (kc = 0) of every kernel row but the last
                wreq_sw  <= fast_q & (wkc == 5'd0) & (w_left > {4'd0, k_q});
                w_first <= 1'b0;
                if (wkc == 5'd0) begin
                    waddr <= waddr + {2'b00, k_q, 1'b0} - 8'd1; // + 2K - 1
                    wkc   <= k_q - 5'd1;
                end else begin
                    waddr <= waddr - 8'd1;
                    wkc   <= wkc - 5'd1;
                end
            end
            // Two-entry shift queue: the head is always q0 (the array edge is a plain
            // register, no select mux), q1 is the second item.  The one-cycle SRAM
            // response is appended; a simultaneous pop and push is supported.
            case ({wreq_pending, cons_w})
                2'b10: begin                                    // push
                    if (wcount == 2'd0) begin
                        wdata_q0 <= rd_wgt; wclr_q0 <= wreq_clr; wsw_q0 <= wreq_sw;
`ifndef SYNTHESIS
                        sh_wtag_q0 <= sh_wreq_tag;
`endif
                    end else begin
                        wdata_q1 <= rd_wgt; wclr_q1 <= wreq_clr; wsw_q1 <= wreq_sw;
`ifndef SYNTHESIS
                        sh_wtag_q1 <= sh_wreq_tag;
`endif
                    end
                    wcount <= wcount + 2'd1;
                end
                2'b01: begin                                    // pop
                    wdata_q0 <= wdata_q1; wclr_q0 <= wclr_q1; wsw_q0 <= wsw_q1;
`ifndef SYNTHESIS
                    sh_wtag_q0 <= sh_wtag_q1;
`endif
                    wcount <= wcount - 2'd1;
                end
                2'b11: begin                                    // pop and push
                    if (wcount == 2'd1) begin
                        wdata_q0 <= rd_wgt; wclr_q0 <= wreq_clr; wsw_q0 <= wreq_sw;
`ifndef SYNTHESIS
                        sh_wtag_q0 <= sh_wreq_tag;
`endif
                    end else begin
                        wdata_q0 <= wdata_q1; wclr_q0 <= wclr_q1; wsw_q0 <= wsw_q1;
                        wdata_q1 <= rd_wgt;   wclr_q1 <= wreq_clr; wsw_q1 <= wreq_sw;
`ifndef SYNTHESIS
                        sh_wtag_q0 <= sh_wtag_q1;
                        sh_wtag_q1 <= sh_wreq_tag;
`endif
                    end
                end
                default: begin end
            endcase
        end
    end

`ifndef SYNTHESIS
    // shadow tag generator: the t at which each weight must be consumed
    always @(posedge clk) begin
        if (tile_start) sh_wl_t <= 9'd7;
        else if (w_issue) begin
            sh_wreq_tag <= sh_wl_t;
            if (wkc == 5'd0 && !fast_q) sh_wl_t <= sh_wl_t + 9'd8;
            else             sh_wl_t <= sh_wl_t + 9'd1;
        end
    end
`endif

    // ---- pixel columns ---------------------------------------------------------------------
    //
    // Column c walks its item stream (rows kr = 0..K-1, columns px = pxs .. ox0
    // descending, 0 outside the image) with the position registers px / py.  The
    // only image data held in flip-flops is the pixel pin (8 b) and img_mem's capture
    // register cap_r (one 32-bit word, 4 pixels); there is no second word buffer.
    //
    // The words that hold real pixels form a chain (ry, rwx): in a row they descend
    // from fcw to the word of ox0, then the first word of the next row.  Every word
    // of the chain ends on lane 0 (ox0 is a multiple of 8), so cap_r is free for the
    // next word exactly when the lane-0 byte moves into pin (ld0).
    //
    // A read is granted at edge E0 and lands in cap_r at E1 (infl = 1 in between).
    // It is requested
    //   - at once when cap_r holds nothing  (capv = 0, urgent), or
    //   - one cycle before lane 0 loads     (spec: next byte is lane 1 and loads
    //     now), or while lane 0 is waiting  (spec: lane 0, retried every cycle).
    // Whether the speculative word may overwrite cap_r is only known in the cycle
    // it arrives (`take`: cap_r empty, or lane 0 loads at this very edge).  When
    // take = 0 img_mem keeps the old word, the read is simply requested again.
    genvar c;
    generate
        for (c = 0; c < 8; c = c + 1) begin : g_col
            localparam [2:0] CC = c;

            // Column geometry.  tile_pk = 0: output row oy0 + c, output columns ox0 .. ox0+7.
            // Packed band (tile_pk = pk > 0, at most 4 output rows): with h = 2^(3-pk) the
            // column takes output row oy0 + (c mod h) and the segment c div h, i.e. output
            // columns ox0 + 8*(c div h) .. +7 (ox0 is then a multiple of 8 * 2^pk, so the
            // segment number fits in the low bits of ox0 / 8).  The weights and the schedule
            // are the same in both cases; only this column's image addresses change.
            wire [2:0] seg_w  = (tile_pk == 2'd0) ? 3'd0 :
                                (tile_pk == 2'd1) ? {2'b00, CC[2]} :
                                (tile_pk == 2'd2) ? {1'b0, CC[2:1]} : CC;
            wire [2:0] rof_w  = (tile_pk == 2'd0) ? CC :
                                (tile_pk == 2'd1) ? {1'b0, CC[1:0]} :
                                (tile_pk == 2'd2) ? {2'b00, CC[0]} : 3'd0;
            wire [5:0] cox0_w = {tile_ox0[5:3] | seg_w, 3'b000};              // the column's ox0
            wire [6:0] cpxs_w = {1'b0, cox0_w} + {2'b00, cfg_k} + 7'd6;        // first item: ox0+L-1
            wire [6:0] clc_w  = (cpxs_w < cfg_n) ? cpxs_w : (cfg_n - 7'd1);    // first real column
            wire [6:0] cy0_w  = {1'b0, tile_oy0} + {4'd0, rof_w};              // first row
            reg  [5:0] c_ox0;
            reg  [6:0] c_pxs;
            reg  [3:0] c_fcw;        // word of the first real column
            reg  [6:0] c_ylim;       // last row of the window, y0 + K - 1
            // fast schedule: main-lane rows 1.. start at ox0+K-1; shadow items ox0+K+6..ox0+K
            wire [6:0] cpxm_w = {1'b0, cox0_w} + {2'b00, cfg_k} - 7'd1;
            wire [6:0] clcm_w = (cpxm_w < cfg_n) ? cpxm_w : (cfg_n - 7'd1);
            wire [6:0] csxe_w = {1'b0, cox0_w} + {2'b00, cfg_k};
            reg  [6:0] c_pxm;
            reg  [3:0] c_fcwm;       // word of the first real column of main rows 1..
            reg  [6:0] c_sxe;        // last shadow item of a row
            reg  [3:0] c_swe;        // its word (last word of the shadow chain in a row)

            // stream position
            reg [6:0] px;            // column of the next item
            reg [6:0] py;            // row of the next item
            reg [4:0] kr;            // kernel rows already loaded
            reg       pv;
            reg [7:0] pin;

            // word in cap_r and the next word of the chain
            reg       capv;
            reg       infl;
            reg [5:0] cy;
            reg [3:0] cwx;
            reg [5:0] ry;
            reg [3:0] rwx;
            reg       nv;            // (ry, rwx) is a word still to be read

            wire more    = (kr != k_q);
            // px < N and py < N are registers (pxl, pyl) kept in step with px and py, so
            // N's comparators (n_q feeds all 16 lanes) are off the request -> SRAM path
            reg  pxl;
            reg  pyl;
            wire real_px = pyl && pxl;
            wire [1:0] lane = px[1:0];

            wire hit     = capv && (cy == py[5:0]) && (cwx == px[5:2]);
            wire avail   = more && (!real_px || hit);
            wire consumed = en && rng[CC];
            wire can_load = run && avail && (!pv || consumed);

            wire real_hit = more && real_px && hit;
            wire L0   = real_hit && (lane == 2'd0);
            wire L1   = real_hit && (lane == 2'd1);
            wire ld0  = can_load && L0;               // last byte of the word leaves cap_r
            wire spec = L0 || (L1 && can_load);

            wire take = infl && (!capv || ld0);

            // successor of (ry, rwx)
            wire       same   = (rwx != c_ox0[5:2]);
            wire [6:0] nrow   = {1'b0, ry} + 7'd1;
            wire       row_ok = (nrow < {1'b0, n_q}) && ({1'b0, ry} < c_ylim);

            wire [7:0] lbyte_w = (lane == 2'd0) ? rsp_data[32*CC      +: 8] :
                                 (lane == 2'd1) ? rsp_data[32*CC + 8  +: 8] :
                                 (lane == 2'd2) ? rsp_data[32*CC + 16 +: 8] :
                                                  rsp_data[32*CC + 24 +: 8];

            // ---- shadow lane (fast schedule): items 0..6 (columns ox0+K+6 .. ox0+K) of the
            // rows y0+1 .. y0+K-1, one row per phase, consumed in the column's shadow window.
            // Same word chain scheme as the main lane, with img_mem's second capture register
            // (rsp_data2); a word ends on lane 0 or on the row's last shadow item.
            reg [6:0] spx;
            reg [6:0] spy;
            reg [4:0] skr;           // shadow rows loaded
            reg       spv;
            reg [7:0] spin;
            reg       capv2;
            reg       infl2;
            reg [5:0] cy2;
            reg [3:0] cwx2;
            reg [5:0] sry;
            reg [3:0] srwx;
            reg       snv;

            wire smore     = fast_q && (skr != k_q - 5'd1);
            reg  spxl;               // spx < N, registered like pxl
            reg  spyl;               // spy < N
            wire sreal     = spyl && spxl;
            wire [1:0] slane = spx[1:0];
            wire shit      = capv2 && (cy2 == spy[5:0]) && (cwx2 == spx[5:2]);
            wire savail    = smore && (!sreal || shit);
            reg  [2:0] scnt;         // items of the next kernel row in the shadow chain
            wire [4:0] remc  = srem[5*CC +: 5];
            wire swn_c     = (remc == 5'd0);            // this step is the column's swap
            wire s_shift   = spv && ((scnt != 3'd7) || swn_c);
            wire sconsumed = en && s_shift;
            wire [2:0] scnt_n = swn_c ? {2'b00, s_shift} : (scnt + {2'b00, s_shift});
            assign scnt_d[3*CC +: 3] = tile_start ? 3'd0 : adv ? scnt_n : scnt;
            // no slack at the next step: items missing (7 - count) = steps left
            wire [4:0] remc_d = srem_d[5*CC +: 5];
            wire [4:0] need_d = 5'd7 - {2'b00, scnt_d[3*CC +: 3]};
            wire       zs_d   = (remc_d != 5'd0) && (need_d >= remc_d);
            wire [4:0] need   = 5'd7 - {2'b00, scnt};
            wire       zs     = (remc != 5'd0) && (need >= remc);
            assign sok_d[CC] = !zs_d || spv_d[CC];
            assign arr_s_en[CC] = en && s_shift;
            always @(posedge clk) begin
                if (!rst_n) scnt <= 3'd0;
                else        scnt <= scnt_d[3*CC +: 3];
            end
            wire scan_load = run && savail && (!spv || sconsumed);
            wire sreal_hit = smore && sreal && shit;
            wire s_end     = (spx == c_sxe);
            wire SL0  = sreal_hit && ((slane == 2'd0) || s_end);              // last byte of the word
            wire SL1  = sreal_hit && !SL0 && ((slane == 2'd1) || (spx == c_sxe + 7'd1));
            wire sld0 = scan_load && SL0;
            wire sspec = SL0 || (SL1 && scan_load);
            wire stake = infl2 && (!capv2 || sld0);
            wire       ssame   = (srwx != c_swe);
            wire [6:0] snrow   = {1'b0, sry} + 7'd1;
            wire       srow_ok = (snrow < {1'b0, n_q}) && ({1'b0, sry} < c_ylim);
            wire [7:0] sbyte_w = (slane == 2'd0) ? rsp_data2[32*CC      +: 8] :
                                 (slane == 2'd1) ? rsp_data2[32*CC + 8  +: 8] :
                                 (slane == 2'd2) ? rsp_data2[32*CC + 16 +: 8] :
                                                   rsp_data2[32*CC + 24 +: 8];

            // one img_mem channel per column: the main lane unless only the shadow lane
            // wants a word, or the shadow lane's is urgent and the main lane's is not
            wire want_m = run && nv && !(infl && take) && (!capv || spec);
            wire want_s = run && snv && !(infl2 && stake) && (!capv2 || sspec);
            // the main lane goes first while it moves (no slack), the shadow lane when the
            // main lane is held (its word would be dropped)
            wire pick_s = want_s && (!want_m || (capv && !can_load));
            assign rq_valid[CC]    = want_m || want_s;
            // fast schedule: a moving main lane needs its word within two cycles, the shadow
            // lane has the rest of the phase and is urgent only when its swap waits for it
            assign rq_urgent[CC]   = pick_s ? (zs && !capv2) : (!capv || (fast_q && can_load));
            assign rsp_take[CC]    = take;
            assign rsp_take2[CC]   = stake;
            assign rq_y[6*CC +: 6] = pick_s ? sry : ry;
            assign rq_wx[4*CC +: 4] = pick_s ? srwx : rwx;

            assign col_ready[CC]   = (!rng[CC] || pv) && (!zs || spv);
            assign spv_d[CC]       = tile_start ? 1'b0 : scan_load ? 1'b1 : sconsumed ? 1'b0 : spv;
            assign arr_s_in[8*CC +: 8] = spin;
            assign pv_d[CC]        = tile_start ? 1'b0 : can_load ? 1'b1 : consumed ? 1'b0 : pv;
            assign arr_p_in[8*CC +: 8] = pin;
            assign arr_p_valid[CC] = run && rng[CC] && pv;

            // next px, py, spx, spy (the same updates as the state block below) and the
            // next N, for the registered compares pxl, pyl, spxl, spyl
            wire       at_eol = (px == {1'b0, c_ox0});
            wire [6:0] n_n    = tile_start ? cfg_n : n_q;
            wire [6:0] px_n   = tile_start ? cpxs_w : !can_load ? px :
                                at_eol ? (fast_q ? c_pxm : c_pxs) : (px - 7'd1);
            wire [6:0] py_n   = tile_start ? cy0_w : (can_load && at_eol) ? (py + 7'd1) : py;
            wire [6:0] spx_n  = tile_start ? cpxs_w : !scan_load ? spx :
                                s_end ? c_pxs : (spx - 7'd1);
            wire [6:0] spy_n  = tile_start ? (cy0_w + 7'd1) :
                                (scan_load && s_end) ? (spy + 7'd1) : spy;
            always @(`ACCEL_RST_SENS) begin
                if (!rst_n) begin
                    pxl  <= 1'b0;
                    pyl  <= 1'b0;
                    spxl <= 1'b0;
                    spyl <= 1'b0;
                end else begin
                    pxl  <= (px_n  < n_n);
                    pyl  <= (py_n  < n_n);
                    spxl <= (spx_n < n_n);
                    spyl <= (spy_n < n_n);
                end
            end
`ifndef SYNTHESIS
            // the registered compares must equal the direct ones in every cycle once N is loaded
            always @(posedge clk) begin
                if (rst_n && sim_n_ok &&
                    ((pxl !== (px < {1'b0, n_q})) || (pyl !== (py < {1'b0, n_q})) ||
                     (spxl !== (spx < {1'b0, n_q})) || (spyl !== (spy < {1'b0, n_q}))))
                    $display("ERROR t=%0t: tile_feeder col %0d: registered N compare differs", $time, CC);
            end
`endif

            always @(`ACCEL_RST_SENS) begin
                if (!rst_n) begin
                    px   <= 7'd0;
                    py   <= 7'd0;
                    kr   <= 5'd0;
                    pv   <= 1'b0;
                    capv <= 1'b0;
                    infl <= 1'b0;
                    cy   <= 6'd0;
                    cwx  <= 4'd0;
                    ry   <= 6'd0;
                    rwx  <= 4'd0;
                    nv   <= 1'b0;
                    spx  <= 7'd0;
                    spy  <= 7'd0;
                    skr  <= 5'd0;
                    spv  <= 1'b0;
                    capv2 <= 1'b0;
                    infl2 <= 1'b0;
                    cy2  <= 6'd0;
                    cwx2 <= 4'd0;
                    sry  <= 6'd0;
                    srwx <= 4'd0;
                    snv  <= 1'b0;
                end else if (tile_start) begin
                    px   <= cpxs_w;
                    py   <= cy0_w;
                    kr   <= 5'd0;
                    pv   <= 1'b0;
                    capv <= 1'b0;
                    infl <= 1'b0;
                    ry   <= cy0_w[5:0];
                    rwx  <= clc_w[5:2];
                    // no real pixel at all: row or segment outside the image
                    nv   <= (cy0_w < cfg_n) && ({1'b0, cox0_w} < cfg_n);
                    spx  <= cpxs_w;
                    spy  <= cy0_w + 7'd1;
                    skr  <= 5'd0;
                    spv  <= 1'b0;
                    capv2 <= 1'b0;
                    infl2 <= 1'b0;
                    sry  <= cy0_w[5:0] + 6'd1;
                    srwx <= clc_w[5:2];
                    // shadow lane: fast schedule and a real pixel in rows y0+1.., columns ox0+K..
                    snv  <= (cfg_k >= 5'd8) && ((cy0_w + 7'd1) < cfg_n) && (csxe_w < cfg_n);
                end else begin
                    infl  <= rq_valid[CC] && rq_ready[CC] && !pick_s;
                    infl2 <= rq_valid[CC] && rq_ready[CC] && pick_s;

                    if (take) begin
                        capv <= 1'b1;
                        cy   <= ry;
                        cwx  <= rwx;
                        ry   <= same ? ry : nrow[5:0];
                        rwx  <= same ? (rwx - 4'd1) : (fast_q ? c_fcwm : c_fcw);
                        nv   <= same || row_ok;
                    end else if (ld0) begin
                        capv <= 1'b0;
                    end

                    if (can_load) begin
                        pv <= 1'b1;
                        if (px == {1'b0, c_ox0}) begin     // last item of the row
                            px <= fast_q ? c_pxm : c_pxs;
                            py <= py + 7'd1;
                            kr <= kr + 5'd1;
                        end else begin
                            px <= px - 7'd1;
                        end
                    end else if (consumed) begin
                        pv <= 1'b0;
                    end

                    // shadow lane
                    if (stake) begin
                        capv2 <= 1'b1;
                        cy2   <= sry;
                        cwx2  <= srwx;
                        sry   <= ssame ? sry : snrow[5:0];
                        srwx  <= ssame ? (srwx - 4'd1) : c_fcw;
                        snv   <= ssame || srow_ok;
                    end else if (sld0) begin
                        capv2 <= 1'b0;
                    end
                    if (scan_load) begin
                        spv <= 1'b1;
                        if (s_end) begin                    // last shadow item of the row
                            spx <= c_pxs;
                            spy <= spy + 7'd1;
                            skr <= skr + 5'd1;
                        end else begin
                            spx <= spx - 7'd1;
                        end
                    end else if (sconsumed) begin
                        spv <= 1'b0;
                    end
                end
            end

            // column geometry: data only, loaded with the tile.  These 46 bits change
            // once per tile, so they get a latch-based clock gate (enable tile_start)
            // instead of a load-enable mux.
            wire gck_t;
`ifdef SYNTHESIS
            (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cgt (.CLK(clk), .GATE(tile_start), .GCLK(gck_t));
`else
            reg ts_lat;                          // tile_start captured while clk is low
            always @* if (!clk) ts_lat = tile_start;
            assign gck_t = clk & ts_lat;
`endif
            always @(posedge gck_t) begin
                c_ox0  <= cox0_w;
                c_pxs  <= cpxs_w;
                c_fcw  <= clc_w[5:2];
                c_ylim <= cy0_w + {2'b00, cfg_k} - 7'd1;
                c_pxm  <= cpxm_w;
                c_fcwm <= clcm_w[5:2];
                c_sxe  <= csxe_w;
                c_swe  <= csxe_w[5:2];
            end

            // pixel pin: data only, no reset (valid is gated by pv)
            always @(posedge clk) begin
                if (rst_n && !tile_start && can_load)
                    pin <= real_px ? lbyte_w : 8'd0;
            end
            // shadow pin: data only (the shadow chain samples it on every array step; only
            // the values in the shadow window reach a pixel register)
            always @(posedge clk) begin
                if (rst_n && !tile_start && scan_load)
                    spin <= sreal ? sbyte_w : 8'd0;
            end

`ifndef SYNTHESIS
            // shadow stream position: the consumed item must be the one for t-c
            reg [8:0] sh_lt;
            always @(posedge clk) begin
                if (!rst_n || tile_start) sh_lt <= 9'd0;
                else begin
                    if (consumed && (sh_lt - 9'd1 + CC) !== sh_t)
                        $display("ERROR t=%0t: tile_feeder col %0d consumes item %0d at t=%0d",
                                 $time, CC, sh_lt - 9'd1, sh_t);
                    if (can_load) sh_lt <= sh_lt + 9'd1;
                    if (consumed && !pv)
                        $display("ERROR t=%0t: tile_feeder col %0d window open but pin empty", $time, CC);
                    if (adv && swn_c && (scnt != 3'd7))
                        $display("ERROR t=%0t: tile_feeder col %0d swaps with %0d shadow items", $time, CC, scnt);
                    if (stake && capv2 && !sld0)
                        $display("ERROR t=%0t: tile_feeder col %0d overwrites a live shadow word", $time, CC);
                    // a word is only overwritten when it is used up
                    if (take && capv && !ld0)
                        $display("ERROR t=%0t: tile_feeder col %0d overwrites a live word", $time, CC);
                end
            end
            // statistics: speculative words refused (read again) per tile
            always @(posedge clk) begin
                if (!rst_n || tile_start) sim_refused[CC] <= 0;
                else if (infl && !take) sim_refused[CC] <= sim_refused[CC] + 1;
            end
`endif
        end
    endgenerate



endmodule
