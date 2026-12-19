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
    input  wire [7:0]           rq_ready,
    input  wire [8*`WORD_W-1:0] rsp_data,
    // sys_array edges
    output wire                 arr_en,
    output wire [8*`WGT_W-1:0]  arr_w_in,
    output wire [7:0]           arr_w_valid,
    output wire [7:0]           arr_w_clr,
    output wire [8*`PIX_W-1:0]  arr_p_in,
    output wire [7:0]           arr_p_valid,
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
    reg [5:0]  oy0_q, ox0_q;
    reg        ds_r;

    // ---- weight engine -----------------------------------------------------------------
    reg [7:0]  wdata_q0, wdata_q1;
    reg        wclr_q0, wclr_q1;
    reg [1:0]  wcount;
    reg        wreq_pending, wreq_clr;
    reg [7:0]  waddr;            // kernel index of the next real weight to read
    reg [4:0]  wkc;              // its tap column
    reg [8:0]  w_left;           // real weights still to read
    reg        w_first;
    reg [4:0]  k_q;

    wire [7:0] col_ready;
    wire [7:0] pv_d;             // next value of each column's pin-valid bit

    // tile constants, computed from the tile_start inputs
    wire [6:0] pxs_w = {1'b0, tile_ox0} + {2'b00, cfg_k} + 7'd6;   // first column of a row: ox0+L-1
    wire [6:0] lc_w  = (pxs_w < cfg_n) ? pxs_w : (cfg_n - 7'd1);    // first real column
    reg  [6:0] pxs_q;
    reg  [3:0] fcw_q;            // word of the first real column
    reg  [6:0] ybase_q;          // oy0 + K - 1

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
                if (run && (virt !== ((sh_t % l_q) < 7 || sh_t >= k_q * l_q)))
                    $display("ERROR t=%0t: tile_feeder virt state wrong at t=%0d", $time, sh_t);
                if (run && (rng[0] !== (sh_t < k_q * l_q)))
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
    assign drain_start = ds_r;
    assign arr_run     = run;
    assign busy        = busy_r;

    wire ts_last = (ts == l_q - 5'd1);

    // next-state values of the en terms (same updates as the registers below)
    wire       adv      = run & en;
    wire       run_d    = tile_start | (run & ~(adv & rng[7] & ~rng[6]));
    wire [7:0] rng_d    = tile_start ? 8'h01 :
                          adv ? {rng[6:0], rng[0] & ~(ts_last & (ph == k_q - 5'd1))} : rng;
    wire       ts_lo_d  = tile_start ? 1'b1 : adv ? (ts_last | (ts < 5'd6)) : ts_lo;
    wire [1:0] wcount_d = tile_start ? 2'd0 :
                          ({wreq_pending, cons_w} == 2'b10) ? wcount + 2'd1 :
                          ({wreq_pending, cons_w} == 2'b01) ? wcount - 2'd1 : wcount;
    wire       en_d     = run_d & (&(~rng_d | pv_d)) &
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
                busy_r <= 1'b1;
                w_left <= cfg_k * cfg_k;
            end else begin
                if (ds_r) busy_r <= 1'b0;
                if (run && en) begin
                    ts    <= ts_last ? 5'd0 : ts + 5'd1;
                    ts_lo <= ts_last | (ts < 5'd6);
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
            oy0_q   <= tile_oy0;
            ox0_q   <= tile_ox0;
            pxs_q   <= pxs_w;
            fcw_q   <= lc_w[5:2];
            ybase_q <= {1'b0, tile_oy0} + {2'b00, cfg_k} - 7'd1;
            waddr   <= {3'b000, cfg_k} - 8'd1;
            wkc     <= cfg_k - 5'd1;
            w_first <= 1'b1;
        end else begin
            wreq_pending <= w_issue;
            if (w_issue) begin
                wreq_clr <= w_first;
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
                        wdata_q0 <= rd_wgt; wclr_q0 <= wreq_clr;
`ifndef SYNTHESIS
                        sh_wtag_q0 <= sh_wreq_tag;
`endif
                    end else begin
                        wdata_q1 <= rd_wgt; wclr_q1 <= wreq_clr;
`ifndef SYNTHESIS
                        sh_wtag_q1 <= sh_wreq_tag;
`endif
                    end
                    wcount <= wcount + 2'd1;
                end
                2'b01: begin                                    // pop
                    wdata_q0 <= wdata_q1; wclr_q0 <= wclr_q1;
`ifndef SYNTHESIS
                    sh_wtag_q0 <= sh_wtag_q1;
`endif
                    wcount <= wcount - 2'd1;
                end
                2'b11: begin                                    // pop and push
                    if (wcount == 2'd1) begin
                        wdata_q0 <= rd_wgt; wclr_q0 <= wreq_clr;
`ifndef SYNTHESIS
                        sh_wtag_q0 <= sh_wreq_tag;
`endif
                    end else begin
                        wdata_q0 <= wdata_q1; wclr_q0 <= wclr_q1;
                        wdata_q1 <= rd_wgt;   wclr_q1 <= wreq_clr;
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
            if (wkc == 5'd0) sh_wl_t <= sh_wl_t + 9'd8;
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
            wire real_px = (py < {1'b0, n_q}) && (px < {1'b0, n_q});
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
            wire       same   = (rwx != ox0_q[5:2]);
            wire [6:0] nrow   = {1'b0, ry} + 7'd1;
            wire       row_ok = (nrow < {1'b0, n_q}) && ({1'b0, ry} < ybase_q + {4'd0, CC});

            wire [7:0] lbyte_w = (lane == 2'd0) ? rsp_data[32*CC      +: 8] :
                                 (lane == 2'd1) ? rsp_data[32*CC + 8  +: 8] :
                                 (lane == 2'd2) ? rsp_data[32*CC + 16 +: 8] :
                                                  rsp_data[32*CC + 24 +: 8];

            assign rq_valid[CC]    = run && nv && !(infl && take) && (!capv || spec);
            assign rq_urgent[CC]   = !capv;
            assign rsp_take[CC]    = take;
            assign rq_y[6*CC +: 6] = ry;
            assign rq_wx[4*CC +: 4] = rwx;

            assign col_ready[CC]   = !rng[CC] || pv;
            assign pv_d[CC]        = tile_start ? 1'b0 : can_load ? 1'b1 : consumed ? 1'b0 : pv;
            assign arr_p_in[8*CC +: 8] = pin;
            assign arr_p_valid[CC] = run && rng[CC] && pv;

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
                end else if (tile_start) begin
                    px   <= pxs_w;
                    py   <= {1'b0, tile_oy0} + {4'd0, CC};
                    kr   <= 5'd0;
                    pv   <= 1'b0;
                    capv <= 1'b0;
                    infl <= 1'b0;
                    ry   <= tile_oy0 + {3'd0, CC};
                    rwx  <= lc_w[5:2];
                    nv   <= ({1'b0, tile_oy0} + {4'd0, CC}) < {1'b0, cfg_n};
                end else begin
                    infl <= rq_valid[CC] && rq_ready[CC];

                    if (take) begin
                        capv <= 1'b1;
                        cy   <= ry;
                        cwx  <= rwx;
                        ry   <= same ? ry : nrow[5:0];
                        rwx  <= same ? (rwx - 4'd1) : fcw_q;
                        nv   <= same || row_ok;
                    end else if (ld0) begin
                        capv <= 1'b0;
                    end

                    if (can_load) begin
                        pv <= 1'b1;
                        if (px == {1'b0, ox0_q}) begin     // last item of the row
                            px <= pxs_q;
                            py <= py + 7'd1;
                            kr <= kr + 5'd1;
                        end else begin
                            px <= px - 7'd1;
                        end
                    end else if (consumed) begin
                        pv <= 1'b0;
                    end
                end
            end

            // pixel pin: data only, no reset (valid is gated by pv)
            always @(posedge clk) begin
                if (rst_n && !tile_start && can_load)
                    pin <= real_px ? lbyte_w : 8'd0;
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
