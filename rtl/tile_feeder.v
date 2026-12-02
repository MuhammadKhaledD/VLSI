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
//   after that drain_start is pulsed (1 cycle).  While run = 0 all valids are 0
//   so the 8 drain shifts flush the array pipeline.
//
// Elastic operation: en = 1 only when the weight pin and every column pin
//   hold the item for the current t (or need none).  Memory latencies simply
//   stall the array.
//
// Per column c: one 8-bit pixel pin register, the img_mem capture register
//   (word of 4 pixels) and a request tag.  Items are loaded in order; the word
//   of the next item is requested as soon as it differs from the captured one.
//   Request (grant at E0, capture at E1, no rsp_valid needed): rqv held until
//   rq_ready, then infl for one cycle, then capv = 1.  Hits are tag compares.
// Weights: two-entry elastic queue. kern_mem accepts one read each cycle;
//   the response is tagged and queued so an array stall cannot lose a weight.
//
// tile_start (pulse) latches the job size and starts the tile.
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
    output wire                 busy
);

    // ---- tile parameters and global control ------------------------------------------
    reg        run;
    reg [8:0]  t;                // compute index
    reg [4:0]  ts;               // t mod L
    reg [4:0]  l_q;              // L = K + 7
    reg [8:0]  kl_q;             // K * L
    reg [6:0]  n_q;
    reg [5:0]  oy0_q, ox0_q;
    reg        ds_r;

    // ---- weight engine -----------------------------------------------------------------
    reg [7:0]  wdata_q0, wdata_q1;
    reg [8:0]  wtag_q0, wtag_q1;
    reg        wclr_q0, wclr_q1;
    reg        whead;
    reg [1:0]  wcount;
    reg        wreq_pending, wreq_clr;
    reg [8:0]  wreq_tag;
    reg [8:0]  wl_t;             // global index of the next real weight to read
    reg [7:0]  waddr;            // its kernel index
    reg [4:0]  wkc;              // its tap column
    reg [8:0]  w_left;           // real weights still to read
    reg        w_first;
    reg [4:0]  k_q;

    wire [7:0] col_ready;
    wire [7:0] col_match;

    wire virt  = (ts < 5'd7) || (t >= kl_q);
    wire w_hit = (wcount != 2'd0) &&
                 (whead ? (wtag_q1 == t) : (wtag_q0 == t));
    wire w_rdy = virt || w_hit;
    wire en    = run && (&col_ready) && w_rdy;
    wire cons_w = en && w_hit;
    // Reserve queue space for the response arriving now, then account for
    // the item consumed now. A new request is allowed only if its next-cycle
    // response will still have a free slot.
    wire [2:0] w_reserved = {1'b0, wcount} + wreq_pending - cons_w;
    wire w_issue = run && (w_left != 9'd0) && (w_reserved < 3'd2);

    assign rd_req = w_issue;
    assign rd_idx = waddr;

    wire w_pin_v = run && w_hit;
    assign arr_en      = en;
    assign arr_w_in    = {8{whead ? wdata_q1 : wdata_q0}};
    assign arr_w_valid = {8{w_pin_v}};
    assign arr_w_clr   = {8{w_pin_v & (whead ? wclr_q1 : wclr_q0)}};
    assign drain_start = ds_r;
    assign busy        = run | ds_r;

    wire [8:0] kl_w = cfg_k * (cfg_k + 5'd7);

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            run    <= 1'b0;
            t      <= 9'd0;
            ts     <= 5'd0;
            ds_r   <= 1'b0;
            w_left       <= 9'd0;
        end else begin
            ds_r <= 1'b0;
            if (tile_start) begin
                run     <= 1'b1;
                t       <= 9'd0;
                ts      <= 5'd0;
                w_left       <= cfg_k * cfg_k;
            end else begin
                if (run && en) begin
                    t  <= t + 9'd1;
                    ts <= (ts == l_q - 5'd1) ? 5'd0 : ts + 5'd1;
                    if (t == kl_q + 9'd6) begin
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
            whead        <= 1'b0;
            wreq_pending <= 1'b0;
            wl_t         <= 9'd0;
            waddr        <= 8'd0;
            wkc          <= 5'd0;
            w_first      <= 1'b0;
        end else if (tile_start) begin
            wcount       <= 2'd0;
            whead        <= 1'b0;
            wreq_pending <= 1'b0;
            k_q     <= cfg_k;
            n_q     <= cfg_n;
            l_q     <= cfg_k + 5'd7;
            kl_q    <= kl_w;
            oy0_q   <= tile_oy0;
            ox0_q   <= tile_ox0;
            wl_t    <= 9'd7;
            waddr   <= {3'b000, cfg_k} - 8'd1;
            wkc     <= cfg_k - 5'd1;
            w_first <= 1'b1;
        end else begin
            wreq_pending <= w_issue;
            if (w_issue) begin
                wreq_tag <= wl_t;
                wreq_clr <= w_first;
                w_first <= 1'b0;
                if (wkc == 5'd0) begin
                    wl_t  <= wl_t + 9'd8;                       // next phase, first real tap
                    waddr <= waddr + {2'b00, k_q, 1'b0} - 8'd1; // + 2K - 1
                    wkc   <= k_q - 5'd1;
                end else begin
                    wl_t  <= wl_t + 9'd1;
                    waddr <= waddr - 8'd1;
                    wkc   <= wkc - 5'd1;
                end
            end
            // Enqueue the one-cycle SRAM response. Simultaneous dequeue and
            // enqueue is supported, including replacement of the head item.
            case ({wreq_pending, cons_w})
                2'b10: begin
                    if ((wcount == 2'd0 && !whead) || (wcount == 2'd1 && whead)) begin
                        wdata_q0 <= rd_wgt; wtag_q0 <= wreq_tag; wclr_q0 <= wreq_clr;
                    end else begin
                        wdata_q1 <= rd_wgt; wtag_q1 <= wreq_tag; wclr_q1 <= wreq_clr;
                    end
                    wcount <= wcount + 2'd1;
                end
                2'b01: begin
                    whead <= ~whead;
                    wcount <= wcount - 2'd1;
                end
                2'b11: begin
                    // Pop the old head and append the arriving response.
                    // At occupancy 1 the new item reuses the old tail; at
                    // occupancy 2 it reuses the slot just popped.
                    if ((wcount == 2'd1 && whead) || (wcount == 2'd2 && !whead)) begin
                        wdata_q0 <= rd_wgt; wtag_q0 <= wreq_tag; wclr_q0 <= wreq_clr;
                    end else begin
                        wdata_q1 <= rd_wgt; wtag_q1 <= wreq_tag; wclr_q1 <= wreq_clr;
                    end
                    whead <= ~whead;
                end
                default: begin end
            endcase
        end
    end

    // ---- pixel columns ---------------------------------------------------------------------
    genvar c;
    generate
        for (c = 0; c < 8; c = c + 1) begin : g_col
            localparam [2:0] CC = c;

            reg [8:0] lt;                 // next item to load
            reg [4:0] kr;
            reg [4:0] tau;
            reg       pv;
            reg [7:0] pin;
            reg       rqv, infl, capv;
            reg [5:0] cy;
            reg [3:0] cwx;

            wire [10:0] tc      = {2'b00, t} - {8'd0, CC};
            wire        in_rng  = run && !tc[10] && (tc < {2'b00, kl_q});
            wire [10:0] pin_idx = {2'b00, lt} - 11'd1;
            wire        match   = pv && (pin_idx == tc);

            wire [6:0]  y    = {1'b0, oy0_q} + {4'd0, CC} + {2'b00, kr};
            wire [4:0]  x    = l_q - 5'd1 - tau;
            wire [6:0]  col  = {1'b0, ox0_q} + {2'b00, x};
            wire        real_px = (y < n_q) && (col < n_q);
            wire [3:0]  wx   = col[5:2];
            wire [1:0]  lane = col[1:0];
            wire        hit  = capv && (cy == y[5:0]) && (cwx == wx);
            wire        avail = (lt < kl_q) && (!real_px || hit);

            wire [31:0] capw = rsp_data[32*CC +: 32];
            wire [7:0]  lbyte = (lane == 2'd0) ? capw[7:0]   :
                                (lane == 2'd1) ? capw[15:8]  :
                                (lane == 2'd2) ? capw[23:16] : capw[31:24];

            wire consumed = en && match;
            wire can_load = run && avail && (!pv || consumed);
            wire need_req = run && (lt < kl_q) && real_px && !hit && !rqv && !infl;
            wire granted  = rqv && rq_ready[CC];

            assign col_ready[CC] = !in_rng || match;
            assign col_match[CC] = match;
            assign rq_valid[CC]  = rqv;
            assign rq_y[6*CC +: 6]  = cy;
            assign rq_wx[4*CC +: 4] = cwx;
            assign arr_p_in[8*CC +: 8] = pin;
            assign arr_p_valid[CC]     = run && match;

            always @(`ACCEL_RST_SENS) begin
                if (!rst_n) begin
                    lt   <= 9'd0;
                    kr   <= 5'd0;
                    tau  <= 5'd0;
                    pv   <= 1'b0;
                    rqv  <= 1'b0;
                    infl <= 1'b0;
                    capv <= 1'b0;
                end else if (tile_start) begin
                    lt   <= 9'd0;
                    kr   <= 5'd0;
                    tau  <= 5'd0;
                    pv   <= 1'b0;
                    rqv  <= 1'b0;
                    infl <= 1'b0;
                    capv <= 1'b0;
                end else begin
                    if (need_req) begin
                        rqv  <= 1'b1;
                        capv <= 1'b0;
                    end else if (granted) begin
                        rqv  <= 1'b0;
                        infl <= 1'b1;
                    end
                    if (infl) begin
                        infl <= 1'b0;
                        capv <= 1'b1;
                    end
                    if (can_load) begin
                        pv <= 1'b1;
                        lt <= lt + 9'd1;
                        if (tau == l_q - 5'd1) begin
                            tau <= 5'd0;
                            kr  <= kr + 5'd1;
                        end else begin
                            tau <= tau + 5'd1;
                        end
                    end else if (consumed) begin
                        pv <= 1'b0;
                    end
                end
            end

            always @(posedge clk) begin
                if (need_req) begin
                    cy  <= y[5:0];
                    cwx <= wx;
                end
                if (can_load) pin <= real_px ? lbyte : 8'd0;
            end
        end
    endgenerate

endmodule
