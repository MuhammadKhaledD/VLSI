// ============================================================================
// out_buf.v  --  12-row ring output band buffer + row-major streamer (Verilog-2005)
//
// Backed by shared_mem words 0..191 (12 ring rows x 16 32-bit words/row):
//   * Write side (from rescale): accepts 16 4-pixel beats per tile in
//     row-major word order:
//       - Normal tile (fold=0): beat bc -> row oy0 + (7-bc[2:0]),
//         word wx = {ox0[5:3], bc[3]}. Out-of-bounds rows/cols are skipped.
//       - Folded tile (fold=1): beat bc -> row oy0 (row_off=0),
//         word wx = {7-bc[2:0], bc[3]}. Out-of-bounds cols are skipped.
//     Pushes per-tile metadata at tile_ack into an 8-entry FIFO so consecutive
//     bands can stream through sys_array + rescale without drain bubbles.
//     Backpressures rescale (wr_ready=0) if a target ring row is still unread.
//   * Read side (to out_pack): on band_start, streams band_rows x ceil(O/4)
//     words at up to 4 pixels/cycle (pix_cnt = 1..4) via a 2-entry word queue.
//     Clears slot_busy[row] once the last word of that row is issued to SRAM.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module out_buf (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 srst_n,
    // tile metadata push (at tile_ack)
    input  wire                 tile_ack,
    input  wire [5:0]           tile_ox0,         // 8 * tile column (0..56)
    input  wire                 tile_fold,        // 1: bottom-only fold (1x64)
    input  wire                 tile_last_in_band,
    input  wire [3:0]           tile_band_rows,   // 1..8
    input  wire [`O_W-1:0]      tile_o_cols,      // O of this tile's job
    // tile write side (from rescale)
    input  wire [`WORD_W-1:0]   wr_data,          // 4 pixels from rescale
    input  wire                 wr_valid,
    output wire                 wr_ready,
    output wire                 wr_done,
    output wire                 band_wr_done,
    // band read side (to out_pack)
    input  wire                 band_start,
    input  wire [3:0]           band_rows,        // 1..8
    input  wire [`O_W-1:0]      o_cols,           // O (latched on band_start)
    output wire [`WORD_W-1:0]   pix_data,
    output wire [2:0]           pix_cnt,
    output wire                 pix_valid,
    input  wire                 pix_ready,
    output wire                 band_done,
    // shared_mem interface (words 320..511)
    output wire                 ob_wr_req,
    output wire [8:0]           ob_wr_addr,
    output wire [31:0]          ob_wr_data,
    output wire [3:0]           ob_wr_wmask,
    output wire                 ob_rd_req,
    output wire [8:0]           ob_rd_addr,
    input  wire [31:0]          ob_rd_data
);

    // ---- Head tile metadata registers + gated 8-entry FIFO -----------------
    // Keeps cur_* directly off flops (breaks 8:1 mux -> wr_ready -> drain_cnt path).
    wire [6:0] ack_o_p3   = {1'b0, tile_o_cols} + 7'd3;
    wire [4:0] ack_owpr   = ack_o_p3[6:2];                      // ceil(O/4), 1..16

    reg        hd_v;
    reg [2:0]  hd_ox_hi;
    reg        hd_fold;
    reg        hd_lastb;
    reg [3:0]  hd_brows;
    reg [4:0]  hd_owpr;

    reg [2:0]  tq_ox_hi   [0:7];
    reg        tq_fold    [0:7];
    reg        tq_last_b  [0:7];
    reg [3:0]  tq_brows   [0:7];
    reg [4:0]  tq_owpr    [0:7];
    reg [2:0]  tq_wr, tq_rd;
    reg [3:0]  tq_cnt;

    wire tq_clk;
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_2 u_tq_icg (
        .CLK(clk), .GATE(tile_ack), .GCLK(tq_clk)
    );
`else
    reg cg_tq_lat;
    always @* if (!clk) cg_tq_lat = tile_ack;
    assign tq_clk = clk & cg_tq_lat;
`endif

    wire [2:0] cur_ox_hi = hd_ox_hi;
    wire       cur_fold  = hd_fold;
    wire       cur_lastb = hd_lastb;
    wire [3:0] cur_brows = hd_brows;
    wire [4:0] cur_owpr  = hd_owpr;

    // ---- 12-row ring occupancy & write side --------------------------------
    reg [11:0] slot_busy;
    reg [3:0]  wr_band_slot;
    reg [3:0]  bc;
    reg        wr_ready_r;
    reg        wr_done_r;
    reg        band_wr_done_r;

    wire [2:0] r_idx      = 3'd7 - bc[2:0];
    wire       h_idx      = bc[3];
    wire [2:0] ry_off     = cur_fold ? 3'd0 : r_idx;
    wire [3:0] wx_wr      = cur_fold ? {r_idx, h_idx} : {cur_ox_hi, h_idx};

    wire       row_valid  = cur_fold ? 1'b1 : ({1'b0, ry_off} < cur_brows);
    wire       col_valid  = ({1'b0, wx_wr} < cur_owpr);
    wire       beat_need  = row_valid & col_valid;

    wire [4:0] wr_sum     = {1'b0, wr_band_slot} + {2'b00, ry_off};
    wire [4:0] wr_sub     = wr_sum - 5'd12;
    wire [3:0] wr_rslot   = (wr_sum >= 5'd12) ? wr_sub[3:0] : wr_sum[3:0];

    assign     wr_ready   = wr_ready_r;
    wire       wr_take    = wr_valid & wr_ready_r;
    wire       tile_fin   = wr_take & (bc == 4'd15);

    wire       tq_pop     = tile_fin & (tq_cnt != 4'd0);
    wire       tq_push    = tile_ack & hd_v & (~tile_fin | (tq_cnt != 4'd0));
    wire       hd_load_ack = tile_ack & (~hd_v | (tile_fin & (tq_cnt == 4'd0)));

    wire [4:0] wr_sram_row = {1'b0, wr_rslot} + 5'd20;
    assign ob_wr_req   = wr_take & beat_need;
    assign ob_wr_addr  = {wr_sram_row, wx_wr};
    assign ob_wr_data  = wr_data;
    assign ob_wr_wmask = 4'hF;
    assign wr_done     = wr_done_r;
    assign band_wr_done = band_wr_done_r;

    wire [4:0] wr_end_sum  = {1'b0, wr_band_slot} + {1'b0, cur_brows};
    wire [4:0] wr_end_sub  = wr_end_sum - 5'd12;
    wire [3:0] wr_next_slot = (wr_end_sum >= 5'd12) ? wr_end_sub[3:0] : wr_end_sum[3:0];

    wire [11:0] mark_mask;
    genvar si;
    generate
        for (si = 0; si < 12; si = si + 1) begin : g_mark
            localparam [4:0] S_IDX = si;
            assign mark_mask[si] =
                ((S_IDX >= {1'b0, wr_band_slot}) && (S_IDX < wr_end_sum)) ||
                ((wr_end_sum >= 5'd12) && (S_IDX < wr_end_sub));
        end
    endgenerate

    // ---- Read side (to out_pack: 4 pixels/cycle) ---------------------------
    reg        rd_act;
    reg [3:0]  rd_rows;
    reg [2:0]  rd_row;
    reg [3:0]  rd_wx;
    reg [4:0]  rd_wpr;
    reg [2:0]  rd_last_cnt;
    reg [3:0]  rd_band_slot;
    reg [3:0]  rd_cur_slot;
    reg        rd_issue_done;

    reg [31:0] q0_d, q1_d;
    reg [2:0]  q0_c, q1_c;
    reg [1:0]  occ;
    reg        infl;
    reg [2:0]  infl_cnt;
    reg        infl_last_row;
    reg [3:0]  infl_slot;
    reg        band_done_r;

    wire       pop   = (occ != 2'd0) & pix_ready;
    wire [2:0] total = {1'b0, occ} + {2'b00, infl} - {2'b00, pop};
    wire       issue = rd_act & ~rd_issue_done & (total < 3'd2);

    wire       rd_last_wx  = ({1'b0, rd_wx} == (rd_wpr - 5'd1));
    wire       rd_last_row = ({1'b0, rd_row} == (rd_rows - 4'd1));
    wire [2:0] cur_rd_cnt  = rd_last_wx ? rd_last_cnt : 3'd4;

    wire [4:0] rd_sram_row = {1'b0, rd_cur_slot} + 5'd20;
    assign ob_rd_req  = issue;
    assign ob_rd_addr = {rd_sram_row, rd_wx};

    wire [6:0] bs_o_p3    = {1'b0, o_cols} + 7'd3;
    wire [4:0] bs_wpr     = bs_o_p3[6:2];
    wire [2:0] bs_last_c  = (o_cols[1:0] == 2'd0) ? 3'd4 : {1'b0, o_cols[1:0]};
    wire [4:0] rd_end_sum = {1'b0, rd_band_slot} + {1'b0, band_rows};
    wire [4:0] rd_end_sub = rd_end_sum - 5'd12;
    wire [3:0] rd_next_slot = (rd_end_sum >= 5'd12) ? rd_end_sub[3:0] : rd_end_sum[3:0];

    wire [3:0] rd_cur_p1  = (rd_cur_slot == 4'd11) ? 4'd0 : (rd_cur_slot + 4'd1);

    wire [3:0] bc_nxt        = wr_take ? (bc + 4'd1) : bc;
    wire [2:0] r_idx_nxt     = 3'd7 - bc_nxt[2:0];
    wire [2:0] ry_off_nxt    = cur_fold ? 3'd0 : r_idx_nxt;
    wire       row_valid_nxt = cur_fold ? 1'b1 : ({1'b0, ry_off_nxt} < cur_brows);
    wire [4:0] wr_sum_nxt    = {1'b0, wr_band_slot} + {2'b00, ry_off_nxt};
    wire [4:0] wr_sub_nxt    = wr_sum_nxt - 5'd12;
    wire [3:0] wr_rslot_nxt  = (wr_sum_nxt >= 5'd12) ? wr_sub_nxt[3:0] : wr_sum_nxt[3:0];
    wire       slot_clr_en   = rd_act & infl & infl_last_row;
    wire       slot_nxt_busy = slot_busy[wr_rslot_nxt] & ~(slot_clr_en & (wr_rslot_nxt == infl_slot));

    // ---- Async reset for control outputs / flags ---------------------------
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            wr_ready_r     <= 1'b0;
            wr_done_r      <= 1'b0;
            band_wr_done_r <= 1'b0;
            rd_act         <= 1'b0;
            occ            <= 2'd0;
            infl           <= 1'b0;
            band_done_r    <= 1'b0;
        end else begin
            wr_ready_r     <= srst_n & hd_v & ~tile_fin & ~(row_valid_nxt & slot_nxt_busy);
            wr_done_r      <= tile_fin;
            band_wr_done_r <= tile_fin & cur_lastb;
            band_done_r    <= 1'b0;

            if (band_start) begin
                rd_act <= 1'b1;
                occ    <= 2'd0;
                infl   <= 1'b0;
            end else if (rd_act) begin
                if (pop) begin
                    if (rd_issue_done && !infl && (occ == 2'd1)) begin
                        band_done_r <= 1'b1;
                        rd_act      <= 1'b0;
                    end
                    if (infl) begin
                        if (occ == 2'd1) occ <= 2'd1;
                        else             occ <= 2'd2;
                    end else begin
                        occ <= occ - 2'd1;
                    end
                end else if (infl) begin
                    occ <= occ + 2'd1;
                end
                infl <= issue;
            end
        end
    end

    // ---- Clock-gated tile metadata FIFO storage ----------------------------
    always @(posedge tq_clk) begin
        if (tq_push) begin
            tq_ox_hi[tq_wr]  <= tile_ox0[5:3];
            tq_fold[tq_wr]   <= tile_fold;
            tq_last_b[tq_wr] <= tile_last_in_band;
            tq_brows[tq_wr]  <= tile_band_rows;
            tq_owpr[tq_wr]   <= ack_owpr;
        end
    end

    // ---- Synchronous state (srst_n) ----------------------------------------
    integer bi;
    always @(posedge clk) begin
        if (!srst_n) begin
            hd_v          <= 1'b0;
            hd_ox_hi      <= 3'd0;
            hd_fold       <= 1'b0;
            hd_lastb      <= 1'b0;
            hd_brows      <= 4'd0;
            hd_owpr       <= 5'd0;
            tq_wr         <= 3'd0;
            tq_rd         <= 3'd0;
            tq_cnt        <= 4'd0;
            slot_busy     <= 12'd0;
            wr_band_slot  <= 4'd0;
            bc            <= 4'd0;
            rd_band_slot  <= 4'd0;
            rd_cur_slot   <= 4'd0;
            rd_row        <= 3'd0;
            rd_wx         <= 4'd0;
            rd_rows       <= 4'd0;
            rd_wpr        <= 5'd0;
            rd_last_cnt   <= 3'd4;
            rd_issue_done <= 1'b0;
            infl_cnt      <= 3'd0;
            infl_last_row <= 1'b0;
            infl_slot     <= 4'd0;
        end else begin
            if (hd_load_ack) begin
                hd_v     <= 1'b1;
                hd_ox_hi <= tile_ox0[5:3];
                hd_fold  <= tile_fold;
                hd_lastb <= tile_last_in_band;
                hd_brows <= tile_band_rows;
                hd_owpr  <= ack_owpr;
            end else if (tq_pop) begin
                hd_v     <= 1'b1;
                hd_ox_hi <= tq_ox_hi[tq_rd];
                hd_fold  <= tq_fold[tq_rd];
                hd_lastb <= tq_last_b[tq_rd];
                hd_brows <= tq_brows[tq_rd];
                hd_owpr  <= tq_owpr[tq_rd];
            end else if (tile_fin) begin
                hd_v     <= 1'b0;
            end

            if (tq_push)
                tq_wr <= tq_wr + 3'd1;
            if (tq_pop)
                tq_rd <= tq_rd + 3'd1;
            tq_cnt <= tq_cnt + {3'd0, tq_push} - {3'd0, tq_pop};

            if (wr_take)
                bc <= bc + 4'd1;

            if (tile_fin && cur_lastb)
                wr_band_slot <= wr_next_slot;

            for (bi = 0; bi < 12; bi = bi + 1) begin
                if (rd_act && infl && infl_last_row && (bi == infl_slot))
                    slot_busy[bi] <= 1'b0;
                else if (tile_fin && cur_lastb && mark_mask[bi])
                    slot_busy[bi] <= 1'b1;
            end

            if (band_start) begin
                rd_rows       <= band_rows;
                rd_wpr        <= bs_wpr;
                rd_last_cnt   <= bs_last_c;
                rd_row        <= 3'd0;
                rd_wx         <= 4'd0;
                rd_cur_slot   <= rd_band_slot;
                rd_band_slot  <= rd_next_slot;
                rd_issue_done <= 1'b0;
                infl_last_row <= 1'b0;
            end else if (rd_act) begin
                if (issue) begin
                    infl_cnt      <= cur_rd_cnt;
                    infl_last_row <= rd_last_wx;
                    infl_slot     <= rd_cur_slot;
                    if (rd_last_wx) begin
                        rd_wx       <= 4'd0;
                        rd_row      <= rd_row + 3'd1;
                        rd_cur_slot <= rd_cur_p1;
                        if (rd_last_row)
                            rd_issue_done <= 1'b1;
                    end else begin
                        rd_wx <= rd_wx + 4'd1;
                    end
                end
            end
        end
    end

    // ---- Read output queue data (clock-gated on rd_act, no reset) ----------
    wire q_clk;
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_2 u_q_icg (
        .CLK(clk), .GATE(rd_act), .GCLK(q_clk)
    );
`else
    reg cg_q_lat;
    always @* if (!clk) cg_q_lat = rd_act;
    assign q_clk = clk & cg_q_lat;
`endif

    always @(posedge q_clk) begin
        if (rd_act) begin
            if (pop) begin
                if (infl) begin
                    if (occ == 2'd1) begin
                        q0_d <= ob_rd_data;
                        q0_c <= infl_cnt;
                    end else begin
                        q0_d <= q1_d;
                        q0_c <= q1_c;
                        q1_d <= ob_rd_data;
                        q1_c <= infl_cnt;
                    end
                end else begin
                    q0_d <= q1_d;
                    q0_c <= q1_c;
                end
            end else if (infl) begin
                if (occ == 2'd0) begin
                    q0_d <= ob_rd_data;
                    q0_c <= infl_cnt;
                end else begin
                    q1_d <= ob_rd_data;
                    q1_c <= infl_cnt;
                end
            end
        end
    end

    assign pix_data  = q0_d;
    assign pix_cnt   = q0_c;
    assign pix_valid = (occ != 2'd0);
    assign band_done = band_done_r;

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n) begin
            if (band_start && rd_act)
                $display("ERROR t=%0t: out_buf: band_start while previous band still streaming", $time);
            if (tq_push && (tq_cnt == 4'd8) && !tq_pop)
                $display("ERROR t=%0t: out_buf: tile metadata FIFO overflow", $time);
            if (wr_valid && !hd_v)
                $display("ERROR t=%0t: out_buf: wr_valid with empty tile metadata FIFO", $time);
        end
    end
`endif

endmodule
