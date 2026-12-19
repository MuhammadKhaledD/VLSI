// ============================================================================
// out_buf.v  --  output band buffer, row-major words (Verilog-2005)
//
// One sky130_sram_1kbyte_1rw1r_32x256_8 macro holds two 128-word band halves
// (ping-pong via wr_bank / rd_bank): while one half streams a finished band
// out to out_pack on port 1, the next band writes its tile outputs into the
// other half on port 0.  Both the base and the overlapped-jobs version use
// this file.
//
// Storage layout (row-major, 4 pixels per word, as on the output stream):
//     word  = {bank, ro, cw},   byte = ox & 3,   cw = ox >> 2
//   ro = output row inside the band (0..7), ox = output column (0..63), so a
//   half holds 8 rows x 16 words = 128 words.
//
// Write side (from rescale): the array drains a tile east, 16 beats of 4
// pixels (sys_array.v):
//   beat b = 2*s + h, lane l  ->  output (oy0 + 7 - s, ox0 + 4h + l)
//   = word {wr_bank, ro = 7 - s, cw = ox0/4 + h}, all four bytes at once.
//   drain_start (1-cycle pulse, the cycle the drain is started) clears the
//   beat counter and latches the tile's ox0; the tile's beats arrive from
//   rescale a few cycles later, and the next drain_start always comes after
//   them: a tile lasts at least K*(K+7)+7 = 25 array steps (K >= 2), its
//   drain 16 steps (checked in simulation).
//   wr_done pulses in the cycle after the 16th beat was written.
//   Pixels of columns ox >= O or rows ro >= band_rows are written like any
//   other (edge tiles) but never read.
//
// Read side (to out_pack): band_start (pulse) starts a read-out of the band in
//   row-major order, one word per beat: for each row ro < band_rows the words
//   cw = 0 .. ceil(O/4)-1, the last one carrying O mod 4 pixels (pix_cnt) when
//   O is not a multiple of 4.  out_pack merges the beats into the continuous
//   output words.  O and the band size are sampled at band_start (with
//   overlapped jobs the top-level O register may already hold the next job's
//   O while this band streams).  Each word is read from macro port 1 (1-cycle
//   latency) into a 2-entry queue; a new read is issued only if the queue
//   cannot overflow.  band_done pulses the cycle after the last beat was
//   accepted by out_pack.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module out_buf (
    input  wire                 clk,
    input  wire                 rst_n,
    // tile write side
    input  wire                 drain_start,     // a tile's drain starts (latch its ox0)
    input  wire [5:0]           tile_ox0,        // 8 * tile column (0..56)
    input  wire [1:0]           tile_pk,         // packed band (ctrl_job.v), 0 = normal
    input  wire [`WORD_W-1:0]   wr_data,         // 4 pixels from rescale
    input  wire                 wr_valid,
    output wire                 wr_done,
    // band read side
    input  wire                 band_start,
    input  wire [3:0]           band_rows,       // 1..8
    input  wire [`O_W-1:0]      o_cols,          // O
    output wire [`WORD_W-1:0]   pix_data,
    output wire [2:0]           pix_cnt,
    output wire                 pix_valid,
    input  wire                 pix_ready,
    output wire                 band_done
);

    // ---- write side ----------------------------------------------------------------
    reg [3:0] bc;                 // beat of the current tile (0..15)
    reg [2:0] tx_q;               // tile column (ox0 / 8)
    reg [1:0] pk_q;               // tile packing
    reg       wr_done_r;
    reg       wr_bank;
    reg       rd_bank;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            bc        <= 4'd0;
            wr_done_r <= 1'b0;
        end else begin
            wr_done_r <= 1'b0;
            if (drain_start) begin
                bc <= 4'd0;
            end else if (wr_valid) begin
                bc <= bc + 4'd1;
                if (bc == 4'd15) wr_done_r <= 1'b1;
            end
        end
    end
    always @(posedge clk) begin
        if (drain_start) begin
            tx_q <= tile_ox0[5:3];
            pk_q <= tile_pk;
        end
    end

    assign wr_done = wr_done_r;

    // beat b = 2s + h comes from array column wc = 7 - s.  Normal tile: output row wc,
    // word tx*2 + h.  Packed tile (pk > 0, h' = 2^(3-pk)): output row wc mod h' of the
    // segment wc div h', word (tx + seg)*2 + h (tx is a multiple of 2^pk, so | = +).
    wire [2:0] wc   = ~bc[3:1];
    wire [2:0] wro  = (pk_q == 2'd0) ? wc :
                      (pk_q == 2'd1) ? {1'b0, wc[1:0]} :
                      (pk_q == 2'd2) ? {2'b00, wc[0]} : 3'd0;
    wire [2:0] wseg = (pk_q == 2'd0) ? 3'd0 :
                      (pk_q == 2'd1) ? {2'b00, wc[2]} :
                      (pk_q == 2'd2) ? {1'b0, wc[2:1]} : wc;

    // ---- read side -----------------------------------------------------------------------
    reg        rd_act;
    reg [7:0]  rem_issue;         // beats still to read (band_rows * ceil(O/4) <= 128)
    reg [7:0]  rem_pop;           // beats still to hand to out_pack
    reg [2:0]  ro;
    reg [3:0]  rcw;
    reg [3:0]  lw_q;              // last word column of a row: ceil(O/4) - 1
    reg [1:0]  lc_q;              // pixels in that word: O mod 4 (0 = 4)
    reg [31:0] q0, q1;
    reg [2:0]  c0, c1;
    reg [1:0]  occ;
    reg        infl;
    reg [2:0]  cnt_f;             // pixel count of the word in flight
    reg        band_done_r;

    wire [`WORD_W-1:0] dout1;

    wire       pop   = (occ != 2'd0) & pix_ready;
    wire [2:0] total = {1'b0, occ} + {2'b00, infl} - {2'b00, pop};   // entries after this cycle's pop
    wire       issue = rd_act & (rem_issue != 8'd0) & (total < 3'd2);
    wire       row_end = (rcw == lw_q);

    // band geometry from the inputs (sampled at band_start)
    wire [`O_W:0] o_p3  = {1'b0, o_cols} + 7'd3;
    wire [4:0]    nw_in = o_p3[6:2];                                  // ceil(O/4), 1..16

    // SRAM port clock gates.  The macro's .lib charges internal energy on every edge of a
    // port's clock pin, selected or not, so each port's clock runs only in cycles in which
    // the port is accessed (enable = !csb).  The address/data timing is unchanged: the
    // gated edge is the clk edge of the access cycle.
    wire gclk0, gclk1;                  // port 0 writes the drain beats, port 1 reads
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg0 (.CLK(clk), .GATE(wr_valid), .GCLK(gclk0));
`else
    reg u_cg0_lat;                      // latch-based gate: enable captured while clk is low
    always @* if (!clk) u_cg0_lat = wr_valid;
    assign gclk0 = clk & u_cg0_lat;
`endif
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg1 (.CLK(clk), .GATE(issue), .GCLK(gclk1));
`else
    reg u_cg1_lat;                      // latch-based gate: enable captured while clk is low
    always @* if (!clk) u_cg1_lat = issue;
    assign gclk1 = clk & u_cg1_lat;
`endif

    sky130_sram_1kbyte_1rw1r_32x256_8 u_sram (
        .clk0   (gclk0),
        .csb0   (~wr_valid),
        .web0   (1'b0),
        .wmask0 (4'hF),
        .addr0  ({wr_bank, wro, tx_q | wseg, bc[0]}),
        .din0   (wr_data),
        .dout0  (),
        .clk1   (gclk1),
        .csb1   (~issue),
        .addr1  ({rd_bank, ro, rcw}),
        .dout1  (dout1)
    );

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            rd_act      <= 1'b0;
            occ         <= 2'd0;
            infl        <= 1'b0;
            band_done_r <= 1'b0;
            rem_issue   <= 8'd0;
            rem_pop     <= 8'd0;
            ro          <= 3'd0;
            rcw         <= 4'd0;
            wr_bank     <= 1'b0;
            rd_bank     <= 1'b0;
        end else begin
            band_done_r <= 1'b0;
            if (band_start) begin
                rd_act    <= 1'b1;
                rd_bank   <= wr_bank;
                wr_bank   <= ~wr_bank;
                ro        <= 3'd0;
                rcw       <= 4'd0;
                occ       <= 2'd0;
                infl      <= 1'b0;
                rem_issue <= band_rows * nw_in;
                rem_pop   <= band_rows * nw_in;
            end else if (rd_act) begin
                // queue: pop from the head, push the word that was read last cycle
                if (pop) begin
                    rem_pop <= rem_pop - 8'd1;
                    if (rem_pop == 8'd1) begin
                        band_done_r <= 1'b1;
                        rd_act      <= 1'b0;
                    end
                    if (infl) begin
                        if (occ == 2'd1) occ <= 2'd1;            // head replaced
                        else             occ <= 2'd2;            // occ == 2: shift, push
                    end else begin
                        occ <= occ - 2'd1;
                    end
                end else if (infl) begin
                    occ <= occ + 2'd1;
                end
                // read issue
                infl <= issue;
                if (issue) begin
                    rem_issue <= rem_issue - 8'd1;
                    if (row_end) begin
                        rcw <= 4'd0;
                        ro  <= ro + 3'd1;
                    end else begin
                        rcw <= rcw + 4'd1;
                    end
                end
            end
        end
    end

    // band geometry, pixel count of the word in flight, queue data (no reset)
    always @(posedge clk) begin
        if (band_start) begin
            lw_q <= nw_in[3:0] - 4'd1;
            lc_q <= o_cols[1:0];
        end
        if (issue) cnt_f <= (row_end && (lc_q != 2'd0)) ? {1'b0, lc_q} : 3'd4;
        if (rd_act) begin
            if (pop) begin
                if (infl) begin
                    if (occ == 2'd1) begin
                        q0 <= dout1;  c0 <= cnt_f;
                    end else begin
                        q0 <= q1;     c0 <= c1;
                        q1 <= dout1;  c1 <= cnt_f;
                    end
                end else begin
                    q0 <= q1;  c0 <= c1;
                end
            end else if (infl) begin
                if (occ == 2'd0) begin q0 <= dout1;  c0 <= cnt_f; end
                else             begin q1 <= dout1;  c1 <= cnt_f; end
            end
        end
    end

    assign pix_data  = q0;
    assign pix_cnt   = c0;
    assign pix_valid = (occ != 2'd0);
    assign band_done = band_done_r;

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n) begin
            if (wr_valid && rd_act && (wr_bank == rd_bank))
                $display("ERROR t=%0t: out_buf: write collides with active read bank %0d", $time, wr_bank);
            if (band_start && rd_act)
                $display("ERROR t=%0t: out_buf: band_start while previous band still streaming", $time);
            if (drain_start && wr_valid)
                $display("ERROR t=%0t: out_buf: drain_start while a tile's beats still arrive", $time);
            if (wr_done_r && bc != 4'd0)
                $display("ERROR t=%0t: out_buf: beat count not 16 at wr_done", $time);
        end
    end
`endif

endmodule
