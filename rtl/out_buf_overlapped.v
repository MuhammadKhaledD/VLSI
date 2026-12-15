// ============================================================================
// out_buf_overlapped.v  --  output band buffer and row-major re-ordering (Verilog-2005)
//
// Overlapped-jobs version (bonus), selected by rtl/files_overlapped.f; the base design uses
// rtl/out_buf.v (rtl/files.f).  Same module name and ports: exactly one of the two is compiled.
//
// One sky130_sram_1kbyte_1rw1r_32x256_8 macro holds two 128-word band halves
// (ping-pong via wr_bank / rd_bank): while one half streams a finished band
// out to out_pack on port 1, the next band writes its tile outputs into the
// other half on port 0.
//
// Storage layout (column-major, so that one drain beat is one word write):
//     word  = {bank, 2*ox + (ro >> 2)},    byte = ro & 3
//   ox = output column inside the image (0..62), ro = output row inside the
//   band (0..7).  A band needs at most 2*62+2 = 126 of the 128 words per half.
//
// Write side (from rescale): every tile produces 16 beats of 4 pixels.
//   beat b : i = b/2, h = b%2, lane l  ->  output (oy0 + 4h + l, ox0 + 7 - i)
//   = word 2*(ox0+7-i) + h, all four bytes written at once (ro = 4h+l).
//   tile_start (1-cycle pulse) clears the beat counter and latches ox0.
//   wr_done pulses (cycle after the 16th beat was written).
//   Pixels of columns ox >= O or rows ro >= band_rows are written like any
//   other (edge tiles) but never read: the reader only visits ro < band_rows,
//   ox < o_cols, which masks out-of-bounds outputs.
//
// Read side (to out_pack): band_start (pulse) starts a read-out of
//   band_rows * o_cols pixels in row-major order, one pixel per beat
//   (pix_cnt = 1; out_pack merges them into words).  Each pixel is read from
//   macro port 1 (1-cycle latency) into a 2-entry queue; a new read is issued
//   only if the queue cannot overflow.  band_done pulses the cycle after the
//   last pixel was accepted by out_pack.
//   o_cols is sampled at band_start (oc_q) for the row wrap: with overlapped
//   jobs the top-level O register already holds the next job's O while the
//   previous job's last band streams out.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module out_buf (
    input  wire                 clk,
    input  wire                 rst_n,
    // tile write side
    input  wire                 tile_start,
    input  wire [5:0]           tile_ox0,        // 8 * tile column (0..56)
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
    reg [4:0] bc;                 // beats written in the current tile (0..16)
    reg [5:0] ox0_q;
    reg       wr_done_r;
    reg       wr_bank;
    reg       rd_bank;

    wire [2:0] bi = bc[3:1];
    wire       bh = bc[0];
    wire [5:0] ox = ox0_q + 6'd7 - {3'b000, bi};

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            bc        <= 5'd0;
            wr_done_r <= 1'b0;
        end else begin
            wr_done_r <= 1'b0;
            if (tile_start) begin
                bc <= 5'd0;
            end else if (wr_valid) begin
                bc <= bc + 5'd1;
                if (bc == 5'd15) wr_done_r <= 1'b1;
            end
        end
    end
    always @(posedge clk) begin
        if (tile_start) ox0_q <= tile_ox0;
    end

    assign wr_done = wr_done_r;

    // ---- read side -----------------------------------------------------------------------
    reg        rd_act;
    reg [8:0]  rem_issue;
    reg [8:0]  rem_pop;
    reg [2:0]  ro;
    reg [5:0]  rcol;
    reg [`O_W-1:0] oc_q;          // O of the band being streamed (latched at band_start:
                                  // with overlapped jobs the next job's O is sampled meanwhile)
    reg [7:0]  q0, q1;
    reg [1:0]  occ;
    reg        infl;
    reg [1:0]  sel_q;
    reg        band_done_r;

    wire [`WORD_W-1:0] dout1;
    wire [7:0] rbyte = (sel_q == 2'd0) ? dout1[7:0]   :
                       (sel_q == 2'd1) ? dout1[15:8]  :
                       (sel_q == 2'd2) ? dout1[23:16] : dout1[31:24];

    wire       pop   = (occ != 2'd0) & pix_ready;
    wire [2:0] total = {1'b0, occ} + {2'b00, infl} - {2'b00, pop};   // entries after this cycle's pop
    wire       issue = rd_act & (rem_issue != 9'd0) & (total < 3'd2);

    sky130_sram_1kbyte_1rw1r_32x256_8 u_sram (
        .clk0   (clk),
        .csb0   (~wr_valid),
        .web0   (1'b0),
        .wmask0 (4'hF),
        .addr0  ({wr_bank, ox, bh}),
        .din0   (wr_data),
        .dout0  (),
        .clk1   (clk),
        .csb1   (~issue),
        .addr1  ({rd_bank, rcol, ro[2]}),
        .dout1  (dout1)
    );

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            rd_act      <= 1'b0;
            occ         <= 2'd0;
            infl        <= 1'b0;
            band_done_r <= 1'b0;
            rem_issue   <= 9'd0;
            rem_pop     <= 9'd0;
            ro          <= 3'd0;
            rcol        <= 6'd0;
            wr_bank     <= 1'b0;
            rd_bank     <= 1'b0;
        end else begin
            band_done_r <= 1'b0;
            if (band_start) begin
                rd_act    <= 1'b1;
                rd_bank   <= wr_bank;
                wr_bank   <= ~wr_bank;
                ro        <= 3'd0;
                rcol      <= 6'd0;
                occ       <= 2'd0;
                infl      <= 1'b0;
                rem_issue <= band_rows * o_cols;
                rem_pop   <= band_rows * o_cols;
            end else if (rd_act) begin
                // queue: pop from the head, push the pixel that was read last cycle
                if (pop) begin
                    rem_pop <= rem_pop - 9'd1;
                    if (rem_pop == 9'd1) begin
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
                    rem_issue <= rem_issue - 9'd1;
                    if (rcol == oc_q - 6'd1) begin
                        rcol <= 6'd0;
                        ro   <= ro + 3'd1;
                    end else begin
                        rcol <= rcol + 6'd1;
                    end
                end
            end
        end
    end

    // queue data and read byte select (no reset)
    always @(posedge clk) begin
        if (band_start) oc_q <= o_cols;
        if (issue) sel_q <= ro[1:0];
        if (rd_act) begin
            if (pop) begin
                if (infl) begin
                    if (occ == 2'd1) begin
                        q0 <= rbyte;
                    end else begin
                        q0 <= q1;
                        q1 <= rbyte;
                    end
                end else begin
                    q0 <= q1;
                end
            end else if (infl) begin
                if (occ == 2'd0) q0 <= rbyte;
                else             q1 <= rbyte;
            end
        end
    end

    assign pix_data  = {24'd0, q0};
    assign pix_cnt   = 3'd1;
    assign pix_valid = (occ != 2'd0);
    assign band_done = band_done_r;

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n) begin
            if (wr_valid && rd_act && (wr_bank == rd_bank))
                $display("ERROR t=%0t: out_buf: write collides with active read bank %0d", $time, wr_bank);
            if (band_start && rd_act)
                $display("ERROR t=%0t: out_buf: band_start while previous band still streaming", $time);
        end
    end
`endif

endmodule
