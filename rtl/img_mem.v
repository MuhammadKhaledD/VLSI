// ============================================================================
// img_mem.v  --  image memory wrapper, S1 baseline (Verilog-2005)
//
// Storage: 2 x sky130_sram_2kbyte_1rw1r_32x512_8 (512 x 32 b each, 4 KB total).
//   Row y lives in bank y[0]; inside a bank the row starts at word
//   {y[5:1], 4'd0}, so a row occupies up to 16 words (N <= 64):
//        pixel (y, x)  ->  bank y[0],  word {y[5:1], x[5:2]},  byte x[1:0]
//   Rows are word aligned in the macros.  The tail bytes of a row's last word
//   (N mod 4 != 0) are never written and read as X: consumers must ignore
//   columns x >= N.
//
// Write side (in_unpack img_wr_*): the incoming stream is CONTINUOUS row-major,
//   4 pixels per word, with no per-row padding, so for N mod 4 != 0 a word can
//   straddle row y / y+1 and can cross a word boundary inside a row.  Each
//   accepted word (nb = popcount(wr_be) valid pixels, first pixel at (wy,wx)) is
//   split into up to three byte-masked writes:
//     A : pixels in the first destination word of row wy      (bank wy[0])
//     B : rest of row wy, next word                           (bank wy[0])
//     C : pixels that wrapped into row wy+1, word 0           (other bank)
//   A and C are written in the accept cycle (different banks, port 0), B one
//   cycle later from a small holding register; wr_ready is low during that
//   cycle.  Only the last word of the image is partial (wr_be = 4'b0001 for odd N).
//   `loaded` rises (and load_done pulses) once the last word has been written.
//
// Read side (tile_feeder): 8 read channels, one per array column.  Channel i
//   requests the 32-bit word (rq_y, rq_wx) = pixels x = 4*wx .. 4*wx+3 of row y.
//   rq_valid[i] must be held (with rq_y/rq_wx stable) until rq_ready[i]; the grant
//   is given in the same cycle (edge E0).  Each bank has one read port (macro
//   port 1), so per bank the lowest channel number with a request wins; channels
//   asking for rows of different parity are served in parallel.  The word is
//   captured at E1 into the channel's 32-bit capture register rsp_data[32*i+:32]
//   and rsp_valid[i] is high for one cycle after E1 (consumer samples at E2).
//   The capture registers (8 x 32 b) are the only data flip-flops outside the
//   macros; they let the feeder stream 4 pixels per fetched word.
//   Do not read a word in the cycle in which it is written (S1: read only after
//   `loaded`).
//
// S1 -> S2 hooks: rows_avail = N once the image is loaded, 0 before (S2: number of
//   complete rows in the ring); row_release is ignored in S1.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module img_mem (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 job_start,
    input  wire [`N_W-1:0]      cfg_n,
    // write side (in_unpack img_wr_*)
    input  wire [`WORD_W-1:0]   wr_data,
    input  wire [3:0]           wr_be,
    input  wire                 wr_last,
    input  wire                 wr_valid,
    output wire                 wr_ready,
    // read side: 8 channels, flattened vectors (channel i in field i)
    input  wire [7:0]           rq_valid,
    input  wire [8*6-1:0]       rq_y,            // row y, 6 b per channel
    input  wire [8*4-1:0]       rq_wx,           // word index in row, 4 b per channel
    output wire [7:0]           rq_ready,
    output wire [7:0]           rsp_valid,
    output wire [8*`WORD_W-1:0] rsp_data,
    // status and S2 hooks
    output wire [`N_W-1:0]      rows_avail,
    input  wire                 row_release,     // ignored in S1
    output wire                 loaded,
    output wire                 load_done
);

    // ========================================================================
    // write path
    // ========================================================================
    reg [`N_W-1:0] n_q;
    reg [5:0]      wy;           // row of the next pixel to arrive
    reg [5:0]      wx;           // column of the next pixel to arrive
    reg            loaded_r;
    reg            ld_pulse;
    reg            b_pend;       // write B waiting for the next cycle
    reg            b_last;       // ... and the image ends with it
    reg            b_bank;
    reg [8:0]      b_addr;
    reg [31:0]     b_data;
    reg [3:0]      b_mask;

    assign wr_ready  = ~b_pend & ~loaded_r;
    wire   acc       = wr_valid & wr_ready;

    function [3:0] mask_n;                 // n low byte-enables
        input [2:0] n;
        begin
            case (n)
                3'd0:    mask_n = 4'b0000;
                3'd1:    mask_n = 4'b0001;
                3'd2:    mask_n = 4'b0011;
                3'd3:    mask_n = 4'b0111;
                default: mask_n = 4'b1111;
            endcase
        end
    endfunction

    // split of the incoming word
    wire [2:0]  nb    = {2'b00, wr_be[0]} + {2'b00, wr_be[1]} + {2'b00, wr_be[2]} + {2'b00, wr_be[3]};
    wire [6:0]  room  = n_q - {1'b0, wx};                       // pixels left in row wy (>= 1)
    wire [2:0]  n1    = ({4'd0, nb} <= room) ? nb : room[2:0];  // pixels staying in row wy
    wire [2:0]  n2    = nb - n1;                                // pixels wrapping to row wy+1
    wire [1:0]  lane0 = wx[1:0];
    wire [3:0]  wa    = wx[5:2];
    wire [2:0]  space = 3'd4 - {1'b0, lane0};
    wire [2:0]  nA    = (n1 <= space) ? n1 : space;             // pixels in the first word
    wire [2:0]  nB    = n1 - nA;                                // pixels in the following word

    wire [31:0] dA = wr_data << {lane0, 3'b000};
    wire [3:0]  mA = mask_n(nA) << lane0;
    wire [31:0] dB = wr_data >> {nA, 3'b000};
    wire [3:0]  mB = mask_n(nB);
    wire [31:0] dC = wr_data >> {n1, 3'b000};
    wire [3:0]  mC = mask_n(n2);

    wire [5:0]  wyc = wy + 6'd1;
    wire [8:0]  aA  = {wy[5:1],  wa};
    wire [8:0]  aB  = {wy[5:1],  wa + 4'd1};
    wire [8:0]  aC  = {wyc[5:1], 4'd0};

    wire a_bk  = wy[0];
    wire c_en  = acc & (n2 != 3'd0);

    wire req0_a = acc  & ~a_bk;
    wire req0_c = c_en &  a_bk;
    wire req0_b = b_pend & ~b_bank;
    wire req1_a = acc  &  a_bk;
    wire req1_c = c_en & ~a_bk;
    wire req1_b = b_pend &  b_bank;

    wire        csb0_0 = ~(req0_a | req0_c | req0_b);
    wire [8:0]  ad0_0  = req0_b ? b_addr : (req0_a ? aA : aC);
    wire [31:0] di0_0  = req0_b ? b_data : (req0_a ? dA : dC);
    wire [3:0]  wm0_0  = req0_b ? b_mask : (req0_a ? mA : mC);

    wire        csb0_1 = ~(req1_a | req1_c | req1_b);
    wire [8:0]  ad0_1  = req1_b ? b_addr : (req1_a ? aA : aC);
    wire [31:0] di0_1  = req1_b ? b_data : (req1_a ? dA : dC);
    wire [3:0]  wm0_1  = req1_b ? b_mask : (req1_a ? mA : mC);

    wire [6:0]  xn = {1'b0, wx} + {4'd0, nb};                   // column after this word

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            wy       <= 6'd0;
            wx       <= 6'd0;
            loaded_r <= 1'b0;
            ld_pulse <= 1'b0;
            b_pend   <= 1'b0;
            b_last   <= 1'b0;
        end else begin
            ld_pulse <= 1'b0;
            if (job_start) begin
                wy       <= 6'd0;
                wx       <= 6'd0;
                loaded_r <= 1'b0;
                b_pend   <= 1'b0;
            end else begin
                if (b_pend) begin
                    b_pend <= 1'b0;
                    if (b_last) begin
                        loaded_r <= 1'b1;
                        ld_pulse <= 1'b1;
                    end
                end
                if (acc) begin
                    if (xn >= n_q) begin
                        wy <= wy + 6'd1;
                        wx <= xn[5:0] - n_q[5:0];
                    end else begin
                        wx <= xn[5:0];
                    end
                    if (nB != 3'd0) begin
                        b_pend <= 1'b1;
                        b_last <= wr_last;
                    end else if (wr_last) begin
                        loaded_r <= 1'b1;
                        ld_pulse <= 1'b1;
                    end
                end
            end
        end
    end

    // configuration and the held write B (data registers, no reset)
    always @(posedge clk) begin
        if (job_start) n_q <= cfg_n;
        if (acc && nB != 3'd0) begin
            b_bank <= a_bk;
            b_addr <= aB;
            b_data <= dB;
            b_mask <= mB;
        end
    end

    assign loaded     = loaded_r;
    assign load_done  = ld_pulse;
    assign rows_avail = loaded_r ? n_q : {`N_W{1'b0}};

    // ========================================================================
    // read path: per-bank arbitration of the 8 channels
    // ========================================================================
    wire [7:0] req_b0;
    wire [7:0] req_b1;
    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : g_req
            assign req_b0[i] = rq_valid[i] & ~rq_y[6*i];
            assign req_b1[i] = rq_valid[i] &  rq_y[6*i];
        end
    endgenerate

    function [3:0] pick;                   // {found, lowest requesting channel}
        input [7:0] r;
        integer k;
        reg     f;
        begin
            pick = 4'd0;
            f    = 1'b0;
            for (k = 0; k < 8; k = k + 1)
                if (r[k] && !f) begin
                    f    = 1'b1;
                    pick = {1'b1, k[2:0]};
                end
        end
    endfunction

    wire [3:0] g0  = pick(req_b0);
    wire [3:0] g1  = pick(req_b1);
    wire [2:0] ch0 = g0[2:0];
    wire [2:0] ch1 = g1[2:0];
    wire [5:0] y0  = rq_y[6*ch0 +: 6];
    wire [3:0] x0  = rq_wx[4*ch0 +: 4];
    wire [5:0] y1  = rq_y[6*ch1 +: 6];
    wire [3:0] x1  = rq_wx[4*ch1 +: 4];

    wire [31:0] dout1_0;
    wire [31:0] dout1_1;

    sky130_sram_2kbyte_1rw1r_32x512_8 u_bank0 (
        .clk0   (clk),
        .csb0   (csb0_0),
        .web0   (1'b0),
        .wmask0 (wm0_0),
        .addr0  (ad0_0),
        .din0   (di0_0),
        .dout0  (),
        .clk1   (clk),
        .csb1   (~g0[3]),
        .addr1  ({y0[5:1], x0}),
        .dout1  (dout1_0)
    );

    sky130_sram_2kbyte_1rw1r_32x512_8 u_bank1 (
        .clk0   (clk),
        .csb0   (csb0_1),
        .web0   (1'b0),
        .wmask0 (wm0_1),
        .addr0  (ad0_1),
        .din0   (di0_1),
        .dout0  (),
        .clk1   (clk),
        .csb1   (~g1[3]),
        .addr1  ({y1[5:1], x1}),
        .dout1  (dout1_1)
    );

    // grant registers: which channel owns each bank's read data one cycle later
    reg       gq_v0, gq_v1;
    reg [2:0] gq_c0, gq_c1;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            gq_v0 <= 1'b0;
            gq_v1 <= 1'b0;
        end else begin
            gq_v0 <= g0[3];
            gq_v1 <= g1[3];
        end
    end
    always @(posedge clk) begin
        gq_c0 <= ch0;
        gq_c1 <= ch1;
    end

    generate
        for (i = 0; i < 8; i = i + 1) begin : g_ch
            wire        sel0 = gq_v0 && (gq_c0 == i);
            wire        sel1 = gq_v1 && (gq_c1 == i);
            reg  [31:0] cap_r;
            reg         rv_r;

            assign rq_ready[i] = (g0[3] && (ch0 == i)) || (g1[3] && (ch1 == i));

            always @(posedge clk) begin
                if (sel0)      cap_r <= dout1_0;
                else if (sel1) cap_r <= dout1_1;
            end
            always @(`ACCEL_RST_SENS) begin
                if (!rst_n) rv_r <= 1'b0;
                else        rv_r <= sel0 | sel1;
            end

            assign rsp_data[32*i +: 32] = cap_r;
            assign rsp_valid[i]         = rv_r;
        end
    endgenerate

endmodule
