// ============================================================================
// img_mem.v  --  image memory wrapper, S1 baseline (Verilog-2005)
//
// Storage: 2 x sky130_sram_2kbyte_1rw1r_32x512_8 (512 x 32 b each, 4 KB total).
//   Word w = x[5:2] of row y lives in bank y[0]^w[0] at address {y, w[3:1]}, so
//   consecutive words of a row alternate between the banks and a row occupies
//   up to 16 words (N <= 64):
//        pixel (y, x)  ->  bank y[0]^x[2],  word {y, x[5:3]},  byte x[1:0]
//   Rows are word aligned in the macros.  The tail bytes of a row's last word
//   (N mod 4 != 0) are never written and read as X: consumers must ignore
//   columns x >= N.
//
// Write side (in_unpack img_wr_*): the incoming stream is CONTINUOUS row-major,
//   4 pixels per word, with no per-row padding, so for N mod 4 != 0 a word can
//   straddle row y / y+1 and can cross a word boundary inside a row.  Each
//   accepted word (nb = popcount(wr_be) valid pixels, first pixel at (wy,wx)) is
//   split into up to three byte-masked writes:
//     A : pixels in the first destination word of row wy      (bank wy[0]^wa[0])
//     B : rest of row wy, next word                           (the other bank)
//     C : pixels that wrapped into row wy+1, word 0           (bank ~wy[0])
//   A and B are always written in the accept cycle (different banks, port 0).  C
//   is written in the same cycle when its bank is free, else one cycle later from
//   a small holding register; wr_ready is low during that cycle.  Only the last
//   word of the image is partial (wr_be = 4'b0001 for odd N).
//   `loaded` rises (and load_done pulses) once the last word has been written.
//
// Read side (tile_feeder): 8 read channels, one per array column.  Channel i
//   requests the 32-bit word (rq_y, rq_wx) = pixels x = 4*wx .. 4*wx+3 of row y.
//   rq_valid[i] must be held (with rq_y/rq_wx stable) until rq_ready[i]; the grant
//   is given in the same cycle (edge E0).  Each bank has one dedicated read port
//   (port 1) and shares port 0 for reads once `loaded` = 1 (R3: two reads per
//   bank per cycle after load, one during load).  Per bank/port, urgent requests
//   win before speculative ones, lowest channel first; channels asking for
//   different banks are served in parallel.  The word is captured at E1 into the
//   channel's 32-bit capture register rsp_data[32*i+:32] and rsp_valid[i] is
//   high for one cycle after E1 (consumer samples at E2).
//   The capture is skipped when rsp_take[i] = 0 (the consumer still needs the old
//   word); the consumer then simply requests again.  rq_urgent[i] = 1 marks a
//   demand read; urgent requests win the bank before non-urgent ones.
//   The capture registers (8 x 32 b) are the only data flip-flops outside the
//   macros; they let the feeder stream 4 pixels per fetched word.
//   Do not read a row before it is complete (S5: only read rows < rows_avail).
//
// S5 progressive availability: rows_avail tracks how many complete rows
//   (0..N) are already written in the macros; tile_feeder only starts a band
//   once all rows it can read are below rows_avail, so reads and writes never
//   touch the same row.  row_release is reserved for future ring buffering.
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
    input  wire [7:0]           rq_urgent,       // demand read: wins the bank over speculative ones
    input  wire [7:0]           rsp_take,        // capture enable of the channel's capture register
    input  wire [7:0]           rsp_take2,       // capture enable of the second (shadow lane) register
    output wire [7:0]           rq_ready,
    output wire [7:0]           rsp_valid,
    output wire [8*`WORD_W-1:0] rsp_data,
    output wire [8*`WORD_W-1:0] rsp_data2,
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
    reg [`N_W-1:0] rows_avail_r;
    reg            loaded_r;
    reg            ld_pulse;
    reg            c_pend;       // write C waiting for the next cycle (bank conflict)
    reg            c_last;       // ... and the image ends with it
    reg            c_bank;
    reg [8:0]      c_addr;
    reg [31:0]     c_data;
    reg [3:0]      c_mask;

    assign wr_ready  = ~c_pend & ~loaded_r;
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

    // Word (y, w) lives in bank y[0]^w[0], macro address {y, w[3:1]}.  Consecutive
    // words of a row therefore alternate banks, so A and B (adjacent words of row
    // wy) are always written in the same cycle.  C (word 0 of row wy+1, bank
    // ~wy[0]) shares a bank with A (wa odd) or with B (nB != 0) and is then held
    // one cycle.
    wire [5:0]  wyc = wy + 6'd1;
    wire [3:0]  wb  = wa + 4'd1;
    wire [8:0]  aA  = {wy,  wa[3:1]};
    wire [8:0]  aB  = {wy,  wb[3:1]};
    wire [8:0]  aC  = {wyc, 3'b000};

    wire a_bk   = wy[0] ^ wa[0];                   // bank of word A (B is in ~a_bk)
    wire b_en   = acc & (nB != 3'd0);
    wire c_en   = acc & (n2 != 3'd0);
    wire c_bk   = ~wy[0];                          // bank of word C
    wire c_conf = c_en & (wa[0] | (nB != 3'd0));   // C collides with A or B
    wire c_im   = c_en & ~c_conf;                  // C written in the accept cycle

    wire req0_a = acc   & ~a_bk;
    wire req0_b = b_en  &  a_bk;
    wire req0_c = c_im  & ~c_bk;
    wire req0_h = c_pend & ~c_bank;
    wire req1_a = acc   &  a_bk;
    wire req1_b = b_en  & ~a_bk;
    wire req1_c = c_im  &  c_bk;
    wire req1_h = c_pend &  c_bank;

    wire        csb0_0 = ~(req0_a | req0_b | req0_c | req0_h);
    wire [8:0]  ad0_0  = req0_h ? c_addr : (req0_a ? aA : (req0_b ? aB : aC));
    wire [31:0] di0_0  = req0_h ? c_data : (req0_a ? dA : (req0_b ? dB : dC));
    wire [3:0]  wm0_0  = req0_h ? c_mask : (req0_a ? mA : (req0_b ? mB : mC));

    wire        csb0_1 = ~(req1_a | req1_b | req1_c | req1_h);
    wire [8:0]  ad0_1  = req1_h ? c_addr : (req1_a ? aA : (req1_b ? aB : aC));
    wire [31:0] di0_1  = req1_h ? c_data : (req1_a ? dA : (req1_b ? dB : dC));
    wire [3:0]  wm0_1  = req1_h ? c_mask : (req1_a ? mA : (req1_b ? mB : mC));

`ifndef SYNTHESIS
    // at most one write per bank port and cycle
    always @(posedge clk) begin
        if (rst_n) begin
            if ((req0_a + req0_b + req0_c + req0_h) > 1 ||
                (req1_a + req1_b + req1_c + req1_h) > 1)
                $display("ERROR t=%0t: img_mem: two writes to one bank port", $time);
        end
    end
`endif

    wire [6:0]  xn = {1'b0, wx} + {4'd0, nb};                   // column after this word

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            wy           <= 6'd0;
            wx           <= 6'd0;
            rows_avail_r <= {`N_W{1'b0}};
            loaded_r     <= 1'b0;
            ld_pulse <= 1'b0;
            c_pend   <= 1'b0;
            c_last   <= 1'b0;
        end else begin
            ld_pulse <= 1'b0;
            if (job_start) begin
                wy           <= 6'd0;
                wx           <= 6'd0;
                rows_avail_r <= {`N_W{1'b0}};
                loaded_r     <= 1'b0;
                c_pend   <= 1'b0;
            end else begin
                if (c_pend) begin
                    c_pend <= 1'b0;
                    if (c_last) begin
                        loaded_r <= 1'b1;
                        ld_pulse <= 1'b1;
                    end
                end
                if (acc) begin
                    if (xn >= n_q) begin
                        wy           <= wy + 6'd1;
                        wx           <= xn[5:0] - n_q[5:0];
                        rows_avail_r <= rows_avail_r + {{(`N_W-1){1'b0}}, 1'b1};
                    end else begin
                        wx <= xn[5:0];
                    end
                    if (c_conf) begin
                        c_pend <= 1'b1;
                        c_last <= wr_last;
                    end else if (wr_last) begin
                        loaded_r <= 1'b1;
                        ld_pulse <= 1'b1;
                    end
                end
            end
        end
    end

    // configuration and the held write C (data registers, no reset)
    always @(posedge clk) begin
        if (job_start) n_q <= cfg_n;
        if (acc && c_conf) begin
            c_bank <= c_bk;
            c_addr <= aC;
            c_data <= dC;
            c_mask <= mC;
        end
    end

    assign loaded     = loaded_r;
    assign load_done  = ld_pulse;
    assign rows_avail = rows_avail_r;

    // ========================================================================
    // read path: per-bank arbitration of the 8 channels
    // ========================================================================
    wire [7:0] req_b0;
    wire [7:0] req_b1;
    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : g_req
            assign req_b0[i] = rq_valid[i] & ~(rq_y[6*i] ^ rq_wx[4*i]);
            assign req_b1[i] = rq_valid[i] &  (rq_y[6*i] ^ rq_wx[4*i]);
        end
    endgenerate

    // Per bank, urgent (demand) requests win before speculative ones, and inside
    // each class the lowest channel wins.  Port 1 reads the first winner.  Once the
    // image is loaded (loaded_r = 1: no write is accepted or pending, so port 0 is
    // free until the next job_start), port 0 reads the second winner: the best of
    // the bank's other requests by the same rule.
    // For timing, both winners are computed in parallel and kept one-hot, and the
    // read addresses are AND-OR selects over them (no index decode on the path):
    //   U = urgent requests, N = the others; a, a2 = lowest and second-lowest bit
    //   of U; b, b2 = the same for N.  The first winner is a if U != 0, else b; the
    //   second is a2 if U has two or more bits, b if it has exactly one, else b2.
    // A channel requests one word, so it lives in one bank and gets at most one
    // grant per cycle.
    function [7:0] low1;                   // lowest set bit of r, one-hot (0 if none)
        input [7:0] r;
        integer k;
        reg     seen;
        begin
            low1 = 8'd0;
            seen = 1'b0;
            for (k = 0; k < 8; k = k + 1) begin
                low1[k] = r[k] & ~seen;
                seen    = seen | r[k];
            end
        end
    endfunction

    function [7:0] win1;                   // first winner, one-hot (0 if none)
        input [7:0] req;
        input [7:0] urg;
        begin
            win1 = (|(req & urg)) ? low1(req & urg) : low1(req);   // U = 0: req = N
        end
    endfunction

    function [7:0] win2;                   // second winner, one-hot (0 if none)
        input [7:0] req;
        input [7:0] urg;
        reg   [7:0] u, n, a, a2, b, b2;
        begin
            u    = req & urg;
            n    = req & ~urg;
            a    = low1(u);
            a2   = low1(u & ~a);
            b    = low1(n);
            b2   = low1(n & ~b);
            win2 = (|a2) ? a2 : ((|u) ? b : b2);
        end
    endfunction

    function [2:0] enc8;                   // index of the set bit of a one-hot vector
        input [7:0] v;
        enc8 = {v[4] | v[5] | v[6] | v[7], v[2] | v[3] | v[6] | v[7], v[1] | v[3] | v[5] | v[7]};
    endfunction

    function [8:0] raddr;                  // read address {y, wx[3:1]} of a one-hot channel
        input [7:0]     v;
        input [8*6-1:0] ys;
        input [8*4-1:0] wxs;
        integer k;
        begin
            raddr = 9'd0;
            for (k = 0; k < 8; k = k + 1)
                raddr = raddr | ({9{v[k]}} & {ys[6*k +: 6], wxs[4*k+1 +: 3]});
        end
    endfunction

    wire [7:0] f_b0  = win1(req_b0, rq_urgent);          // port 1 winner, one-hot
    wire [7:0] f_b1  = win1(req_b1, rq_urgent);
    wire [7:0] s_b0  = win2(req_b0, rq_urgent);          // port 0 winner, one-hot
    wire [7:0] s_b1  = win2(req_b1, rq_urgent);
    wire       g0    = |f_b0;                            // bank 0, port 1 reads
    wire       g1    = |f_b1;
    wire       p0r0  = loaded_r & (|s_b0);               // bank 0, port 0 reads
    wire       p0r1  = loaded_r & (|s_b1);
    wire [2:0] ch0   = enc8(f_b0);                       // for the grant registers
    wire [2:0] ch1   = enc8(f_b1);
    wire [2:0] dh0   = enc8(s_b0);
    wire [2:0] dh1   = enc8(s_b1);
    wire [8:0] ra1_0 = raddr(f_b0, rq_y, rq_wx);
    wire [8:0] ra1_1 = raddr(f_b1, rq_y, rq_wx);
    wire [8:0] ra0_0 = raddr(s_b0, rq_y, rq_wx);
    wire [8:0] ra0_1 = raddr(s_b1, rq_y, rq_wx);

    // port 0: writes while loading, reads after (web0 = 1: read)
    wire       pcsb0_0 = loaded_r ? ~p0r0 : csb0_0;
    wire       pcsb0_1 = loaded_r ? ~p0r1 : csb0_1;
    wire [8:0] pad0_0  = loaded_r ? ra0_0 : ad0_0;
    wire [8:0] pad0_1  = loaded_r ? ra0_1 : ad0_1;

    wire [31:0] dout1_0;
    wire [31:0] dout1_1;
    wire [31:0] dout0_0;
    wire [31:0] dout0_1;

    // SRAM port clock gates.  The macro's .lib charges internal energy on every edge of a
    // port's clock pin, selected or not, so each port's clock runs only in cycles in which
    // the port is accessed (enable = !csb).  The address/data timing is unchanged: the
    // gated edge is the clk edge of the access cycle.
    wire gclk0_0, gclk1_0, gclk0_1, gclk1_1;   // port 0 / port 1 of bank 0 / bank 1
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg0_0 (.CLK(clk), .GATE(~pcsb0_0), .GCLK(gclk0_0));
`else
    reg u_cg0_0_lat;                      // latch-based gate: enable captured while clk is low
    always @* if (!clk) u_cg0_0_lat = ~pcsb0_0;
    assign gclk0_0 = clk & u_cg0_0_lat;
`endif
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg1_0 (.CLK(clk), .GATE(g0), .GCLK(gclk1_0));
`else
    reg u_cg1_0_lat;                      // latch-based gate: enable captured while clk is low
    always @* if (!clk) u_cg1_0_lat = g0;
    assign gclk1_0 = clk & u_cg1_0_lat;
`endif
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg0_1 (.CLK(clk), .GATE(~pcsb0_1), .GCLK(gclk0_1));
`else
    reg u_cg0_1_lat;                      // latch-based gate: enable captured while clk is low
    always @* if (!clk) u_cg0_1_lat = ~pcsb0_1;
    assign gclk0_1 = clk & u_cg0_1_lat;
`endif
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg1_1 (.CLK(clk), .GATE(g1), .GCLK(gclk1_1));
`else
    reg u_cg1_1_lat;                      // latch-based gate: enable captured while clk is low
    always @* if (!clk) u_cg1_1_lat = g1;
    assign gclk1_1 = clk & u_cg1_1_lat;
`endif

    sky130_sram_2kbyte_1rw1r_32x512_8 u_bank0 (
        .clk0   (gclk0_0),
        .csb0   (pcsb0_0),
        .web0   (loaded_r),
        .wmask0 (wm0_0),
        .addr0  (pad0_0),
        .din0   (di0_0),
        .dout0  (dout0_0),
        .clk1   (gclk1_0),
        .csb1   (~g0),
        .addr1  (ra1_0),
        .dout1  (dout1_0)
    );

    sky130_sram_2kbyte_1rw1r_32x512_8 u_bank1 (
        .clk0   (gclk0_1),
        .csb0   (pcsb0_1),
        .web0   (loaded_r),
        .wmask0 (wm0_1),
        .addr0  (pad0_1),
        .din0   (di0_1),
        .dout0  (dout0_1),
        .clk1   (gclk1_1),
        .csb1   (~g1),
        .addr1  (ra1_1),
        .dout1  (dout1_1)
    );

    // grant registers: which channel owns each port's read data one cycle later
    // fsm_encoding none: these 3-bit registers are only compared with channel numbers;
    // without the attribute Yosys' FSM extraction takes them for state registers and
    // crashes (consteval.h assertion) in the LibreLane 3.0.14 synthesis step.
    reg       gq_v0, gq_v1, hq_v0, hq_v1;
    (* fsm_encoding = "none" *) reg [2:0] gq_c0;
    (* fsm_encoding = "none" *) reg [2:0] gq_c1;
    (* fsm_encoding = "none" *) reg [2:0] hq_c0;
    (* fsm_encoding = "none" *) reg [2:0] hq_c1;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            gq_v0 <= 1'b0;
            gq_v1 <= 1'b0;
            hq_v0 <= 1'b0;
            hq_v1 <= 1'b0;
        end else begin
            gq_v0 <= g0;
            gq_v1 <= g1;
            hq_v0 <= p0r0;
            hq_v1 <= p0r1;
        end
    end
    always @(posedge clk) begin
        gq_c0 <= ch0;
        gq_c1 <= ch1;
        hq_c0 <= dh0;
        hq_c1 <= dh1;
    end

`ifndef SYNTHESIS
    // once loaded, port 0 only reads: no write may be requested then (it would be
    // dropped); a channel never gets two grants
    always @(posedge clk) begin
        if (rst_n) begin
            if (loaded_r && (!csb0_0 || !csb0_1))
                $display("ERROR t=%0t: img_mem: write requested while loaded (port 0 reads)", $time);
            if ((p0r0 && (f_b0 & s_b0) != 8'd0) || (p0r1 && (f_b1 & s_b1) != 8'd0))
                $display("ERROR t=%0t: img_mem: one channel granted twice in a bank", $time);
        end
    end
`endif

    generate
        for (i = 0; i < 8; i = i + 1) begin : g_ch
            wire        sel0 = gq_v0 && (gq_c0 == i);
            wire        sel1 = gq_v1 && (gq_c1 == i);
            wire        sel2 = hq_v0 && (hq_c0 == i);
            wire        sel3 = hq_v1 && (hq_c1 == i);
            reg  [31:0] cap_r;
            reg  [31:0] cap2_r;          // second capture register: the feeder's shadow lane
            reg         rv_r;

            assign rq_ready[i] = f_b0[i] | f_b1[i] | (loaded_r & (s_b0[i] | s_b1[i]));

            // at most one of sel0..sel3 is set (one grant per channel and cycle):
            // an AND-OR select instead of a priority chain
            wire [31:0] rdw  = ({32{sel0}} & dout1_0) | ({32{sel1}} & dout1_1) |
                               ({32{sel2}} & dout0_0) | ({32{sel3}} & dout0_1);
            wire        cen  = (sel0 | sel1 | sel2 | sel3) & rsp_take[i];
            wire        cen2 = (sel0 | sel1 | sel2 | sel3) & rsp_take2[i];

            // the two 32-bit capture registers load only when a word arrives for their
            // lane: each has its own latch-based clock gate instead of a load-enable mux
            wire gck, gck2;
`ifdef SYNTHESIS
            (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cgc  (.CLK(clk), .GATE(cen),  .GCLK(gck));
            (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cgc2 (.CLK(clk), .GATE(cen2), .GCLK(gck2));
`else
            reg cen_lat, cen2_lat;               // enables captured while clk is low
            always @* if (!clk) cen_lat  = cen;
            always @* if (!clk) cen2_lat = cen2;
            assign gck  = clk & cen_lat;
            assign gck2 = clk & cen2_lat;
`endif
            always @(posedge gck)  cap_r  <= rdw;
            always @(posedge gck2) cap2_r <= rdw;
            always @(`ACCEL_RST_SENS) begin
                if (!rst_n) rv_r <= 1'b0;
                else        rv_r <= (sel0 | sel1 | sel2 | sel3) & rsp_take[i];
            end

            assign rsp_data[32*i +: 32] = cap_r;
            assign rsp_data2[32*i +: 32] = cap2_r;
            assign rsp_valid[i]         = rv_r;
        end
    endgenerate

endmodule
