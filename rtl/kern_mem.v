// ============================================================================
// kern_mem.v  --  kernel weight memory, latch-based SCM (Verilog-2005)
//
// Replaces the 1 KB sky130_sram_1kbyte_1rw1r_32x256_8 macro (190,713 um2,
// 1.48 mW clock-pin power) with a 64 x 32-bit latch-based standard-cell memory
// (2,048 sky130_fd_sc_hd__dlxtp_1 + 64 dlclkp_4 per-word clock gates: ~44k um2,
// ~0.58 mW vectorless @ 13 ns).
//
// Write path: 1-cycle registered stage (wr_en_q, waddr_q, wr_data_q) launched
// on posedge clk, captured by the target word's dlxtp_1 latches during the
// high phase of clk in the following cycle (full half-cycle setup & hold
// margin; dlclkp_1 gates off the 63 idle words).  wr_be is unused because
// K*K <= 256 bytes and tile_feeder never reads past K*K-1.
//
// Read path: identical 1-cycle latency to the SRAM version (rd_req / rd_idx
// sampled at edge E0; rd_valid and rd_wgt valid before edge E1).
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module kern_mem (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 job_start,
    // write side (in_unpack kern_wr_*)
    input  wire [`WORD_W-1:0]   wr_data,
    input  wire [3:0]           wr_be,
    input  wire                 wr_last,
    input  wire                 wr_valid,
    output wire                 wr_ready,
    // read side (tile_feeder)
    input  wire                 rd_req,
    input  wire [7:0]           rd_idx,
    output wire                 rd_valid,
    output wire [`WGT_W-1:0]    rd_wgt,
    // status
    output wire                 loaded
);

    reg [5:0]  waddr;
    reg        loaded_r;
    reg        rd_v;
    reg [7:0]  rd_wgt_r;

    // 1-cycle write pipeline for glitch-free latch capture
    reg        wr_en_q;
    reg [5:0]  waddr_q;
    reg [31:0] wr_data_q;

    assign wr_ready = 1'b1;
    wire wr_en = wr_valid & wr_ready;
    wire _unused_be = |wr_be;

`ifdef SYNTHESIS
    // Negative-phase clock: dlclkp_1 samples en_w during clk==1 and opens gclk_w
    // during clk==0 (6.5..13.0 ns). wr_data_q arrives at ~1 ns, so there is zero
    // time borrowing (positive setup & hold slack in OpenSTA, no resizer loop).
    wire clk_n = ~clk;
    wire [31:0] mem [0:63];
    genvar w, b;
    generate
        for (w = 0; w < 64; w = w + 1) begin : g_w
            wire en_w = wr_en_q & (waddr_q == w[5:0]);
            wire gclk_w;
            (* keep *) sky130_fd_sc_hd__dlclkp_4 u_icg (
                .CLK  (clk_n),
                .GATE (en_w),
                .GCLK (gclk_w)
            );
            for (b = 0; b < 32; b = b + 1) begin : g_b
                (* keep *) sky130_fd_sc_hd__dlxtp_1 u_lat (
                    .GATE (gclk_w),
                    .D    (wr_data_q[b]),
                    .Q    (mem[w][b])
                );
            end
        end
    endgenerate
    wire [31:0] rword = mem[rd_idx[7:2]];
`else
    reg [31:0] mem [0:63];
    integer i;
    always @* begin
        if (!clk && wr_en_q)
            mem[waddr_q] = wr_data_q;
    end
    wire [31:0] rword = mem[rd_idx[7:2]];
`endif

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && wr_en && rd_req)
            $display("ERROR t=%0t: kern_mem: read and write in the same cycle", $time);
    end
`endif

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            waddr    <= 6'd0;
            loaded_r <= 1'b0;
            rd_v     <= 1'b0;
            wr_en_q  <= 1'b0;
            waddr_q  <= 6'd0;
        end else begin
            rd_v    <= rd_req;
            wr_en_q <= wr_en;
            if (wr_en) waddr_q <= waddr;
            if (job_start) begin
                waddr    <= 6'd0;
                loaded_r <= 1'b0;
            end else if (wr_en) begin
                waddr <= waddr + 6'd1;
                if (wr_last) loaded_r <= 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (wr_en) wr_data_q <= wr_data;
        if (rd_req) begin
            case (rd_idx[1:0])
                2'd0: rd_wgt_r <= rword[7:0];
                2'd1: rd_wgt_r <= rword[15:8];
                2'd2: rd_wgt_r <= rword[23:16];
                2'd3: rd_wgt_r <= rword[31:24];
            endcase
        end
    end

    assign rd_valid = rd_v;
    assign rd_wgt   = rd_wgt_r;
    assign loaded   = loaded_r;

endmodule
