// ============================================================================
// kern_mem.v  --  kernel weight memory wrapper (Verilog-2005)
//
// One sky130_sram_1kbyte_1rw1r_32x256_8 macro (256 x 32 b).  The kernel is
// stored exactly as it arrives from in_unpack: K*K weights, row-major, packed
// 4 per word (weight w in word w/4, byte w%4), so weight index
//     idx = kr*K + kc      (0 .. K*K-1 <= 255)
// is simply {word = idx[7:2], byte = idx[1:0]}.  K*K <= 256 gives <= 64 words.
// The packed stream needs no re-alignment: only the last word may be partial
// (wr_be = 4'b0001 for odd K), and the byte mask is passed on as wmask.
//
// Write (from in_unpack): auto-incrementing word address, 0 on job_start.
//   wr_ready is always 1; port 0 of the macro is write-only here.
//   `loaded` goes high the cycle after the last word (wr_last) was accepted.
// Read (for tile_feeder), macro port 1:
//   rd_req / rd_idx are sampled at edge E0; rd_valid is high in the cycle after
//   E0 and rd_wgt = selected byte of the macro output, valid before edge E1
//   (the consumer samples rd_valid / rd_wgt at E1).  One read per cycle.
//   Do not read a weight in the same cycle in which its word is written.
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

    reg [7:0] waddr;
    reg       loaded_r;
    reg       rd_v;
    reg [1:0] sel_q;

    assign wr_ready = 1'b1;
    wire wr_en = wr_valid & wr_ready;

    wire [`WORD_W-1:0] dout1;

    sky130_sram_1kbyte_1rw1r_32x256_8 u_sram (
        .clk0   (clk),
        .csb0   (~wr_en),
        .web0   (1'b0),
        .wmask0 (wr_be),
        .addr0  (waddr),
        .din0   (wr_data),
        .dout0  (),
        .clk1   (clk),
        .csb1   (~rd_req),
        .addr1  ({2'b00, rd_idx[7:2]}),
        .dout1  (dout1)
    );

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            waddr    <= 8'd0;
            loaded_r <= 1'b0;
            rd_v     <= 1'b0;
        end else begin
            rd_v <= rd_req;
            if (job_start) begin
                waddr    <= 8'd0;
                loaded_r <= 1'b0;
            end else if (wr_en) begin
                waddr <= waddr + 8'd1;
                if (wr_last) loaded_r <= 1'b1;
            end
        end
    end

    always @(posedge clk) sel_q <= rd_idx[1:0];

    assign rd_valid = rd_v;
    assign rd_wgt   = (sel_q == 2'd0) ? dout1[7:0]   :
                      (sel_q == 2'd1) ? dout1[15:8]  :
                      (sel_q == 2'd2) ? dout1[23:16] : dout1[31:24];
    assign loaded   = loaded_r;

endmodule
