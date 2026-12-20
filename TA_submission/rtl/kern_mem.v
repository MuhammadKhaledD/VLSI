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
// One port only: writes and reads both use macro port 0 (1rw); port 1 is
// unused and its clock is tied low.  The two never overlap: the feeder reads
// weights only after `loaded` (ctrl_job starts no tile before kern_loaded), and
// the next job's kernel is written only after that job is accepted, which is
// after the current job's done.  A port whose clock does not toggle draws no
// clock-pin power (the .lib charges that energy on every edge, selected or not).
//
// Write (from in_unpack): auto-incrementing word address, 0 on job_start.
//   wr_ready is always 1.
//   `loaded` goes high the cycle after the last word (wr_last) was accepted.
// Read (for tile_feeder), macro port 0 with web0 = 1:
//   rd_req / rd_idx are sampled at edge E0; rd_valid is high in the cycle after
//   E0 and rd_wgt = selected byte of the macro output, valid before edge E1
//   (the consumer samples rd_valid / rd_wgt at E1).  One read per cycle.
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

    // shared port 0: a write (load) or a read (feed), never both in one cycle
    wire [7:0]         p0_addr = wr_en ? waddr : {2'b00, rd_idx[7:2]};
    wire [`WORD_W-1:0] dout0;

    // SRAM port clock gates.  The macro's .lib charges internal energy on every edge of a
    // port's clock pin, selected or not, so each port's clock runs only in cycles in which
    // the port is accessed (enable = !csb).  The address/data timing is unchanged: the
    // gated edge is the clk edge of the access cycle.
    wire gclk0;
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg0 (.CLK(clk), .GATE(wr_en | rd_req), .GCLK(gclk0));
`else
    reg u_cg0_lat;                      // latch-based gate: enable captured while clk is low
    always @* if (!clk) u_cg0_lat = wr_en | rd_req;
    assign gclk0 = clk & u_cg0_lat;
`endif

    sky130_sram_1kbyte_1rw1r_32x256_8 u_sram (
        .clk0   (gclk0),
        .csb0   (~(wr_en | rd_req)),
        .web0   (~wr_en),
        .wmask0 (wr_be),
        .addr0  (p0_addr),
        .din0   (wr_data),
        .dout0  (dout0),
        .clk1   (1'b0),              // port 1 unused: clock tied low
        .csb1   (1'b1),
        .addr1  (8'd0),
        .dout1  ()
    );

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && wr_en && rd_req)
            $display("ERROR t=%0t: kern_mem: read and write in the same cycle", $time);
    end
`endif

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
    assign rd_wgt   = (sel_q == 2'd0) ? dout0[7:0]   :
                      (sel_q == 2'd1) ? dout0[15:8]  :
                      (sel_q == 2'd2) ? dout0[23:16] : dout0[31:24];
    assign loaded   = loaded_r;

endmodule
