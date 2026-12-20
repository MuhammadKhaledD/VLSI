// ============================================================================
// shared_mem.v  --  single unified 2 KB SRAM macro (img + kernel + out_buf)
//
// Macro: 1 x sky130_sram_2kbyte_1rw1r_32x512_8 (512 x 32-bit words, 1rw + 1r).
//   * Words   0..255 ({1'b0, y[3:0], wx[3:0]}):      16-row rolling image ring
//   * Words 256..319 ({3'b100, idx[5:0]}):           kernel weights (<= 256 B)
//   * Words 320..511 ({slot_p20[4:0], wx[3:0]}):     12-row output ring buffer
//
// Arbitration (all writes on Port 0; reads share Port 1 and idle Port 0):
//   * Port 0 (1rw): ob_wr > img_wr > k_wr > (spill k_rd) > img_rd0/img_rd1
//   * Port 1 (1r) : ob_rd > k_rd > img_rd0
//
// Clock gating:
//   * dlclkp_4 gates clk0 and clk1 independently when idle (0 post-ICG clkbufs
//     after CTS for clean zero-delay GLS).
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module shared_mem (
    input  wire        clk,
    input  wire        rst_n,
    // out_buf write -> Port 0 (priority 1, always granted)
    input  wire        ob_wr_req,
    input  wire [8:0]  ob_wr_addr,
    input  wire [31:0] ob_wr_data,
    input  wire [3:0]  ob_wr_wmask,
    // img_mem write -> Port 0 (priority 2)
    input  wire        img_wr_req,
    input  wire [7:0]  img_wr_addr,
    input  wire [31:0] img_wr_data,
    input  wire [3:0]  img_wr_wmask,
    output wire        img_wr_gnt,
    // kernel write -> Port 0 (priority 3)
    input  wire        k_wr_req,
    input  wire [5:0]  k_wr_addr,
    input  wire [31:0] k_wr_data,
    input  wire [3:0]  k_wr_wmask,
    output wire        k_wr_gnt,
    // out_buf read -> Port 1 (priority 1, always granted)
    input  wire        ob_rd_req,
    input  wire [8:0]  ob_rd_addr,
    output wire [31:0] ob_rd_data,
    // kernel read -> Port 1 (if !ob_rd), else Port 0 (if no write)
    input  wire        k_rd_req,
    input  wire [5:0]  k_rd_addr,
    output wire        k_rd_gnt,
    output wire [31:0] k_rd_data,
    // tile_feeder image read channel 0 & channel 1 (direct SRAM dout, 1-cyc latency)
    input  wire        img_rd0_req,
    input  wire [7:0]  img_rd0_addr,
    output wire        img_rd0_gnt,
    output wire [31:0] img_rd0_data,
    input  wire        img_rd1_req,
    input  wire [7:0]  img_rd1_addr,
    output wire        img_rd1_gnt,
    output wire [31:0] img_rd1_data
);

    // ---- Port 0 write arbitration ----
    wire p0_wr_ob  = ob_wr_req;
    wire p0_wr_img = ~ob_wr_req & img_wr_req;
    wire p0_wr_k   = ~ob_wr_req & ~img_wr_req & k_wr_req;
    wire p0_wr_any = ob_wr_req | img_wr_req | k_wr_req;

    // ---- Port 1 read arbitration (ob_rd > img_rd0 > img_rd1 > k_rd) ----
    wire p1_rd_ob = ob_rd_req;
    wire p1_rd_i0 = ~ob_rd_req & img_rd0_req;
    wire p1_rd_i1 = ~ob_rd_req & ~img_rd0_req & img_rd1_req;
    wire p1_rd_k  = ~ob_rd_req & ~img_rd0_req & ~img_rd1_req & k_rd_req;

    // ---- Port 0 read arbitration (when no write: k_rd > img_rd0 > img_rd1) ----
    // Prevents img_rd0/img_rd1 bursts from starving kern_mem's 1-word weight fetch.
    wire p0_rd_k  = ~p0_wr_any & ~p1_rd_k & k_rd_req;
    wire p0_rd_i0 = ~p0_wr_any & ~p0_rd_k & ~p1_rd_i0 & img_rd0_req;
    wire p0_rd_i1 = ~p0_wr_any & ~p0_rd_k & ~p0_rd_i0 & ~p1_rd_i1 & img_rd1_req;

    assign img_wr_gnt  = p0_wr_img;
    assign k_wr_gnt    = p0_wr_k;
    assign k_rd_gnt    = p1_rd_k | p0_rd_k;
    assign img_rd0_gnt = p1_rd_i0 | p0_rd_i0;
    assign img_rd1_gnt = p1_rd_i1 | p0_rd_i1;

    wire p0_act = p0_wr_any | p0_rd_k | p0_rd_i0 | p0_rd_i1;
    wire p1_act = p1_rd_ob | p1_rd_k | p1_rd_i0 | p1_rd_i1;

    wire        csb0_w   = ~p0_act;
    wire        web0_w   = ~p0_wr_any;
    wire [3:0]  wmask0_w = p0_wr_ob  ? ob_wr_wmask :
                           p0_wr_img ? img_wr_wmask : k_wr_wmask;
    wire [8:0]  addr0_w  = p0_wr_ob  ? ob_wr_addr :
                           p0_wr_img ? {1'b0, img_wr_addr} :
                           p0_wr_k   ? {3'b100, k_wr_addr} :
                           p0_rd_k   ? {3'b100, k_rd_addr} :
                           p0_rd_i0  ? {1'b0, img_rd0_addr} : {1'b0, img_rd1_addr};
    wire [31:0] din0_w   = p0_wr_ob  ? ob_wr_data :
                           p0_wr_img ? img_wr_data : k_wr_data;

    wire        csb1_w   = ~p1_act;
    wire [8:0]  addr1_w  = p1_rd_ob  ? ob_rd_addr :
                           p1_rd_k   ? {3'b100, k_rd_addr} :
                           p1_rd_i0  ? {1'b0, img_rd0_addr} : {1'b0, img_rd1_addr};

    wire clk0_g, clk1_g;
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_4 u_icg0 (
        .CLK(clk), .GATE(p0_act), .GCLK(clk0_g)
    );
    (* keep *) sky130_fd_sc_hd__dlclkp_4 u_icg1 (
        .CLK(clk), .GATE(p1_act), .GCLK(clk1_g)
    );
`else
    reg cg0_lat, cg1_lat;
    always @* if (!clk) cg0_lat = p0_act;
    always @* if (!clk) cg1_lat = p1_act;
    assign clk0_g = clk & cg0_lat;
    assign clk1_g = clk & cg1_lat;
`endif

    wire [31:0] dout0, dout1;

    sky130_sram_2kbyte_1rw1r_32x512_8 u_sram (
        .clk0   (clk0_g),
        .csb0   (csb0_w),
        .web0   (web0_w),
        .wmask0 (wmask0_w),
        .addr0  (addr0_w),
        .din0   (din0_w),
        .dout0  (dout0),
        .clk1   (clk1_g),
        .csb1   (csb1_w),
        .addr1  (addr1_w),
        .dout1  (dout1)
    );

    reg k_rd_p0_q, i0_rd_p0_q, i1_rd_p0_q;
    always @(posedge clk) begin
        k_rd_p0_q  <= p0_rd_k;
        i0_rd_p0_q <= p0_rd_i0;
        i1_rd_p0_q <= p0_rd_i1;
    end

    assign ob_rd_data   = dout1;
    assign k_rd_data    = k_rd_p0_q  ? dout0 : dout1;
    assign img_rd0_data = i0_rd_p0_q ? dout0 : dout1;
    assign img_rd1_data = i1_rd_p0_q ? dout0 : dout1;

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && !csb0_w && !web0_w && !csb1_w && (addr0_w == addr1_w))
            $display("ERROR t=%0t: shared_mem: same-addr write/read %0d", $time, addr0_w);
        if (rst_n && ob_wr_req && (ob_wr_addr < 9'd320))
            $display("ERROR t=%0t: shared_mem: out_buf write addr OOB %0d", $time, ob_wr_addr);
        if (rst_n && ob_rd_req && (ob_rd_addr < 9'd320))
            $display("ERROR t=%0t: shared_mem: out_buf read addr OOB %0d", $time, ob_rd_addr);
    end
`endif

endmodule
