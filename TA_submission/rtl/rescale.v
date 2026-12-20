// ============================================================================
// rescale.v  --  4-lane, 3-stage pipelined output rescaling (Verilog-2005)
//
//   out = min( round_half_up( acc * M / 2^s ), 255 )
//   s == 0 : acc * M
//   s  > 0 : ((acc * M) + (1 << (s-1))) >> s        (33-bit intermediate)
//
// Beat format: 4 accumulators (24 b each, lane 0 in [23:0]) in, 4 pixels
// (8 b each, lane 0 in [7:0]) out.  One cfg_m / cfg_s per beat: they are
// sampled together with the beat (s travels down the pipeline with its data),
// so the configuration may change from one beat to the next.
//
// Pipeline (8 ns target, one block per stage):
//   stage 1 : prod = acc * M                        (24x8 multiplier, 32 b)
//   stage 2 : sum  = prod + rounding constant       (33 b adder)
//   stage 3 : pix  = saturate( sum >> s )           (barrel shift + compare)
// Latency: 3 cycles when out_ready stays 1.
//
// Handshake: valid/ready on both sides.  Stage-wise bubble collapsing:
//   r3 = ~v3 | out_ready ;  r2 = ~v2 | r3 ;  r1 = ~v1 | r2 ;  in_ready = r1
// Only valid bits are reset; data registers carry no reset.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module rescale (
    input  wire                       clk,
    input  wire                       rst_n,
    // input beat
    input  wire [`LANES*`ACC_W-1:0]   acc_in,      // 4 x 24 b
    input  wire [`M_W-1:0]            cfg_m,       // 1..255
    input  wire [`S_W-1:0]            cfg_s,       // 0..31
    input  wire                       in_valid,
    output wire                       in_ready,
    // output beat
    output wire [`LANES*`PIX_W-1:0]   pix_out,     // 4 x 8 b
    output wire                       out_valid,
    input  wire                       out_ready
);

    // ---- control: valid bits and per-stage load enables ---------------------
    reg v1, v2, v3;
    wire r3 = ~v3 | out_ready;
    wire r2 = ~v2 | r3;
    wire r1 = ~v1 | r2;

    assign in_ready  = r1;
    assign out_valid = v3;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            v1 <= 1'b0;
            v2 <= 1'b0;
            v3 <= 1'b0;
        end else begin
            if (r1) v1 <= in_valid;
            if (r2) v2 <= v1;
            if (r3) v3 <= v2;
        end
    end

    // ---- data-register clocks ---------------------------------------------------
    // A stage's data registers (shift, products, sums, pixels) matter only while its
    // valid bit is set, so they load only when a valid beat moves into the stage
    // (e1..e3), through a latch-based clock gate per stage instead of loading on every
    // ready cycle.  The valid bits above keep their reset and their r1..r3 enables.
    wire e1 = r1 & in_valid;
    wire e2 = r2 & v1;
    wire e3 = r3 & v2;
    wire gck1, gck2, gck3;
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg1 (.CLK(clk), .GATE(e1), .GCLK(gck1));
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg2 (.CLK(clk), .GATE(e2), .GCLK(gck2));
    (* keep *) sky130_fd_sc_hd__dlclkp_1 u_cg3 (.CLK(clk), .GATE(e3), .GCLK(gck3));
`else
    reg e1_lat, e2_lat, e3_lat;          // enables captured while clk is low
    always @* if (!clk) e1_lat = e1;
    always @* if (!clk) e2_lat = e2;
    always @* if (!clk) e3_lat = e3;
    assign gck1 = clk & e1_lat;
    assign gck2 = clk & e2_lat;
    assign gck3 = clk & e3_lat;
`endif

    // ---- shift amount travels with the data ---------------------------------
    reg [`S_W-1:0] s1;      // shift of the beat held in stage 1
    reg [`S_W-1:0] s2;      // shift of the beat held in stage 2

    always @(posedge gck1) s1 <= cfg_s;
    always @(posedge gck2) s2 <= s1;

    // rounding constant for the beat in stage 1 (same for all lanes)
    wire [`SUM_W-1:0] rc = (s1 == {`S_W{1'b0}})
                         ? {`SUM_W{1'b0}}
                         : ({{(`SUM_W-1){1'b0}}, 1'b1} << (s1 - {{(`S_W-1){1'b0}}, 1'b1}));

    // ---- lanes ----------------------------------------------------------------
    genvar i;
    generate
        for (i = 0; i < `LANES; i = i + 1) begin : g_lane
            reg  [`PROD_W-1:0] prod_r;
            reg  [`SUM_W-1:0]  sum_r;
            reg  [`PIX_W-1:0]  pix_r;

            wire [`ACC_W-1:0]  a   = acc_in[i*`ACC_W +: `ACC_W];
            wire [`SUM_W-1:0]  shf = sum_r >> s2;
            wire               ovf = |shf[`SUM_W-1:`PIX_W];     // result > 255

            always @(posedge gck1) prod_r <= a * cfg_m;
            always @(posedge gck2) sum_r  <= {1'b0, prod_r} + rc;
            always @(posedge gck3) pix_r  <= ovf ? {`PIX_W{1'b1}} : shf[`PIX_W-1:0];

            assign pix_out[i*`PIX_W +: `PIX_W] = pix_r;
        end
    endgenerate

endmodule
