// ============================================================================
// rescale.v  --  4-lane, 5-stage pipelined output rescaling (Verilog-2005)
//
//   out = min( round_half_up( acc * M / 2^s ), 255 )
//   s == 0 : acc * M
//   s  > 0 : ((acc * M) + (1 << (s-1))) >> s        (33-bit intermediate)
//
// 5-stage pipeline (< 4.5 ns target under AREA 0 + SYNTH_MUL_BOOTH):
//   stage 1 : plo <= a[11:0]*M (20b), phi <= a[23:12]*M (20b), s1 <= cfg_s
//   stage 2 : prod_r <= {plo[19:12]+phi, plo[11:0]} (32b), rc2 <= round const
//   stage 3 : sum_r <= prod_r + rc2 (33b)
//   stage 4 : shf_w = sum_r >> s3; shf_r <= {|shf_w[32:8], shf_w[7:0]} (9b)
//   stage 5 : pix_r <= shf_r[8] ? 255 : shf_r[7:0] (8b)
//
// Output valid (v5) uses async rst_n for standalone TB compatibility; internal
// stages use sync srst_n (or rst_n when tested standalone).
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module rescale #(
    parameter HALF_LANE = 0
) (
    input  wire                       clk,
    input  wire                       rst_n,
    input  wire                       srst_n,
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

    localparam PL = HALF_LANE ? (`LANES / 2) : `LANES;

    reg v1, v2, v3, v4, v5;
    reg half_in;
    reg half_out;
    wire r5 = ~v5 | (HALF_LANE ? (~half_out | out_ready) : out_ready);
    wire r4 = ~v4 | r5;
    wire r3 = ~v3 | r4;
    wire r2 = ~v2 | r3;
    wire r1 = ~v1 | r2;

    // Input serializer for HALF_LANE=1 (2-lane datapath halves area & FF count)
    wire pipe_in_v = in_valid;
    wire take_in   = pipe_in_v & r1;

    assign in_ready  = HALF_LANE ? (r1 & half_in) : r1;
    assign out_valid = HALF_LANE ? (v5 & half_out) : v5;

    always @(posedge clk) begin
        if (!srst_n) begin
            half_in  <= 1'b0;
            half_out <= 1'b0;
            v1 <= 1'b0;
            v2 <= 1'b0;
            v3 <= 1'b0;
            v4 <= 1'b0;
        end else begin
            if (HALF_LANE && take_in) half_in <= ~half_in;
            if (r1) v1 <= pipe_in_v;
            if (r2) v2 <= v1;
            if (r3) v3 <= v2;
            if (r4) v4 <= v3;
            if (HALF_LANE && v5) begin
                if (!half_out) half_out <= 1'b1;
                else if (out_ready) half_out <= 1'b0;
            end
        end
    end

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) v5 <= 1'b0;
        else if (r5) v5 <= v4;
    end

    // Clock gate for datapath registers (~6.25% active duty cycle on K=16)
    wire res_act = pipe_in_v | v1 | v2 | v3 | v4 | (HALF_LANE ? (v5 & ~half_out) : 1'b0);
    wire res_clk;
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_4 u_res_icg (
        .CLK(clk), .GATE(res_act), .GCLK(res_clk)
    );
`else
    reg cg_res_lat;
    always @* if (!clk) cg_res_lat = res_act;
    assign res_clk = clk & cg_res_lat;
`endif

    // Shift amount & rounding constant (shared across lanes)
    reg [`S_W-1:0] s1, s2, s3;
    reg [30:0]     rc2;

    always @(posedge res_clk) begin
        if (r1 && pipe_in_v) s1 <= cfg_s;
        if (r2 && v1) begin
            s2  <= s1;
            rc2 <= (s1 == 5'd0) ? 31'd0 : (31'd1 << (s1 - 5'd1));
        end
        if (r3 && v2) s3 <= s2;
    end

    wire [PL*`PIX_W-1:0] lane_pix;
    genvar i;
    generate
        for (i = 0; i < PL; i = i + 1) begin : g_lane
            wire [`ACC_W-1:0]  a;
            if (HALF_LANE) begin : g_asel
                assign a = half_in ? acc_in[(i + PL)*`ACC_W +: `ACC_W]
                                   : acc_in[i*`ACC_W +: `ACC_W];
            end else begin : g_afull
                assign a = acc_in[i*`ACC_W +: `ACC_W];
            end
            reg  [19:0]        plo, phi;
            reg  [`PROD_W-1:0] prod_r;
            reg  [`SUM_W-1:0]  sum_r;
            reg  [8:0]         shf_r;
            reg  [`PIX_W-1:0]  pix_r;

            wire [19:0]        hi_sum = {12'd0, plo[19:12]} + phi;
            wire [`SUM_W-1:0]  shf_w  = sum_r >> s3;

            always @(posedge res_clk) begin
                if (r1 && pipe_in_v) begin
                    plo <= a[11:0]  * cfg_m;
                    phi <= a[23:12] * cfg_m;
                end
                if (r2 && v1) prod_r <= {hi_sum, plo[11:0]};
                if (r3 && v2) sum_r  <= {1'b0, prod_r} + {2'b00, rc2};
                if (r4 && v3) shf_r  <= {(|shf_w[`SUM_W-1:`PIX_W]), shf_w[`PIX_W-1:0]};
                if (r5 && v4) pix_r  <= shf_r[8] ? {`PIX_W{1'b1}} : shf_r[7:0];
            end

            assign lane_pix[i*`PIX_W +: `PIX_W] = pix_r;
        end
    endgenerate

    generate
        if (HALF_LANE) begin : g_half
            reg [15:0] lo_pix_r;
            always @(posedge res_clk) begin
                if (v5 && !half_out) lo_pix_r <= lane_pix;
            end
            assign pix_out = {lane_pix, lo_pix_r};
        end else begin : g_full
            assign pix_out = lane_pix;
        end
    endgenerate

endmodule
