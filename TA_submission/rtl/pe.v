// ============================================================================
// pe.v  --  1-stage fused Dadda-tree dual-lane output-stationary PE (Verilog-2005)
//
// Neighbour-to-neighbour flow, exactly one register per hop:
//   weights : North -> South (w_in/w_valid/w_clr/w_last/w_lane -> *_out)
//   pixels  : West -> East   (p0_in, p1_in -> p0_out, p1_out), two parallel lanes
//   results : North -> South via 24-bit shadow drain register (shd_n -> shd_r)
//
// Single-stage fused MAC (strictly 1 x 8x8 multiplier + 1 x 24-bit accumulator/PE):
//   * w_eff   = w_valid ? w_in : 8'd0        (X-safe on idle/reset bubbles)
//   * acc_eff = w_clr_eff ? 24'd0 : acc_r    (X-safe via and2b_2 on first job)
//   * Synthesis: 4-level Dadda 3:2 CSA tree (56 sky130_fd_sc_hd__fa_1 cells)
//     fuses all 64 partial products + acc_eff[23:0] directly into a 17-bit CPA
//     plus upper 7-bit carry increment (no prod_r stage -> -1,024 FFs across 8x8).
//   * Shadow drain (shd_clk) captures mac_w on the last-tap cycle (w_valid &&
//     w_last) and shifts finished sums South when shd_shift = 1.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module pe (
    input  wire                 clk,           // gated compute clock (comp_clk)
    input  wire                 shd_clk,       // gated shadow-drain clock
    input  wire                 rst_n,         // async reset for w_valid_out only
    input  wire                 shd_shift,     // shift shadow chain South
    // from North
    input  wire [`WGT_W-1:0]    w_in,
    input  wire                 w_valid,
    input  wire                 w_clr,
    input  wire                 w_last,
    input  wire                 w_lane,
    input  wire [`ACC_W-1:0]    shd_n,
    // from West
    input  wire [`PIX_W-1:0]    p0_in,
    input  wire [`PIX_W-1:0]    p1_in,
    // to South
    (* keep *) output reg [`WGT_W-1:0] w_out,
    (* keep *) output reg              w_valid_out,
    (* keep *) output reg              w_clr_out,
    (* keep *) output reg              w_last_out,
    (* keep *) output reg              w_lane_out,
    output reg  [`ACC_W-1:0]    shd_r,
    // to East
    output reg  [`PIX_W-1:0]    p0_out,
    output reg  [`PIX_W-1:0]    p1_out
);

    reg  [`ACC_W-1:0] acc_r;
    wire [`PIX_W-1:0] p_sel     = w_lane ? p1_in : p0_in;
    wire              w_clr_eff = w_valid & w_clr;
    wire [`ACC_W-1:0] mac_w;

`ifdef SYNTHESIS
    wire [7:0]  w_eff;
    wire [63:0] pp;
    wire [23:0] acc_eff;
    genvar gi, gj;
    generate
        for (gi = 0; gi < 8; gi = gi + 1) begin : g_w
            sky130_fd_sc_hd__and2_2 u_weff (.A(w_valid), .B(w_in[gi]), .X(w_eff[gi]));
            for (gj = 0; gj < 8; gj = gj + 1) begin : g_pp
                sky130_fd_sc_hd__and2_2 u_pp (.A(w_eff[gi]), .B(p_sel[gj]), .X(pp[gi*8 + gj]));
            end
        end
        for (gi = 0; gi < 24; gi = gi + 1) begin : g_ae
            sky130_fd_sc_hd__and2b_2 u_ae (.A_N(w_clr_eff), .B(acc_r[gi]), .X(acc_eff[gi]));
        end
    endgenerate

    // ---- 4-level Dadda 3:2 CSA reduction (56 sky130_fd_sc_hd__fa_1) --------

    wire cs_s_0, cs_c_0;
    wire cs_s_1, cs_c_1;
    wire cs_s_2, cs_c_2;
    wire cs_s_3, cs_c_3;
    wire cs_s_4, cs_c_4;
    wire cs_s_5, cs_c_5;
    wire cs_s_6, cs_c_6;
    wire cs_s_7, cs_c_7;
    wire cs_s_8, cs_c_8;
    wire cs_s_9, cs_c_9;
    wire cs_s_10, cs_c_10;
    wire cs_s_11, cs_c_11;
    wire cs_s_12, cs_c_12;
    wire cs_s_13, cs_c_13;
    wire cs_s_14, cs_c_14;
    wire cs_s_15, cs_c_15;
    wire cs_s_16, cs_c_16;
    wire cs_s_17, cs_c_17;
    wire cs_s_18, cs_c_18;
    wire cs_s_19, cs_c_19;
    wire cs_s_20, cs_c_20;
    wire cs_s_21, cs_c_21;
    wire cs_s_22, cs_c_22;
    wire cs_s_23, cs_c_23;
    wire cs_s_24, cs_c_24;
    wire cs_s_25, cs_c_25;
    wire cs_s_26, cs_c_26;
    wire cs_s_27, cs_c_27;
    wire cs_s_28, cs_c_28;
    wire cs_s_29, cs_c_29;
    wire cs_s_30, cs_c_30;
    wire cs_s_31, cs_c_31;
    wire cs_s_32, cs_c_32;
    wire cs_s_33, cs_c_33;
    wire cs_s_34, cs_c_34;
    wire cs_s_35, cs_c_35;
    wire cs_s_36, cs_c_36;
    wire cs_s_37, cs_c_37;
    wire cs_s_38, cs_c_38;
    wire cs_s_39, cs_c_39;
    wire cs_s_40, cs_c_40;
    wire cs_s_41, cs_c_41;
    wire cs_s_42, cs_c_42;
    wire cs_s_43, cs_c_43;
    wire cs_s_44, cs_c_44;
    wire cs_s_45, cs_c_45;
    wire cs_s_46, cs_c_46;
    wire cs_s_47, cs_c_47;
    wire cs_s_48, cs_c_48;
    wire cs_s_49, cs_c_49;
    wire cs_s_50, cs_c_50;
    wire cs_s_51, cs_c_51;
    wire cs_s_52, cs_c_52;
    wire cs_s_53, cs_c_53;
    wire cs_s_54, cs_c_54;
    wire cs_s_55, cs_c_55;
    sky130_fd_sc_hd__fa_1 u_fa_0 (.A(pp[5]), .B(pp[12]), .CIN(pp[19]), .SUM(cs_s_0), .COUT(cs_c_0));
    sky130_fd_sc_hd__fa_1 u_fa_1 (.A(pp[6]), .B(pp[13]), .CIN(pp[20]), .SUM(cs_s_1), .COUT(cs_c_1));
    sky130_fd_sc_hd__fa_1 u_fa_2 (.A(pp[27]), .B(pp[34]), .CIN(pp[41]), .SUM(cs_s_2), .COUT(cs_c_2));
    sky130_fd_sc_hd__fa_1 u_fa_3 (.A(pp[7]), .B(pp[14]), .CIN(pp[21]), .SUM(cs_s_3), .COUT(cs_c_3));
    sky130_fd_sc_hd__fa_1 u_fa_4 (.A(pp[28]), .B(pp[35]), .CIN(pp[42]), .SUM(cs_s_4), .COUT(cs_c_4));
    sky130_fd_sc_hd__fa_1 u_fa_5 (.A(pp[49]), .B(pp[56]), .CIN(acc_eff[7]), .SUM(cs_s_5), .COUT(cs_c_5));
    sky130_fd_sc_hd__fa_1 u_fa_6 (.A(pp[15]), .B(pp[22]), .CIN(pp[29]), .SUM(cs_s_6), .COUT(cs_c_6));
    sky130_fd_sc_hd__fa_1 u_fa_7 (.A(pp[36]), .B(pp[43]), .CIN(pp[50]), .SUM(cs_s_7), .COUT(cs_c_7));
    sky130_fd_sc_hd__fa_1 u_fa_8 (.A(pp[57]), .B(acc_eff[8]), .CIN(1'b0), .SUM(cs_s_8), .COUT(cs_c_8));
    sky130_fd_sc_hd__fa_1 u_fa_9 (.A(pp[23]), .B(pp[30]), .CIN(pp[37]), .SUM(cs_s_9), .COUT(cs_c_9));
    sky130_fd_sc_hd__fa_1 u_fa_10 (.A(pp[44]), .B(pp[51]), .CIN(pp[58]), .SUM(cs_s_10), .COUT(cs_c_10));
    sky130_fd_sc_hd__fa_1 u_fa_11 (.A(pp[31]), .B(pp[38]), .CIN(pp[45]), .SUM(cs_s_11), .COUT(cs_c_11));
    sky130_fd_sc_hd__fa_1 u_fa_12 (.A(pp[3]), .B(pp[10]), .CIN(pp[17]), .SUM(cs_s_12), .COUT(cs_c_12));
    sky130_fd_sc_hd__fa_1 u_fa_13 (.A(pp[4]), .B(pp[11]), .CIN(pp[18]), .SUM(cs_s_13), .COUT(cs_c_13));
    sky130_fd_sc_hd__fa_1 u_fa_14 (.A(pp[25]), .B(pp[32]), .CIN(acc_eff[4]), .SUM(cs_s_14), .COUT(cs_c_14));
    sky130_fd_sc_hd__fa_1 u_fa_15 (.A(cs_s_0), .B(pp[26]), .CIN(pp[33]), .SUM(cs_s_15), .COUT(cs_c_15));
    sky130_fd_sc_hd__fa_1 u_fa_16 (.A(pp[40]), .B(acc_eff[5]), .CIN(1'b0), .SUM(cs_s_16), .COUT(cs_c_16));
    sky130_fd_sc_hd__fa_1 u_fa_17 (.A(cs_c_0), .B(cs_s_1), .CIN(cs_s_2), .SUM(cs_s_17), .COUT(cs_c_17));
    sky130_fd_sc_hd__fa_1 u_fa_18 (.A(pp[48]), .B(acc_eff[6]), .CIN(1'b0), .SUM(cs_s_18), .COUT(cs_c_18));
    sky130_fd_sc_hd__fa_1 u_fa_19 (.A(cs_c_1), .B(cs_c_2), .CIN(cs_s_3), .SUM(cs_s_19), .COUT(cs_c_19));
    sky130_fd_sc_hd__fa_1 u_fa_20 (.A(cs_s_4), .B(cs_s_5), .CIN(1'b0), .SUM(cs_s_20), .COUT(cs_c_20));
    sky130_fd_sc_hd__fa_1 u_fa_21 (.A(cs_c_3), .B(cs_c_4), .CIN(cs_c_5), .SUM(cs_s_21), .COUT(cs_c_21));
    sky130_fd_sc_hd__fa_1 u_fa_22 (.A(cs_s_6), .B(cs_s_7), .CIN(cs_s_8), .SUM(cs_s_22), .COUT(cs_c_22));
    sky130_fd_sc_hd__fa_1 u_fa_23 (.A(cs_c_6), .B(cs_c_7), .CIN(cs_c_8), .SUM(cs_s_23), .COUT(cs_c_23));
    sky130_fd_sc_hd__fa_1 u_fa_24 (.A(cs_s_9), .B(cs_s_10), .CIN(acc_eff[9]), .SUM(cs_s_24), .COUT(cs_c_24));
    sky130_fd_sc_hd__fa_1 u_fa_25 (.A(cs_c_9), .B(cs_c_10), .CIN(cs_s_11), .SUM(cs_s_25), .COUT(cs_c_25));
    sky130_fd_sc_hd__fa_1 u_fa_26 (.A(pp[52]), .B(pp[59]), .CIN(acc_eff[10]), .SUM(cs_s_26), .COUT(cs_c_26));
    sky130_fd_sc_hd__fa_1 u_fa_27 (.A(cs_c_11), .B(pp[39]), .CIN(pp[46]), .SUM(cs_s_27), .COUT(cs_c_27));
    sky130_fd_sc_hd__fa_1 u_fa_28 (.A(pp[53]), .B(pp[60]), .CIN(acc_eff[11]), .SUM(cs_s_28), .COUT(cs_c_28));
    sky130_fd_sc_hd__fa_1 u_fa_29 (.A(pp[47]), .B(pp[54]), .CIN(pp[61]), .SUM(cs_s_29), .COUT(cs_c_29));
    sky130_fd_sc_hd__fa_1 u_fa_30 (.A(pp[2]), .B(pp[9]), .CIN(pp[16]), .SUM(cs_s_30), .COUT(cs_c_30));
    sky130_fd_sc_hd__fa_1 u_fa_31 (.A(cs_s_12), .B(pp[24]), .CIN(acc_eff[3]), .SUM(cs_s_31), .COUT(cs_c_31));
    sky130_fd_sc_hd__fa_1 u_fa_32 (.A(cs_c_12), .B(cs_s_13), .CIN(cs_s_14), .SUM(cs_s_32), .COUT(cs_c_32));
    sky130_fd_sc_hd__fa_1 u_fa_33 (.A(cs_c_13), .B(cs_c_14), .CIN(cs_s_15), .SUM(cs_s_33), .COUT(cs_c_33));
    sky130_fd_sc_hd__fa_1 u_fa_34 (.A(cs_c_15), .B(cs_c_16), .CIN(cs_s_17), .SUM(cs_s_34), .COUT(cs_c_34));
    sky130_fd_sc_hd__fa_1 u_fa_35 (.A(cs_c_17), .B(cs_c_18), .CIN(cs_s_19), .SUM(cs_s_35), .COUT(cs_c_35));
    sky130_fd_sc_hd__fa_1 u_fa_36 (.A(cs_c_19), .B(cs_c_20), .CIN(cs_s_21), .SUM(cs_s_36), .COUT(cs_c_36));
    sky130_fd_sc_hd__fa_1 u_fa_37 (.A(cs_c_21), .B(cs_c_22), .CIN(cs_s_23), .SUM(cs_s_37), .COUT(cs_c_37));
    sky130_fd_sc_hd__fa_1 u_fa_38 (.A(cs_c_23), .B(cs_c_24), .CIN(cs_s_25), .SUM(cs_s_38), .COUT(cs_c_38));
    sky130_fd_sc_hd__fa_1 u_fa_39 (.A(cs_c_25), .B(cs_c_26), .CIN(cs_s_27), .SUM(cs_s_39), .COUT(cs_c_39));
    sky130_fd_sc_hd__fa_1 u_fa_40 (.A(cs_c_27), .B(cs_c_28), .CIN(cs_s_29), .SUM(cs_s_40), .COUT(cs_c_40));
    sky130_fd_sc_hd__fa_1 u_fa_41 (.A(cs_c_29), .B(pp[55]), .CIN(pp[62]), .SUM(cs_s_41), .COUT(cs_c_41));
    sky130_fd_sc_hd__fa_1 u_fa_42 (.A(pp[1]), .B(pp[8]), .CIN(acc_eff[1]), .SUM(cs_s_42), .COUT(cs_c_42));
    sky130_fd_sc_hd__fa_1 u_fa_43 (.A(cs_s_30), .B(acc_eff[2]), .CIN(1'b0), .SUM(cs_s_43), .COUT(cs_c_43));
    sky130_fd_sc_hd__fa_1 u_fa_44 (.A(cs_c_30), .B(cs_s_31), .CIN(1'b0), .SUM(cs_s_44), .COUT(cs_c_44));
    sky130_fd_sc_hd__fa_1 u_fa_45 (.A(cs_c_31), .B(cs_s_32), .CIN(1'b0), .SUM(cs_s_45), .COUT(cs_c_45));
    sky130_fd_sc_hd__fa_1 u_fa_46 (.A(cs_c_32), .B(cs_s_33), .CIN(cs_s_16), .SUM(cs_s_46), .COUT(cs_c_46));
    sky130_fd_sc_hd__fa_1 u_fa_47 (.A(cs_c_33), .B(cs_s_34), .CIN(cs_s_18), .SUM(cs_s_47), .COUT(cs_c_47));
    sky130_fd_sc_hd__fa_1 u_fa_48 (.A(cs_c_34), .B(cs_s_35), .CIN(cs_s_20), .SUM(cs_s_48), .COUT(cs_c_48));
    sky130_fd_sc_hd__fa_1 u_fa_49 (.A(cs_c_35), .B(cs_s_36), .CIN(cs_s_22), .SUM(cs_s_49), .COUT(cs_c_49));
    sky130_fd_sc_hd__fa_1 u_fa_50 (.A(cs_c_36), .B(cs_s_37), .CIN(cs_s_24), .SUM(cs_s_50), .COUT(cs_c_50));
    sky130_fd_sc_hd__fa_1 u_fa_51 (.A(cs_c_37), .B(cs_s_38), .CIN(cs_s_26), .SUM(cs_s_51), .COUT(cs_c_51));
    sky130_fd_sc_hd__fa_1 u_fa_52 (.A(cs_c_38), .B(cs_s_39), .CIN(cs_s_28), .SUM(cs_s_52), .COUT(cs_c_52));
    sky130_fd_sc_hd__fa_1 u_fa_53 (.A(cs_c_39), .B(cs_s_40), .CIN(acc_eff[12]), .SUM(cs_s_53), .COUT(cs_c_53));
    sky130_fd_sc_hd__fa_1 u_fa_54 (.A(cs_c_40), .B(cs_s_41), .CIN(acc_eff[13]), .SUM(cs_s_54), .COUT(cs_c_54));
    sky130_fd_sc_hd__fa_1 u_fa_55 (.A(cs_c_41), .B(pp[63]), .CIN(acc_eff[14]), .SUM(cs_s_55), .COUT(cs_c_55));
    wire [16:0] s_r0  = {acc_eff[16], cs_c_55, cs_c_54, cs_c_53, cs_c_52, cs_c_51, cs_c_50, cs_c_49, cs_c_48, cs_c_47, cs_c_46, cs_c_45, cs_c_44, cs_c_43, cs_c_42, cs_s_42, pp[0]};
    wire [16:0] s_r1  = {1'b0, acc_eff[15], cs_s_55, cs_s_54, cs_s_53, cs_s_52, cs_s_51, cs_s_50, cs_s_49, cs_s_48, cs_s_47, cs_s_46, cs_s_45, cs_s_44, cs_s_43, 1'b0, acc_eff[0]};
    wire [17:0] sum16 = {1'b0, s_r0} + {1'b0, s_r1};
    assign mac_w = {acc_eff[23:17] + {6'd0, sum16[17]}, sum16[16:0]};
`else
    wire [`WGT_W+`PIX_W-1:0] prod_w = w_valid ? (w_in * p_sel) : {(`WGT_W+`PIX_W){1'b0}};
    assign mac_w = w_clr_eff ? {8'd0, prod_w} : (acc_r + {8'd0, prod_w});
    initial acc_r = {`ACC_W{1'bx}};
`endif

    // Valid bit uses async rst_n so comp_clk gates purely on en (no ~srst_n term).
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) w_valid_out <= 1'b0;
        else        w_valid_out <= w_valid;
    end

    // Compute & hop registers (no reset; w_eff=0 on !w_valid and w_clr_eff masks acc_r)
    always @(posedge clk) begin
        w_clr_out  <= w_clr_eff;
        w_last_out <= w_last;
        w_lane_out <= w_lane;
        w_out      <= w_in;
        p0_out     <= p0_in;
        p1_out     <= p1_in;
        acc_r      <= mac_w;
    end

    // Shadow drain register: captures finished tile sum on last-tap cycle
    // (only when compute advances), else shifts South on shd_shift.
    always @(posedge shd_clk) begin
        if (shd_shift)              shd_r <= shd_n;
        else if (w_valid && w_last) shd_r <= mac_w;
    end

endmodule
