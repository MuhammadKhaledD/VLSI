// ============================================================================
// pe.v  --  output-stationary processing element (Verilog-2005)
//
// Neighbour-to-neighbour data flow, exactly one register per hop:
//   weights : West -> East   (w_in/w_valid/w_clr  ->  w_out/w_valid_out/w_clr_out)
//   pixels  : North -> South (p_in/p_valid        ->  p_out/p_valid_out)
//   shadow  : North -> South (s_in -> s_out): a second pixel chain that holds the
//             next kernel row's first window while the current row computes
//   swap    : West -> East with the weights (w_sw -> w_sw_out): on the last tap of a
//             kernel row the pixel register takes the shadow value (p_out <= s_out),
//             so the next row starts without refilling the window (fast schedule,
//             tile_feeder.v)
//   results : West -> East during the drain (acc_w -> acc_r; acc_r is also the
//             output that the eastern neighbour sees as its acc_w)
// No broadcast, no delay FIFOs: the only state is the two pass-through
// registers, the valid/clear bits and the 24-bit accumulator.
//
// Every clock edge of the (gated) row clock does one of:
//   shift  (shift = 1): acc_r <= acc_w   (drain: one column east per shift)
//   MAC    (w_valid && p_valid):
//             acc_r <= w_clr ? w_in*p_in : acc_r + w_in*p_in
//          the first tap of a tile carries w_clr and so replaces the old sum
//          (no separate clear cycle).
//   hold   otherwise.
// shift and a MAC never meet in one PE: the drain frees column c (its value has
// moved on to column c+1) before the next tile's first tap reaches column c
// (sys_array.v, "Overlap"); sys_array checks this in simulation.
// There is no enable input: sys_array gates the row clock, so a stalled PE gets
// no clock edge and every register holds.
//
// Reset (ACCEL_RST_SENS) clears only the valid/clr bits.  The data registers
// (w_out, p_out, acc_r) carry no reset: acc_r is unknown until the first tap of
// a tile (w_clr) overwrites it, and it is only read by the drain that follows.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module pe (
    input  wire                 clk,           // gated row clock: edges only when the PE advances
    input  wire                 rst_n,
    input  wire                 shift,         // 1: take the western neighbour's sum (drain)
    // from West
    input  wire [`WGT_W-1:0]    w_in,
    input  wire                 w_valid,
    input  wire                 w_clr,
    input  wire                 w_sw,          // load the pixel register from the shadow
    input  wire [`ACC_W-1:0]    acc_w,         // west neighbour's acc_r
    // from North
    input  wire [`PIX_W-1:0]    p_in,
    input  wire                 p_valid,
    input  wire [`PIX_W-1:0]    s_in,
    input  wire                 s_en,          // shift the shadow chain this step
    // to East
    // (* keep *): all 8 rows see the same weight stream, so the 512 w_out flops have
    // identical D inputs across rows.  They are distinct registers (the neighbour-only
    // weight pipeline of the handout); keep stops synthesis from merging them into one.
    (* keep *) output reg  [`WGT_W-1:0]    w_out,
    (* keep *) output reg                  w_valid_out,
    (* keep *) output reg                  w_clr_out,
    (* keep *) output reg                  w_sw_out,
    output reg  [`ACC_W-1:0]    acc_r,
    // to South
    output reg  [`PIX_W-1:0]    p_out,
    (* keep *) output reg                  p_valid_out,
    output reg  [`PIX_W-1:0]    s_out
);

    wire [`WGT_W+`PIX_W-1:0] prod = w_in * p_in;      // 16-bit unsigned product
    wire                     mac  = w_valid & p_valid;

    // First tap of a tile (w_clr) replaces the old sum:  acc_mac = w_clr ? prod : acc_r + prod.
    // The clear is applied AFTER the adder, so the late, high-fanout w_clr no longer enters
    // the 24-bit carry chain (it only drives the final select).  In synthesis the select is
    // an explicit library cell on every bit, because left to the optimiser it folds into
    // logic that still reads acc_r and never resolves the unreset X in gate-level
    // simulation.  mux2 (S = w_clr) passes A1 = product whatever A0 (the X sum) is; for
    // the upper 8 bits A1 would be a constant 0, so an AND with ~w_clr is used instead
    // (same result, no tie cell).  An instantiated cell cannot be looked through.
    wire [`ACC_W-1:0] prod_ext = {8'd0, prod};
    wire [`ACC_W-1:0] sum      = acc_r + prod_ext;
    wire [`ACC_W-1:0] acc_mac;
`ifdef SYNTHESIS
    genvar b;
    generate
        for (b = 0; b < 16; b = b + 1) begin : g_mux
            (* keep *) sky130_fd_sc_hd__mux2_1 u_clr (
                .S(w_clr), .A0(sum[b]), .A1(prod_ext[b]), .X(acc_mac[b])
            );
        end
        for (b = 16; b < `ACC_W; b = b + 1) begin : g_and
            (* keep *) sky130_fd_sc_hd__and2b_1 u_clr (
                .A_N(w_clr), .B(sum[b]), .X(acc_mac[b])
            );
        end
    endgenerate
`else
    assign acc_mac = w_clr ? prod_ext : sum;

    // simulation only: make the unknown power-up value explicit
    initial acc_r = {`ACC_W{1'bx}};
`endif

    // control: valid / clear bits, reset
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            w_valid_out <= 1'b0;
            w_clr_out   <= 1'b0;
            w_sw_out    <= 1'b0;
            p_valid_out <= 1'b0;
        end else begin
            w_valid_out <= w_valid;
            w_clr_out   <= w_clr;
            w_sw_out    <= w_sw;
            p_valid_out <= p_valid;
        end
    end

    // datapath: pass-through registers and accumulator, no reset
    always @(posedge clk) begin
        w_out <= w_in;
        if (s_en) s_out <= s_in;
        p_out <= w_sw ? s_out : p_in;
        if (shift)
            acc_r <= acc_w;
        else if (mac)
            acc_r <= acc_mac;
    end

endmodule
