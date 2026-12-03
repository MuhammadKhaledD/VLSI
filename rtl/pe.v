// ============================================================================
// pe.v  --  output-stationary processing element (Verilog-2005)
//
// Neighbour-to-neighbour data flow, exactly one register per hop:
//   weights : West -> East   (w_in/w_valid/w_clr  ->  w_out/w_valid_out/w_clr_out)
//   pixels  : North -> South (p_in/p_valid        ->  p_out/p_valid_out)
//   results : North -> South during drain (acc_n -> acc_r, acc_r is also the
//             output that the southern neighbour sees as its acc_n)
// No broadcast, no delay FIFOs: the only state is the two pass-through
// registers, the valid/clear bits and the 24-bit accumulator.
//
// Compute  (!drain_en): if w_valid && p_valid
//             acc_r <= w_clr ? w_in*p_in : acc_r + w_in*p_in
//          the first tap of a tile carries w_clr and so replaces the old sum
//          (no separate clear cycle).
// Drain    ( drain_en): acc_r <= acc_n   (one row down per clock edge)
// There is no enable input: sys_array gates the row clock with the advance
// enable, so a stalled PE gets no clock edge and every register holds.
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
    input  wire                 drain_en,      // 1: shift accumulators south
    // from West
    input  wire [`WGT_W-1:0]    w_in,
    input  wire                 w_valid,
    input  wire                 w_clr,
    // from North
    input  wire [`PIX_W-1:0]    p_in,
    input  wire                 p_valid,
    input  wire [`ACC_W-1:0]    acc_n,         // north neighbour's acc_r
    // to East
    // (* keep *): all 8 rows see the same weight stream, so the 512 w_out flops have
    // identical D inputs across rows.  They are distinct registers (the neighbour-only
    // weight pipeline of the handout); keep stops synthesis from merging them into one.
    (* keep *) output reg  [`WGT_W-1:0]    w_out,
    (* keep *) output reg                  w_valid_out,
    (* keep *) output reg                  w_clr_out,
    // to South
    output reg  [`PIX_W-1:0]    p_out,
    (* keep *) output reg                  p_valid_out,
    output reg  [`ACC_W-1:0]    acc_r
);

    wire [`WGT_W+`PIX_W-1:0] prod = w_in * p_in;      // 16-bit unsigned product
    wire                     mac  = w_valid & p_valid;

    // Adder operand: the old sum, forced to 0 by w_clr.  In synthesis this is
    // an explicit library AND gate (X = ~A_N & B) on every bit.  Left to the
    // optimiser, the clear gets folded into XOR-like logic that still reads
    // acc_r; that is correct for 0/1 but never resolves the unreset X in
    // gate-level simulation.  An instantiated cell cannot be looked through.
    wire [`ACC_W-1:0] acc_base;
`ifdef SYNTHESIS
    genvar b;
    generate
        for (b = 0; b < `ACC_W; b = b + 1) begin : g_base
            (* keep *) sky130_fd_sc_hd__and2b_1 u_clr (
                .A_N(w_clr), .B(acc_r[b]), .X(acc_base[b])
            );
        end
    endgenerate
`else
    assign acc_base = w_clr ? {`ACC_W{1'b0}} : acc_r;

    // simulation only: make the unknown power-up value explicit
    initial acc_r = {`ACC_W{1'bx}};
`endif

    // control: valid / clear bits, reset
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            w_valid_out <= 1'b0;
            w_clr_out   <= 1'b0;
            p_valid_out <= 1'b0;
        end else begin
            w_valid_out <= w_valid;
            w_clr_out   <= w_clr;
            p_valid_out <= p_valid;
        end
    end

    // datapath: pass-through registers and accumulator, no reset
    always @(posedge clk) begin
        w_out <= w_in;
        p_out <= p_in;
        if (drain_en)
            acc_r <= acc_n;
        else if (mac)
            acc_r <= acc_base + {8'd0, prod};
    end

endmodule
