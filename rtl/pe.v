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
// Compute  (en && !drain_en): if w_valid && p_valid
//             acc_r <= w_clr ? w_in*p_in : acc_r + w_in*p_in
//          the first tap of a tile carries w_clr and so replaces the old sum
//          (no separate clear cycle).
// Drain    (en &&  drain_en): acc_r <= acc_n   (one row down per enabled cycle)
// en = 0 freezes every register of the PE.
//
// Reset (ACCEL_RST_SENS) clears valid/clr bits and the accumulator; the
// w_out / p_out data registers carry no reset.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module pe (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 en,            // global advance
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
    output reg  [`WGT_W-1:0]    w_out,
    output reg                  w_valid_out,
    output reg                  w_clr_out,
    // to South
    output reg  [`PIX_W-1:0]    p_out,
    output reg                  p_valid_out,
    output reg  [`ACC_W-1:0]    acc_r
);

    wire [`WGT_W+`PIX_W-1:0] prod = w_in * p_in;      // 16-bit unsigned product
    wire                     mac  = w_valid & p_valid;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            w_valid_out <= 1'b0;
            w_clr_out   <= 1'b0;
            p_valid_out <= 1'b0;
            acc_r       <= {`ACC_W{1'b0}};
        end else if (en) begin
            w_valid_out <= w_valid;
            w_clr_out   <= w_clr;
            p_valid_out <= p_valid;
            if (drain_en)
                acc_r <= acc_n;
            else if (mac)
                acc_r <= w_clr ? {8'd0, prod} : (acc_r + {8'd0, prod});
        end
    end

    // data pass-through registers: no reset
    always @(posedge clk) begin
        if (en) begin
            w_out <= w_in;
            p_out <= p_in;
        end
    end

endmodule
