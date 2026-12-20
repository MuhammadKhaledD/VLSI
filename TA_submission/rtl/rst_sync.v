// ============================================================================
// rst_sync.v  --  async-assert, sync-deassert reset bridge (Verilog-2005)
//
// Raw rst_n feeds ONLY this flop and the top-level interface output flops
// (ready, done, in_ready, out_valid) that must clear asynchronously when
// rst_n = 0.  All internal control/datapath flops use sync_rst_n synchronously,
// eliminating the chip-wide async recovery tree and converting dfrtp -> dfxtp.
// ============================================================================
module rst_sync (
    input  wire clk,
    input  wire rst_n,
    output wire sync_rst_n
);
    (* keep *) reg q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) q <= 1'b0;
        else        q <= 1'b1;
    end

    assign sync_rst_n = q;
endmodule
