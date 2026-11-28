// ============================================================================
// mon_x.v  --  passive X monitor, compiled next to tb_conv_accel as a second
// top module:  iverilog ... -s tb_conv_accel -s mon_x ... tb/compute/mon_x.v
// Counts accepted drain beats and rescale output beats, and how many had an X.
// ============================================================================
`timescale 1ns/1ps

module mon_x;
    integer drain_n, drain_x, pix_n, pix_x;

    initial begin
        drain_n = 0; drain_x = 0; pix_n = 0; pix_x = 0;
    end

    always @(posedge tb_conv_accel.dut.u_sys_array.clk) begin
        if (tb_conv_accel.dut.u_sys_array.drain_valid === 1'b1 &&
            tb_conv_accel.dut.u_sys_array.drain_ready === 1'b1) begin
            drain_n = drain_n + 1;
            if (^tb_conv_accel.dut.u_sys_array.drain_acc === 1'bx) drain_x = drain_x + 1;
        end
        if (tb_conv_accel.dut.u_rescale.out_valid === 1'b1 &&
            tb_conv_accel.dut.u_rescale.out_ready === 1'b1) begin
            pix_n = pix_n + 1;
            if (^tb_conv_accel.dut.u_rescale.pix_out === 1'bx) pix_x = pix_x + 1;
        end
    end

    // the testbench ends the run with $finish: report from the running counts
    always @(drain_n or pix_n)
        if (drain_x != 0 || pix_x != 0)
            $display("MON_X ERROR: X at %0t", $time);

    always @(posedge tb_conv_accel.dut.u_sys_array.drain_done)
        $display("MON_X drain_beats=%0d x=%0d  pix_beats=%0d x=%0d",
                 drain_n, drain_x, pix_n, pix_x);
endmodule
