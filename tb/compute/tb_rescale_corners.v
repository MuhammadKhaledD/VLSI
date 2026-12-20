// ============================================================================
// tb_rescale_corners.v  --  rounding and saturation corners (Verilog-2005)
// Streams beats with cfg_m / cfg_s changing every beat and random back-pressure.
// Accumulators are chosen around the round-half-up and saturation boundaries.
// ============================================================================
`include "accel_defs.vh"
`timescale 1ns/1ps

module tb_rescale_corners;
    localparam NMAX = 4096;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg                       rst_n;
    reg  [`LANES*`ACC_W-1:0]  acc_in;
    reg  [`M_W-1:0]           cfg_m;
    reg  [`S_W-1:0]           cfg_s;
    reg                       in_valid, out_ready;
    wire                      in_ready, out_valid;
    wire [`LANES*`PIX_W-1:0]  pix_out;

    rescale dut (
        .clk(clk), .rst_n(rst_n), .srst_n(rst_n),
        .acc_in(acc_in), .cfg_m(cfg_m), .cfg_s(cfg_s),
        .in_valid(in_valid), .in_ready(in_ready),
        .pix_out(pix_out), .out_valid(out_valid), .out_ready(out_ready)
    );

    reg [`LANES*`PIX_W-1:0] exp_q [0:NMAX-1];
    integer sent, got, errors, seed, n_up, n_down, n_sat, n_255;

    function integer rnd;
        input integer n;
        begin
            rnd = {$random(seed)} % n;
        end
    endfunction

    // reference model, also counts which corner each value hits
    task ref_pix;
        input  [`ACC_W-1:0] acc;
        input  integer      m;
        input  integer      s;
        output [`PIX_W-1:0] pix;
        reg [63:0] v, frac;
        begin
            v = acc;
            v = v * m;
            if (s > 0) begin
                frac = v & ((64'd1 << s) - 1);
                if (frac == (64'd1 << (s - 1))) n_up = n_up + 1;
                if (frac == (64'd1 << (s - 1)) - 1) n_down = n_down + 1;
                v = (v + (64'd1 << (s - 1))) >> s;
            end
            if (v > 255) n_sat = n_sat + 1;
            if (v == 255) n_255 = n_255 + 1;
            pix = (v > 255) ? 8'd255 : v[7:0];
        end
    endtask

    // acc such that acc*m is at or next to (q + 1/2) * 2^s, or a fixed corner
    function [`ACC_W-1:0] pick_acc;
        input integer m;
        input integer s;
        reg [63:0] v;
        integer q;
        begin
            case (rnd(5))
                0: q = 254;
                1: q = 255;
                2: q = 256;
                default: q = rnd(256);
            endcase
            v = q;
            v = (v << s) + ((s > 0) ? (64'd1 << (s - 1)) : 64'd0);
            v = v / m + rnd(3);
            if (v > 0) v = v - 1;
            if (v > 24'hFFFFFF) v = 24'hFFFFFF;
            case (rnd(10))
                0: pick_acc = 24'd0;
                1: pick_acc = 24'hFFFFFF;
                2: pick_acc = 24'd16646400;     // 16*16 * 255*255
                default: pick_acc = v[`ACC_W-1:0];
            endcase
        end
    endfunction

    always @(negedge clk) begin
        #4;
        if (rst_n && out_valid && out_ready) begin
            if (pix_out !== exp_q[got]) begin
                errors = errors + 1;
                $display("ERROR: beat %0d pix %h expected %h", got, pix_out, exp_q[got]);
            end
            got = got + 1;
        end
    end

    integer i, l, m, s;
    reg [`ACC_W-1:0] a;
    reg [`PIX_W-1:0] p;
    reg taken;

    initial begin
        sent = 0; got = 0; errors = 0; seed = 32'hc0de;
        n_up = 0; n_down = 0; n_sat = 0; n_255 = 0;
        rst_n = 1'b0; in_valid = 1'b0; out_ready = 1'b1;
        acc_in = 0; cfg_m = 1; cfg_s = 0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;

        for (i = 0; i < NMAX; i = i + 1) begin
            @(negedge clk);
            case (rnd(4))
                0: m = 1;
                1: m = 255;
                default: m = 1 + rnd(255);
            endcase
            case (rnd(5))
                0: s = 0;
                1: s = 31;
                2: s = 16;
                default: s = rnd(32);
            endcase
            cfg_m = m; cfg_s = s;
            for (l = 0; l < `LANES; l = l + 1) begin
                a = pick_acc(m, s);
                acc_in[l*`ACC_W +: `ACC_W] = a;
                ref_pix(a, m, s, p);
                exp_q[sent][l*`PIX_W +: `PIX_W] = p;
            end
            in_valid = 1'b1;
            taken = 1'b0;
            while (!taken) begin
                out_ready = (rnd(100) >= 30);
                #4 taken = in_ready;
                if (!taken) @(negedge clk);
            end
            sent = sent + 1;
        end
        @(negedge clk);
        in_valid = 1'b0; out_ready = 1'b1;
        repeat (10) @(negedge clk);

        if (n_up == 0 || n_down == 0 || n_sat == 0 || n_255 == 0) begin
            errors = errors + 1;
            $display("ERROR: a corner was never hit");
        end
        if (errors == 0 && got == NMAX)
            $display("TB_RESCALE_CORNERS PASS (%0d beats; half-up %0d, half-down %0d, saturated %0d, exact-255 %0d)",
                     got, n_up, n_down, n_sat, n_255);
        else
            $display("TB_RESCALE_CORNERS FAIL (%0d errors, %0d of %0d beats)", errors, got, NMAX);
        $finish;
    end

    initial begin
        #2000000 $display("TB_RESCALE_CORNERS WATCHDOG"); $finish;
    end
endmodule
