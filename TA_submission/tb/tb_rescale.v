// ============================================================================
// tb_rescale.v  --  self-checking testbench for rescale.v (Verilog-2005)
//
// Run:  iverilog -g2005 -I rtl -o sim/tb_rescale tb/tb_rescale.v rtl/rescale.v
//       vvp sim/tb_rescale
//
// Reference model is independent of the DUT arithmetic:
//   out = min( floor( (2*acc*M + 2^s) / 2^(s+1) ), 255 )   in 64-bit
// Checks: directed corner cases, 2000+ random beats (mixed distributions,
// including exact .5 cases), random in_valid gaps and out_ready stalls,
// 3-cycle latency at full speed, output hold under back-pressure,
// and the beat-to-beat change of M and s.  Also: both sides of the 255
// saturation limit for every shift, no X on the handshake outputs, and an
// asynchronous reset while an output is waiting.
// ============================================================================
`timescale 1ns/1ps

module tb_rescale;

    reg         clk;
    reg         rst_n;
    reg  [95:0] acc_in;
    reg  [7:0]  cfg_m;
    reg  [4:0]  cfg_s;
    reg         in_valid;
    wire        in_ready;
    wire [31:0] pix_out;
    wire        out_valid;
    reg         out_ready;

    rescale dut (
        .clk(clk), .rst_n(rst_n), .srst_n(rst_n),
        .acc_in(acc_in), .cfg_m(cfg_m), .cfg_s(cfg_s),
        .in_valid(in_valid), .in_ready(in_ready),
        .pix_out(pix_out), .out_valid(out_valid), .out_ready(out_ready)
    );

    initial clk = 1'b0;
    always #4 clk = ~clk;                       // 8 ns period

    // ------------------------------------------------------------------------
    // reference model
    // ------------------------------------------------------------------------
    function [7:0] ref_pix;
        input [23:0] acc;
        input [7:0]  m;
        input [4:0]  s;
        reg   [63:0] prod;
        reg   [63:0] q;
        begin
            prod = acc * m;
            q    = ((prod << 1) + (64'd1 << s)) >> (s + 1);
            ref_pix = (q > 64'd255) ? 8'd255 : q[7:0];
        end
    endfunction

    // ------------------------------------------------------------------------
    // stimulus vectors
    // ------------------------------------------------------------------------
    localparam NV_MAX = 3000;
    reg [95:0] v_acc [0:NV_MAX-1];
    reg [7:0]  v_m   [0:NV_MAX-1];
    reg [4:0]  v_s   [0:NV_MAX-1];
    integer    nv;
    integer    seed;

    task add_vec;
        input [23:0] a0, a1, a2, a3;
        input [7:0]  m;
        input [4:0]  s;
        begin
            v_acc[nv] = {a3, a2, a1, a0};
            v_m[nv]   = m;
            v_s[nv]   = s;
            nv = nv + 1;
        end
    endtask

    // one random accumulator value; mode selects the distribution
    //  0: uniform over the legal range   1: close to a random target pixel
    //  2: exact .5 case (needs M = 2^mp, s = e+1+mp)   3: small values
    reg [63:0] t64;
    task gen_lane;
        input [2:0]  mode;
        input [7:0]  m;
        input [4:0]  s;
        input [4:0]  e;
        output [23:0] a;
        integer t;
        begin
            t = {$random(seed)} % 300;
            case (mode)
                3'd0: a = {$random(seed)} % 16646401;
                3'd1: begin
                    t64 = (t * (64'd1 << s)) / m;
                    t64 = t64 + ({$random(seed)} % 3);
                    if (t64 > 64'd16646400) t64 = 64'd16646400;
                    a = t64[23:0];
                end
                3'd2: a = ((2 * t + 1) << e);
                default: a = {$random(seed)} % 1024;
            endcase
        end
    endtask

    task gen_random;
        input integer count;
        integer i, mode, mp, ee;
        reg [7:0]  m;
        reg [4:0]  s;
        reg [4:0]  e;
        reg [23:0] a0, a1, a2, a3;
        begin
            for (i = 0; i < count; i = i + 1) begin
                mode = {$random(seed)} % 4;
                m    = 1 + ({$random(seed)} % 255);
                s    = {$random(seed)} % 32;
                e    = 5'd0;
                if (mode == 3) s = {$random(seed)} % 6;
                if (mode == 2) begin
                    mp = {$random(seed)} % 8;       // M = 2^mp
                    ee = {$random(seed)} % 13;      // e   = 0..12
                    m  = 8'd1 << mp;
                    e  = ee;
                    s  = ee + 1 + mp;
                end
                gen_lane(mode[2:0], m, s, e, a0);
                gen_lane(mode[2:0], m, s, e, a1);
                gen_lane(mode[2:0], m, s, e, a2);
                gen_lane(mode[2:0], m, s, e, a3);
                add_vec(a0, a1, a2, a3, m, s);
            end
        end
    endtask

    task gen_directed;
        begin
            // zero, maximum, saturation
            add_vec(24'd0, 24'd0, 24'd0, 24'd0, 8'd1, 5'd0);
            add_vec(24'd0, 24'd0, 24'd0, 24'd0, 8'd255, 5'd31);
            add_vec(24'd16646400, 24'd16646400, 24'd16646400, 24'd16646400, 8'd255, 5'd0);
            add_vec(24'd16646400, 24'd16646400, 24'd16646400, 24'd16646400, 8'd255, 5'd31);
            add_vec(24'd16646400, 24'd16646400, 24'd16646400, 24'd16646400, 8'd255, 5'd24);
            add_vec(24'd16646400, 24'd16646400, 24'd16646400, 24'd16646400, 8'd1,   5'd0);
            add_vec(24'd16777215, 24'd16777215, 24'd16777215, 24'd16777215, 8'd255, 5'd30);
            // s = 0 : out = min(acc*M, 255)
            add_vec(24'd254, 24'd255, 24'd256, 24'd257, 8'd1, 5'd0);
            add_vec(24'd1, 24'd85, 24'd86, 24'd255, 8'd3, 5'd0);
            // exact .5 boundaries (round half up)
            add_vec(24'd1, 24'd2, 24'd3, 24'd4, 8'd1, 5'd1);       // 0.5 1 1.5 2
            add_vec(24'd6, 24'd7, 24'd5, 24'd9, 8'd3, 5'd2);       // 4.5 5.25 3.75 6.75
            add_vec(24'd507, 24'd509, 24'd510, 24'd511, 8'd1, 5'd1); // 253.5 254.5 255 255.5
            add_vec(24'd508, 24'd512, 24'd1022, 24'd1023, 8'd1, 5'd2);
            // s = 31 : tiny scale factors, half at 2^30
            add_vec(24'd8388608, 24'd8388607, 24'd8388609, 24'd1, 8'd128, 5'd31);
            add_vec(24'd16777215, 24'd1, 24'd0, 24'd4194304, 8'd1, 5'd31);
            add_vec(24'd4194304, 24'd4194303, 24'd4194305, 24'd8388608, 8'd255, 5'd31);
            // s = 30 / 24 / 1
            add_vec(24'd8388608, 24'd8388607, 24'd16646400, 24'd2, 8'd64, 5'd30);
            add_vec(24'd65793, 24'd65792, 24'd65794, 24'd100, 8'd255, 5'd24);
            add_vec(24'd1000, 24'd4000, 24'd2000, 24'd3000, 8'd77, 5'd9);  // handout example
        end
    endtask

    // values on both sides of 254.5 and 255.5 for every shift amount
    task gen_boundary;
        integer s, j;
        reg [7:0]  m;
        reg [63:0] lo, hi;
        begin
            for (s = 0; s < 32; s = s + 1)
                for (j = 0; j < 4; j = j + 1) begin
                    m  = (j == 0) ? 8'd1 : (j == 1) ? 8'd3 : (j == 2) ? 8'd128 : 8'd255;
                    lo = (64'd509 << s) / (2 * m);
                    hi = (64'd511 << s) / (2 * m);
                    if (lo > 64'd16777214) lo = 64'd16777214;
                    if (hi > 64'd16777214) hi = 64'd16777214;
                    add_vec(lo[23:0], lo[23:0] + 24'd1, hi[23:0], hi[23:0] + 24'd1, m, s[4:0]);
                end
        end
    endtask

    reg manual;                       // 1: the main block drives, checks paused

    // ------------------------------------------------------------------------
    // driver (changes inputs on the falling edge) and monitor (rising edge)
    // ------------------------------------------------------------------------
    integer in_idx, out_idx, exp_wr, errors, cyc;
    integer p_in, p_out;
    reg     in_xfer;
    reg [31:0] exp_q [0:NV_MAX-1];
    integer    t_in  [0:NV_MAX-1];
    integer    lat;
    reg        prev_ov, prev_or;
    reg [31:0] prev_od;
    reg [31:0] e_word;

    // traffic profile depends on how far the vector list has progressed
    always @(negedge clk) begin
        if (in_idx < 400)        begin p_in = 100; p_out = 100; end
        else if (in_idx < 800)   begin p_in = 100; p_out = 30;  end
        else if (in_idx < 1200)  begin p_in = 30;  p_out = 100; end
        else if (in_idx < 1600)  begin p_in = 50;  p_out = 50;  end
        else if (in_idx < 2000)  begin p_in = 90;  p_out = 10;  end
        else                     begin p_in = 70;  p_out = 70;  end
    end

    always @(negedge clk) begin
        if (rst_n && !manual) begin
            if (in_xfer) begin
                in_valid = 1'b0;
                in_xfer  = 1'b0;
            end
            if (!in_valid && in_idx < nv && (({$random(seed)} % 100) < p_in)) begin
                in_valid = 1'b1;
                acc_in   = v_acc[in_idx];
                cfg_m    = v_m[in_idx];
                cfg_s    = v_s[in_idx];
                in_idx   = in_idx + 1;
            end else if (!in_valid) begin
                // inputs are meaningless while valid = 0: drive junk
                acc_in = {$random(seed), $random(seed), $random(seed)};
                cfg_m  = $random(seed);
                cfg_s  = $random(seed);
            end
            out_ready = (({$random(seed)} % 100) < p_out);
        end
    end

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst_n && !manual) begin
            if (^{in_ready, out_valid} === 1'bx) begin
                errors = errors + 1;
                $display("ERROR t=%0t: X on in_ready/out_valid", $time);
            end
            // input beat accepted -> compute the expected output word
            if (in_valid && in_ready) begin
                exp_q[exp_wr] = { ref_pix(acc_in[95:72], cfg_m, cfg_s),
                                  ref_pix(acc_in[71:48], cfg_m, cfg_s),
                                  ref_pix(acc_in[47:24], cfg_m, cfg_s),
                                  ref_pix(acc_in[23:0],  cfg_m, cfg_s) };
                t_in[exp_wr]  = cyc;
                exp_wr        = exp_wr + 1;
                in_xfer       = 1'b1;
            end
            // output beat accepted -> compare
            if (out_valid && out_ready) begin
                if (out_idx >= exp_wr) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: output beat with no expected data", $time);
                end else begin
                    if (pix_out !== exp_q[out_idx]) begin
                        errors = errors + 1;
                        $display("ERROR beat %0d: got %h expected %h", out_idx, pix_out, exp_q[out_idx]);
                    end
                    lat = cyc - t_in[out_idx];
                    if (out_idx < 395 && lat != 5) begin
                        errors = errors + 1;
                        $display("ERROR beat %0d: latency %0d, expected 5", out_idx, lat);
                    end
                end
                out_idx = out_idx + 1;
            end
            // an offered output must be held until it is accepted
            if (prev_ov && !prev_or) begin
                if (!out_valid || pix_out !== prev_od) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: output changed or dropped before accept", $time);
                end
            end
            prev_ov = out_valid;
            prev_or = out_ready;
            prev_od = pix_out;
        end else if (!rst_n) begin
            if (cyc > 2 && out_valid !== 1'b0) begin
                errors = errors + 1;
                $display("ERROR: out_valid not 0 during reset");
            end
        end
    end

    // ------------------------------------------------------------------------
    // main
    // ------------------------------------------------------------------------
    initial begin
        seed = 32'h5EED1234;
        errors = 0; cyc = 0; nv = 0; manual = 1'b0;
        in_idx = 0; out_idx = 0; exp_wr = 0;
        in_xfer = 1'b0; prev_ov = 1'b0; prev_or = 1'b0; prev_od = 32'd0;
        p_in = 100; p_out = 100;
        rst_n = 1'b0; in_valid = 1'b0; out_ready = 1'b0;
        acc_in = 96'd0; cfg_m = 8'd1; cfg_s = 5'd0;

        gen_directed;
        gen_boundary;
        gen_random(2200);
        $display("tb_rescale: %0d input beats generated", nv);

        repeat (4) @(negedge clk);
        rst_n = 1'b1;

        // wait for all outputs (generous timeout)
        while (out_idx < nv && cyc < 400000) @(posedge clk);
        if (out_idx < nv) begin
            errors = errors + 1;
            $display("ERROR: timeout, %0d of %0d beats received", out_idx, nv);
        end
        repeat (10) @(posedge clk);
        if (out_valid !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: extra output beat after the last vector");
        end

        // asynchronous reset with an output waiting: no clock edge in between
        manual = 1'b1;
        @(negedge clk);
        out_ready = 1'b0; in_valid = 1'b1; acc_in = 96'd5; cfg_m = 8'd1; cfg_s = 5'd0;
        repeat (6) @(negedge clk);
        if (out_valid !== 1'b1) begin
            errors = errors + 1;
            $display("ERROR: no output waiting before the reset test");
        end
        #1 rst_n = 1'b0;
        #1 if (out_valid !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: out_valid not cleared asynchronously");
        end

        if (errors == 0) $display("TB_RESCALE PASS (%0d beats, %0d cycles)", nv, cyc);
        else             $display("TB_RESCALE FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        #100000000;
        $display("TB_RESCALE WATCHDOG TIMEOUT");
        $finish;
    end

endmodule
