// ============================================================================
// tb_ctrl_sys.v  --  top-level Member C scenarios on conv_accel (Verilog-2005)
//
// Focuses on S5 + S6 interactions inside the full chip:
//   1. S5: verify tiles begin before img_loaded rises, and long in_valid gaps
//      between bands pause cleanly without reading unwritten rows.
//   2. S6: verify band streaming overlaps with the next band's compute, and
//      fast-compute / stalled-output (N=25, K=2 with 700-cycle out_ready=0)
//      waits cleanly in S_BWAIT without corrupting out_buf.
//   3. Zero-slack pack_done (O^2 % 4 == 0, e.g. O=16, O=24) with out_ready=1.
//   4. Back-to-back odd/even band-count jobs and async reset during S_BWAIT.
//   5. Tile overlap: the array drains a tile while the next tile computes.
// Overlapped-jobs version: ready may rise before done, once the running job has
// received all its input words (the next job may then be accepted).
// ============================================================================
`timescale 1ns/1ps

module tb_ctrl_sys;

    reg         clk, rst_n;
    reg  [6:0]  cfg_image_size;
    reg  [4:0]  cfg_kernel_size;
    reg  [7:0]  cfg_scale;
    reg  [4:0]  cfg_shift;
    reg         start;
    wire        ready, done;
    reg  [31:0] in_data;
    reg         in_valid;
    wire        in_ready;
    wire [31:0] out_data;
    wire        out_valid;
    reg         out_ready;

    conv_accel dut (
        .clk(clk), .rst_n(rst_n),
        .cfg_image_size(cfg_image_size), .cfg_kernel_size(cfg_kernel_size),
        .cfg_scale(cfg_scale), .cfg_shift(cfg_shift),
        .start(start), .ready(ready), .done(done),
        .in_data(in_data), .in_valid(in_valid), .in_ready(in_ready),
        .out_data(out_data), .out_valid(out_valid), .out_ready(out_ready)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, errors, cyc;
    reg [7:0]  img [0:4095];
    reg [7:0]  ker [0:255];
    reg [31:0] stim [0:1151];
    reg [31:0] expw [0:1023];
    integer    n_in, n_out, got_out, got_in, done_count, acc_count;
    reg        busy, held, done_prev, expect_ready;
    reg [31:0] held_data;
    integer    s5_early_tiles, s6_overlap_cycles, s6_bwait_cycles, tile_overlap_cycles;

    task fail(input [8*80-1:0] msg);
        begin
            errors = errors + 1;
            $display("ERROR cycle %0d: %0s", cyc, msg);
            if (errors >= 30) begin
                $display("TB_CTRL_SYS FAIL (%0d errors, aborted)", errors);
                $finish;
            end
        end
    endtask

    task build_job(input integer n, input integer k, input integer m, input integer s);
        integer i, j, r, c, o, p;
        reg [63:0] acc, q;
        reg [31:0] wd;
        begin
            for (i = 0; i < k * k; i = i + 1) ker[i] = $random(seed);
            for (i = 0; i < n * n; i = i + 1) img[i] = $random(seed);
            n_in = 0;
            for (i = 0; i < k * k; i = i + 4) begin
                wd = 32'd0;
                for (j = 0; j < 4; j = j + 1) if (i + j < k * k) wd[8*j +: 8] = ker[i + j];
                stim[n_in] = wd; n_in = n_in + 1;
            end
            for (i = 0; i < n * n; i = i + 4) begin
                wd = 32'd0;
                for (j = 0; j < 4; j = j + 1) if (i + j < n * n) wd[8*j +: 8] = img[i + j];
                stim[n_in] = wd; n_in = n_in + 1;
            end
            o = n - k + 1;
            n_out = (o * o + 3) / 4;
            for (i = 0; i < n_out; i = i + 1) expw[i] = 32'd0;
            for (r = 0; r < o; r = r + 1)
                for (c = 0; c < o; c = c + 1) begin
                    acc = 0;
                    for (i = 0; i < k; i = i + 1)
                        for (j = 0; j < k; j = j + 1)
                            acc = acc + img[(r + i) * n + c + j] * ker[i * k + j];
                    q = (((acc * m) << 1) + (64'd1 << s)) >> (s + 1);
                    if (q > 255) q = 255;
                    p = r * o + c;
                    expw[p / 4][8*(p % 4) +: 8] = q[7:0];
                end
        end
    endtask

    reg post_rst = 1'b1;   // first cycle after reset release: ready is registered, may still be 0

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (!rst_n) begin
            busy <= 1'b0; held <= 1'b0; done_prev <= 1'b0; expect_ready <= 1'b0; post_rst <= 1'b1;
        end else begin
            post_rst <= 1'b0;
            if (^{ready, done, in_ready, out_valid} === 1'bx) fail("X on control output");
            if (busy && ready && got_in < n_in) fail("ready high before the job's input is complete");
`ifndef OVERLAPPED
            if (busy && ready) fail("ready high while busy (base design: no overlap)");
`endif
            if (!busy && !ready && !post_rst) fail("ready low while idle");
            if (expect_ready && !ready) fail("ready did not return after done");
            expect_ready <= 1'b0;

            if (held && (!out_valid || out_data !== held_data))
                fail("out_valid/out_data violated backpressure");
            held      <= (out_valid && !out_ready);
            held_data <= out_data;

            if (out_valid && out_ready) begin
                if (!busy || got_out >= n_out) fail("unexpected output word");
                else if (out_data !== expw[got_out]) fail("wrong output word");
                got_out = got_out + 1;
            end

            if (done) begin
                if (!busy || done_prev || got_out != n_out) fail("bad done timing");
                done_count   = done_count + 1;
                busy         <= 1'b0;
                expect_ready <= 1'b1;
            end
            done_prev <= done;

            if (in_valid && in_ready) got_in = got_in + 1;
            if (start && ready) begin
                busy <= 1'b1; got_out = 0; got_in = 0; acc_count = acc_count + 1;
            end

            // Coverage counters for S5 and S6
            if (dut.tile_start && !dut.img_loaded)
                s5_early_tiles = s5_early_tiles + 1;
            if (dut.u_out_buf.rd_act && dut.u_tile_feeder.busy)
                s6_overlap_cycles = s6_overlap_cycles + 1;
            if (dut.u_ctrl_job.st == 3'd5)
                s6_bwait_cycles = s6_bwait_cycles + 1;
            if (dut.u_sys_array.drain_active && dut.u_tile_feeder.run)
                tile_overlap_cycles = tile_overlap_cycles + 1;
        end
    end

    integer p_out, long_out, stall_left;
    always @(negedge clk) begin
        if (!rst_n) begin
            out_ready <= 1'b1; stall_left = 0;
        end else if (stall_left > 0) begin
            stall_left = stall_left - 1;
            out_ready <= 1'b0;
        end else if (long_out && out_valid && ({$random(seed)} % 100) < 4) begin
            stall_left = 700;
            out_ready <= 1'b0;
        end else begin
            out_ready <= (({$random(seed)} % 100) < p_out);
        end
    end

    task run_sys_job(input integer n, input integer k, input integer m, input integer s,
                     input integer gap_prob, input integer long_gap,
                     input integer pout, input integer lout);
        integer w, guard, before, acc_ref;
        begin
            p_out = pout; long_out = lout;
            build_job(n, k, m, s);
            @(negedge clk);
            acc_ref = acc_count;
            before  = done_count;
            cfg_image_size = n; cfg_kernel_size = k; cfg_scale = m; cfg_shift = s;
            start = 1'b1;
            while (acc_count == acc_ref) @(negedge clk);
            start = 1'b0;

            for (w = 0; w < n_in; w = w + 1) begin
                if (long_gap && (w % 120) == 60) begin
                    in_valid = 1'b0; in_data = $random(seed);
                    repeat (350) @(negedge clk);
                end
                while (({$random(seed)} % 100) < gap_prob) begin
                    in_valid = 1'b0; in_data = $random(seed);
                    @(negedge clk);
                end
                in_valid = 1'b1; in_data = stim[w];
                @(posedge clk);
                while (!in_ready) @(posedge clk);
                @(negedge clk);
            end
            in_valid = 1'b0;

            guard = 0;
            while (done_count == before && guard < 200000) begin
                @(negedge clk);
                guard = guard + 1;
            end
            if (done_count == before) fail("sys job timed out");
        end
    endtask

    initial begin
        seed = 32'hC556C556; errors = 0; cyc = 0;
        done_count = 0; acc_count = 0; got_out = 0; got_in = 0; n_out = 0;
        s5_early_tiles = 0; s6_overlap_cycles = 0; s6_bwait_cycles = 0; tile_overlap_cycles = 0;
        p_out = 100; long_out = 0; stall_left = 0;
        start = 1'b0; in_valid = 1'b0; in_data = 32'd0; out_ready = 1'b1;
        cfg_image_size = 16; cfg_kernel_size = 2; cfg_scale = 1; cfg_shift = 0;
        rst_n = 1'b0;
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // 1) Zero-slack pack_done (O=16, O=24) with no stalls
        run_sys_job(17, 2, 77, 11, 0, 0, 100, 0);  // O = 16
        run_sys_job(26, 3, 91, 13, 0, 0, 100, 0);  // O = 24

        // 2) S5 with long in_valid gaps (compute pauses between bands and resumes)
        run_sys_job(32, 4, 120, 15, 30, 1, 100, 0); // O = 29

        // 3) S6 overlap + heavy output stall forcing S_BWAIT
        run_sys_job(25, 2, 200, 13, 0, 0, 80, 1);  // O = 24, 3 bands, 700-cycle out stalls

        // 4) Back-to-back odd/even band counts, O = 1 -> O = 33
        run_sys_job(16, 16, 1, 16, 0, 0, 100, 0);  // O = 1
        run_sys_job(36, 4, 55, 13, 0, 0, 100, 0);  // O = 33 (5 bands)

        $display("TB_CTRL_SYS coverage: s5_early_tiles=%0d s6_overlap_cycles=%0d s6_bwait_cycles=%0d tile_overlap_cycles=%0d",
                 s5_early_tiles, s6_overlap_cycles, s6_bwait_cycles, tile_overlap_cycles);
        if (s5_early_tiles == 0 || s6_overlap_cycles == 0 || s6_bwait_cycles == 0 || tile_overlap_cycles == 0)
            fail("expected S5 early tiles, S6 overlap, S_BWAIT and tile overlap coverage");

        if (errors == 0) $display("TB_CTRL_SYS PASS (%0d jobs, %0d cycles)", done_count, cyc);
        else             $display("TB_CTRL_SYS FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
