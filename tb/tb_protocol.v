// ============================================================================
// tb_protocol.v  --  strict interface testbench for conv_accel (Verilog-2005)
//
// Complements the course testbench (tb_conv_accel.v, left unchanged).  It has
// its own reference model and checks what the course testbench does not:
//   * ready, done, in_ready, out_valid are 0 during reset, and go to 0 without
//     a clock edge (asynchronous reset), with start/in_valid/out_ready high
//   * no X on any control output; no X on out_data while out_valid
//   * overlapped jobs (bonus version): ready may rise before done, but only
//     once the newest job has received all its input words; at most two jobs
//     are accepted and not yet done; with no job running ready is 1.
//     Compiled without -DOVERLAPPED (base design, rtl/files.f) it also checks
//     that ready stays 0 from acceptance to done (no overlap)
//   * outputs and done pulses follow the job order (reference per job)
//   * in_ready is 0 when no job takes input and after the last input word
//   * done is one cycle, after the last output word; no extra words
//   * start held high from one job into the next
//   * long out_ready stalls and long in_valid gaps
//   * reset in the middle of a job (input, compute, output), then a correct job.
//     The handout applies reset only at power-up; this is a robustness check.
// ============================================================================
`timescale 1ns/1ps

module tb_protocol;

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

    // ---- job data and reference ------------------------------------------
    integer seed, errors, cyc, nerr_shown;
    reg [7:0]  img [0:4095];
    reg [7:0]  ker [0:255];
    reg [31:0] stim [0:4607];     // input words, slot = job index mod 4, 1152 per job
    // reference of up to 4 jobs (built, accepted or still streaming out),
    // slot = job index mod 4: job j's words are expw[j%4*1024 + i]
    reg [31:0] expw [0:4095];
    integer    n_in, n_out;
    integer    n_in_s [0:3], n_out_s [0:3];
    integer    built;          // jobs built so far (= index of the next job)

    task fail(input [8*80-1:0] msg);
        begin
            errors = errors + 1;
            if (nerr_shown < 20) $display("ERROR cycle %0d: %0s", cyc, msg);
            nerr_shown = nerr_shown + 1;
            if (errors >= 50) begin                  // broken design: stop early
                $display("TB_PROTOCOL FAIL (%0d errors, stopped)", errors);
                $finish;
            end
        end
    endtask

    // kind: 0 random, 1 all 255
    task build_job(input integer n, input integer k, input integer m, input integer s,
                   input integer kind);
        integer i, j, r, c, o, p;
        reg [63:0] acc, q;
        reg [31:0] wd;
        begin
            for (i = 0; i < k * k; i = i + 1) ker[i] = kind ? 8'd255 : $random(seed);
            for (i = 0; i < n * n; i = i + 1) img[i] = kind ? 8'd255 : $random(seed);
            n_in = 0;
            for (i = 0; i < k * k; i = i + 4) begin
                wd = 32'd0;
                for (j = 0; j < 4; j = j + 1) if (i + j < k * k) wd[8*j +: 8] = ker[i + j];
                stim[(built % 4) * 1152 + n_in] = wd; n_in = n_in + 1;
            end
            for (i = 0; i < n * n; i = i + 4) begin
                wd = 32'd0;
                for (j = 0; j < 4; j = j + 1) if (i + j < n * n) wd[8*j +: 8] = img[i + j];
                stim[(built % 4) * 1152 + n_in] = wd; n_in = n_in + 1;
            end
            o = n - k + 1;
            n_out = (o * o + 3) / 4;
            for (i = 0; i < n_out; i = i + 1) expw[(built % 4) * 1024 + i] = 32'd0;
            for (r = 0; r < o; r = r + 1)
                for (c = 0; c < o; c = c + 1) begin
                    acc = 0;
                    for (i = 0; i < k; i = i + 1)
                        for (j = 0; j < k; j = j + 1)
                            acc = acc + img[(r + i) * n + c + j] * ker[i * k + j];
                    q = (((acc * m) << 1) + (64'd1 << s)) >> (s + 1);   // round half up
                    if (q > 255) q = 255;
                    p = r * o + c;
                    expw[(built % 4) * 1024 + p / 4][8*(p % 4) +: 8] = q[7:0];
                end
            n_in_s[built % 4]  = n_in;
            n_out_s[built % 4] = n_out;
            built = built + 1;
        end
    endtask

    // ---- monitor ----------------------------------------------------------
    // acc_count / done_count: jobs accepted / finished (a reset drops the running
    // ones).  Input words belong to the newest accepted job, output words and
    // done to the oldest job not yet done.
    reg     held;
    reg [31:0] held_data;
    integer got_in, got_out, done_count, acc_count;
    reg     done_prev;
    reg     post_rst = 1'b1;     // first cycle after reset release: ready is registered, may still be 0
    wire    running   = (acc_count > done_count);
    wire    in_open   = running && (got_in < n_in_s[(acc_count - 1) % 4]);

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (!rst_n) begin
            if (ready !== 1'b0 || done !== 1'b0 || in_ready !== 1'b0 || out_valid !== 1'b0)
                fail("control output not 0 during reset");
            held = 1'b0; done_prev = 1'b0; post_rst = 1'b1;
            done_count = acc_count; got_in = 0; got_out = 0;     // running jobs are dropped
        end else begin
            if (^{ready, done, in_ready, out_valid} === 1'bx) fail("X on a control output");
            if (out_valid === 1'b1 && ^out_data === 1'bx)     fail("X on out_data");
            if (ready === 1'b1 && in_open)                    fail("ready high while the newest job still needs input");
            if (ready === 1'b1 && acc_count - done_count >= 2) fail("ready high with two jobs in flight");
`ifndef OVERLAPPED
            if (ready === 1'b1 && running)                    fail("ready high while a job runs (base design: no overlap)");
`endif
            if (!running && !post_rst && ready !== 1'b1)       fail("ready low while idle");
            post_rst = 1'b0;
            if (in_ready === 1'b1 && !in_open)
                fail("in_ready high with no input word expected");
            if (held && (out_valid !== 1'b1 || out_data !== held_data))
                fail("output word not held under back-pressure");
            held      = (out_valid === 1'b1 && !out_ready);
            held_data = out_data;
            if (out_valid === 1'b1 && out_ready) begin
                if (!running || got_out >= n_out_s[done_count % 4]) fail("unexpected output word");
                else if (out_data !== expw[(done_count % 4) * 1024 + got_out]) fail("wrong output word");
                got_out = got_out + 1;
            end
            if (done === 1'b1) begin
                if (!running)                              fail("done with no job running");
                else if (got_out != n_out_s[done_count % 4]) fail("done before the last output word");
                if (done_prev)                             fail("done longer than one cycle");
                done_count = done_count + 1;
                got_out    = 0;
            end
            done_prev = (done === 1'b1);
            if (in_valid && in_ready === 1'b1) got_in = got_in + 1;
            if (start && ready === 1'b1) begin
                acc_count = acc_count + 1; got_in = 0;
            end
        end
    end

    // ---- watchdog: a hung handshake must end the run quickly ---------------
    integer quiet;
    initial quiet = 0;
    always @(posedge clk) begin
        if (!rst_n || done === 1'b1 || (start && ready === 1'b1) ||
            (in_valid && in_ready === 1'b1) || (out_valid === 1'b1 && out_ready))
            quiet = 0;
        else
            quiet = quiet + 1;
        if (quiet == 100000) begin
            $display("TB_PROTOCOL FAIL (no transfer for 100000 cycles, %0d errors)", errors);
            $finish;
        end
    end

    // ---- output side ------------------------------------------------------
    integer p_out, long_out, stall_left;
    always @(negedge clk) begin
        if (stall_left > 0) begin
            stall_left = stall_left - 1;
            out_ready  = 1'b0;
        end else if (long_out && out_valid === 1'b1 && ({$random(seed)} % 100) < 3) begin
            stall_left = 700;                       // longer than a whole band
            out_ready  = 1'b0;
        end else
            out_ready = (({$random(seed)} % 100) < p_out);
    end

    // ---- input side -------------------------------------------------------
    integer widx;
    task offer_config(input integer n, input integer k, input integer m, input integer s);
        begin
            cfg_image_size = n; cfg_kernel_size = k; cfg_scale = m; cfg_shift = s;
        end
    endtask

    // Runs one job.  nn != 0: after the last input word, start is raised with the
    // next job's configuration (nn, nk, nm, ns) and held until it is accepted.
    // stop_words >= 0: return after that many input words (job left unfinished).
    integer offered, acc_ref;
    task run_job(input integer n, input integer k, input integer m, input integer s,
                 input integer kind, input integer p_in, input integer long_in,
                 input integer stop_words,
                 input integer nn, input integer nk, input integer nm, input integer ns,
                 input integer nkind);
        integer guard, jslot;
        begin
            if (!offered) begin
                @(negedge clk);
                built   = acc_count;
                build_job(n, k, m, s, kind);
                acc_ref = acc_count;
                offer_config(n, k, m, s);
                start = 1'b1;
            end                                       // offered: built when it was offered
            jslot = acc_ref % 4;
            while (acc_count == acc_ref) @(negedge clk);
            start = 1'b0;
            offered = 0;
            offer_config($random(seed), $random(seed), $random(seed), $random(seed));
            for (widx = 0; widx < n_in_s[jslot] && (stop_words < 0 || widx < stop_words); widx = widx + 1) begin
                if (long_in && (widx % 97) == 50) begin
                    in_valid = 1'b0; in_data = $random(seed);
                    repeat (300) @(negedge clk);
                end
                while (({$random(seed)} % 100) >= p_in) begin
                    in_valid = 1'b0; in_data = $random(seed);
                    @(negedge clk);
                end
                in_valid = 1'b1; in_data = stim[jslot * 1152 + widx];
                @(posedge clk);
                while (in_ready !== 1'b1) @(posedge clk);
                @(negedge clk);
            end
            in_valid = 1'b0; in_data = $random(seed);
            if (nn != 0) begin
                // overlapped jobs: the next job is offered at once; its reference is
                // built first (slot of job acc_count), stim is rebuilt in its run_job
                built   = acc_count;
                build_job(nn, nk, nm, ns, nkind);
                acc_ref = acc_count;
                offer_config(nn, nk, nm, ns);
                start   = 1'b1;
                offered = 1;
            end else if (stop_words < 0) begin
                guard = 0;
                while (done_count < acc_count && guard < 400000) begin
                    @(negedge clk);
                    guard = guard + 1;
                end
                if (done_count < acc_count) begin
                    fail("job did not finish");
                    $display("TB_PROTOCOL FAIL (%0d errors)", errors);
                    $finish;
                end
            end
        end
    endtask

    // reset between two clock edges: outputs must fall without an edge
    task async_reset;
        begin
            @(negedge clk);
            #1 rst_n = 1'b0;
            #1 if (ready !== 1'b0 || done !== 1'b0 || in_ready !== 1'b0 || out_valid !== 1'b0)
                fail("reset is not asynchronous");
            start = 1'b1; in_valid = 1'b1;           // must be ignored during reset
            repeat (3) @(negedge clk);
            start = 1'b0; in_valid = 1'b0;
            @(negedge clk);
            rst_n = 1'b1;
            repeat (2) @(negedge clk);
        end
    endtask

    initial begin
        seed = 32'h7E57AB1E; errors = 0; cyc = 0; nerr_shown = 0;
        held = 0; done_prev = 0; done_count = 0;
        got_in = 0; got_out = 0; acc_count = 0; built = 0; offered = 0; acc_ref = 0; n_in = 0; n_out = 0; held_data = 0;
        p_out = 100; long_out = 0; stall_left = 0; widx = 0;
        start = 1'b1; in_valid = 1'b1; in_data = 32'hFFFFFFFF; out_ready = 1'b1;
        offer_config(16, 2, 1, 0);
        rst_n = 1'b1;
        #2 rst_n = 1'b0;
        #1 if (ready !== 1'b0 || done !== 1'b0 || in_ready !== 1'b0 || out_valid !== 1'b0)
            fail("control output not 0 right after power-up reset");
        repeat (4) @(negedge clk);
        start = 1'b0; in_valid = 1'b0;
        rst_n = 1'b1;
        repeat (3) @(negedge clk);

        // back to back, start held from one job into the next
        p_out = 100;
        run_job(16, 2, 1, 0, 0, 100, 0, -1, 16, 16, 255, 0, 1);
        run_job(16, 16, 255, 0, 1, 100, 0, -1, 16, 16, 1, 17, 1);   // O = 1, saturates
        run_job(16, 16, 1, 17, 1, 100, 0, -1, 0, 0, 0, 0, 0);   // largest sum, mid-range
        // stalls
        p_out = 50;
        run_job(17, 3, 5, 11, 0, 50, 0, -1, 23, 5, 200, 17, 0);
        long_out = 1;
        run_job(23, 5, 200, 17, 0, 100, 1, -1, 0, 0, 0, 0, 0);
        long_out = 0; p_out = 100;
        run_job(16, 3, 1, 31, 1, 100, 0, -1, 0, 0, 0, 0, 0);   // all outputs 0

        // reset during kernel input, then image input
        run_job(19, 7, 99, 16, 0, 100, 0, 5, 0, 0, 0, 0, 0);
        async_reset;
        run_job(17, 2, 3, 9, 0, 80, 0, -1, 0, 0, 0, 0, 0);
        run_job(23, 4, 77, 15, 0, 100, 0, 60, 0, 0, 0, 0, 0);
        async_reset;
        run_job(16, 5, 33, 14, 0, 100, 0, -1, 0, 0, 0, 0, 0);

        // reset during compute (all input sent, no output yet)
        run_job(24, 9, 13, 15, 0, 100, 0, 165, 0, 0, 0, 0, 0);   // 21 kernel + 144 image words
        repeat (400) @(negedge clk);
        async_reset;
        run_job(18, 3, 45, 13, 0, 100, 0, -1, 0, 0, 0, 0, 0);

        // reset while an output word is waiting
        p_out = 0;
        run_job(16, 2, 201, 14, 0, 100, 0, 65, 0, 0, 0, 0, 0);   // 1 kernel + 64 image words
        while (out_valid !== 1'b1) @(negedge clk);
        repeat (5) @(negedge clk);
        async_reset;
        p_out = 70;
        run_job(33, 6, 91, 17, 0, 90, 0, -1, 0, 0, 0, 0, 0);
        repeat (50) @(negedge clk);

        if (errors == 0) $display("TB_PROTOCOL PASS (%0d jobs completed, %0d cycles)", done_count, cyc);
        else             $display("TB_PROTOCOL FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        #100000000;
        $display("TB_PROTOCOL WATCHDOG TIMEOUT");
        $finish;
    end

endmodule
