// ============================================================================
// tb_edge.v  --  targeted edge cases for conv_accel (Verilog-2005)
//
// Same reference model, monitor and job runner as tb_protocol.  Adds, with
// `force` on conv_accel-internal nets:
//   T1  stalls that interrupt a speculative image read (infl = 1, rsp_take = 0):
//       1..3 cycle feeder stalls (the feeder's en register en_q forced to 0, so
//       the array does not advance, as a late memory would do) while a tile computes
//   T2  a 60-cycle stall window per tile, and 1..8 cycle stalls while the
//       previous tile's drain overlaps the tile (the drain must stall with it)
//   T3  back-to-back jobs, large N then small N, N % 4 != 0, no reset between
//   T4  asynchronous reset while speculative reads are in flight, in the middle
//       of a stalled overlapping drain, with a stall forced, and during the image
//       write; each followed by a clean job
//   Always: no valid lane reaches the array while the feeder is idle (run = 0:
//       the cycles in which a drain steps and flushes the array pipeline), and
//       no compute step (arr_en) while a stall is forced.
//   T5  every image request of every channel is checked: row < N, row <
//       oy0 + c + K, word inside the row, and row < img_rows_avail (S5).
//       (img_mem prints ERROR if two writes ever hit one bank port in a cycle.)
// ============================================================================
`timescale 1ns/1ps

module tb_edge;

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
    reg [31:0] stim [0:1151];
    reg [31:0] expw [0:1023];
    integer    n_in, n_out;

    task fail(input [8*80-1:0] msg);
        begin
            errors = errors + 1;
            if (nerr_shown < 20) $display("ERROR cycle %0d: %0s", cyc, msg);
            nerr_shown = nerr_shown + 1;
            if (errors >= 50) begin                  // broken design: stop early
                $display("TB_EDGE FAIL (%0d errors, stopped)", errors);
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
                    q = (((acc * m) << 1) + (64'd1 << s)) >> (s + 1);   // round half up
                    if (q > 255) q = 255;
                    p = r * o + c;
                    expw[p / 4][8*(p % 4) +: 8] = q[7:0];
                end
        end
    endtask

    // ---- monitor ----------------------------------------------------------
    reg     busy, expect_ready, held, post_rst;
    reg [31:0] held_data;
    integer got_in, got_out, done_count, acc_count;
    reg     done_prev;

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (!rst_n) begin
            if (ready !== 1'b0 || done !== 1'b0 || in_ready !== 1'b0 || out_valid !== 1'b0)
                fail("control output not 0 during reset");
            busy = 1'b0; held = 1'b0; expect_ready = 1'b0; done_prev = 1'b0; post_rst = 1'b1;
        end else begin
            if (^{ready, done, in_ready, out_valid} === 1'bx) fail("X on a control output");
            if (out_valid === 1'b1 && ^out_data === 1'bx)     fail("X on out_data");
            if (busy && ready === 1'b1 && got_in < n_in)      fail("ready high while input remains");
`ifndef OVERLAPPED
            if (busy && ready !== 1'b0)                       fail("ready high while a job runs");
`endif
            if (!busy && !post_rst && ready !== 1'b1)         fail("ready low while idle");
            post_rst = 1'b0;
            if (expect_ready && ready !== 1'b1)               fail("ready not back after done");
            expect_ready = 1'b0;
            if (in_ready === 1'b1 && (!busy || got_in >= n_in))
                fail("in_ready high with no input word expected");
            if (held && (out_valid !== 1'b1 || out_data !== held_data))
                fail("output word not held under back-pressure");
            held      = (out_valid === 1'b1 && !out_ready);
            held_data = out_data;
            if (done === 1'b1) begin
                if (!busy)             fail("done with no job running");
                if (done_prev)         fail("done longer than one cycle");
                if (got_out != n_out)  fail("done before the last output word");
                done_count   = done_count + 1;
                busy         = 1'b0;
                expect_ready = 1'b1;
            end
            done_prev = (done === 1'b1);
            if (in_valid && in_ready === 1'b1) got_in = got_in + 1;
            if (out_valid === 1'b1 && out_ready) begin
                if (!busy || got_out >= n_out)       fail("unexpected output word");
                else if (out_data !== expw[got_out]) fail("wrong output word");
                got_out = got_out + 1;
            end
            if (start && ready === 1'b1) begin
                busy = 1'b1; got_in = 0; got_out = 0; acc_count = acc_count + 1;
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
            $display("TB_EDGE FAIL (no transfer for 100000 cycles, %0d errors)", errors);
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
                 input integer nn, input integer nk, input integer nm, input integer ns);
        integer guard, before;
        begin
            if (!offered) begin
                @(negedge clk);
                acc_ref = acc_count;
                offer_config(n, k, m, s);
                start = 1'b1;
            end
            build_job(n, k, m, s, kind);
            before = done_count;
            while (acc_count == acc_ref) @(negedge clk);
            start = 1'b0;
            offered = 0;
            offer_config($random(seed), $random(seed), $random(seed), $random(seed));
            for (widx = 0; widx < n_in && (stop_words < 0 || widx < stop_words); widx = widx + 1) begin
                if (long_in && (widx % 97) == 50) begin
                    in_valid = 1'b0; in_data = $random(seed);
                    repeat (300) @(negedge clk);
                end
                while (({$random(seed)} % 100) >= p_in) begin
                    in_valid = 1'b0; in_data = $random(seed);
                    @(negedge clk);
                end
                in_valid = 1'b1; in_data = stim[widx];
                @(posedge clk);
                while (in_ready !== 1'b1) @(posedge clk);
                @(negedge clk);
            end
            in_valid = 1'b0; in_data = $random(seed);
`ifndef OVERLAPPED
            if (nn != 0) begin
                acc_ref = acc_count;
                offer_config(nn, nk, nm, ns);
                start   = 1'b1;
                offered = 1;
            end
`endif
            if (stop_words < 0) begin
                guard = 0;
                while (done_count == before && guard < 400000) begin
                    @(negedge clk);
                    guard = guard + 1;
                end
                if (done_count == before) begin
                    fail("job did not finish");
                    $display("TB_EDGE FAIL (%0d errors)", errors);
                    $finish;
                end
            end
`ifdef OVERLAPPED
            if (nn != 0) begin
                acc_ref = acc_count;
                offer_config(nn, nk, nm, ns);
                start   = 1'b1;
                offered = 1;
            end
`endif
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

    // ========================================================================
    // Edge-case additions (tb_edge only)
    // ========================================================================
    // inj_mode bit0: 1..3 cycle stall pulses into the feeder during compute
    //          bit1: one 60-cycle stall window per tile during compute
    //          bit2: 1..8 cycle stalls while a drain overlaps the compute
    // A stall forces the feeder's en register (en_q) to 0: the array does not advance
    // while run = 1.  sim_stall_ok tells the feeder's en check that this is a test stall.
    integer inj_mode;
    integer freeze_left, bp_left;
    reg     in_freeze, in_bp, long_armed, drain_prev;
    integer cnt_pulse, cnt_long, cnt_bp, cnt_bp_cycles, bp_max;
    integer cnt_refused, cnt_refused_stall, cnt_ro_bound;

    task clear_inj;
        begin
            if (in_freeze || in_bp) release dut.u_tile_feeder.en_q;
            in_freeze = 1'b0; in_bp = 1'b0; freeze_left = 0; bp_left = 0;
        end
    endtask

    always @(negedge clk) begin
        if (!rst_n) begin
            clear_inj;
            long_armed = 1'b0;
        end else begin
            if (dut.tile_start === 1'b1) long_armed = 1'b1;

            // ---- stalls into the feeder while a tile computes -----------------------
            if (in_freeze) begin
                freeze_left = freeze_left - 1;
                if (freeze_left <= 0) begin release dut.u_tile_feeder.en_q; in_freeze = 1'b0; end
            end else if (in_bp) begin
                // ---- stall while the previous tile's drain overlaps this tile ----------
                bp_left = bp_left - 1;
                if (bp_left <= 0) begin release dut.u_tile_feeder.en_q; in_bp = 1'b0; end
            end else if (dut.u_tile_feeder.run === 1'b1) begin
                if (inj_mode[2] && dut.u_sys_array.drain_active === 1'b1 &&
                    ({$random(seed)} % 100) < 30) begin
                    bp_left = 1 + ({$random(seed)} % 8);
                    if (bp_left > bp_max) bp_max = bp_left;
                    force dut.u_tile_feeder.en_q = 1'b0; in_bp = 1'b1; cnt_bp = cnt_bp + 1;
                end else if (inj_mode[1] && long_armed && ({$random(seed)} % 100) < 6) begin
                    force dut.u_tile_feeder.en_q = 1'b0; in_freeze = 1'b1; freeze_left = 60;
                    long_armed = 1'b0; cnt_long = cnt_long + 1;
                end else if (inj_mode[0] && ({$random(seed)} % 100) < 15) begin
                    force dut.u_tile_feeder.en_q = 1'b0; in_freeze = 1'b1;
                    freeze_left = 1 + ({$random(seed)} % 3); cnt_pulse = cnt_pulse + 1;
                end
            end
            drain_prev = (dut.u_sys_array.drain_active === 1'b1);
        end
    end

    // no compute step while a stall is forced; no valid lane while the feeder is idle
    // (run = 0: a drain then steps every cycle and flushes the array pipeline);
    // count the drain steps lost to stalls of an overlapping tile
    always @(posedge clk) begin
        if (rst_n === 1'b1 && (in_freeze || in_bp) && dut.arr_en !== 1'b0)
            fail("compute step while a stall is forced");
        if (rst_n === 1'b1 && dut.arr_run === 1'b0 &&
            ((|dut.arr_w_valid) !== 1'b0 || (|dut.arr_p_valid) !== 1'b0))
            fail("valid lane at the array edge while the feeder is idle");
        if (rst_n === 1'b1 && dut.u_sys_array.drain_active === 1'b1 && dut.arr_run === 1'b1 &&
            dut.arr_en === 1'b0)
            cnt_bp_cycles = cnt_bp_cycles + 1;
    end

    // ---- read bounds: every request (granted or not) of every channel -----------
    integer ci;
    always @(posedge clk) begin
        if (rst_n === 1'b1) begin
            for (ci = 0; ci < 8; ci = ci + 1) begin
                if (dut.img_rq_valid[ci] === 1'b1) begin
                    cnt_ro_bound = cnt_ro_bound + 1;
                    if (dut.img_rq_y[6*ci +: 6] >= dut.img_rows_avail)
                        fail("image read row >= rows_avail (not yet written)");
                    if (dut.img_rq_y[6*ci +: 6] >= dut.u_tile_feeder.n_q)
                        fail("read row >= N");
                    if ({dut.img_rq_wx[4*ci +: 4], 2'b00} >= dut.u_tile_feeder.n_q)
                        fail("read word starts beyond column N");
                end
            end
        end
    end

    // a column reads only rows of its window, y0 .. y0 + K - 1 (the feeder's c_ylim): y0 = oy0 + c,
    // or the column's row in a packed last band; the shadow lane reads rows y0 + 1 .. y0 + K - 1
    genvar gr;
    generate
        for (gr = 0; gr < 8; gr = gr + 1) begin : g_rbound
            always @(posedge clk)
                if (rst_n === 1'b1 && dut.img_rq_valid[gr] === 1'b1 &&
                    {1'b0, dut.img_rq_y[6*gr +: 6]} > dut.u_tile_feeder.g_col[gr].c_ylim)
                    fail("read row > the column's last window row (y0 + K - 1)");
        end
    endgenerate

    // ---- speculative reads that land on a word that is still needed -------------
    genvar gi;
    generate
        for (gi = 0; gi < 8; gi = gi + 1) begin : g_cov
            always @(posedge clk) begin
                if (rst_n === 1'b1 && dut.u_tile_feeder.g_col[gi].infl === 1'b1 &&
                    dut.u_tile_feeder.g_col[gi].take === 1'b0) begin
                    cnt_refused = cnt_refused + 1;
                    if (dut.arr_en === 1'b0) cnt_refused_stall = cnt_refused_stall + 1;
                end
            end
        end
    endgenerate

    // wait helper: returns when the condition code is true (1: reads in flight in
    // compute, 2: drain running), at most 300000 cycles
    task wait_state(input integer what);
        integer g;
        reg     hit;
        begin
            g = 0; hit = 1'b0;
            while (!hit && g < 300000) begin
                @(negedge clk);
                g = g + 1;
                if (what == 1) hit = (dut.u_tile_feeder.run === 1'b1) && (|dut.img_rq_valid) &&
                                     (|dut.u_tile_feeder.g_col[3].infl);
                if (what == 2) hit = (dut.u_sys_array.drain_active === 1'b1);
            end
            if (!hit) fail("wait_state timed out");
        end
    endtask

    // stalls are injected below: tell the feeder's en check (after its own time-0 init)
    initial #1 dut.u_tile_feeder.sim_stall_ok = 1'b1;

    initial begin
        seed = 32'h0ED6E5E1; errors = 0; cyc = 0; nerr_shown = 0;
        busy = 0; held = 0; expect_ready = 0; done_prev = 0; done_count = 0; post_rst = 1;
        got_in = 0; got_out = 0; acc_count = 0; offered = 0; acc_ref = 0; n_in = 0; n_out = 0; held_data = 0;
        p_out = 100; long_out = 0; stall_left = 0; widx = 0;
        inj_mode = 0; freeze_left = 0; bp_left = 0; in_freeze = 0; in_bp = 0; long_armed = 0; drain_prev = 0;
        cnt_pulse = 0; cnt_long = 0; cnt_bp = 0; cnt_bp_cycles = 0; bp_max = 0;
        cnt_refused = 0; cnt_refused_stall = 0; cnt_ro_bound = 0;
        start = 1'b1; in_valid = 1'b1; in_data = 32'hFFFFFFFF; out_ready = 1'b1;
        offer_config(16, 2, 1, 0);
        rst_n = 1'b1;
        #2 rst_n = 1'b0;
        repeat (4) @(negedge clk);
        start = 1'b0; in_valid = 1'b0;
        rst_n = 1'b1;
        repeat (3) @(negedge clk);

        // ---- T3: back to back, large N then small N, N % 4 != 0, no reset ---------
        $display("TB_EDGE T3 back-to-back large -> small");
        p_out = 100;
        run_job(63,  7, 155, 20, 0, 100, 0, -1,   17,  3,  77, 15);
        run_job(17,  3,  77, 15, 0, 100, 0, -1,   64,  4, 200, 18);
        run_job(64,  4, 200, 18, 0, 100, 0, -1,   18,  2,   9,  7);
        run_job(18,  2,   9,  7, 0, 100, 0, -1,   61,  5, 133, 19);
        run_job(61,  5, 133, 19, 0,  70, 0, -1,   19,  3, 255, 24);
        run_job(19,  3, 255, 24, 0, 100, 0, -1,   30, 16,  91, 22);
        run_job(30, 16,  91, 22, 0, 100, 0, -1,   17,  2,   1,  0);
        run_job(17,  2,   1,  0, 0, 100, 0, -1,    0,  0,   0,  0);

        // ---- T1 + T2: stalls into the feeder, long stall windows, overlapped-drain stalls
        $display("TB_EDGE T1/T2 stall injection, long stall windows, overlapped-drain stalls");
        inj_mode = 7;
        run_job(24,  5, 172, 19, 0, 100, 0, -1,   40,  7, 155, 20);
        run_job(40,  7, 155, 20, 0,  90, 0, -1,   21, 16, 138, 22);
        run_job(21, 16, 138, 22, 0, 100, 0, -1,   17,  3,   1,  0);
        run_job(17,  3,   1,  0, 1, 100, 0, -1,    0,  0,   0,  0);
        inj_mode = 0;

        // ---- T4: reset while reads are in flight (compute), during the drain, ---
        //          during the image write, each followed by a clean job
        $display("TB_EDGE T4 mid-job resets");
        inj_mode = 4;                                   // reset inside a stalled overlapping drain
        run_job(32,  6,  91, 17, 0, 100, 0, 100000,   0, 0, 0, 0);
        wait_state(2);
        repeat (20) @(negedge clk);
        async_reset;
        inj_mode = 0;
        run_job(23,  4,  77, 15, 0, 100, 0, -1,   0, 0, 0, 0);

        run_job(40,  9,  13, 15, 0, 100, 0, 100000,   0, 0, 0, 0);
        wait_state(1);
        async_reset;                                    // speculative reads in flight
        run_job(18,  3,  45, 13, 0, 100, 0, -1,   0, 0, 0, 0);

        inj_mode = 3;
        run_job(26,  5, 200, 18, 0, 100, 0, 100000,   0, 0, 0, 0);
        wait_state(1);
        inj_mode = 0;
        force dut.u_tile_feeder.en_q = 1'b0; in_freeze = 1'b1; freeze_left = 1000;
        repeat (7) @(negedge clk);
        async_reset;                                    // reset while a stall is forced
        run_job(19,  4,  99, 16, 0, 100, 0, -1,   0, 0, 0, 0);

        run_job(21,  6,  50, 12, 0, 100, 0,  40,   0, 0, 0, 0);   // reset during the image write
        async_reset;
        run_job(22,  2,  17, 11, 0, 100, 0, -1,   0, 0, 0, 0);
        repeat (50) @(negedge clk);

        // ---- verdict ---------------------------------------------------------------
        $display("TB_EDGE coverage: stall pulses=%0d long windows=%0d, overlapped-drain stalls=%0d (longest %0d), drain cycles stalled with the next tile=%0d, refused reads=%0d (%0d with en=0), checked read requests=%0d",
                 cnt_pulse, cnt_long, cnt_bp, bp_max, cnt_bp_cycles, cnt_refused, cnt_refused_stall, cnt_ro_bound);
        if (cnt_pulse == 0 || cnt_long == 0 || cnt_bp == 0 || cnt_bp_cycles == 0 ||
            cnt_refused_stall == 0 || cnt_ro_bound == 0) begin
            errors = errors + 1;
            $display("ERROR: an injector or a check was never exercised");
        end
        if (errors == 0) $display("TB_EDGE PASS (%0d jobs completed, %0d cycles)", done_count, cyc);
        else             $display("TB_EDGE FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        #400000000;
        $display("TB_EDGE WATCHDOG TIMEOUT");
        $finish;
    end

endmodule
