// ============================================================================
// tb_ctrl_unit.v  --  unit testbench for ctrl_job + out_buf + out_pack
//
// Tests S5 band-readiness gating, S6 ping-pong buffering inside out_buf,
// S_BWAIT backpressure safety, zero-slack pack_done (O^2 % 4 == 0), O=1,
// back-to-back odd/even band jobs without reset, and async reset recovery.
// The tile responder models feeder + array + rescale: drain_start a compute
// time after tile_start, then the 16 east-drain beats (row-major words) with a
// random latency and random gaps, written while the next tile computes; the
// next drain_start never comes before the previous tile's last beat (as in the
// array, where a tile is longer than its drain).
// ============================================================================
`timescale 1ns/1ps

module tb_ctrl_unit;

    reg        clk, rst_n;
    reg        start;
    reg  [6:0] cfg_n;
    reg  [4:0] cfg_k;
    reg  [5:0] cfg_o;
    reg        kern_loaded;
    reg  [6:0] rows_avail;

    wire       ready, done;
    wire       accept = start & ready;

    reg  [31:0] ob_wr_data;
    reg         ob_wr_valid;
    wire        ob_wr_done;
    reg         drain_start;
    wire        tile_start, band_start;
    wire [5:0]  tile_oy0, tile_ox0;
    wire [1:0]  tile_pk;
    wire [3:0]  band_rows;

    wire [31:0] ob_pix_data;
    wire [2:0]  ob_pix_cnt;
    wire        ob_pix_valid, ob_band_done;
    wire        op_pix_ready, op_done;
    wire [31:0] out_data;
    wire        out_valid;
    reg         out_ready;

    reg  [6:0]  job_n_r;
    reg  [4:0]  job_k_r;
    reg  [5:0]  job_o_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            job_n_r <= 7'd0;
            job_k_r <= 5'd0;
            job_o_r <= 6'd0;
        end else if (accept) begin
            job_n_r <= cfg_n;
            job_k_r <= cfg_k;
            job_o_r <= cfg_o;
        end
    end

    ctrl_job u_ctrl (
        .clk         (clk),
        .rst_n       (rst_n),
        .accept      (accept),
        .job_n       (job_n_r),
        .job_k       (job_k_r),
        .job_o       (job_o_r),
        .kern_loaded (kern_loaded),
        .rows_avail  (rows_avail),
        .drain_start (drain_start),
        .wr_done     (ob_wr_done),
        .band_done   (ob_band_done),
        .pack_done   (op_done),
        .ready       (ready),
        .done        (done),
        .tile_start  (tile_start),
        .tile_oy0    (tile_oy0),
        .tile_ox0    (tile_ox0),
        .tile_pk     (tile_pk),
        .band_start  (band_start),
        .band_rows   (band_rows)
    );

    out_buf u_obuf (
        .clk        (clk),
        .rst_n      (rst_n),
        .drain_start(drain_start),
        .tile_ox0   (tile_ox0),
        .tile_pk    (tile_pk),
        .wr_data    (ob_wr_data),
        .wr_valid   (ob_wr_valid),
        .wr_done    (ob_wr_done),
        .band_start (band_start),
        .band_rows  (band_rows),
        .o_cols     (job_o_r),
        .pix_data   (ob_pix_data),
        .pix_cnt    (ob_pix_cnt),
        .pix_valid  (ob_pix_valid),
        .pix_ready  (op_pix_ready),
        .band_done  (ob_band_done)
    );

    out_pack u_opack (
        .clk       (clk),
        .rst_n     (rst_n),
        .job_start (accept),
        .cfg_o     (cfg_o),
        .pix_data  (ob_pix_data),
        .pix_cnt   (ob_pix_cnt),
        .pix_valid (ob_pix_valid),
        .pix_ready (op_pix_ready),
        .out_data  (out_data),
        .out_valid (out_valid),
        .out_ready (out_ready),
        .pack_done (op_done)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, errors, cyc, jobs_done;
    reg [7:0]  grid [0:4095];
    reg [31:0] expw [0:1023];
    integer    cur_n, cur_k, cur_o, n_out, got_out;
    integer    tile_delay, out_prob, stall_left, long_stall, gap_prob;
    reg        job_running, held;
    reg [31:0] held_data;
    reg        done_seen;

    task fail(input [8*80-1:0] msg);
        begin
            errors = errors + 1;
            $display("ERROR cycle %0d: %0s", cyc, msg);
            if (errors >= 30) begin
                $display("TB_CTRL_UNIT FAIL (%0d errors, aborted)", errors);
                $finish;
            end
        end
    endtask

    // Tile responder.  Compute side: drain_start `tile_delay` cycles after
    // tile_start (not before the previous tile's beats are all written).  Write
    // side: after a random latency of 0..4 cycles, 16 beats in the array's east
    // drain order, with random gaps (array stalls):
    //   beat b: s = b/2, h = b%2, lane l, array column c = 7 - s ->
    //     output (oy0 + c mod hh, ox0 + 8 * (c div hh) + 4*h + l), hh = 2^(3-pk)
    //   (pk = 0: output (oy0 + 7 - s, ox0 + 4*h + l); pk > 0: packed band)
    integer beat_idx, delay_cnt, wlat;
    reg     tile_pend, wr_pend;
    reg [5:0] lat_oy0, lat_ox0, w_oy0, w_ox0;
    reg [1:0] lat_pk, w_pk;

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (!rst_n) begin
            tile_pend <= 1'b0;
            wr_pend   <= 1'b0;
            beat_idx  <= 0;
            delay_cnt <= 0;
            wlat      <= 0;
            drain_start <= 1'b0;
            ob_wr_valid <= 1'b0;
            ob_wr_data  <= 32'd0;
            held        <= 1'b0;
            done_seen   <= 1'b0;
        end else begin
            // S5 invariant: tile_start must never fire before all needed rows are available
            if (tile_start) begin
                begin : chk_s5
                    integer req;
                    req = tile_oy0 + cur_k + 7;
                    if (req > cur_n) req = cur_n;
                    if (!kern_loaded || rows_avail < req)
                        fail("tile_start before kern_loaded and rows_avail >= req");
                end
                if (tile_pend) fail("tile_start while the previous tile computes");
                tile_pend <= 1'b1;
                lat_oy0   <= tile_oy0;
                lat_ox0   <= tile_ox0;
                lat_pk    <= tile_pk;
                delay_cnt <= tile_delay;
            end

            // compute side: drain_start after the compute time
            drain_start <= 1'b0;
            if (tile_pend && !tile_start) begin
                if (delay_cnt > 0) begin
                    delay_cnt <= delay_cnt - 1;
                end else if (!wr_pend) begin
                    drain_start <= 1'b1;
                    tile_pend   <= 1'b0;
                    wr_pend     <= 1'b1;
                    beat_idx    <= 0;
                    wlat        <= {$random(seed)} % 5;
                    w_oy0       <= lat_oy0;
                    w_ox0       <= lat_ox0;
                    w_pk        <= lat_pk;
                end
            end

            // write side: 16 beats
            ob_wr_valid <= 1'b0;
            if (wr_pend) begin
                if (wlat > 0) begin
                    wlat <= wlat - 1;
                end else if (({$random(seed)} % 100) >= gap_prob) begin
                    begin : mk_beat
                        integer bs, bh, l, ry, rx, ac, hh;
                        reg [31:0] wd;
                        bs = beat_idx / 2;
                        bh = beat_idx % 2;
                        ac = 7 - bs;
                        hh = 8 >> w_pk;
                        wd = 32'd0;
                        for (l = 0; l < 4; l = l + 1) begin
                            ry = w_oy0 + (ac % hh);
                            rx = w_ox0 + 8 * (ac / hh) + 4 * bh + l;
                            if (ry < cur_o && rx < cur_o)
                                wd[8*l +: 8] = grid[ry * cur_o + rx];
                            else
                                wd[8*l +: 8] = 8'hA5; // out-of-bounds poison byte
                        end
                        ob_wr_valid <= 1'b1;
                        ob_wr_data  <= wd;
                        if (beat_idx == 15) wr_pend  <= 1'b0;
                        else                beat_idx <= beat_idx + 1;
                    end
                end
            end

            // Output monitor
            if (held && (out_valid !== 1'b1 || out_data !== held_data))
                fail("out_valid/out_data violated backpressure");
            held      <= (out_valid === 1'b1 && !out_ready);
            held_data <= out_data;

            if (out_valid && out_ready) begin
                if (!job_running || got_out >= n_out)
                    fail("unexpected output word");
                else if (out_data !== expw[got_out])
                    fail("output word mismatch");
                got_out = got_out + 1;
            end

            if (done) begin
                if (!job_running || got_out != n_out)
                    fail("done at wrong time");
                done_seen   = 1'b1;
                job_running = 1'b0;
                jobs_done   = jobs_done + 1;
            end
        end
    end

    // out_ready driver
    always @(negedge clk) begin
        if (!rst_n) begin
            out_ready <= 1'b1;
            stall_left = 0;
        end else if (stall_left > 0) begin
            stall_left = stall_left - 1;
            out_ready <= 1'b0;
        end else if (long_stall && out_valid && ({$random(seed)} % 100) < 4) begin
            stall_left = 600;
            out_ready <= 1'b0;
        end else begin
            out_ready <= (({$random(seed)} % 100) < out_prob);
        end
    end

    task prep_job(input integer n, input integer k, input integer tdel, input integer p_out, input integer l_stall);
        integer r, c, p;
        begin
            cur_n = n; cur_k = k; cur_o = n - k + 1;
            // compute time of a tile: K*(K+7)+7 >= 25 steps for K >= 2 (24 cycles
            // from tile_start to drain_start at the least), plus the given extra
            tile_delay = 23 + tdel; out_prob = p_out; long_stall = l_stall;
            n_out = (cur_o * cur_o + 3) / 4;
            for (r = 0; r < cur_o; r = r + 1)
                for (c = 0; c < cur_o; c = c + 1)
                    grid[r * cur_o + c] = $random(seed);
            for (r = 0; r < n_out; r = r + 1) expw[r] = 32'd0;
            for (r = 0; r < cur_o; r = r + 1)
                for (c = 0; c < cur_o; c = c + 1) begin
                    p = r * cur_o + c;
                    expw[p / 4][8*(p % 4) +: 8] = grid[p];
                end
        end
    endtask

    task run_unit_job(input integer n, input integer k, input integer tdel,
                      input integer p_out, input integer l_stall, input integer slow_rows);
        integer r, guard;
        begin
            prep_job(n, k, tdel, p_out, l_stall);
            @(negedge clk);
            cfg_n = n; cfg_k = k; cfg_o = cur_o;
            kern_loaded = 1'b0; rows_avail = 7'd0;
            got_out = 0; done_seen = 1'b0; job_running = 1'b1;
            start = 1'b1;
            @(posedge clk);
            while (!ready) @(posedge clk);
            @(negedge clk);
            start = 1'b0;

            if (slow_rows) begin
                repeat (15) @(negedge clk);
                kern_loaded = 1'b1;
                for (r = 1; r <= n; r = r + 1) begin
                    repeat (8) @(negedge clk);
                    rows_avail = r;
                end
            end else begin
                kern_loaded = 1'b1;
                rows_avail  = n;
            end

            guard = 0;
            while (!done_seen && guard < 100000) begin
                @(negedge clk);
                guard = guard + 1;
            end
            if (!done_seen) fail("job hung (watchdog)");
        end
    endtask

    initial begin
        seed = 32'hC0117E57; errors = 0; cyc = 0; jobs_done = 0;
        job_running = 1'b0; tile_pend = 1'b0; wr_pend = 1'b0; ob_wr_valid = 1'b0;
        drain_start = 1'b0; gap_prob = 0;
        start = 1'b0; kern_loaded = 1'b0; rows_avail = 7'd0;
        cfg_n = 7'd16; cfg_k = 5'd2; cfg_o = 6'd15;
        rst_n = 1'b0; out_ready = 1'b1;
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // 1) Zero-slack pack_done cases (O^2 % 4 == 0) with out_ready=1
        gap_prob = 0;
        run_unit_job(17, 2, 1, 100, 0, 0);   // O = 16 (2 bands, 256 px)
        run_unit_job(26, 3, 1, 100, 0, 0);   // O = 24 (3 bands, 576 px)
        run_unit_job(64, 3, 1, 100, 0, 0);   // O = 62 (8 bands, 3844 px)

        // 2) O = 1 (single pixel) and odd band counts / odd pixel counts, beat gaps
        gap_prob = 30;
        run_unit_job(16, 16, 1, 100, 0, 0);  // O = 1  (1 band, 1 px)
        run_unit_job(19, 3,  1, 100, 0, 0);  // O = 17 (3 bands, 289 px)
        run_unit_job(18, 2,  5, 100, 0, 0);  // O = 17 (last word of a row: 1 px)
        run_unit_job(21, 3,  9, 100, 0, 0);  // O = 19 (3 px)
        run_unit_job(29, 2,  0, 100, 0, 0);  // O = 28 (row = 7 words)

        // 3) Fast compute vs output backpressure (forces S_BWAIT on prev band)
        gap_prob = 0;
        run_unit_job(64, 2, 0, 30, 0, 0);    // O = 63, out_ready 30%
        gap_prob = 20;
        run_unit_job(32, 3, 0, 50, 1, 0);    // O = 30 + 600-cycle out_ready stalls

        // 4) Progressive S5 rows_avail with compute catching up between bands
        gap_prob = 10;
        run_unit_job(32, 5, 2, 100, 0, 1);   // O = 28, progressive rows_avail
        run_unit_job(64, 16, 2, 80, 0, 1);   // O = 49, progressive rows_avail

        // 5) Mid-stream async reset during S_BWAIT, then clean job
        prep_job(32, 2, 1, 0, 0);
        @(negedge clk);
        cfg_n = 32; cfg_k = 2; cfg_o = 31;
        got_out = 0; done_seen = 1'b0; job_running = 1'b1;
        start = 1'b1; kern_loaded = 1'b1; rows_avail = 32;
        @(posedge clk);
        while (!ready) @(posedge clk);
        @(negedge clk);
        start = 1'b0;
        repeat (600) @(negedge clk);
        if (u_ctrl.st !== 3'd5) fail("reset test: ctrl_job not in S_BWAIT");
        #1 rst_n = 1'b0;
        #1 if (ready !== 1'b0 || done !== 1'b0 || out_valid !== 1'b0)
            fail("async reset did not clear ctrl/output signals");
        job_running = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        run_unit_job(20, 4, 2, 100, 0, 0);

        if (errors == 0) $display("TB_CTRL_UNIT PASS (%0d jobs, %0d cycles)", jobs_done, cyc);
        else             $display("TB_CTRL_UNIT FAIL (%0d errors)", errors);
        $finish;
    end

endmodule
