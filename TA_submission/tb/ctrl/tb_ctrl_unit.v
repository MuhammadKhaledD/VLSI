// ============================================================================
// tb_ctrl_unit.v  --  unit testbench for ctrl_job + out_buf + shared_mem + out_pack
//
// Tests S5 band-readiness gating, 12-row ring buffering in out_buf + shared_mem
// (slot_busy backpressure + bottom-only fold tile_fold=1), S_BWAIT backpressure
// safety, zero-slack pack_done (O^2 % 4 == 0), O=1, back-to-back odd/even band
// jobs without reset, and async reset recovery (compatible with base & OVERLAPPED).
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

    wire       sync_rst_n;
    rst_sync u_rst_sync (.clk(clk), .rst_n(rst_n), .sync_rst_n(sync_rst_n));

    wire       ready, done;
    wire       accept = start & ready;

    reg  [31:0] ob_wr_data;
    reg         ob_wr_valid;
    wire        ob_wr_ready;
    wire        ob_wr_done, ob_band_wr_done;
    wire        tile_req, tile_ack, tile_fold, tile_last_in_band, band_start;
    wire [5:0]  tile_oy0, tile_ox0;
    wire [3:0]  tile_band_rows, band_rows;

    wire [31:0] ob_pix_data;
    wire [2:0]  ob_pix_cnt;
    wire        ob_pix_valid, ob_band_done;
    wire        op_pix_ready, op_done;
    wire [31:0] out_data;
    wire        out_valid;
    reg         out_ready;

    wire        sm_ob_wr_req, sm_ob_rd_req;
    wire [8:0]  sm_ob_wr_addr, sm_ob_rd_addr;
    wire [31:0] sm_ob_wr_data, sm_ob_rd_data;
    wire [3:0]  sm_ob_wr_wmask;

    reg  [6:0]  job_n_r;
    reg  [4:0]  job_k_r;
    reg  [5:0]  job_o_r;

    always @(posedge clk) begin
        if (!sync_rst_n) begin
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
        .clk               (clk),
        .rst_n             (rst_n),
        .srst_n            (sync_rst_n),
        .accept            (accept),
        .job_n             (job_n_r),
        .job_k             (job_k_r),
        .job_o             (job_o_r),
        .kern_loaded       (kern_loaded),
        .rows_avail        (rows_avail),
        .tile_ack          (tile_ack),
        .band_wr_done      (ob_band_wr_done),
        .band_done         (ob_band_done),
        .pack_done         (op_done),
        .ready             (ready),
        .done              (done),
        .tile_req          (tile_req),
        .tile_oy0          (tile_oy0),
        .tile_ox0          (tile_ox0),
        .tile_fold         (tile_fold),
        .tile_last_in_band (tile_last_in_band),
        .tile_band_rows    (tile_band_rows),
        .band_start        (band_start),
        .band_rows         (band_rows)
    );

    out_buf u_obuf (
        .clk               (clk),
        .rst_n             (rst_n),
        .srst_n            (sync_rst_n),
        .tile_ack          (tile_ack),
        .tile_ox0          (tile_ox0),
        .tile_fold         (tile_fold),
        .tile_last_in_band (tile_last_in_band),
        .tile_band_rows    (tile_band_rows),
        .tile_o_cols       (job_o_r),
        .wr_data           (ob_wr_data),
        .wr_valid          (ob_wr_valid),
        .wr_ready          (ob_wr_ready),
        .wr_done           (ob_wr_done),
        .band_wr_done      (ob_band_wr_done),
        .band_start        (band_start),
        .band_rows         (band_rows),
        .o_cols            (job_o_r),
        .pix_data          (ob_pix_data),
        .pix_cnt           (ob_pix_cnt),
        .pix_valid         (ob_pix_valid),
        .pix_ready         (op_pix_ready),
        .band_done         (ob_band_done),
        .ob_wr_req         (sm_ob_wr_req),
        .ob_wr_addr        (sm_ob_wr_addr),
        .ob_wr_data        (sm_ob_wr_data),
        .ob_wr_wmask       (sm_ob_wr_wmask),
        .ob_rd_req         (sm_ob_rd_req),
        .ob_rd_addr        (sm_ob_rd_addr),
        .ob_rd_data        (sm_ob_rd_data)
    );

    shared_mem u_sm (
        .clk          (clk),
        .rst_n        (rst_n),
        .ob_wr_req    (sm_ob_wr_req),
        .ob_wr_addr   (sm_ob_wr_addr),
        .ob_wr_data   (sm_ob_wr_data),
        .ob_wr_wmask  (sm_ob_wr_wmask),
        .img_wr_req   (1'b0),
        .img_wr_addr  (8'd0),
        .img_wr_data  (32'd0),
        .img_wr_wmask (4'd0),
        .img_wr_gnt   (),
        .k_wr_req     (1'b0),
        .k_wr_addr    (6'd0),
        .k_wr_data    (32'd0),
        .k_wr_wmask   (4'd0),
        .k_wr_gnt     (),
        .ob_rd_req    (sm_ob_rd_req),
        .ob_rd_addr   (sm_ob_rd_addr),
        .ob_rd_data   (sm_ob_rd_data),
        .k_rd_req     (1'b0),
        .k_rd_addr    (6'd0),
        .k_rd_gnt     (),
        .k_rd_data    (),
        .img_rd0_req  (1'b0),
        .img_rd0_addr (8'd0),
        .img_rd0_gnt  (),
        .img_rd0_data (),
        .img_rd1_req  (1'b0),
        .img_rd1_addr (8'd0),
        .img_rd1_gnt  (),
        .img_rd1_data ()
    );

    out_pack u_opack (
        .clk       (clk),
        .rst_n     (rst_n),
        .srst_n    (sync_rst_n),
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
    integer    tile_delay, out_prob, stall_left, long_stall;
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

    // 4-entry tile responder: accepts up to 4 lookahead tiles via tile_req/tile_ack,
    // waits tile_delay cycles after previous tile finishes, then emits 16 row-major
    // drain beats matching sys_array + rescale (r = 7..0, left cols 0..3 then right 4..7)
    // and respects ob_wr_ready backpressure.
    reg [5:0] rq_oy0  [0:3];
    reg [5:0] rq_ox0  [0:3];
    reg       rq_fold [0:3];
    reg [1:0] rq_wr, rq_rd;
    reg [2:0] rq_cnt;
    integer   beat_idx, delay_cnt;

    assign tile_ack = tile_req & (rq_cnt < 3'd4);

    wire wr_adv   = !ob_wr_valid || ob_wr_ready;
    wire pop_tile = (rq_cnt != 3'd0) && (delay_cnt == 0) && wr_adv && (beat_idx == 15);

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (!rst_n) begin
            rq_wr       <= 2'd0;
            rq_rd       <= 2'd0;
            rq_cnt      <= 3'd0;
            beat_idx    <= 0;
            delay_cnt   <= 0;
            ob_wr_valid <= 1'b0;
            ob_wr_data  <= 32'd0;
            held        <= 1'b0;
            done_seen   <= 1'b0;
        end else begin
            // S5 invariant: tile_req/tile_ack must never fire before all needed rows are available
            if (tile_ack) begin
                begin : chk_s5
                    integer req;
                    req = tile_oy0 + cur_k + (tile_fold ? 0 : 7);
                    if (req > cur_n) req = cur_n;
                    if (!kern_loaded || rows_avail < req)
                        fail("tile_ack before kern_loaded and rows_avail >= req");
                end
                rq_oy0[rq_wr]  <= tile_oy0;
                rq_ox0[rq_wr]  <= tile_ox0;
                rq_fold[rq_wr] <= tile_fold;
                rq_wr          <= rq_wr + 2'd1;
                if (rq_cnt == 3'd0 || pop_tile)
                    delay_cnt <= tile_delay;
            end

            rq_cnt <= rq_cnt + {2'b00, tile_ack} - {2'b00, pop_tile};

            // Drive 16 row-major beats per queued tile while honoring wr_ready
            if (wr_adv) begin
                ob_wr_valid <= 1'b0;
                if (rq_cnt != 3'd0) begin
                    if (delay_cnt > 0) begin
                        delay_cnt <= delay_cnt - 1;
                    end else begin
                        begin : mk_beat
                            integer r_idx, h_idx, l, ry, rx;
                            reg [31:0] wd;
                            r_idx = 7 - (beat_idx % 8);
                            h_idx = beat_idx / 8;
                            wd    = 32'd0;
                            for (l = 0; l < 4; l = l + 1) begin
                                if (rq_fold[rq_rd]) begin
                                    ry = rq_oy0[rq_rd];
                                    rx = 8 * r_idx + 4 * h_idx + l;
                                end else begin
                                    ry = rq_oy0[rq_rd] + r_idx;
                                    rx = rq_ox0[rq_rd] + 4 * h_idx + l;
                                end
                                if (ry < cur_o && rx < cur_o)
                                    wd[8*l +: 8] = grid[ry * cur_o + rx];
                                else
                                    wd[8*l +: 8] = 8'hA5; // out-of-bounds poison byte
                            end
                            ob_wr_valid <= 1'b1;
                            ob_wr_data  <= wd;
                            if (beat_idx == 15) begin
                                beat_idx  <= 0;
                                rq_rd     <= rq_rd + 2'd1;
                                delay_cnt <= tile_delay;
                            end else begin
                                beat_idx  <= beat_idx + 1;
                            end
                        end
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
            tile_delay = tdel; out_prob = p_out; long_stall = l_stall;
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
        job_running = 1'b0; ob_wr_valid = 1'b0;
        start = 1'b0; kern_loaded = 1'b0; rows_avail = 7'd0;
        cfg_n = 7'd16; cfg_k = 5'd2; cfg_o = 6'd15;
        rst_n = 1'b0; out_ready = 1'b1;
        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // 1) Zero-slack pack_done cases (O^2 % 4 == 0) with out_ready=1
        run_unit_job(17, 2, 2, 100, 0, 0);   // O = 16 (2 bands, 256 px)
        run_unit_job(26, 3, 2, 100, 0, 0);   // O = 24 (3 bands, 576 px)
        run_unit_job(64, 3, 2, 100, 0, 0);   // O = 62 (8 bands, 3844 px)

        // 2) O = 1 (single pixel) and odd band / bottom-fold cases (O=17, O=49)
        run_unit_job(16, 16, 2, 100, 0, 0);  // O = 1  (1 band, 1 px)
        run_unit_job(19, 3,  2, 100, 0, 0);  // O = 17 (3 bands, band 2 fold=1)
        run_unit_job(64, 16, 2, 100, 0, 0);  // O = 49 (7 bands, band 6 fold=1)

        // 3) Fast compute vs long output backpressure (forces slot_busy & S_BWAIT)
        run_unit_job(64, 2, 1, 100, 0, 0);   // O = 63: compute faster than 504-px stream!
        run_unit_job(32, 3, 1, 50,  1, 0);   // O = 30 + 600-cycle out_ready stalls

        // 4) Progressive S5 rows_avail with compute catching up between bands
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
        repeat (150) @(negedge clk);
        #1 rst_n = 1'b0;
        #1 if (ready !== 1'b0 || done !== 1'b0 || out_valid !== 1'b0)
            fail("async reset did not clear ctrl/output signals");
        job_running = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);
        run_unit_job(20, 4, 2, 100, 0, 0);

        if (errors == 0) $display("TB_CTRL_UNIT PASS (%0d jobs, %0d cycles)", jobs_done, cyc);
        else             $display("TB_CTRL_UNIT FAIL (%0d errors)", errors);
        $finish;
    end

endmodule