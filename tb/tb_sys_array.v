// ============================================================================
// tb_sys_array.v  --  self-checking testbench for sys_array.v + pe.v
//
// Run:  iverilog -g2005 -Wall -I rtl -o sim/out/tb_sys_array \
//                tb/tb_sys_array.v rtl/pe.v rtl/sys_array.v
//       vvp sim/out/tb_sys_array
//
// For every tile (oy0, ox0) of a random N x N image and K x K kernel the
// testbench feeds the array with the sliding-window schedule (L = K + 7):
//   column c, cycle t = kr*L + x + c          : pixel I[oy0+c+kr][ox0+x]
//   row    r, cycle t = kr*L + (r+kc) + r     : weight W[kr][kc],
//                                               w_clr when kr == 0 && kc == 0
// (pixels delayed c cycles per column, weights 2r cycles per row).  Pixels
// outside the image are 0.  Invalid lanes carry random junk.  `t` advances only
// on cycles where en = 1, so random en stalls are tolerated.
// After the last MAC drain_start is pulsed and the 16 drain beats are captured
// with random drain_ready stalls.  Beat b = {shift i = b/2, half h = b%2},
// lane l  <->  output (oy0 + 4h + l, ox0 + 7 - i).
// Checks per tile:
//   * active outputs (inside the valid N-K+1 square) against a direct
//     convolution of the image,
//   * all 64 accumulators against the zero-padded model (edge-tile junk lanes
//     must be deterministic as well),
//   * exactly 16 beats, drain_valid held until accepted, no drain_valid outside
//     a drain, drain_done a single pulse one cycle after the last beat.
// Tiles run back to back without reset (the first tap's w_clr must replace the
// old sums).  Also: the largest legal sum (all 255, K = 16), no X on the
// drain handshake, and an asynchronous reset during a drain.
// ============================================================================
`timescale 1ns/1ps

module tb_sys_array;

    reg         clk;
    reg         rst_n;
    reg         en;
    reg  [7:0]  w_in;
    reg         w_valid;
    reg         w_clr;
    reg         w_last;
    reg         w_lane;
    reg  [63:0] p0_in;
    reg  [63:0] p1_in;
    wire [95:0] drain_acc;
    wire        drain_valid;
    reg         drain_ready;
    wire        drain_done;
    wire        drain_busy;

    sys_array dut (
        .clk(clk), .rst_n(rst_n), .srst_n(rst_n), .en(en),
        .w_in(w_in), .w_valid(w_valid), .w_clr(w_clr),
        .w_last(w_last), .w_lane(w_lane),
        .p0_in(p0_in), .p1_in(p1_in),
        .drain_acc(drain_acc), .drain_valid(drain_valid), .drain_ready(drain_ready),
        .drain_done(drain_done), .drain_busy(drain_busy)
    );

    initial clk = 1'b0;
    always #4 clk = ~clk;

    // ------------------------------------------------------------------------
    // job data and reference
    // ------------------------------------------------------------------------
    integer seed, errors, cyc;
    integer jn, jk, jo, oy0, ox0, lphase, stile;
    reg     cur_lane0;
    reg [7:0] img [0:4095];
    reg [7:0] ker [0:255];
    reg [23:0] gold_pad [0:63];          // [r*8 + c], zero-padded model
    reg [23:0] gold_dir [0:63];          // direct convolution (valid where active)
    reg [23:0] cap      [0:63];          // captured [r*8 + c]

    function [7:0] px;
        input integer y;
        input integer x;
        begin
            if (y < 0 || x < 0 || y >= jn || x >= jn) px = 8'd0;
            else                                       px = img[y * jn + x];
        end
    endfunction

    task new_job;
        input integer n;
        input integer k;
        integer i;
        begin
            jn = n; jk = k; jo = n - k + 1;
            lphase = (k >= 7) ? k : ((k + 8) >> 1);
            stile  = (k * lphase < 16) ? 16 : (k * lphase);
            for (i = 0; i < n * n; i = i + 1) img[i] = $random(seed);
            for (i = 0; i < k * k; i = i + 1) ker[i] = $random(seed);
            $display("job N=%0d K=%0d (O=%0d, L_phase=%0d, S_tile=%0d)", n, k, jo, lphase, stile);
        end
    endtask

    task make_gold;
        integer r, c, kr, kc, a, d;
        begin
            for (r = 0; r < 8; r = r + 1)
                for (c = 0; c < 8; c = c + 1) begin
                    a = 0; d = 0;
                    for (kr = 0; kr < jk; kr = kr + 1)
                        for (kc = 0; kc < jk; kc = kc + 1) begin
                            a = a + px(oy0 + r + kr, ox0 + c + kc) * ker[kr * jk + kc];
                            if ((oy0 + r) < jo && (ox0 + c) < jo)
                                d = d + img[(oy0 + r + kr) * jn + (ox0 + c + kc)] * ker[kr * jk + kc];
                        end
                    gold_pad[r * 8 + c] = a;
                    gold_dir[r * 8 + c] = d;
                end
        end
    endtask

    // ------------------------------------------------------------------------
    // edge feeding for compute cycle index t
    // ------------------------------------------------------------------------
    task set_edges;
        input integer t;
        integer r, kr, kc, x;
        begin
            w_in    = $random(seed);
            w_clr   = $random(seed);
            w_last  = $random(seed);
            w_lane  = $random(seed);
            w_valid = 1'b0;
            p0_in   = {$random(seed), $random(seed)};
            p1_in   = {$random(seed), $random(seed)};

            if (t >= 0) begin
                kr = t / lphase;
                kc = t % lphase;
                if (kr < jk && kc < jk) begin
                    w_valid = 1'b1;
                    w_in    = ker[kr * jk + kc];
                    w_clr   = (kr == 0 && kc == 0);
                    w_last  = (kr == jk - 1 && kc == jk - 1);
                    w_lane  = cur_lane0 ^ (kr & 1);
                end
                for (r = 0; r < 8; r = r + 1) begin
                    for (kr = 0; kr < jk; kr = kr + 1) begin
                        x = t - r - kr * lphase;
                        if (x >= 0 && x < jk + 7) begin
                            if ((cur_lane0 ^ (kr & 1)) == 1'b0)
                                p0_in[8*r +: 8] = px(oy0 + r + kr, ox0 + x);
                            else
                                p1_in[8*r +: 8] = px(oy0 + r + kr, ox0 + x);
                        end
                    end
                end
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // driver (falling edge)
    // ------------------------------------------------------------------------
    integer t_idx, p_en, p_dr;
    reg     feeding;
    reg     feed_cur;      // set by the driver: the inputs driven this cycle belong to compute index t_idx

    always @(negedge clk) begin
        if (rst_n) begin
            feed_cur = feeding;
            if (feeding) begin
                en = (({$random(seed)} % 100) < p_en);
                set_edges(t_idx);
            end else begin
                en = (({$random(seed)} % 100) < 50);        // must be ignored in drain
                set_edges(-1000);                           // all lanes invalid, junk data
            end
            drain_ready = (({$random(seed)} % 100) < p_dr);
        end
    end

    // ------------------------------------------------------------------------
    // monitor (rising edge)
    // ------------------------------------------------------------------------
    integer beat;
    reg     exp_drain, done_expect, done_seen;
    reg     pv_d, pr_d;
    reg [95:0] pd_d;
    integer l;

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst_n) begin
            if (^{drain_valid, drain_done, drain_busy} === 1'bx) begin
                errors = errors + 1;
                $display("ERROR t=%0t: X on a drain output", $time);
            end
            if (feed_cur && en) t_idx = t_idx + 1;

            // drain_done: single pulse right after the 16th beat
            if (done_expect) begin
                if (drain_done !== 1'b1) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: drain_done missing", $time);
                end
                done_expect = 1'b0;
                done_seen   = 1'b1;
            end else if (drain_done !== 1'b0) begin
                errors = errors + 1;
                $display("ERROR t=%0t: unexpected drain_done", $time);
            end

            if (drain_valid && !exp_drain) begin
                errors = errors + 1;
                $display("ERROR t=%0t: drain_valid outside a drain", $time);
            end

            if (drain_valid && drain_ready) begin
                if (beat < 16) begin
                    for (l = 0; l < 4; l = l + 1)
                        cap[(7 - (beat % 8)) * 8 + 4 * (beat / 8) + l] = drain_acc[24*l +: 24];
                end else begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: more than 16 drain beats", $time);
                end
                beat = beat + 1;
                if (beat == 16) begin
                    done_expect = 1'b1;
                    exp_drain   = 1'b0;
                end
            end

            // offered beat must be held until accepted
            if (pv_d && !pr_d && (!drain_valid || drain_acc !== pd_d)) begin
                errors = errors + 1;
                $display("ERROR t=%0t: drain_valid/data not held", $time);
            end
            pv_d = drain_valid; pr_d = drain_ready; pd_d = drain_acc;
        end else begin
            if (cyc > 2 && (drain_valid !== 1'b0 || drain_done !== 1'b0)) begin
                errors = errors + 1;
                $display("ERROR: drain outputs not idle during reset");
            end
        end
    end

    // ------------------------------------------------------------------------
    // one tile
    // ------------------------------------------------------------------------
    task run_tile;
        input integer ty;
        input integer tx;
        input integer pen;
        input integer pdr;
        integer guard, r, c, act_r, act_c, bad, t_end;
        begin
            oy0 = ty; ox0 = tx; p_en = pen; p_dr = pdr;
            act_r = jo - ty; if (act_r > 8) act_r = 8; if (act_r < 0) act_r = 0;   // output rows
            act_c = jo - tx; if (act_c > 8) act_c = 8; if (act_c < 0) act_c = 0;   // output cols
            make_gold;
            for (r = 0; r < 64; r = r + 1) cap[r] = 24'hxxxxxx;   // no stale results
            $display("  tile (oy0=%0d, ox0=%0d): active %0d x %0d, en/drain_ready %0d/%0d%%",
                     ty, tx, act_r, act_c, pen, pdr);

            beat = 0; done_seen = 1'b0; done_expect = 1'b0; exp_drain = 1'b1;
            pv_d = 1'b0; pr_d = 1'b0;
            t_end = (jk - 1) * lphase + (jk - 1) + 23;
            @(negedge clk);
            t_idx = 0; feeding = 1'b1;

            // compute through PE(7,7) completion (drain starts automatically at w_last)
            guard = 0;
            while (!done_seen && guard < 100 * (t_end + 80)) begin
                @(posedge clk);
                if (t_idx >= t_end) begin
                    @(negedge clk);
                    feeding = 1'b0;
                end
                guard = guard + 1;
            end
            @(negedge clk);
            feeding = 1'b0;
            if (!done_seen) begin
                errors = errors + 1;
                $display("ERROR: drain timeout (%0d beats)", beat);
            end
            exp_drain = 1'b0;
            repeat (4) @(posedge clk);
            if (beat != 16) begin
                errors = errors + 1;
                $display("ERROR: %0d drain beats, expected 16", beat);
            end

            // compare
            bad = 0;
            for (r = 0; r < 8; r = r + 1)
                for (c = 0; c < 8; c = c + 1) begin
                    if (cap[r * 8 + c] !== gold_pad[r * 8 + c]) begin
                        bad = bad + 1;
                        if (bad <= 8)
                            $display("ERROR tile (%0d,%0d) PE(r=%0d,c=%0d): got %0d expected %0d (padded model)",
                                     ty, tx, r, c, cap[r * 8 + c], gold_pad[r * 8 + c]);
                    end
                    if ((ty + r) < jo && (tx + c) < jo && cap[r * 8 + c] !== gold_dir[r * 8 + c]) begin
                        bad = bad + 1;
                        $display("ERROR tile (%0d,%0d) out(%0d,%0d): got %0d expected %0d (direct conv)",
                                 ty, tx, ty + r, tx + c, cap[r * 8 + c], gold_dir[r * 8 + c]);
                    end
                end
            errors = errors + bad;
            cur_lane0 = cur_lane0 ^ (jk & 1);
        end
    endtask

    // ------------------------------------------------------------------------
    // main
    // ------------------------------------------------------------------------
    initial begin
        seed = 32'h51570001;
        errors = 0; cyc = 0; t_idx = 0; beat = 0;
        feeding = 1'b0; feed_cur = 1'b0; p_en = 100; p_dr = 100;
        exp_drain = 1'b0; done_expect = 1'b0; done_seen = 1'b0;
        pv_d = 1'b0; pr_d = 1'b0; pd_d = 96'd0;
        jn = 16; jk = 2; jo = 15; oy0 = 0; ox0 = 0; lphase = 5; stile = 16;
        cur_lane0 = 1'b0;
        rst_n = 1'b0; en = 1'b0; drain_ready = 1'b0;
        w_in = 8'd0; w_valid = 1'b0; w_clr = 1'b0; w_last = 1'b0; w_lane = 1'b0;
        p0_in = 64'd0; p1_in = 64'd0;

        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // N = 64, K = 3: full 8x8 tiles and a 6x6 edge tile
        new_job(64, 3);
        run_tile( 0,  0, 100, 100);
        run_tile( 8, 16,  90,  50);
        run_tile(56, 56,  70,  30);
        run_tile(24,  0, 100,  10);

        // N = 64, K = 16: full tiles, 1x8 and 1x1 edge tiles
        new_job(64, 16);
        run_tile( 0,  0, 100, 100);
        run_tile(40, 40,  80,  60);
        run_tile(48, 40,  90,  90);
        run_tile(48, 48, 100,  40);

        // N = 16, K = 16: single output (1x1 active tile)
        new_job(16, 16);
        run_tile( 0,  0, 100, 100);
        run_tile( 0,  0,  60,  30);

        // N = 16, K = 3: O = 14, edge tiles 6x8, 8x6, 6x6
        new_job(16, 3);
        run_tile( 0,  0, 100, 100);
        run_tile( 8,  0,  80,  70);
        run_tile( 0,  8,  80,  70);
        run_tile( 8,  8,  60,  50);

        // smallest image holding exactly one full 8x8 tile with K = 16
        new_job(23, 16);
        run_tile( 0,  0, 100, 100);

        // other kernel sizes
        new_job(16, 2);
        run_tile( 0,  0, 100, 100);
        run_tile( 8,  8,  50,  50);
        new_job(40, 8);
        run_tile(16, 24,  85,  60);
        new_job(37, 5);
        run_tile(24, 24, 100,  80);

        // largest legal accumulator: 256 * 255 * 255 = 16,646,400, twice in a row
        new_job(23, 16);
        for (t_idx = 0; t_idx < 23 * 23; t_idx = t_idx + 1) img[t_idx] = 8'd255;
        for (t_idx = 0; t_idx < 256; t_idx = t_idx + 1)     ker[t_idx] = 8'd255;
        run_tile(0, 0, 100, 100);
        run_tile(0, 0,  70,  40);
        if (cap[0] !== 24'd16646400 || cap[63] !== 24'd16646400) begin
            errors = errors + 1;
            $display("ERROR: largest sum is %0d / %0d", cap[0], cap[63]);
        end

        // asynchronous reset during a drain: drive a quick K=3 tile with drain_ready=0
        new_job(16, 3);
        oy0 = 0; ox0 = 0; p_en = 100; p_dr = 0;
        beat = 0; done_seen = 1'b0; done_expect = 1'b0; exp_drain = 1'b1;
        pv_d = 1'b0; pr_d = 1'b0;
        @(negedge clk);
        t_idx = 0; feeding = 1'b1;
        while (!drain_valid && cyc < 500000) @(negedge clk);
        feeding = 1'b0;
        repeat (3) @(negedge clk);
        if (drain_valid !== 1'b1) begin
            errors = errors + 1;
            $display("ERROR: drain not active before the reset test");
        end
        #1 rst_n = 1'b0;
        #1 if (drain_valid !== 1'b0 || drain_done !== 1'b0 || drain_busy !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: drain outputs not cleared asynchronously");
        end

        if (errors == 0) $display("TB_SYS_ARRAY PASS (%0d cycles)", cyc);
        else             $display("TB_SYS_ARRAY FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        #200000000;
        $display("TB_SYS_ARRAY WATCHDOG TIMEOUT");
        $finish;
    end

endmodule
