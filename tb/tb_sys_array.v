// ============================================================================
// tb_sys_array.v  --  self-checking testbench for sys_array.v + pe.v
//
// Run:  iverilog -g2005 -Wall -I rtl -o sim/out/tb_sys_array \
//                tb/tb_sys_array.v rtl/pe.v rtl/sys_array.v
//       vvp sim/out/tb_sys_array
//
// The array is fed exactly like tile_feeder.v does it (schedule "v2",
// L = K + 7, t counts `en` cycles):
//   weights: ONE stream on all 8 row lanes in the same cycle; at index t,
//            phase kr = t / L, s = t % L, a weight is valid for 7 <= s <= K+6:
//            W[kr][K+6-s], w_clr on the first one (kr = 0, s = 7)
//   pixels : column c at its own index u = t - c (0 <= u < K*L): kr = u / L,
//            tau = u % L, pixel I[oy0 + c + kr][ox0 + L-1-tau], 0 outside the
//            image
// Invalid lanes carry random junk.  `run` is 1 while a tile is fed; `en` is 1
// on random cycles of it (stalls).  After the last index (t = K*L + 6)
// drain_start is pulsed with run = 0, and the next tile is started after a
// gap of >= 1 more run = 0 cycles (the controller's minimum is 1), so its
// compute overlaps the drain of the previous tile.
// Drain beats are captured whenever drain_valid = 1 (drain_ready is tied to 1,
// as in the chip): beat b = 2s + h, lane l  <->  PE(4h + l, 7 - s)
//                                       =  output (oy0 + 7 - s, ox0 + 4h + l).
// Checks:
//   * every cycle: drain_valid == (drain in progress) & (en | ~run), so the
//     drain steps on every idle cycle and on every `en` cycle of the next tile,
//   * exactly 16 beats per drain, drain_done a single pulse one cycle after the
//     16th beat, no X on the drain outputs,
//   * all 64 sums of every tile against the zero-padded model and the active
//     outputs (inside the valid N-K+1 square) against a direct convolution,
//   * the array's own simulation checks (a tap in column c before beat 2c+1 of
//     the drain, a drain_start during a drain) print ERROR, which fails the run.
// Tiles run back to back without reset (the first tap's w_clr must replace the
// old sums), the job (N, K, image, kernel) may change while a drain is still in
// progress, plus the largest legal sum (all 255, K = 16) and an asynchronous
// reset during a drain.
// ============================================================================
`timescale 1ns/1ps

module tb_sys_array;

    reg         clk;
    reg         rst_n;
    reg         en;
    reg         run;
    reg  [63:0] w_in;
    reg  [7:0]  w_valid;
    reg  [7:0]  w_clr;
    reg  [63:0] p_in;
    reg  [7:0]  p_valid;
    reg         drain_start;
    wire [95:0] drain_acc;
    wire        drain_valid;
    wire        drain_done;

    sys_array dut (
        .clk(clk), .rst_n(rst_n), .en(en), .run(run),
        .w_in(w_in), .w_valid(w_valid), .w_clr(w_clr),
        .p_in(p_in), .p_valid(p_valid),
        .w_sw(8'h00), .s_in(64'd0), .s_en(8'h00),   // shadow chain unused (normal schedule)
        .drain_start(drain_start),
        .drain_acc(drain_acc), .drain_valid(drain_valid), .drain_ready(1'b1),
        .drain_done(drain_done)
    );

    initial clk = 1'b0;
    always #4 clk = ~clk;

    // ------------------------------------------------------------------------
    // job data and reference
    // ------------------------------------------------------------------------
    integer seed, errors, cyc, tiles, i;
    integer jn, jk, jo, oy0, ox0, kL;
    reg [7:0] img [0:4095];
    reg [7:0] ker [0:255];
    // tile being computed (c): references, geometry
    reg [23:0] gold_pad [0:63];          // [c*8 + r], zero-padded model
    reg [23:0] gold_dir [0:63];          // direct convolution (valid where active)
    // tile being drained (d): copied at drain_start
    reg [23:0] dgold_pad [0:63];
    reg [23:0] dgold_dir [0:63];
    integer    d_oy0, d_ox0, d_jo;
    reg [23:0] cap [0:63];               // captured [c*8 + r]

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
        integer q;
        begin
            jn = n; jk = k; jo = n - k + 1; kL = k * (k + 7);
            for (q = 0; q < n * n; q = q + 1) img[q] = $random(seed);
            for (q = 0; q < k * k; q = q + 1) ker[q] = $random(seed);
            $display("job N=%0d K=%0d (O=%0d)", n, k, jo);
        end
    endtask

    task make_gold;
        integer c, r, kr, kc, a, d;
        begin
            for (c = 0; c < 8; c = c + 1)
                for (r = 0; r < 8; r = r + 1) begin
                    a = 0; d = 0;
                    for (kr = 0; kr < jk; kr = kr + 1)
                        for (kc = 0; kc < jk; kc = kc + 1) begin
                            a = a + px(oy0 + c + kr, ox0 + r + kc) * ker[kr * jk + kc];
                            if ((oy0 + c) < jo && (ox0 + r) < jo)
                                d = d + img[(oy0 + c + kr) * jn + (ox0 + r + kc)] * ker[kr * jk + kc];
                        end
                    gold_pad[c * 8 + r] = a;
                    gold_dir[c * 8 + r] = d;
                end
        end
    endtask

    // ------------------------------------------------------------------------
    // edge values for compute index t (schedule v2); t < 0: all lanes invalid
    // ------------------------------------------------------------------------
    task set_edges;
        input integer t;
        integer c, u, kr, tau, s, L;
        reg [7:0] wv;
        begin
            L = jk + 7;
            // junk on every lane, then overwrite the valid ones
            w_in    = {$random(seed), $random(seed)};
            p_in    = {$random(seed), $random(seed)};
            w_clr   = $random(seed);
            w_valid = 8'd0;
            p_valid = 8'd0;
            if (t >= 0 && t < kL) begin
                kr = t / L;
                s  = t % L;
                if (s >= 7) begin
                    wv      = ker[kr * jk + (jk + 6 - s)];
                    w_in    = {8{wv}};
                    w_valid = 8'hFF;
                    w_clr   = (kr == 0 && s == 7) ? 8'hFF : 8'h00;
                end
            end
            for (c = 0; c < 8; c = c + 1) begin
                u = t - c;
                if (t >= 0 && u >= 0 && u < kL) begin
                    kr  = u / L;
                    tau = u % L;
                    p_valid[c]     = 1'b1;
                    p_in[8*c +: 8] = px(oy0 + c + kr, ox0 + L - 1 - tau);
                end
            end
        end
    endtask

    // idle cycle: feeder not running (all lanes invalid)
    task idle_cycle;
        begin
            @(negedge clk);
            run = 1'b0; en = 1'b0; drain_start = 1'b0;
            set_edges(-1000);
        end
    endtask

    // ------------------------------------------------------------------------
    // monitor (rising edge): drain stepping, capture, compare
    // ------------------------------------------------------------------------
    integer beat;
    reg     exp_active, done_expect;
    integer drains_checked;
    integer l, c2, r2, bad;

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst_n) begin
            if (^{drain_valid, drain_done} === 1'bx) begin
                errors = errors + 1;
                $display("ERROR t=%0t: X on a drain output", $time);
            end
            // the drain steps on idle cycles and on en cycles
            if (drain_valid !== (exp_active & (en | ~run))) begin
                errors = errors + 1;
                $display("ERROR t=%0t: drain_valid=%b, expected %b (beat %0d, en=%b run=%b)",
                         $time, drain_valid, exp_active & (en | ~run), beat, en, run);
            end
            // drain_done: single pulse right after the 16th beat
            if (done_expect) begin
                if (drain_done !== 1'b1) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: drain_done missing", $time);
                end
                done_expect = 1'b0;
            end else if (drain_done !== 1'b0) begin
                errors = errors + 1;
                $display("ERROR t=%0t: unexpected drain_done", $time);
            end

            if (drain_valid && exp_active) begin
                for (l = 0; l < 4; l = l + 1)
                    cap[(7 - beat / 2) * 8 + 4 * (beat % 2) + l] = drain_acc[24*l +: 24];
                beat = beat + 1;
                if (beat == 16) begin
                    exp_active  = 1'b0;
                    done_expect = 1'b1;
                    // compare the whole tile
                    bad = 0;
                    for (c2 = 0; c2 < 8; c2 = c2 + 1)
                        for (r2 = 0; r2 < 8; r2 = r2 + 1) begin
                            if (cap[c2 * 8 + r2] !== dgold_pad[c2 * 8 + r2]) begin
                                bad = bad + 1;
                                if (bad <= 8)
                                    $display("ERROR tile (%0d,%0d) PE(r=%0d,c=%0d): got %0d expected %0d (padded model)",
                                             d_oy0, d_ox0, r2, c2, cap[c2 * 8 + r2], dgold_pad[c2 * 8 + r2]);
                            end
                            if ((d_oy0 + c2) < d_jo && (d_ox0 + r2) < d_jo &&
                                cap[c2 * 8 + r2] !== dgold_dir[c2 * 8 + r2]) begin
                                bad = bad + 1;
                                $display("ERROR tile (%0d,%0d) out(%0d,%0d): got %0d expected %0d (direct conv)",
                                         d_oy0, d_ox0, d_oy0 + c2, d_ox0 + r2, cap[c2 * 8 + r2], dgold_dir[c2 * 8 + r2]);
                            end
                        end
                    errors = errors + bad;
                    drains_checked = drains_checked + 1;
                end
            end

            if (drain_start) begin
                if (exp_active) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: TB issued drain_start during a drain", $time);
                end
                exp_active = 1'b1;
                beat = 0;
            end
        end else begin
            if (cyc > 2 && (drain_valid !== 1'b0 || drain_done !== 1'b0)) begin
                errors = errors + 1;
                $display("ERROR: drain outputs not idle during reset");
            end
        end
    end

    // ------------------------------------------------------------------------
    // one tile: gap idle cycles, feed with en stalls, drain_start
    // ------------------------------------------------------------------------
    task run_tile;
        input integer ty;
        input integer tx;
        input integer pen;      // % of fed cycles with en = 1
        input integer gap;      // idle cycles before the tile (>= 1 after a drain_start)
        integer t, g;
        begin
            oy0 = ty; ox0 = tx;
            make_gold;
            tiles = tiles + 1;
            $display("  tile (oy0=%0d, ox0=%0d) K=%0d: en %0d%%, gap %0d", ty, tx, jk, pen, gap);
            for (g = 0; g < gap; g = g + 1) idle_cycle;
            t = 0;
            while (t <= kL + 6) begin
                @(negedge clk);
                run = 1'b1; drain_start = 1'b0;
                en  = (({$random(seed)} % 100) < pen);
                set_edges(t);
                if (en) t = t + 1;
            end
            // the cycle after the last index: drain_start, feeder idle.  The tile's
            // references move to the drain side now (the caller may start a new
            // job and tile before the drain_start edge).
            @(negedge clk);
            run = 1'b0; en = 1'b0; drain_start = 1'b1;
            set_edges(-1000);
            for (g = 0; g < 64; g = g + 1) begin
                dgold_pad[g] = gold_pad[g];
                dgold_dir[g] = gold_dir[g];
                cap[g]       = 24'hxxxxxx;          // no stale results
            end
            d_oy0 = oy0; d_ox0 = ox0; d_jo = jo;
        end
    endtask

    task wait_drain;          // let the last drain finish
        integer g;
        begin
            g = 0;
            idle_cycle;
            while ((exp_active || done_expect) && g < 100) begin
                idle_cycle;
                g = g + 1;
            end
            if (exp_active) begin
                errors = errors + 1;
                $display("ERROR: drain did not finish (%0d beats)", beat);
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // main
    // ------------------------------------------------------------------------
    integer rn, rk, rty, rtx, rpen, rgap, nt;
    initial begin
        seed = 32'h51570002;
        errors = 0; cyc = 0; tiles = 0; drains_checked = 0; beat = 0;
        exp_active = 1'b0; done_expect = 1'b0;
        jn = 16; jk = 2; jo = 15; oy0 = 0; ox0 = 0; kL = 18;
        d_oy0 = 0; d_ox0 = 0; d_jo = 0;
        rst_n = 1'b0; en = 1'b0; run = 1'b0; drain_start = 1'b0;
        w_in = 64'd0; p_in = 64'd0; w_valid = 8'd0; w_clr = 8'd0; p_valid = 8'd0;

        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // N = 64, K = 3: full 8x8 tiles and a 6x6 edge tile, back to back (gap 1)
        new_job(64, 3);
        run_tile( 0,  0, 100, 1);
        run_tile( 8, 16,  90, 1);
        run_tile(56, 56,  70, 1);
        run_tile(24,  0, 100, 2);

        // N = 64, K = 16: full tiles, 1x8 and 1x1 edge tiles
        new_job(64, 16);
        run_tile( 0,  0, 100, 1);
        run_tile(40, 40,  80, 1);
        run_tile(48, 40,  90, 3);
        run_tile(48, 48, 100, 1);

        // N = 16, K = 16: single output (1x1 active tile)
        new_job(16, 16);
        run_tile( 0,  0, 100, 1);
        run_tile( 0,  0,  60, 1);

        // N = 16, K = 3: O = 14, edge tiles 6x8, 8x6, 6x6
        new_job(16, 3);
        run_tile( 0,  0, 100, 1);
        run_tile( 8,  0,  80, 1);
        run_tile( 0,  8,  80, 1);
        run_tile( 8,  8,  60, 1);

        // K = 2: the shortest tile (K*L + 7 = 25 steps), drain ends in the next tile
        new_job(16, 2);
        run_tile( 0,  0, 100, 1);
        run_tile( 8,  8, 100, 1);
        run_tile( 0,  8,  50, 1);
        run_tile( 8,  0, 100, 1);

        // job changes while a drain is in progress
        new_job(23, 16);
        run_tile( 0,  0, 100, 1);
        new_job(40, 8);
        run_tile(16, 24,  85, 1);
        new_job(37, 5);
        run_tile(24, 24, 100, 1);
        new_job(16, 2);
        run_tile( 8,  8, 100, 1);

        // long idle gap: the whole drain runs while the feeder is idle
        run_tile( 0,  0, 100, 40);
        run_tile( 0,  8,  30, 17);

        // random tiles, mostly the minimum gap
        for (nt = 0; nt < 12; nt = nt + 1) begin
            if (nt % 3 == 0) begin
                rk = 2 + {$random(seed)} % 15;          // K = 2..16
                rn = 16 + {$random(seed)} % 49;         // N = 16..64
                new_job(rn, rk);
            end
            rty  = 8 * ({$random(seed)} % ((jo + 7) / 8));
            rtx  = 8 * ({$random(seed)} % ((jo + 7) / 8));
            rpen = 40 + {$random(seed)} % 61;
            rgap = (({$random(seed)} % 4) == 0) ? 1 + {$random(seed)} % 20 : 1;
            run_tile(rty, rtx, rpen, rgap);
        end

        // largest legal accumulator: 256 * 255 * 255 = 16,646,400, twice in a row
        new_job(23, 16);
        for (i = 0; i < 23 * 23; i = i + 1) img[i] = 8'd255;
        for (i = 0; i < 256; i = i + 1)     ker[i] = 8'd255;
        run_tile(0, 0, 100, 1);
        run_tile(0, 0,  70, 1);
        wait_drain;
        if (cap[0] !== 24'd16646400 || cap[63] !== 24'd16646400) begin
            errors = errors + 1;
            $display("ERROR: largest sum is %0d / %0d", cap[0], cap[63]);
        end

        if (drains_checked != tiles) begin
            errors = errors + 1;
            $display("ERROR: %0d tiles fed, %0d drains checked", tiles, drains_checked);
        end

        // asynchronous reset during a drain
        new_job(16, 2);
        run_tile(0, 0, 100, 1);
        idle_cycle;
        idle_cycle;
        if (drain_valid !== 1'b1) begin
            errors = errors + 1;
            $display("ERROR: drain not active before the reset test");
        end
        #1 rst_n = 1'b0;
        #1 if (drain_valid !== 1'b0 || drain_done !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: drain outputs not cleared asynchronously");
        end
        exp_active = 1'b0; done_expect = 1'b0;

        if (errors == 0) $display("TB_SYS_ARRAY PASS (%0d tiles, %0d cycles)", tiles, cyc);
        else             $display("TB_SYS_ARRAY FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        #200000000;
        $display("TB_SYS_ARRAY WATCHDOG TIMEOUT");
        $finish;
    end

endmodule
