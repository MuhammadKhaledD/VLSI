// ============================================================================
// tb_array_reset.v  --  sys_array + rescale after S2 (Verilog-2005)
//
// Feeds whole tiles (per-row skewed weights: the array itself has no schedule,
// a MAC happens wherever a valid weight meets a valid pixel), drains through
// rescale and compares every accumulator and pixel with a behavioural model.
//   * first job after reset (accumulators still X), no X on any accepted beat
//   * reset asserted in the middle of compute / drain, then the next job
//   * random `en` stalls while `run` = 1, always including the cycle before the
//     last MAC, and idle cycles (run = 0) before drain_start; the drain steps on
//     every idle cycle (run = 0) and must not need back-pressure: drain_ready
//     (rescale in_ready, out_ready = 1 as in the chip) is checked by the array
//   * east drain order: beat b = 2s + h, lane l = PE(4h + l, 7 - s)
//   * corners: pixel and weight 0 / 255 (both unsigned), M 1 / 255, s 0 / 31,
//     K = 1 and K = 16 (largest sum)
// ============================================================================
`include "accel_defs.vh"
`timescale 1ns/1ps

module tb_array_reset;
    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg                       rst_n;
    reg                       en;
    reg                       run;
    reg  [8*`WGT_W-1:0]       w_in;
    reg  [7:0]                w_valid, w_clr;
    reg  [8*`PIX_W-1:0]       p_in;
    reg  [7:0]                p_valid;
    reg                       drain_start;
    wire [`LANES*`ACC_W-1:0]  drain_acc;
    wire                      drain_valid, drain_ready, drain_done;
    reg  [`M_W-1:0]           cfg_m;
    reg  [`S_W-1:0]           cfg_s;
    wire [`LANES*`PIX_W-1:0]  pix_out;
    wire                      out_valid;
    reg                       out_ready;

    sys_array u_arr (
        .clk(clk), .rst_n(rst_n), .en(en), .run(run),
        .w_in(w_in), .w_valid(w_valid), .w_clr(w_clr),
        .p_in(p_in), .p_valid(p_valid),
        .w_sw(8'h00), .s_in(64'd0), .s_en(8'h00),   // shadow chain unused (normal schedule)
        .drain_start(drain_start), .drain_acc(drain_acc),
        .drain_valid(drain_valid), .drain_ready(drain_ready),
        .drain_done(drain_done)
    );

    rescale u_res (
        .clk(clk), .rst_n(rst_n),
        .acc_in(drain_acc), .cfg_m(cfg_m), .cfg_s(cfg_s),
        .in_valid(drain_valid), .in_ready(drain_ready),
        .pix_out(pix_out), .out_valid(out_valid), .out_ready(out_ready)
    );

    integer errors, jobs, aborted, stalls, seed;

    integer img  [0:22][0:22];
    integer wgt  [0:15][0:15];
    integer gold [0:7][0:7];        // [PE row][PE column]
    integer in_beat, out_beat, done_cnt;

    function integer rnd;
        input integer n;
        begin
            rnd = {$random(seed)} % n;
        end
    endfunction

    function [`PIX_W-1:0] ref_pix;
        input integer acc;
        input integer m;
        input integer s;
        reg [63:0] v;
        begin
            v = acc;
            v = v * m;
            if (s > 0) v = (v + (64'd1 << (s - 1))) >> s;
            ref_pix = (v > 255) ? 8'd255 : v[7:0];
        end
    endfunction

    // ---- monitor: sampled just before the active edge ----------------------
    integer ml, mi, mh;
    always @(negedge clk) begin
        #4;
        if (!rst_n) begin
            if ({drain_valid, drain_done, out_valid} !== 3'b000) begin
                errors = errors + 1;
                $display("ERROR: control outputs not 0 in reset: %b",
                         {drain_valid, drain_done, out_valid});
            end
        end else begin
            if (^{drain_valid, drain_ready, drain_done, out_valid} === 1'bx) begin
                errors = errors + 1;
                $display("ERROR: X on a control output at %0t", $time);
            end
            if (drain_done === 1'b1) done_cnt = done_cnt + 1;
            if (drain_valid && drain_ready) begin
                mi = in_beat / 2;
                mh = in_beat % 2;
                for (ml = 0; ml < `LANES; ml = ml + 1)
                    if (drain_acc[ml*`ACC_W +: `ACC_W] !== gold[4*mh+ml][7-mi]) begin
                        errors = errors + 1;
                        $display("ERROR: job %0d beat %0d lane %0d acc %h expected %h", jobs,
                                 in_beat, ml, drain_acc[ml*`ACC_W +: `ACC_W], gold[4*mh+ml][7-mi]);
                    end
                in_beat = in_beat + 1;
            end
            if (out_valid && out_ready) begin
                mi = out_beat / 2;
                mh = out_beat % 2;
                for (ml = 0; ml < `LANES; ml = ml + 1)
                    if (pix_out[ml*`PIX_W +: `PIX_W] !==
                        ref_pix(gold[4*mh+ml][7-mi], cfg_m, cfg_s)) begin
                        errors = errors + 1;
                        $display("ERROR: job %0d beat %0d lane %0d pix %h", jobs,
                                 out_beat, ml, pix_out[ml*`PIX_W +: `PIX_W]);
                    end
                out_beat = out_beat + 1;
            end
        end
    end

    task idle_edges;
        begin
            w_valid = 8'd0; w_clr = 8'd0; p_valid = 8'd0;
            w_in = {8{8'd0}}; p_in = {8{8'd0}};
        end
    endtask

    task junk_edges;                // must be ignored while en = 0 and no drain step
        begin
            w_in = {$random(seed), $random(seed)};
            p_in = {$random(seed), $random(seed)};
            w_valid = $random(seed); w_clr = $random(seed); p_valid = $random(seed);
        end
    endtask

    task set_edges;
        input integer t;
        input integer k;
        integer c, r, q, kr, kc, len;
        begin
            len = k + 7;
            idle_edges;
            for (c = 0; c < 8; c = c + 1) begin
                q = t - c;
                if (q >= 0 && q < k * len) begin
                    p_valid[c] = 1'b1;
                    p_in[c*8 +: 8] = img[c + q / len][q % len];
                end
            end
            for (r = 0; r < 8; r = r + 1) begin
                q = t - 2 * r;
                if (q >= 0) begin
                    kr = q / len;
                    kc = q % len;           // q = t - 2r = kr*L + kc
                    if (kr < k && kc < k) begin
                        w_valid[r] = 1'b1;
                        w_clr[r]   = (kr == 0 && kc == 0);
                        w_in[r*8 +: 8] = wgt[kr][kc];
                    end
                end
            end
        end
    endtask

    // mode: 0 random data, 1 all 255, 2 all 0, 3 random 0/255
    function integer sample;
        input integer mode;
        begin
            case (mode)
                1:       sample = 255;
                2:       sample = 0;
                3:       sample = rnd(2) ? 255 : 0;
                default: sample = rnd(256);
            endcase
        end
    endfunction

    task make_job;
        input integer k;
        input integer mode;
        integer a, b, r, c, sum;
        begin
            for (a = 0; a < 23; a = a + 1)
                for (b = 0; b < 23; b = b + 1) img[a][b] = sample(mode);
            for (a = 0; a < 16; a = a + 1)
                for (b = 0; b < 16; b = b + 1) wgt[a][b] = sample(mode);
            for (r = 0; r < 8; r = r + 1)
                for (c = 0; c < 8; c = c + 1) begin
                    sum = 0;
                    for (a = 0; a < k; a = a + 1)
                        for (b = 0; b < k; b = b + 1)
                            sum = sum + wgt[a][b] * img[c + a][r + b];
                    gold[r][c] = sum;
                end
        end
    endtask

    task do_reset;                  // asserted and released between clock edges
        begin
            #2 rst_n = 1'b0;
            en = 1'b0; run = 1'b0; drain_start = 1'b0;
            idle_edges;
            repeat (3) @(negedge clk);
            #2 rst_n = 1'b1;
            @(negedge clk);
        end
    endtask

    // abort_at >= 0: assert reset that many clock cycles into the job
    task run_job;
        input integer k;
        input integer mode;
        input integer m;
        input integer s;
        input integer stall_pct;
        input integer abort_at;
        integer t, t_end, cyc, last_stall;
        reg stop;
        begin
            make_job(k, mode);
            cfg_m = m; cfg_s = s;
            in_beat = 0; out_beat = 0; done_cnt = 0;
            t_end = k * (k + 7) + 13;       // cycle of the last MAC, PE(7,7)
            t = 0; cyc = 0; stop = 0; last_stall = 0;
            run = 1'b1;
            while (t <= t_end && !stop) begin
                if (abort_at >= 0 && cyc == abort_at) stop = 1;
                else begin
                    // forced stall before the last MAC, then random ones
                    if ((t == t_end && !last_stall) || rnd(100) < stall_pct) begin
                        if (t == t_end) last_stall = 1;
                        en = 1'b0; junk_edges; stalls = stalls + 1;
                    end else begin
                        en = 1'b1; set_edges(t, k); t = t + 1;
                    end
                    @(negedge clk); cyc = cyc + 1;
                end
            end
            if (!stop) begin
                // feeder idle (run = 0, en = 0) for 1..3 cycles before drain_start;
                // no drain is active, so the rows get no clock and the junk is ignored
                run = 1'b0; en = 1'b0; junk_edges;
                repeat (1 + rnd(3)) begin
                    @(negedge clk); cyc = cyc + 1; stalls = stalls + 1;
                end
                idle_edges;
                en = 1'b0; drain_start = 1'b1;
                @(negedge clk); cyc = cyc + 1;
                drain_start = 1'b0;
                while (out_beat < 16 && !stop) begin
                    if (abort_at >= 0 && cyc >= abort_at) stop = 1;
                    else begin
                        en = 1'b0;          // feeder idle: the drain steps every cycle
                        out_ready = 1'b1;   // no back-pressure (out_buf always accepts)
                        @(negedge clk); cyc = cyc + 1;
                        if (cyc > 20000) begin
                            $display("TB_ARRAY_RESET WATCHDOG"); $finish;
                        end
                    end
                end
            end
            en = 1'b0; run = 1'b0; out_ready = 1'b1;
            if (stop) begin
                aborted = aborted + 1;
                do_reset;
            end else begin
                repeat (3) @(negedge clk);
                if (in_beat != 16 || out_beat != 16 || done_cnt != 1) begin
                    errors = errors + 1;
                    $display("ERROR: job %0d beats in %0d out %0d done %0d",
                             jobs, in_beat, out_beat, done_cnt);
                end
                jobs = jobs + 1;
            end
        end
    endtask

    integer i, k, t_len;

    initial begin
        errors = 0; jobs = 0; aborted = 0; stalls = 0; seed = 32'h5eed;
        rst_n = 1'b1; en = 1'b0; run = 1'b0; drain_start = 1'b0; out_ready = 1'b1;
        cfg_m = 1; cfg_s = 0;
        idle_edges;
        do_reset;

        // first job after power-on reset: accumulators have never been written
        if (^drain_acc !== 1'bx) begin
            errors = errors + 1;
            $display("ERROR: accumulators are not X after reset (test not sensitive)");
        end
        run_job(1, 0, 1, 0, 0, -1);
        do_reset;
        run_job(3, 0, 129, 17, 0, -1);

        // arithmetic corners
        run_job(16, 1, 1,   0,  0, -1);     // largest sum, saturates
        run_job(16, 1, 255, 31, 0, -1);     // largest product, shift 31
        run_job(16, 1, 1,   16, 20, -1);    // largest sum, in range
        run_job(16, 2, 255, 0,  0, -1);     // all zero after a large tile
        run_job(16, 3, 255, 31, 20, -1);
        run_job(1,  1, 1,   31, 0, -1);
        run_job(1,  1, 255, 0,  0, -1);
        run_job(16, 0, 138, 22, 30, -1);

        // random stalls
        for (i = 0; i < 40; i = i + 1)
            run_job(1 + rnd(16), (i % 4 == 0) ? 3 : 0, 1 + rnd(255), rnd(32),
                    10 + rnd(50), -1);

        // reset during compute, then the next job
        for (i = 0; i < 12; i = i + 1) begin
            k = 1 + rnd(8);
            run_job(k, 0, 1 + rnd(255), rnd(24), 0, 1 + rnd(k * (k + 7) + 12));
            run_job(1 + rnd(8), 0, 1 + rnd(255), rnd(24), 20, -1);
        end
        // reset during drain / rescale in flight, then the next job
        for (i = 0; i < 12; i = i + 1) begin
            k = 1 + rnd(8);
            t_len = k * (k + 7) + 13;
            run_job(k, 0, 1 + rnd(255), rnd(24), 0, t_len + 5 + rnd(16));
            run_job(1 + rnd(8), 0, 1 + rnd(255), rnd(24), 20, -1);
        end

        if (errors == 0)
            $display("TB_ARRAY_RESET PASS (%0d jobs checked, %0d aborted by reset, %0d stall cycles)",
                     jobs, aborted, stalls);
        else
            $display("TB_ARRAY_RESET FAIL (%0d errors)", errors);
        $finish;
    end
endmodule
