// ============================================================================
// tb_out_pack.v  --  self-checking testbench for out_pack.v (Verilog-2005)
//
// Run:  iverilog -g2005 -I rtl -o sim/tb_out_pack tb/tb_out_pack.v rtl/out_pack.v
//       vvp sim/tb_out_pack
//
// For each output size O the testbench creates P = O*O random pixels and
// offers them in three beat styles:
//   mode 0 : always 4 pixels per beat (what rescale.v delivers); the last
//            beat may carry junk pixels beyond P, which must be dropped
//   mode 1 : ragged beats of 0..4 pixels, exact, junk in the unused lanes
//   mode 2 : ragged beats of 0..4 pixels, the last beat may overrun P
// with random pix_valid gaps and random out_ready back-pressure.  Checks:
//   * exactly ceil(P/4) words, row-major little-endian packing
//   * unused upper bytes of the last word are zero (O=14: 196 px -> 49 words,
//     O=19: 361 px -> 91 words with 3 zero bytes, O=63: 3969 px -> 993 words)
//   * pack_done is a single-cycle pulse, exactly one cycle after the last
//     word was accepted, and never otherwise
//   * out_valid/out_data held until accepted; jobs back to back, no reset
//   * every legal O from 1 to 63; out_ready held low for hundreds of cycles
//   * no X on the control outputs; asynchronous reset with a word waiting
// ============================================================================
`timescale 1ns/1ps

module tb_out_pack;

    reg         clk;
    reg         rst_n;
    reg         job_start;
    reg  [5:0]  cfg_o;
    reg  [31:0] pix_data;
    reg  [2:0]  pix_cnt;
    reg         pix_valid;
    wire        pix_ready;
    wire [31:0] out_data;
    wire        out_valid;
    reg         out_ready;
    wire        pack_done;

    out_pack dut (
        .clk(clk), .rst_n(rst_n), .srst_n(rst_n),
        .job_start(job_start), .cfg_o(cfg_o),
        .pix_data(pix_data), .pix_cnt(pix_cnt),
        .pix_valid(pix_valid), .pix_ready(pix_ready),
        .out_data(out_data), .out_valid(out_valid), .out_ready(out_ready),
        .pack_done(pack_done)
    );

    initial clk = 1'b0;
    always #4 clk = ~clk;

    integer seed, errors, cyc;
    integer p_in, p_out, mode;
    integer P, W, ppos, widx, done_cnt;
    reg [7:0] pxs [0:4095];
    reg       running, beat_flag, done_expect, done_seen;
    reg       hold_out;                  // 1: out_ready forced low
    integer   oi;

    // ------------------------------------------------------------------------
    // driver (falling edge)
    // ------------------------------------------------------------------------
    integer cnt, bd, rem_px;
    reg [7:0] byd;

    always @(negedge clk) begin
        if (rst_n) begin
            out_ready = !hold_out && (({$random(seed)} % 100) < p_out);
            if (running) begin
                if (beat_flag) begin
                    pix_valid = 1'b0;
                    beat_flag = 1'b0;
                end
                if (!pix_valid && ppos < P && (({$random(seed)} % 100) < p_in)) begin
                    rem_px = P - ppos;
                    if (mode == 0) begin
                        cnt = 4;
                    end else begin
                        cnt = {$random(seed)} % 5;               // 0..4
                        if (mode == 1 && cnt > rem_px) cnt = rem_px;
                    end
                    pix_data = 32'd0;
                    for (bd = 0; bd < 4; bd = bd + 1) begin
                        byd = $random(seed);                      // junk by default
                        if (bd < cnt && (ppos + bd) < P) byd = pxs[ppos + bd];
                        pix_data[8*bd +: 8] = byd;
                    end
                    pix_cnt   = cnt;
                    pix_valid = 1'b1;
                    ppos      = ppos + cnt;
                end else if (!pix_valid) begin
                    pix_data = $random(seed);
                    pix_cnt  = $random(seed);                     // junk, even illegal counts
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // monitor (rising edge)
    // ------------------------------------------------------------------------
    integer    bm, pm;
    reg [31:0] exp_w;
    reg        pv_o, pr_o;
    reg [31:0] pd_o;

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst_n) begin
            if (^{pix_ready, out_valid, pack_done} === 1'bx) begin
                errors = errors + 1;
                $display("ERROR t=%0t: X on a control output", $time);
            end
            // completion pulse: one cycle, exactly one cycle after the last word
            if (done_expect) begin
                if (pack_done !== 1'b1) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: pack_done missing after last word", $time);
                end
                done_expect = 1'b0;
                done_seen   = 1'b1;
                done_cnt    = done_cnt + 1;
            end else if (pack_done !== 1'b0) begin
                errors = errors + 1;
                $display("ERROR t=%0t: unexpected pack_done", $time);
            end

            if (pix_valid && pix_ready) beat_flag = 1'b1;

            if (out_valid && out_ready) begin
                if (widx >= W) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: extra output word %0d", $time, widx);
                end else begin
                    exp_w = 32'd0;
                    for (bm = 0; bm < 4; bm = bm + 1) begin
                        pm = 4 * widx + bm;
                        if (pm < P) exp_w[8*bm +: 8] = pxs[pm];
                    end
                    if (out_data !== exp_w) begin
                        errors = errors + 1;
                        $display("ERROR word %0d/%0d: got %h expected %h", widx, W, out_data, exp_w);
                    end
                    if (widx == W - 1) done_expect = 1'b1;
                end
                widx = widx + 1;
            end

            // offered word must be held until accepted
            if (pv_o && !pr_o && (!out_valid || out_data !== pd_o)) begin
                errors = errors + 1;
                $display("ERROR t=%0t: out_valid/out_data not held", $time);
            end
            pv_o = out_valid; pr_o = out_ready; pd_o = out_data;
        end else begin
            if (cyc > 2 && (out_valid !== 1'b0 || pix_ready !== 1'b0 || pack_done !== 1'b0)) begin
                errors = errors + 1;
                $display("ERROR: outputs not idle during reset");
            end
        end
    end

    // ------------------------------------------------------------------------
    // one job
    // ------------------------------------------------------------------------
    task run_job;
        input [5:0]   o;
        input integer m;
        input integer pin;
        input integer pout;
        integer i, guard;
        begin
            P = o * o;
            W = (P + 3) / 4;
            for (i = 0; i < P; i = i + 1) pxs[i] = $random(seed);
            mode = m; p_in = pin; p_out = pout;
            ppos = 0; widx = 0; done_cnt = 0; done_seen = 1'b0; done_expect = 1'b0;
            beat_flag = 1'b0; pv_o = 1'b0; pr_o = 1'b0; pd_o = 32'd0;
            $display("job O=%0d: %0d pixels -> %0d words, mode %0d, stalls in/out = %0d/%0d%%",
                     o, P, W, m, pin, pout);

            @(negedge clk);
            cfg_o = o; job_start = 1'b1; running = 1'b0; pix_valid = 1'b0;
            @(negedge clk);
            job_start = 1'b0; running = 1'b1;

            guard = 0;
            while (!done_seen && guard < 60 * W + 2000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (!done_seen) begin
                errors = errors + 1;
                $display("ERROR: timeout, %0d of %0d words, pack_done not seen", widx, W);
            end
            repeat (3) @(posedge clk);          // monitor checks the pulse is one cycle
            running = 1'b0;
            @(negedge clk);
            pix_valid = 1'b0; beat_flag = 1'b0;
            repeat (20) @(posedge clk);         // no extra words or pulses afterwards
            if (widx != W) begin
                errors = errors + 1;
                $display("ERROR: %0d words transferred, expected %0d", widx, W);
            end
            if (done_cnt != 1) begin
                errors = errors + 1;
                $display("ERROR: %0d pack_done pulses, expected 1", done_cnt);
            end
            if (out_valid !== 1'b0) begin
                errors = errors + 1;
                $display("ERROR: out_valid high after the job");
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // main
    // ------------------------------------------------------------------------
    initial begin
        seed = 32'h0B5E55ED;
        errors = 0; cyc = 0;
        P = 0; W = 0; ppos = 0; widx = 0; done_cnt = 0; mode = 0;
        p_in = 100; p_out = 100;
        running = 1'b0; beat_flag = 1'b0; done_expect = 1'b0; done_seen = 1'b0;
        hold_out = 1'b0;
        pv_o = 1'b0; pr_o = 1'b0; pd_o = 32'd0;
        rst_n = 1'b0; job_start = 1'b0; cfg_o = 6'd1;
        pix_data = 32'd0; pix_cnt = 3'd0; pix_valid = 1'b0; out_ready = 1'b0;

        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // O = 14: 196 pixels = 49 words, no padding
        run_job(6'd14, 0, 100, 100);
        run_job(6'd14, 1,  70,  60);
        run_job(6'd14, 2, 100,  20);
        // O = 19: 361 pixels -> 91 words, last word has 1 pixel + 3 zero bytes
        run_job(6'd19, 0, 100, 100);
        run_job(6'd19, 1,  50,  50);
        run_job(6'd19, 2,  90,  30);
        // tiny and odd sizes
        run_job(6'd1,  0, 100, 100);
        run_job(6'd1,  1,  50,  50);
        run_job(6'd2,  2, 100, 100);
        run_job(6'd3,  1, 100, 100);
        run_job(6'd5,  2,  40,  70);
        run_job(6'd7,  0,  60,  60);
        run_job(6'd17, 1, 100, 100);
        // the largest legal output: 63 x 63 = 3969 pixels -> 993 words
        run_job(6'd63, 0, 100, 100);
        run_job(6'd63, 2,  60,  40);
        run_job(6'd16, 1,  80, 100);

        for (oi = 1; oi <= 63; oi = oi + 1)
            run_job(oi[5:0], oi % 3, 80, 70);

        // out_ready low for a long time, in the middle of a job
        fork
            run_job(6'd19, 0, 100, 100);
            begin
                repeat (30) @(negedge clk);
                hold_out = 1'b1;
                repeat (500) @(negedge clk);
                hold_out = 1'b0;
            end
        join

        // asynchronous reset while an output word is waiting
        P = 361; W = 91; mode = 0; p_in = 100; ppos = 0; widx = 0;
        beat_flag = 1'b0; pv_o = 1'b0; done_expect = 1'b0;
        hold_out = 1'b1;
        @(negedge clk);
        cfg_o = 6'd19; job_start = 1'b1; running = 1'b0; pix_valid = 1'b0;
        @(negedge clk);
        job_start = 1'b0; running = 1'b1;
        repeat (10) @(negedge clk);
        if (out_valid !== 1'b1) begin
            errors = errors + 1;
            $display("ERROR: no word waiting before the reset test");
        end
        #1 rst_n = 1'b0;
        #1 if (out_valid !== 1'b0 || pix_ready !== 1'b0 || pack_done !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: outputs not cleared asynchronously");
        end
        running = 1'b0; pix_valid = 1'b0; beat_flag = 1'b0; hold_out = 1'b0; pv_o = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);
        run_job(6'd5, 0, 80, 80);

        if (errors == 0) $display("TB_OUT_PACK PASS (%0d cycles)", cyc);
        else             $display("TB_OUT_PACK FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        #200000000;
        $display("TB_OUT_PACK WATCHDOG TIMEOUT");
        $finish;
    end

endmodule
