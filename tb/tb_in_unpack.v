// ============================================================================
// tb_in_unpack.v  --  self-checking testbench for in_unpack.v (Verilog-2005)
//
// Run:  iverilog -g2005 -I rtl -o sim/tb_in_unpack tb/tb_in_unpack.v rtl/in_unpack.v
//       vvp sim/tb_in_unpack
//
// Per job the testbench builds a stream (kernel words, then image words) with
// random bytes, drives it with random in_valid gaps, and randomly stalls the
// kernel and image write sides.  Checks:
//   * kernel words go to the kernel port, image words to the image port, in
//     order, exactly ceil(K^2/4) and ceil(N^2/4) of them;
//   * data, byte enables and *_wr_last are right; unused bytes of the last
//     word of a block are forced to 0 (half of the jobs drive garbage there);
//   * in_ready/valid consistency, valid held until accepted;
//   * nothing is accepted before job_start or after the job's last word;
//   * busy drops at the end; jobs run back to back without reset;
//   * no X on the control outputs; asynchronous reset in the middle of a job,
//     followed by a correct job.
// ============================================================================
`timescale 1ns/1ps

module tb_in_unpack;

    reg         clk;
    reg         rst_n;
    reg         job_start;
    reg  [6:0]  cfg_n;
    reg  [4:0]  cfg_k;
    reg  [31:0] in_data;
    reg         in_valid;
    wire        in_ready;
    wire [31:0] kern_wr_data;
    wire [3:0]  kern_wr_be;
    wire        kern_wr_last;
    wire        kern_wr_valid;
    reg         kern_wr_ready;
    wire [31:0] img_wr_data;
    wire [3:0]  img_wr_be;
    wire        img_wr_last;
    wire        img_wr_valid;
    reg         img_wr_ready;
    wire        busy;

    in_unpack dut (
        .clk(clk), .rst_n(rst_n), .srst_n(rst_n),
        .job_start(job_start), .cfg_n(cfg_n), .cfg_k(cfg_k),
        .in_data(in_data), .in_valid(in_valid), .in_ready(in_ready),
        .kern_wr_data(kern_wr_data), .kern_wr_be(kern_wr_be),
        .kern_wr_last(kern_wr_last), .kern_wr_valid(kern_wr_valid),
        .kern_wr_ready(kern_wr_ready),
        .img_wr_data(img_wr_data), .img_wr_be(img_wr_be),
        .img_wr_last(img_wr_last), .img_wr_valid(img_wr_valid),
        .img_wr_ready(img_wr_ready),
        .busy(busy)
    );

    initial clk = 1'b0;
    always #4 clk = ~clk;

    // ------------------------------------------------------------------------
    // test data
    // ------------------------------------------------------------------------
    integer seed, errors, cyc;
    integer p_in, p_k, p_i;                 // probabilities in percent
    integer kw, iw, nwords, widx, kcnt, icnt;
    reg [31:0] stim  [0:1151];              // kernel words then image words
    reg [31:0] exp_k [0:63];
    reg [31:0] exp_i [0:1023];
    reg [3:0]  be_k_last, be_i_last;
    reg        running, job_active, xfer_flag;

    task build_job;
        input [6:0] n;
        input [4:0] k;
        input       garbage;                // garbage in the padding bytes?
        integer kpx, ipx, w, b, p;
        reg [7:0]  by;
        reg [31:0] wd, ex;
        begin
            kpx = k * k;
            ipx = n * n;
            kw  = (kpx + 3) / 4;
            iw  = (ipx + 3) / 4;
            for (w = 0; w < kw; w = w + 1) begin
                wd = 32'd0; ex = 32'd0;
                for (b = 0; b < 4; b = b + 1) begin
                    p  = 4 * w + b;
                    by = $random(seed);
                    if (p < kpx) begin
                        wd[8*b +: 8] = by;
                        ex[8*b +: 8] = by;
                    end else if (garbage) begin
                        wd[8*b +: 8] = by;
                    end
                end
                stim[w]  = wd;
                exp_k[w] = ex;
            end
            for (w = 0; w < iw; w = w + 1) begin
                wd = 32'd0; ex = 32'd0;
                for (b = 0; b < 4; b = b + 1) begin
                    p  = 4 * w + b;
                    by = $random(seed);
                    if (p < ipx) begin
                        wd[8*b +: 8] = by;
                        ex[8*b +: 8] = by;
                    end else if (garbage) begin
                        wd[8*b +: 8] = by;
                    end
                end
                stim[kw + w] = wd;
                exp_i[w]     = ex;
            end
            be_k_last = ((kpx % 4) == 0) ? 4'hF : ((4'd1 << (kpx % 4)) - 4'd1);
            be_i_last = ((ipx % 4) == 0) ? 4'hF : ((4'd1 << (ipx % 4)) - 4'd1);
        end
    endtask

    // ------------------------------------------------------------------------
    // driver: falling edge.  Sender raises valid with random gaps, holds the
    // word until it was transferred.  Write-side ready is random every cycle.
    // ------------------------------------------------------------------------
    always @(negedge clk) begin
        if (rst_n) begin
            kern_wr_ready = (({$random(seed)} % 100) < p_k);
            img_wr_ready  = (({$random(seed)} % 100) < p_i);
            if (running) begin
                if (xfer_flag) begin
                    in_valid  = 1'b0;
                    xfer_flag = 1'b0;
                end
                if (!in_valid && widx < nwords && (({$random(seed)} % 100) < p_in)) begin
                    in_valid = 1'b1;
                    in_data  = stim[widx];
                    widx     = widx + 1;
                end else if (!in_valid) begin
                    in_data = $random(seed);          // junk while valid = 0
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // monitor: rising edge
    // ------------------------------------------------------------------------
    reg        kx, ix, ox;
    reg        pv_k, pr_k, pv_i, pr_i;
    reg [31:0] pd_k, pd_i;

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst_n) begin
            kx = kern_wr_valid && kern_wr_ready;
            ix = img_wr_valid  && img_wr_ready;
            ox = in_valid && in_ready;
            if (^{in_ready, kern_wr_valid, img_wr_valid, busy} === 1'bx) begin
                errors = errors + 1;
                $display("ERROR t=%0t: X on a control output", $time);
            end

            if (kern_wr_valid && img_wr_valid) begin
                errors = errors + 1;
                $display("ERROR t=%0t: kernel and image valid together", $time);
            end
            if (!job_active && (in_ready || kern_wr_valid || img_wr_valid)) begin
                errors = errors + 1;
                $display("ERROR t=%0t: activity outside a job", $time);
            end
            if (ox !== (kx || ix)) begin
                errors = errors + 1;
                $display("ERROR t=%0t: in_valid&in_ready does not match write transfer", $time);
            end

            if (kx) begin
                if (kcnt >= kw) begin
                    errors = errors + 1;
                    $display("ERROR: extra kernel word %0d", kcnt);
                end else begin
                    if (kern_wr_data !== exp_k[kcnt]) begin
                        errors = errors + 1;
                        $display("ERROR kernel word %0d: got %h expected %h", kcnt, kern_wr_data, exp_k[kcnt]);
                    end
                    if (kern_wr_be !== ((kcnt == kw - 1) ? be_k_last : 4'hF)) begin
                        errors = errors + 1;
                        $display("ERROR kernel word %0d: be %b", kcnt, kern_wr_be);
                    end
                    if (kern_wr_last !== (kcnt == kw - 1)) begin
                        errors = errors + 1;
                        $display("ERROR kernel word %0d: last flag %b", kcnt, kern_wr_last);
                    end
                end
                kcnt = kcnt + 1;
            end

            if (ix) begin
                if (kcnt < kw) begin
                    errors = errors + 1;
                    $display("ERROR: image word before kernel block complete");
                end
                if (icnt >= iw) begin
                    errors = errors + 1;
                    $display("ERROR: extra image word %0d", icnt);
                end else begin
                    if (img_wr_data !== exp_i[icnt]) begin
                        errors = errors + 1;
                        $display("ERROR image word %0d: got %h expected %h", icnt, img_wr_data, exp_i[icnt]);
                    end
                    if (img_wr_be !== ((icnt == iw - 1) ? be_i_last : 4'hF)) begin
                        errors = errors + 1;
                        $display("ERROR image word %0d: be %b", icnt, img_wr_be);
                    end
                    if (img_wr_last !== (icnt == iw - 1)) begin
                        errors = errors + 1;
                        $display("ERROR image word %0d: last flag %b", icnt, img_wr_last);
                    end
                end
                icnt = icnt + 1;
            end

            // valid must be held, with stable data, until accepted
            if (pv_k && !pr_k && (!kern_wr_valid || kern_wr_data !== pd_k)) begin
                errors = errors + 1;
                $display("ERROR t=%0t: kern_wr_valid/data not held", $time);
            end
            if (pv_i && !pr_i && (!img_wr_valid || img_wr_data !== pd_i)) begin
                errors = errors + 1;
                $display("ERROR t=%0t: img_wr_valid/data not held", $time);
            end
            pv_k = kern_wr_valid; pr_k = kern_wr_ready; pd_k = kern_wr_data;
            pv_i = img_wr_valid;  pr_i = img_wr_ready;  pd_i = img_wr_data;

            if (ox) xfer_flag = 1'b1;
        end else begin
            if (cyc > 2 && (in_ready !== 1'b0 || kern_wr_valid !== 1'b0 ||
                            img_wr_valid !== 1'b0 || busy !== 1'b0)) begin
                errors = errors + 1;
                $display("ERROR: outputs not idle during reset");
            end
        end
    end

    // ------------------------------------------------------------------------
    // one job
    // ------------------------------------------------------------------------
    task run_job;
        input [6:0]  n;
        input [4:0]  k;
        input        garbage;
        input integer pin;
        input integer pk;
        input integer pi;
        integer guard, j;
        begin
            build_job(n, k, garbage);
            nwords = kw + iw;
            widx = 0; kcnt = 0; icnt = 0;
            p_in = pin; p_k = pk; p_i = pi;
            pv_k = 1'b0; pv_i = 1'b0; pr_k = 1'b0; pr_i = 1'b0;
            $display("job N=%0d K=%0d: %0d kernel words + %0d image words (stalls in/k/i = %0d/%0d/%0d%%)",
                     n, k, kw, iw, pin, pk, pi);

            @(negedge clk);
            cfg_n = n; cfg_k = k; job_start = 1'b1;
            job_active = 1'b1; xfer_flag = 1'b0; in_valid = 1'b0;
            running = 1'b1;
            @(negedge clk);
            job_start = 1'b0;

            guard = 0;
            while (!(kcnt == kw && icnt == iw) && guard < 40 * nwords + 2000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (!(kcnt == kw && icnt == iw)) begin
                errors = errors + 1;
                $display("ERROR: timeout, kernel %0d/%0d image %0d/%0d", kcnt, kw, icnt, iw);
            end
            repeat (2) @(posedge clk);
            if (busy !== 1'b0) begin
                errors = errors + 1;
                $display("ERROR: busy still high after the last word");
            end
            job_active = 1'b0;
            running    = 1'b0;
            @(negedge clk);
            in_valid = 1'b0; xfer_flag = 1'b0;

            // words offered after the job must be ignored (in_ready stays 0)
            for (j = 0; j < 8; j = j + 1) begin
                @(negedge clk);
                in_valid = 1'b1;
                in_data  = $random(seed);
                @(posedge clk);
            end
            @(negedge clk);
            in_valid = 1'b0;
        end
    endtask

    // ------------------------------------------------------------------------
    // main
    // ------------------------------------------------------------------------
    initial begin
        seed = 32'hBEEF0001;
        errors = 0; cyc = 0;
        kw = 0; iw = 0; nwords = 0; widx = 0; kcnt = 0; icnt = 0;
        p_in = 100; p_k = 100; p_i = 100;
        running = 1'b0; job_active = 1'b0; xfer_flag = 1'b0;
        pv_k = 1'b0; pv_i = 1'b0; pr_k = 1'b0; pr_i = 1'b0; pd_k = 32'd0; pd_i = 32'd0;
        rst_n = 1'b0; job_start = 1'b0; cfg_n = 7'd16; cfg_k = 5'd2;
        in_data = 32'd0; in_valid = 1'b0; kern_wr_ready = 1'b0; img_wr_ready = 1'b0;

        repeat (4) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        // odd N and K (last words carry 1 valid byte)
        run_job(7'd23, 5'd3,  1'b0, 100, 100, 100);
        run_job(7'd23, 5'd3,  1'b1,  60,  50,  50);
        // N = K = 16: both blocks are whole words, 64 words each
        run_job(7'd16, 5'd16, 1'b0, 100, 100, 100);
        run_job(7'd16, 5'd16, 1'b1,  40,  70,  30);
        // other shapes, different stall profiles
        run_job(7'd17, 5'd5,  1'b1,  90,  20,  80);
        run_job(7'd16, 5'd2,  1'b0,  50,  90,  10);
        run_job(7'd63, 5'd15, 1'b1,  70,  60,  60);
        run_job(7'd64, 5'd2,  1'b0, 100,  50,  50);
        run_job(7'd64, 5'd16, 1'b1,  80,  80,  80);
        run_job(7'd19, 5'd7,  1'b1,  30,  30,  30);

        // asynchronous reset in the middle of a job
        build_job(7'd23, 5'd3, 1'b0);
        nwords = kw + iw; widx = 0; kcnt = 0; icnt = 0;
        p_in = 100; p_k = 100; p_i = 100;
        @(negedge clk);
        cfg_n = 7'd23; cfg_k = 5'd3; job_start = 1'b1; job_active = 1'b1; running = 1'b1;
        @(negedge clk);
        job_start = 1'b0;
        repeat (20) @(negedge clk);
        #1 rst_n = 1'b0;
        #1 if (in_ready !== 1'b0 || kern_wr_valid !== 1'b0 || img_wr_valid !== 1'b0 ||
               busy !== 1'b0) begin
            errors = errors + 1;
            $display("ERROR: outputs not cleared asynchronously");
        end
        running = 1'b0; job_active = 1'b0; in_valid = 1'b0; xfer_flag = 1'b0;
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        repeat (2) @(negedge clk);
        run_job(7'd17, 5'd3, 1'b1, 80, 80, 80);

        if (errors == 0) $display("TB_IN_UNPACK PASS (%0d cycles)", cyc);
        else             $display("TB_IN_UNPACK FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        #200000000;
        $display("TB_IN_UNPACK WATCHDOG TIMEOUT");
        $finish;
    end

endmodule
