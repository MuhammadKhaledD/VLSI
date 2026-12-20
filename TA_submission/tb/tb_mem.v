// ============================================================================
// tb_mem.v  --  self-checking testbench for kern_mem.v and img_mem.v
//
// Run (see sim/run_all.sh):
//   iverilog -g2005 -Wall -I rtl -o sim/out/tb_mem tb/tb_mem.v rtl/in_unpack.v \
//            rtl/kern_mem.v rtl/img_mem.v <SRAM models>
// SRAM models: the PDK macro models, or tb/models/sky130_sram_stub.v.
//   vvp sim/out/tb_mem
//
// The real in_unpack.v feeds both memories, so the continuous row-major packed
// stream (kernel words, then image words starting on a new word, only the last
// word of each block partial) is tested end to end, including words that
// straddle two image rows when N is odd.  Clock period 10 ns (> 2*DELAY of the
// SRAM model).  Per job:
//   1. stream the packed words with random in_valid bubbles
//      (the memories may add back-pressure),
//   2. wait for loaded / rows_avail = N, check word counts, load_done pulse,
//      rows_avail never partial and never early,
//   3. kernel reads: every weight back to back, then random reads with gaps,
//      each checked one cycle after the request (rd_valid, rd_wgt),
//   4. image reads over 8 channels: every (row, word) once, then random ones,
//      with random request timing; each response is checked against the golden
//      image (lanes with x >= N are ignored), per-bank arbitration is checked
//      (grants per bank <= read ports: 1 while loading, 2 once `loaded`; a bank
//      with requests uses min(requests, ports) of them).
// Jobs run back to back without reset.  Also: reset values of every status
// output, no X on loaded/ready, and a load of every image size 16..64.
// ============================================================================
`timescale 1ns/1ps

module tb_mem;

    reg         clk;
    reg         rst_n;
    reg         job_start;
    reg  [6:0]  cfg_n;
    reg  [4:0]  cfg_k;
    reg  [31:0] in_data;
    reg         in_valid;
    wire        in_ready;

    wire [31:0] kw_data, iw_data;
    wire [3:0]  kw_be, iw_be;
    wire        kw_last, iw_last, kw_valid, iw_valid, kw_ready, iw_ready, unp_busy;

    in_unpack u_unp (
        .clk(clk), .rst_n(rst_n), .job_start(job_start),
        .cfg_n(cfg_n), .cfg_k(cfg_k),
        .in_data(in_data), .in_valid(in_valid), .in_ready(in_ready),
        .kern_wr_data(kw_data), .kern_wr_be(kw_be), .kern_wr_last(kw_last),
        .kern_wr_valid(kw_valid), .kern_wr_ready(kw_ready),
        .img_wr_data(iw_data), .img_wr_be(iw_be), .img_wr_last(iw_last),
        .img_wr_valid(iw_valid), .img_wr_ready(iw_ready),
        .busy(unp_busy)
    );

    // ---- kernel memory ------------------------------------------------------
    reg        rd_req;
    reg  [7:0] rd_idx;
    wire       rd_valid;
    wire [7:0] rd_wgt;
    wire       k_loaded;

    kern_mem u_k (
        .clk(clk), .rst_n(rst_n), .job_start(job_start),
        .wr_data(kw_data), .wr_be(kw_be), .wr_last(kw_last),
        .wr_valid(kw_valid), .wr_ready(kw_ready),
        .rd_req(rd_req), .rd_idx(rd_idx), .rd_valid(rd_valid), .rd_wgt(rd_wgt),
        .loaded(k_loaded)
    );

    // ---- image memory ---------------------------------------------------------
    reg  [7:0]   rq_valid;
    reg  [47:0]  rq_y;
    reg  [31:0]  rq_wx;
    wire [7:0]   rq_ready;
    wire [7:0]   rsp_valid;
    wire [255:0] rsp_data;
    wire [6:0]   rows_avail;
    reg          row_release;
    wire         i_loaded;
    wire         load_done;

    img_mem u_i (
        .clk(clk), .rst_n(rst_n), .job_start(job_start), .cfg_n(cfg_n),
        .wr_data(iw_data), .wr_be(iw_be), .wr_last(iw_last),
        .wr_valid(iw_valid), .wr_ready(iw_ready),
        .rq_valid(rq_valid), .rq_y(rq_y), .rq_wx(rq_wx),
        .rq_urgent(8'h00), .rsp_take(8'hFF), .rsp_take2(8'h00), .rq_ready(rq_ready),
        .rsp_valid(rsp_valid), .rsp_data(rsp_data), .rsp_data2(),
        .rows_avail(rows_avail), .row_release(row_release),
        .loaded(i_loaded), .load_done(load_done)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;                       // 10 ns period

    // ------------------------------------------------------------------------
    // golden data
    // ------------------------------------------------------------------------
    integer seed, errors, cyc;
    integer jn, jk, kpx, ipx, kwords, iwords, nwords, wpr;
    reg [7:0]  ker  [0:255];
    reg [7:0]  img  [0:4095];
    reg [31:0] stim [0:1151];

    task build_job;
        input integer n;
        input integer k;
        integer i, w;
        reg [31:0] wd;
        begin
            jn = n; jk = k; kpx = k * k; ipx = n * n;
            kwords = (kpx + 3) / 4; iwords = (ipx + 3) / 4; nwords = kwords + iwords;
            wpr = (n + 3) / 4;
            for (i = 0; i < kpx; i = i + 1) ker[i] = $random(seed);
            for (i = 0; i < ipx; i = i + 1) img[i] = $random(seed);
            for (w = 0; w < kwords; w = w + 1) begin
                wd = 32'd0;
                for (i = 0; i < 4; i = i + 1)
                    if (4 * w + i < kpx) wd[8*i +: 8] = ker[4 * w + i];
                stim[w] = wd;
            end
            for (w = 0; w < iwords; w = w + 1) begin
                wd = 32'd0;
                for (i = 0; i < 4; i = i + 1)
                    if (4 * w + i < ipx) wd[8*i +: 8] = img[4 * w + i];
                stim[kwords + w] = wd;
            end
        end
    endtask

    // ------------------------------------------------------------------------
    // stream driver (falling edge)
    // ------------------------------------------------------------------------
    integer p_in, p_rq, widx;
    reg     streaming, xfer_flag;

    always @(negedge clk) begin
        if (rst_n && streaming) begin
            if (xfer_flag) begin
                in_valid  = 1'b0;
                xfer_flag = 1'b0;
            end
            if (!in_valid && widx < nwords && (({$random(seed)} % 100) < p_in)) begin
                in_valid = 1'b1;
                in_data  = stim[widx];
                widx     = widx + 1;
            end else if (!in_valid) begin
                in_data = $random(seed);
            end
        end
    end

    // ------------------------------------------------------------------------
    // monitor: stream, write counts, load status
    // ------------------------------------------------------------------------
    integer kw_cnt, iw_cnt, ld_cnt, px_acc, exp_rows;
    integer img_extra, ni;             // random reads per job, size sweep index
    reg     chk_en;

    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst_n) begin
            if (in_valid && in_ready) xfer_flag = 1'b1;
            if (chk_en) begin
                px_acc   = (iw_cnt * 4 > ipx) ? ipx : (iw_cnt * 4);
                exp_rows = px_acc / jn;
                if (^{in_ready, k_loaded, i_loaded, load_done, rd_valid, rsp_valid, rows_avail} === 1'bx) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: X on a memory status output", $time);
                end
                if (load_done) ld_cnt = ld_cnt + 1;
                if (k_loaded && kw_cnt < kwords) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: kern_mem loaded before all kernel words", $time);
                end
                if (rows_avail !== exp_rows[6:0]) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: rows_avail %0d, expected %0d", $time, rows_avail, exp_rows);
                end
                if (i_loaded && rows_avail !== jn[6:0]) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: i_loaded high while rows_avail %0d != %0d", $time, rows_avail, jn);
                end
            end
            if (kw_valid && kw_ready) kw_cnt = kw_cnt + 1;
            if (iw_valid && iw_ready) iw_cnt = iw_cnt + 1;
        end
    end

    // ------------------------------------------------------------------------
    // kernel read check: request sampled at E0, rd_valid / rd_wgt checked at E1
    // ------------------------------------------------------------------------
    reg       kchk_en, kpend_v;
    reg [7:0] kpend_e;

    always @(posedge clk) begin
        if (rst_n && kchk_en) begin
            if (rd_valid !== kpend_v) begin
                errors = errors + 1;
                $display("ERROR t=%0t: rd_valid %b, expected %b", $time, rd_valid, kpend_v);
            end else if (kpend_v && rd_wgt !== kpend_e) begin
                errors = errors + 1;
                $display("ERROR t=%0t: rd_wgt %h expected %h", $time, rd_wgt, kpend_e);
            end
            kpend_v = rd_req;
            kpend_e = rd_req ? ker[rd_idx] : 8'd0;
        end
    end

    task do_kern_reads;
        integer i, j, guard;
        begin
            kpend_v = 1'b0; kpend_e = 8'd0;
            @(negedge clk);
            kchk_en = 1'b1;
            for (i = 0; i < kpx; i = i + 1) begin           // back to back, in order
                @(negedge clk);
                rd_req = 1'b1; rd_idx = i;
            end
            for (j = 0; j < 400; j = j + 1) begin           // random order, random gaps
                @(negedge clk);
                if (({$random(seed)} % 100) < 60) begin
                    rd_req = 1'b1; rd_idx = {$random(seed)} % kpx;
                end else begin
                    rd_req = 1'b0; rd_idx = $random(seed);
                end
            end
            @(negedge clk);
            rd_req = 1'b0; rd_idx = $random(seed);
            repeat (4) @(posedge clk);
            @(negedge clk);
            kchk_en = 1'b0;
        end
    endtask

    // ------------------------------------------------------------------------
    // image read driver (falling edge): 8 channels, request held until granted
    // ------------------------------------------------------------------------
    integer req_cnt, req_total, resp_cnt, ci, ry, rw;
    reg     img_test;
    reg [7:0] gr_flag;

    always @(negedge clk) begin
        if (rst_n && img_test) begin
            for (ci = 0; ci < 8; ci = ci + 1) begin
                if (gr_flag[ci]) begin
                    rq_valid[ci] = 1'b0;
                    gr_flag[ci]  = 1'b0;
                end
                if (!rq_valid[ci] && req_cnt < req_total && (({$random(seed)} % 100) < p_rq)) begin
                    if (req_cnt < jn * wpr) begin            // every (row, word) once
                        ry = req_cnt / wpr;
                        rw = req_cnt % wpr;
                    end else begin                           // then random ones
                        ry = {$random(seed)} % jn;
                        rw = {$random(seed)} % wpr;
                    end
                    rq_valid[ci]        = 1'b1;
                    rq_y[6*ci +: 6]     = ry;
                    rq_wx[4*ci +: 4]    = rw;
                    req_cnt             = req_cnt + 1;
                end else if (!rq_valid[ci]) begin
                    rq_y[6*ci +: 6]  = $random(seed);        // junk while not valid
                    rq_wx[4*ci +: 4] = $random(seed);
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // image read monitor (rising edge)
    //   grant at E0 -> capture at E1 -> response checked at E2
    // ------------------------------------------------------------------------
    reg [7:0] e1v, e2v;
    reg [5:0] e1y [0:7];
    reg [5:0] e2y [0:7];
    reg [3:0] e1x [0:7];
    reg [3:0] e2x [0:7];
    integer mi, ln, xcol, g0c, g1c, n0c, n1c, lim;

    always @(posedge clk) begin
        if (rst_n && img_test) begin
            // 1) responses belonging to grants two edges ago
            for (mi = 0; mi < 8; mi = mi + 1) begin
                if (rsp_valid[mi] !== e2v[mi]) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: ch%0d rsp_valid %b expected %b", $time, mi, rsp_valid[mi], e2v[mi]);
                end else if (e2v[mi]) begin
                    for (ln = 0; ln < 4; ln = ln + 1) begin
                        xcol = 4 * e2x[mi] + ln;
                        if (xcol < jn) begin
                            if (rsp_data[32*mi + 8*ln +: 8] !== img[e2y[mi] * jn + xcol]) begin
                                errors = errors + 1;
                                $display("ERROR t=%0t: ch%0d y=%0d x=%0d got %h expected %h", $time, mi,
                                         e2y[mi], xcol, rsp_data[32*mi + 8*ln +: 8], img[e2y[mi] * jn + xcol]);
                            end
                        end
                    end
                    resp_cnt = resp_cnt + 1;
                end
            end
            // 2) shift the expectation pipeline
            e2v = e1v;
            for (mi = 0; mi < 8; mi = mi + 1) begin
                e2y[mi] = e1y[mi];
                e2x[mi] = e1x[mi];
            end
            // 3) grants at this edge, arbitration checks
            //    read ports per bank: 1 (port 1) while loading, 2 (ports 0 and 1) once loaded
            e1v = 8'd0; g0c = 0; g1c = 0; n0c = 0; n1c = 0;
            lim = (i_loaded === 1'b1) ? 2 : 1;
            for (mi = 0; mi < 8; mi = mi + 1) begin
                if (rq_valid[mi] && !(rq_y[6*mi] ^ rq_wx[4*mi])) n0c = n0c + 1;
                if (rq_valid[mi] &&  (rq_y[6*mi] ^ rq_wx[4*mi])) n1c = n1c + 1;
                if (rq_ready[mi] && !rq_valid[mi]) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: ch%0d rq_ready without rq_valid", $time, mi);
                end
                if (rq_valid[mi] && rq_ready[mi]) begin
                    e1v[mi] = 1'b1;
                    e1y[mi] = rq_y[6*mi +: 6];
                    e1x[mi] = rq_wx[4*mi +: 4];
                    gr_flag[mi] = 1'b1;
                    if (rq_y[6*mi] ^ rq_wx[4*mi]) g1c = g1c + 1; else g0c = g0c + 1;
                end
            end
            if (g0c > lim || g1c > lim) begin
                errors = errors + 1;
                $display("ERROR t=%0t: more grants in a bank than read ports (%0d/%0d, limit %0d)",
                         $time, g0c, g1c, lim);
            end
            if (g0c < ((n0c < lim) ? n0c : lim) || g1c < ((n1c < lim) ? n1c : lim)) begin
                errors = errors + 1;
                $display("ERROR t=%0t: bank with requests left a read port idle", $time);
            end
        end
    end

    task do_img_reads;
        input integer extra;
        integer guard;
        begin
            req_total = jn * wpr + extra;
            req_cnt = 0; resp_cnt = 0; gr_flag = 8'd0;
            e1v = 8'd0; e2v = 8'd0;
            @(negedge clk);
            rq_valid = 8'd0;
            img_test = 1'b1;
            guard = 0;
            while (resp_cnt < req_total && guard < 40 * req_total + 2000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (resp_cnt < req_total) begin
                errors = errors + 1;
                $display("ERROR: image read timeout, %0d of %0d responses", resp_cnt, req_total);
            end
            repeat (4) @(posedge clk);
            @(negedge clk);
            img_test = 1'b0;
            rq_valid = 8'd0;
        end
    endtask

    // ------------------------------------------------------------------------
    // one job
    // ------------------------------------------------------------------------
    task run_job;
        input integer n;
        input integer k;
        input integer pin;
        input integer prq;
        integer guard;
        begin
            build_job(n, k);
            $display("job N=%0d K=%0d: %0d kernel + %0d image words, in_valid %0d%%, read requests %0d%%",
                     n, k, kwords, iwords, pin, prq);
            p_in = pin; p_rq = prq;
            kw_cnt = 0; iw_cnt = 0; ld_cnt = 0; widx = 0;
            chk_en = 1'b0; xfer_flag = 1'b0; img_test = 1'b0; kchk_en = 1'b0;

            @(negedge clk);
            cfg_n = n; cfg_k = k; job_start = 1'b1;
            in_valid = 1'b0; streaming = 1'b1;
            @(negedge clk);
            job_start = 1'b0;
            chk_en = 1'b1;

            guard = 0;
            while (!(k_loaded === 1'b1 && i_loaded === 1'b1) && guard < 60 * nwords + 2000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (!(k_loaded === 1'b1 && i_loaded === 1'b1)) begin
                errors = errors + 1;
                $display("ERROR: load timeout (kernel words %0d/%0d, image words %0d/%0d)",
                         kw_cnt, kwords, iw_cnt, iwords);
            end
            repeat (3) @(posedge clk);
            if (kw_cnt != kwords || iw_cnt != iwords) begin
                errors = errors + 1;
                $display("ERROR: %0d/%0d kernel and %0d/%0d image words written", kw_cnt, kwords, iw_cnt, iwords);
            end
            if (rows_avail !== jn[6:0]) begin
                errors = errors + 1;
                $display("ERROR: rows_avail %0d, expected %0d", rows_avail, jn);
            end
            if (ld_cnt != 1) begin
                errors = errors + 1;
                $display("ERROR: %0d load_done pulses, expected 1", ld_cnt);
            end
            streaming = 1'b0;
            @(negedge clk);
            in_valid = 1'b0;

            do_kern_reads;
            do_img_reads(img_extra);
            chk_en = 1'b0;
        end
    endtask

    // ------------------------------------------------------------------------
    // main
    // ------------------------------------------------------------------------
    initial begin
        seed = 32'h3E300001;
        errors = 0; cyc = 0; p_in = 100; p_rq = 100; widx = 0;
        kw_cnt = 0; iw_cnt = 0; ld_cnt = 0; kwords = 0; iwords = 0; nwords = 0; jn = 16; jk = 3; wpr = 4;
        kpx = 9; ipx = 256;
        streaming = 1'b0; xfer_flag = 1'b0; chk_en = 1'b0; kchk_en = 1'b0; kpend_v = 1'b0; kpend_e = 8'd0;
        img_test = 1'b0; gr_flag = 8'd0; e1v = 8'd0; e2v = 8'd0;
        rst_n = 1'b0; job_start = 1'b0; cfg_n = 7'd16; cfg_k = 5'd3;
        in_data = 32'd0; in_valid = 1'b0; rd_req = 1'b0; rd_idx = 8'd0;
        rq_valid = 8'd0; rq_y = 48'd0; rq_wx = 32'd0; row_release = 1'b0;

        img_extra = 600;
        repeat (4) @(negedge clk);
        if (in_ready !== 1'b0 || rd_valid !== 1'b0 || k_loaded !== 1'b0 || i_loaded !== 1'b0 ||
            load_done !== 1'b0 || rows_avail !== 7'd0 || rsp_valid !== 8'd0 ||
            rq_ready !== 8'd0) begin
            errors = errors + 1;
            $display("ERROR: memory outputs not 0 during reset");
        end
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        run_job(16,  3, 100, 100);      // even sizes, no straddling
        run_job(19,  7,  60,  60);      // odd N and K: words straddle rows
        run_job(64, 16,  80, 100);      // largest image and kernel
        run_job(17,  2,  30,  50);
        run_job(23,  5, 100,  30);
        run_job(61, 11,  50, 100);
        run_job(16, 16, 100, 100);
        run_job(64,  2,  70,  70);

        // every image size: all row alignments of the write splitter
        img_extra = 40;
        for (ni = 16; ni <= 64; ni = ni + 1)
            run_job(ni, 2 + (ni % 15), 90, 100);

        if (errors == 0) $display("TB_MEM PASS (%0d cycles)", cyc);
        else             $display("TB_MEM FAIL (%0d errors)", errors);
        $finish;
    end

    initial begin
        #400000000;
        $display("TB_MEM WATCHDOG TIMEOUT");
        $finish;
    end

endmodule
