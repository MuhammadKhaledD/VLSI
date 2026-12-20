// ============================================================================
// tb_mem.v  --  self-checking testbench for shared_mem, kern_mem, img_mem
//
// Tests the unified 1 x 2 KB SRAM (words 0..255: 16-row image ring, 256..319:
// kernel, 320..511: output buffer), in_unpack -> img_mem shifting 1-word skid
// writer (including row-straddling words for odd N and ring wraparound with
// row_release/row_rel_cnt), kern_mem reads, and 2-port img_rd0/img_rd1 reads
// across every image size N = 16..64.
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
        .clk(clk), .rst_n(rst_n), .srst_n(rst_n), .job_start(job_start),
        .cfg_n(cfg_n), .cfg_k(cfg_k),
        .in_data(in_data), .in_valid(in_valid), .in_ready(in_ready),
        .kern_wr_data(kw_data), .kern_wr_be(kw_be), .kern_wr_last(kw_last),
        .kern_wr_valid(kw_valid), .kern_wr_ready(kw_ready),
        .img_wr_data(iw_data), .img_wr_be(iw_be), .img_wr_last(iw_last),
        .img_wr_valid(iw_valid), .img_wr_ready(iw_ready),
        .busy(unp_busy)
    );

    wire        k_wr_req, k_wr_gnt, k_rd_req, k_rd_gnt;
    wire [5:0]  k_wr_addr, k_rd_addr;
    wire [31:0] k_wr_data, k_rd_data;
    wire [3:0]  k_wr_wmask;

    wire        img_wr_req, img_wr_gnt;
    wire [7:0]  img_wr_addr;
    wire [31:0] img_wr_data;
    wire [3:0]  img_wr_wmask;

    reg         rd0_req, rd1_req;
    reg  [7:0]  rd0_addr, rd1_addr;
    wire        rd0_gnt, rd1_gnt;
    wire [31:0] rd0_data, rd1_data;

    shared_mem u_smem (
        .clk(clk), .rst_n(rst_n),
        .ob_wr_req(1'b0), .ob_wr_addr(9'd0), .ob_wr_data(32'd0), .ob_wr_wmask(4'd0),
        .img_wr_req(img_wr_req), .img_wr_addr(img_wr_addr), .img_wr_data(img_wr_data),
        .img_wr_wmask(img_wr_wmask), .img_wr_gnt(img_wr_gnt),
        .k_wr_req(k_wr_req), .k_wr_addr(k_wr_addr), .k_wr_data(k_wr_data),
        .k_wr_wmask(k_wr_wmask), .k_wr_gnt(k_wr_gnt),
        .ob_rd_req(1'b0), .ob_rd_addr(9'd0), .ob_rd_data(),
        .k_rd_req(k_rd_req), .k_rd_addr(k_rd_addr), .k_rd_gnt(k_rd_gnt),
        .k_rd_data(k_rd_data),
        .img_rd0_req(rd0_req), .img_rd0_addr(rd0_addr), .img_rd0_gnt(rd0_gnt),
        .img_rd0_data(rd0_data),
        .img_rd1_req(rd1_req), .img_rd1_addr(rd1_addr), .img_rd1_gnt(rd1_gnt),
        .img_rd1_data(rd1_data)
    );

    reg        rd_req;
    reg  [7:0] rd_idx;
    wire       rd_ready, rd_valid;
    wire [7:0] rd_wgt;
    wire       k_loaded;

    kern_mem u_k (
        .clk(clk), .rst_n(rst_n), .srst_n(rst_n), .job_start(job_start),
        .wr_data(kw_data), .wr_be(kw_be), .wr_last(kw_last),
        .wr_valid(kw_valid), .wr_ready(kw_ready),
        .rd_req(rd_req), .rd_idx(rd_idx), .rd_ready(rd_ready),
        .rd_valid(rd_valid), .rd_wgt(rd_wgt),
        .loaded(k_loaded),
        .k_wr_req(k_wr_req), .k_wr_addr(k_wr_addr), .k_wr_data(k_wr_data),
        .k_wr_wmask(k_wr_wmask), .k_wr_gnt(k_wr_gnt),
        .k_rd_req(k_rd_req), .k_rd_addr(k_rd_addr), .k_rd_gnt(k_rd_gnt),
        .k_rd_data(k_rd_data)
    );

    wire [6:0] rows_avail;
    reg        row_release;
    reg  [3:0] row_rel_cnt;
    wire       i_loaded, load_done;

    img_mem u_i (
        .clk(clk), .rst_n(rst_n), .srst_n(rst_n), .job_start(job_start), .cfg_n(cfg_n),
        .wr_data(iw_data), .wr_be(iw_be), .wr_last(iw_last),
        .wr_valid(iw_valid), .wr_ready(iw_ready),
        .img_wr_req(img_wr_req), .img_wr_addr(img_wr_addr), .img_wr_data(img_wr_data),
        .img_wr_wmask(img_wr_wmask), .img_wr_gnt(img_wr_gnt),
        .rows_avail(rows_avail), .row_release(row_release), .row_rel_cnt(row_rel_cnt),
        .loaded(i_loaded), .load_done(load_done)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer seed, errors, cyc;
    integer jn, jk, kpx, ipx, kwords, iwords, nwords, wpr;
    reg [7:0]  ker  [0:255];
    reg [7:0]  img  [0:4095];
    reg [31:0] stim [0:1151];

    task build_job(input integer n, input integer k);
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

    integer p_in, widx;
    reg     streaming, xfer_flag;
    always @(negedge clk) begin
        if (rst_n && streaming) begin
            if (xfer_flag) begin in_valid = 1'b0; xfer_flag = 1'b0; end
            if (!in_valid && widx < nwords && (({$random(seed)} % 100) < p_in)) begin
                in_valid = 1'b1; in_data = stim[widx]; widx = widx + 1;
            end else if (!in_valid) in_data = $random(seed);
        end
    end

    integer kw_cnt, iw_cnt, ld_cnt, img_extra, ni;
    reg     chk_en;
    always @(posedge clk) begin
        cyc = cyc + 1;
        if (rst_n) begin
            if (in_valid && in_ready) xfer_flag = 1'b1;
            if (chk_en) begin
                if (^{in_ready, k_loaded, i_loaded, load_done, rd_valid, rows_avail} === 1'bx) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: X on a memory status output", $time);
                end
                if (load_done) ld_cnt = ld_cnt + 1;
                if (k_loaded && kw_cnt < kwords) begin
                    errors = errors + 1;
                    $display("ERROR t=%0t: kern_mem loaded before all kernel words", $time);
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

    // ---- kernel read check (1-cycle latency when rd_ready) ----
    reg       kchk_en, kpend_v;
    reg [7:0] kpend_e;
    always @(posedge clk) begin
        if (rst_n && kchk_en) begin
            if (rd_valid !== kpend_v) begin
                errors = errors + 1;
                $display("ERROR t=%0t: rd_valid %b expected %b", $time, rd_valid, kpend_v);
            end else if (kpend_v && rd_wgt !== kpend_e) begin
                errors = errors + 1;
                $display("ERROR t=%0t: rd_wgt %h expected %h", $time, rd_wgt, kpend_e);
            end
            kpend_v = rd_req && rd_ready;
            kpend_e = (rd_req && rd_ready) ? ker[rd_idx] : 8'd0;
        end
    end

    task do_kern_reads;
        integer i, j;
        begin
            kpend_v = 1'b0; kpend_e = 8'd0;
            @(negedge clk); kchk_en = 1'b1;
            for (i = 0; i < kpx; i = i + 1) begin
                @(negedge clk); rd_req = 1'b1; rd_idx = i;
            end
            for (j = 0; j < 200; j = j + 1) begin
                @(negedge clk);
                if (({$random(seed)} % 100) < 60) begin
                    rd_req = 1'b1; rd_idx = {$random(seed)} % kpx;
                end else begin
                    rd_req = 1'b0; rd_idx = $random(seed);
                end
            end
            @(negedge clk); rd_req = 1'b0;
            repeat (4) @(posedge clk);
            @(negedge clk); kchk_en = 1'b0;
        end
    endtask

    // ---- 2-port shared_mem image read check (1-cycle latency after grant) ----
    task check_word(input integer y, input integer wx, input [31:0] got);
        integer ln, xc;
        begin
            for (ln = 0; ln < 4; ln = ln + 1) begin
                xc = 4 * wx + ln;
                if (xc < jn && got[8*ln +: 8] !== img[y * jn + xc]) begin
                    errors = errors + 1;
                    if (errors <= 20)
                        $display("ERROR t=%0t: img y=%0d x=%0d got %h exp %h",
                                 $time, y, xc, got[8*ln +: 8], img[y * jn + xc]);
                end
            end
        end
    endtask

    task do_img_reads(input integer y0, input integer ny, input integer extra);
        integer sent, total, r0y, r0w, r1y, r1w, p0v, p1v, p0y, p0w, p1y, p1w, guard;
        begin
            total = ny * wpr + extra;
            sent = 0; p0v = 0; p1v = 0;
            r0y = 0; r0w = 0; r1y = 0; r1w = 0;
            guard = 0;
            @(negedge clk);
            rd0_req = 1'b0; rd1_req = 1'b0;
            while ((sent < total || p0v || p1v) && guard < 20 * total + 500) begin
                if (sent < total) begin
                    if (sent < ny * wpr) begin r0y = y0 + (sent / wpr); r0w = sent % wpr; end
                    else begin r0y = y0 + ({$random(seed)} % ny); r0w = {$random(seed)} % wpr; end
                    rd0_req = 1'b1; rd0_addr = {r0y[3:0], r0w[3:0]};
                    sent = sent + 1;
                end else rd0_req = 1'b0;
                if (sent < total) begin
                    if (sent < ny * wpr) begin r1y = y0 + (sent / wpr); r1w = sent % wpr; end
                    else begin r1y = y0 + ({$random(seed)} % ny); r1w = {$random(seed)} % wpr; end
                    rd1_req = 1'b1; rd1_addr = {r1y[3:0], r1w[3:0]};
                    sent = sent + 1;
                end else rd1_req = 1'b0;

                @(posedge clk);
                if (p0v) check_word(p0y, p0w, rd0_data);
                if (p1v) check_word(p1y, p1w, rd1_data);
                p0v = rd0_req && rd0_gnt; p0y = r0y; p0w = r0w;
                p1v = rd1_req && rd1_gnt; p1y = r1y; p1w = r1w;
                @(negedge clk);
                guard = guard + 1;
            end
            rd0_req = 1'b0; rd1_req = 1'b0;
            if (guard >= 20 * total + 500) begin
                errors = errors + 1;
                $display("ERROR: do_img_reads timeout");
            end
        end
    endtask

    task run_job(input integer n, input integer k, input integer pin);
        integer guard, rbase, reln;
        begin
            build_job(n, k);
            p_in = pin;
            kw_cnt = 0; iw_cnt = 0; ld_cnt = 0; widx = 0; rbase = 0;
            chk_en = 1'b0; xfer_flag = 1'b0; kchk_en = 1'b0;

            @(negedge clk);
            cfg_n = n; cfg_k = k; job_start = 1'b1; in_valid = 1'b0; streaming = 1'b1;
            @(negedge clk);
            job_start = 1'b0; chk_en = 1'b1;

            guard = 0;
            while (!(k_loaded === 1'b1 && i_loaded === 1'b1) && guard < 80 * nwords + 4000) begin
                @(posedge clk);
                guard = guard + 1;
                if (k_loaded === 1'b1 && (jn - rbase > 14) && (rows_avail >= rbase + 8)) begin
                    reln = 8;
                    do_img_reads(rbase, reln, 8);
                    @(negedge clk); row_release = 1'b1; row_rel_cnt = reln[3:0];
                    @(negedge clk); row_release = 1'b0;
                    rbase = rbase + reln;
                end
            end
            if (!(k_loaded === 1'b1 && i_loaded === 1'b1)) begin
                errors = errors + 1;
                $display("ERROR N=%0d K=%0d: load timeout (k=%0d/%0d i=%0d/%0d rbase=%0d)",
                         n, k, kw_cnt, kwords, iw_cnt, iwords, rbase);
            end
            repeat (3) @(posedge clk);
            if (kw_cnt != kwords || iw_cnt != iwords) begin
                errors = errors + 1;
                $display("ERROR N=%0d: %0d/%0d kern, %0d/%0d img words", n, kw_cnt, kwords, iw_cnt, iwords);
            end
            if (rows_avail !== jn[6:0] || ld_cnt != 1) begin
                errors = errors + 1;
                $display("ERROR N=%0d: rows_avail=%0d (exp %0d) ld_cnt=%0d", n, rows_avail, jn, ld_cnt);
            end
            streaming = 1'b0; @(negedge clk); in_valid = 1'b0;

            do_kern_reads;
            do_img_reads(rbase, jn - rbase, img_extra);
            chk_en = 1'b0;
        end
    endtask

    initial begin
        seed = 32'h3E300001;
        errors = 0; cyc = 0; p_in = 100; widx = 0;
        kw_cnt = 0; iw_cnt = 0; ld_cnt = 0; kwords = 0; iwords = 0; nwords = 0;
        jn = 16; jk = 3; wpr = 4; kpx = 9; ipx = 256;
        streaming = 1'b0; xfer_flag = 1'b0; chk_en = 1'b0; kchk_en = 1'b0;
        kpend_v = 1'b0; kpend_e = 8'd0;
        rst_n = 1'b0; job_start = 1'b0; cfg_n = 7'd16; cfg_k = 5'd3;
        in_data = 32'd0; in_valid = 1'b0; rd_req = 1'b0; rd_idx = 8'd0;
        rd0_req = 1'b0; rd0_addr = 8'd0; rd1_req = 1'b0; rd1_addr = 8'd0;
        row_release = 1'b0; row_rel_cnt = 4'd8;

        img_extra = 200;
        repeat (4) @(negedge clk);
        if (in_ready !== 1'b0 || rd_valid !== 1'b0 || k_loaded !== 1'b0 ||
            i_loaded !== 1'b0 || load_done !== 1'b0 || rows_avail !== 7'd0) begin
            errors = errors + 1;
            $display("ERROR: memory outputs not 0 during reset");
        end
        rst_n = 1'b1;
        repeat (2) @(negedge clk);

        run_job(16,  3, 100);
        run_job(19,  7,  60);
        run_job(64, 16,  80);
        run_job(17,  2,  30);
        run_job(23,  5, 100);
        run_job(61, 11,  50);
        run_job(16, 16, 100);
        run_job(64,  2,  70);

        img_extra = 20;
        for (ni = 16; ni <= 64; ni = ni + 1)
            run_job(ni, 2 + (ni % 15), 90);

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
