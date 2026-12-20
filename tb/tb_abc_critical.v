// tb_abc_critical.v - cross-member integration stress test of conv_accel (Verilog-2005)
//
// Targets the hazards between the three feature sets merged on one design:
//   B + C : S3 speculative pixel prefetch vs. S5 early compute (bursty / slow in_valid, so the
//           array catches up with the image load): every image read must be below rows_avail,
//           below N, and never hit the address that the write port touches in the same cycle.
//   A+B+C : S6 ping-pong band output + zero-slack done + S9 clock gating: output sizes whose pixel
//           count is / is not a multiple of 4, long out_ready stalls across several bands,
//           back-to-back jobs; out_buf write bank must never be the bank that is streaming.
//   A + C : asynchronous reset in the middle of a job (ready_r, cg_en): ready, done, in_ready,
//           out_valid are 0 during reset, start is held high through reset and release, and the
//           first job after reset must be bit-exact (X in any output word is a mismatch).
//
// Expected output comes from model/gold.py through tb/gen_abc_critical.py (one .dat per scenario).
//   python3 tb/gen_abc_critical.py sim/out/abc
//   vvp -n sim/out/tb_abc_critical +sc=sim/out/abc/pp_o16_free.dat
// Inputs change on the falling edge, outputs are sampled on the rising edge.
// The interrupted job of a reset scenario is not checked; all other jobs must match word for word.
`timescale 1ns/1ps

module tb_abc_critical;
  localparam MAXJ   = 4;
  localparam MAXIN  = 5000;
  localparam MAXOUT = 4200;

  reg         clk = 1'b0, rst_n = 1'b0;
  reg  [6:0]  cfg_image_size = 0;
  reg  [4:0]  cfg_kernel_size = 0;
  reg  [7:0]  cfg_scale = 0;
  reg  [4:0]  cfg_shift = 0;
  reg         start = 1'b0;
  wire        ready, done;
  reg  [31:0] in_data = 0;
  reg         in_valid = 1'b0;
  wire        in_ready;
  wire [31:0] out_data;
  wire        out_valid;
  reg         out_ready = 1'b1;

  conv_accel dut (
    .clk(clk), .rst_n(rst_n),
    .cfg_image_size(cfg_image_size), .cfg_kernel_size(cfg_kernel_size),
    .cfg_scale(cfg_scale), .cfg_shift(cfg_shift),
    .start(start), .ready(ready), .done(done),
    .in_data(in_data), .in_valid(in_valid), .in_ready(in_ready),
    .out_data(out_data), .out_valid(out_valid), .out_ready(out_ready));

  always #5 clk = ~clk;

  // ---------------- scenario data ----------------
  reg [8*512-1:0] scname;
  integer fd, r, rr, j;
  integer njobs, rst_job, rst_at, in_mode, out_mode;
  integer jN [0:MAXJ-1], jK [0:MAXJ-1], jM [0:MAXJ-1], jS [0:MAXJ-1];
  integer jnin [0:MAXJ-1], jnout [0:MAXJ-1], jib [0:MAXJ-1], job_ [0:MAXJ-1];
  reg [31:0] inw  [0:MAXIN-1];
  reg [31:0] expw [0:MAXOUT-1];
  reg [31:0] tmpw;

  // ---------------- state shared by monitor and drivers ----------------
  integer cyc = 0, errors = 0;
  integer cur = 0;                    // job being run
  reg     job_active = 1'b0;          // accepted, done not yet seen
  reg     check_cur = 1'b0;
  reg     acc_ev = 1'b0, done_ev = 1'b0;
  integer in_idx = 0, in_end = 0, in_base = 0, nout_cur = 0, ob = 0, ow = 0;
  reg     in_run = 1'b0, in_taken = 1'b0, gap_set = 1'b0;
  integer gap_left = 0;
  integer ostall = 0, ocnt = 0;
  integer acc_cyc = 0, last_ow_cyc = 0, done_cnt = 0, lat_max = 0;
  reg     prev_hold = 1'b0, prev_done = 1'b0;
  reg [31:0] prev_data = 0;
  integer seed = 77;
  reg     rst_applied = 1'b0;
  // evidence counters
  integer ov_cnt = 0, bwait_cnt = 0, early_tiles = 0, rq_cnt = 0, wlow_cnt = 0;

  task err(input [8*64-1:0] msg);
    begin
      errors = errors + 1;
      if (errors <= 12) $display("ERROR t=%0t cyc=%0d job %0d: %0s", $time, cyc, cur, msg);
    end
  endtask

  function integer rnd(input integer n);
    rnd = ({$random(seed)} & 32'h7fffffff) % n;
  endfunction

  // ---------------- monitor: samples on the rising edge ----------------
  integer ci;
  always @(posedge clk) begin
    cyc = cyc + 1;
    in_taken = 1'b0;
    done_ev  = 1'b0;
    if (!rst_n) begin
      prev_hold = 1'b0;
      prev_done = 1'b0;
      if (cyc > 2 && (ready !== 1'b0 || done !== 1'b0 || in_ready !== 1'b0 || out_valid !== 1'b0))
        err("ready/done/in_ready/out_valid not 0 during reset");
    end else begin
      if (^{ready, done, in_ready, out_valid} === 1'bx) err("X on a control output");

      // ---- job acceptance
      if (start && ready) begin
        if (job_active) err("job accepted while another is active");
        acc_ev     = 1'b1;
        job_active = 1'b1;
        acc_cyc    = cyc;
        in_idx     = 0;  in_end = jnin[cur];  in_base = jib[cur];
        nout_cur   = jnout[cur];  ob = job_[cur];  ow = 0;
        ocnt       = 0;
        ostall     = (out_mode == 2) ? 800 : 0;
        in_run     = 1'b1;  gap_set = 1'b0;  gap_left = 0;
      end else if (job_active && ready === 1'b1) begin
        if (in_idx < in_end) err("ready is 1 while input words still remain");
`ifndef OVERLAPPED
        else err("ready is 1 while a job is running");
`endif
      end

      // ---- input stream
      if (in_valid && in_ready) begin
        if (!job_active) err("input word taken without an accepted job");
        in_idx   = in_idx + 1;
        in_taken = 1'b1;
      end

      // ---- output stream
      if (out_valid !== 1'b0 && !job_active && !(start && ready)) err("out_valid without a running job");
      if (prev_hold && (out_valid !== 1'b1 || out_data !== prev_data))
        err("out_valid/out_data changed before the transfer");
      prev_hold = out_valid && !out_ready;
      prev_data = out_data;
      if (out_valid && out_ready) begin
        if (ow >= nout_cur) err("more output words than expected");
        else if (check_cur && out_data !== expw[ob + ow]) begin
          err("output word mismatch");
          if (errors <= 12) $display("       word %0d got %h expected %h", ow, out_data, expw[ob + ow]);
        end
        ow = ow + 1;
        ocnt = ocnt + 1;
        last_ow_cyc = cyc;
        if (out_mode == 2 && (ocnt % 48) == 0) ostall = 700;
        if (out_mode == 3 && (ocnt % 32) == 0) ostall = 500;
      end

      // ---- done: one cycle, after the last output word was transferred
      if (done === 1'b1) begin
        if (!job_active) err("done without a running job");
        else begin
          if (ow != nout_cur) err("done before the last output word");
          if (prev_done) err("done longer than one cycle");
          if (cyc - last_ow_cyc < 1 || cyc - last_ow_cyc > 3) err("done not right after the last word");
          if (cyc - last_ow_cyc > lat_max) lat_max = cyc - last_ow_cyc;
          done_cnt = done_cnt + 1;
          job_active = 1'b0;
          in_run     = 1'b0;
          done_ev    = 1'b1;
          if (check_cur)
            $display("  job %0d N=%0d K=%0d: %0d cycles, %0d words, done %0d cycle(s) after last word",
                     cur, jN[cur], jK[cur], cyc - acc_cyc, ow, cyc - last_ow_cyc);
        end
      end
      prev_done = (done === 1'b1);

      // ---- B + C hazards: image reads (hierarchical probes)
      for (ci = 0; ci < 8; ci = ci + 1) begin
        if (dut.img_rq_valid[ci] === 1'b1) begin
          rq_cnt = rq_cnt + 1;
          if (dut.img_rq_y[6*ci +: 6] >= dut.img_rows_avail) err("image read row >= rows_avail");
          if (dut.img_rq_y[6*ci +: 6] >= dut.u_tile_feeder.n_q) err("image read row >= N");
        end
      end
      // read and write of one bank address in the same cycle
      if (dut.u_img_mem.pcsb0_0 === 1'b0 && dut.u_img_mem.loaded_r === 1'b0 &&
          dut.u_img_mem.g0 === 1'b1 && dut.u_img_mem.pad0_0 === dut.u_img_mem.ra1_0)
        err("img_mem bank0: write and read of one address");
      if (dut.u_img_mem.pcsb0_1 === 1'b0 && dut.u_img_mem.loaded_r === 1'b0 &&
          dut.u_img_mem.g1 === 1'b1 && dut.u_img_mem.pad0_1 === dut.u_img_mem.ra1_1)
        err("img_mem bank1: write and read of one address");
      if (dut.tile_start && !dut.img_loaded) early_tiles = early_tiles + 1;

      // ---- S6 hazards: output buffer
`ifdef OVERLAPPED
      if (dut.u_out_buf.wr_valid === 1'b1 && dut.u_out_buf.issue === 1'b1 &&
          {dut.u_out_buf.wr_bank, dut.u_out_buf.ox, dut.u_out_buf.bh} ===
          {dut.u_out_buf.rd_bank, dut.u_out_buf.rcol, dut.u_out_buf.ro[2]})
        err("out_buf: write and read of one address");
      if (dut.u_out_buf.wr_valid === 1'b1 && dut.u_out_buf.rd_act === 1'b1) begin
        ov_cnt = ov_cnt + 1;
        if (dut.u_out_buf.wr_bank === dut.u_out_buf.rd_bank) err("out_buf: write into the streaming band");
      end
      if (dut.u_ctrl_job.st === 3'd5) bwait_cnt = bwait_cnt + 1;
`else
      if (dut.u_out_buf.wr_valid === 1'b1 && (dut.u_out_buf.rd_act === 1'b1 || dut.u_out_buf.pv_r === 1'b1))
        err("out_buf: write collides with active read");
      if (dut.u_out_buf.rd_act === 1'b1 && dut.u_tile_feeder.busy === 1'b1)
        ov_cnt = ov_cnt + 1;
      if (dut.u_ctrl_job.st === 3'd5 || dut.drain_pend_r === 1'b1)
        bwait_cnt = bwait_cnt + 1;
`endif
    end
  end

  // ---------------- drivers: change inputs on the falling edge ----------------
  function integer calc_gap(input integer idx);
    begin
      case (in_mode)
        1: calc_gap = (rnd(100) < 40) ? 1 + rnd(6) : 0;
        2: calc_gap = (idx > 0 && (idx % 90) == 89) ? 250 : 0;
        3: calc_gap = 7;
        default: calc_gap = 0;
      endcase
    end
  endfunction

  always @(negedge clk) begin
    // input side
    if (!rst_n || !in_run) begin
      in_valid = 1'b0;
      in_data  = $random(seed);
    end else if (in_valid && !in_taken) begin
      // held until transferred
    end else begin
      in_valid = 1'b0;
      in_data  = $random(seed);
      if (in_idx < in_end) begin
        if (!gap_set) begin gap_left = calc_gap(in_idx); gap_set = 1'b1; end
        if (gap_left > 0) gap_left = gap_left - 1;
        else begin
          in_valid = 1'b1;
          in_data  = inw[in_base + in_idx];
          gap_set  = 1'b0;
        end
      end
    end
    // output side
    if (!rst_n) out_ready = 1'b1;
    else begin
      case (out_mode)
        0: out_ready = 1'b1;
        1: out_ready = (rnd(100) < 50);
        default: begin
          if (ostall > 0) begin ostall = ostall - 1; out_ready = 1'b0; end
          else out_ready = 1'b1;
        end
      endcase
    end
  end

  // ---------------- main sequence ----------------
  integer t, k;
  task run_job(input integer jj);
    begin
      cur       = jj;
      check_cur = (jj != rst_job);
      @(negedge clk);
      cfg_image_size  = jN[jj];
      cfg_kernel_size = jK[jj];
      cfg_scale       = jM[jj];
      cfg_shift       = jS[jj];
      start           = 1'b1;
      while (!acc_ev) @(negedge clk);
      acc_ev = 1'b0;
      start  = 1'b0;                              // configuration may change after acceptance
      cfg_image_size  = $random(seed);
      cfg_kernel_size = $random(seed);
      cfg_scale       = $random(seed);
      cfg_shift       = $random(seed);
      if (jj == rst_job) begin
        t = 0;
        while (t < rst_at && job_active) begin @(negedge clk); t = t + 1; end
        if (job_active) begin
          $display("  job %0d interrupted by reset %0d cycles after acceptance (%0d of %0d output words out)",
                   jj, t, ow, nout_cur);
          #1 rst_n = 1'b0;                        // asynchronous: between two clock edges
          rst_applied = 1'b1;
          in_run = 1'b0; job_active = 1'b0; in_valid = 1'b0;
          if (jj + 1 < njobs) begin               // next job requested while still in reset
            cfg_image_size  = jN[jj+1];
            cfg_kernel_size = jK[jj+1];
            cfg_scale       = jM[jj+1];
            cfg_shift       = jS[jj+1];
            start           = 1'b1;
          end
          repeat (3) @(negedge clk);
          rst_n = 1'b1;
          cur = jj + 1;
        end else begin
          $display("  job %0d finished before the reset point (%0d cycles); no reset applied", jj, rst_at);
          errors = errors + 1000;                 // the scenario must hit a running job
        end
      end else begin
        while (job_active) @(negedge clk);
      end
    end
  endtask

  initial begin
    if (!$value$plusargs("sc=%s", scname)) begin
      $display("TB_ABC FAIL: +sc=<scenario.dat> missing");
      $finish;
    end
    fd = $fopen(scname, "r");
    if (fd == 0) begin $display("TB_ABC FAIL: cannot open %0s", scname); $finish; end
    r = $fscanf(fd, "%d %d %d %d %d", njobs, rst_job, rst_at, in_mode, out_mode);
    k = 0; t = 0;
    for (j = 0; j < njobs; j = j + 1) begin
      r = $fscanf(fd, "%d %d %d %d %d %d", jN[j], jK[j], jM[j], jS[j], jnin[j], jnout[j]);
      jib[j] = k;  job_[j] = t;
      for (r = 0; r < jnin[j];  r = r + 1) begin tmpw = 0; rr = $fscanf(fd, "%h", tmpw); inw[k + r]  = tmpw; end
      for (r = 0; r < jnout[j]; r = r + 1) begin tmpw = 0; rr = $fscanf(fd, "%h", tmpw); expw[t + r] = tmpw; end
      k = k + jnin[j];  t = t + jnout[j];
    end
    $fclose(fd);
    $display("scenario %0s: %0d job(s) in_mode %0d out_mode %0d rst_job %0d rst_at %0d",
             scname, njobs, in_mode, out_mode, rst_job, rst_at);

    rst_n = 1'b0;
    repeat (4) @(negedge clk);
    rst_n = 1'b1;
    j = 0;
    while (j < njobs) begin
      run_job(j);
      j = j + 1;
    end
    repeat (20) @(negedge clk);
    if (job_active) err("job still active at the end");
    if (out_valid !== 1'b0) err("out_valid after the last done");
    if (done_cnt != njobs - (rst_applied ? 1 : 0))
      err("number of done pulses wrong");
    $display("  evidence: reads=%0d tiles-before-loaded=%0d write-while-streaming=%0d BWAIT-cycles=%0d done-latency<=%0d",
             rq_cnt, early_tiles, ov_cnt, bwait_cnt, lat_max);
    if (errors == 0) $display("TB_ABC PASS %0s", scname);
    else             $display("TB_ABC FAIL %0s (%0d error(s))", scname, errors);
    $finish;
  end

  initial begin
    #1;
    wait (cyc > 4000000);
    $display("TB_ABC FAIL: watchdog (4M cycles)");
    $finish;
  end
endmodule
