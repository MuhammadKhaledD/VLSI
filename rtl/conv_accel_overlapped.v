// conv_accel_overlapped.v -- top level, overlapped-jobs version (bonus), selected by
// rtl/files_overlapped.f; the base design is rtl/conv_accel.v (rtl/files.f).  Same module
// name and ports (project FAQ): exactly one of the two is compiled.
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module conv_accel (
    input  wire        clk,
    input  wire        rst_n,

    // Job configuration
    input  wire [6:0]  cfg_image_size,
    input  wire [4:0]  cfg_kernel_size,
    input  wire [7:0]  cfg_scale,
    input  wire [4:0]  cfg_shift,
    input  wire        start,
    output wire        ready,
    output wire        done,

    // Input AXI-Stream-like interface
    input  wire [31:0] in_data,
    input  wire        in_valid,
    output wire        in_ready,

    // Output AXI-Stream-like interface
    output wire [31:0] out_data,
    output wire        out_valid,
    input  wire        out_ready
);

    // -------------------------------------------------------------------------
    // Job acceptance & configuration latching
    // -------------------------------------------------------------------------
    wire       ctrl_ready;
    wire       accept;
    wire [6:0] o_calc;
    wire [5:0] o_next;

    wire       pack_pend;                    // a job waits for the output side (overlap)
    assign accept = start & ready;
    assign o_calc = cfg_image_size - {2'b00, cfg_kernel_size} + 7'd1;
    assign o_next = o_calc[5:0];

    reg [6:0] cfg_n_r;
    reg [4:0] cfg_k_r;
    reg [5:0] cfg_o_r;
    reg [7:0] cfg_m_r;
    reg [4:0] cfg_s_r;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            cfg_n_r <= 7'd0;
            cfg_k_r <= 5'd0;
            cfg_o_r <= 6'd0;
            cfg_m_r <= 8'd0;
            cfg_s_r <= 5'd0;
        end else if (accept) begin
            cfg_n_r <= cfg_image_size;
            cfg_k_r <= cfg_kernel_size;
            cfg_o_r <= o_next;
            cfg_m_r <= cfg_scale;
            cfg_s_r <= cfg_shift;
        end
    end

    // Overlapped jobs: the controller raises ready as soon as the compute side is
    // free (the previous job's last band may still be streaming out).  At most
    // one job waits for out_pack, so ready is also held low while one does.
    // Both terms are flip-flops: no combinational path from rst_n to ready.
    assign ready = ctrl_ready & ~pack_pend;

    // -------------------------------------------------------------------------
    // Output-side job queue (overlapped jobs)
    //   out_pack counts the output words of one job (O*O pixels).  A job that is
    //   accepted while out_pack still sends the previous job's words keeps its O
    //   in o_pend and starts out_pack in the cycle of the previous pack_done.
    //   Its pixels cannot arrive earlier: out_pack takes no beat while idle
    //   (rem = 0), and out_buf streams the bands in job order.
    // -------------------------------------------------------------------------
    wire       opack_done;
    reg        pack_busy;                    // out_pack owns a job (start .. pack_done)
    reg        pack_pend_r;
    reg  [5:0] o_pend;
    wire       pack_free  = ~pack_busy | opack_done;
    wire       pack_now   = accept & pack_free;              // start out_pack at once
    wire       pack_queue = accept & ~pack_free;             // previous job still packing
    wire       pack_deq   = pack_pend_r & pack_free;         // queued job starts now
    wire       pack_start = pack_now | pack_deq;
    wire [5:0] pack_o     = pack_deq ? o_pend : o_next;
    assign pack_pend = pack_pend_r;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            pack_busy   <= 1'b0;
            pack_pend_r <= 1'b0;
        end else begin
            if (pack_start)        pack_busy <= 1'b1;
            else if (opack_done) pack_busy <= 1'b0;
            if (pack_queue)        pack_pend_r <= 1'b1;
            else if (pack_deq)     pack_pend_r <= 1'b0;
        end
    end
    always @(posedge clk) begin
        if (pack_queue) o_pend <= o_next;
    end

    // -------------------------------------------------------------------------
    // Interconnect wires
    // -------------------------------------------------------------------------
    wire [31:0] kern_wr_data;
    wire [3:0]  kern_wr_be;
    wire        kern_wr_last;
    wire        kern_wr_valid;
    wire        kern_wr_ready;

    wire [31:0] img_wr_data;
    wire [3:0]  img_wr_be;
    wire        img_wr_last;
    wire        img_wr_valid;
    wire        img_wr_ready;

    wire        unpack_busy;

    wire        kern_rd_req;
    wire [7:0]  kern_rd_idx;
    wire        kern_rd_valid;
    wire [7:0]  kern_rd_wgt;
    wire        kern_loaded;

    wire [7:0]   img_rq_valid;
    wire [47:0]  img_rq_y;
    wire [31:0]  img_rq_wx;
    wire [7:0]   img_rq_urgent;
    wire [7:0]   img_rsp_take;
    wire [7:0]   img_rsp_take2;
    wire [7:0]   img_rq_ready;
    wire [7:0]   img_rsp_valid;
    wire [255:0] img_rsp_data;
    wire [255:0] img_rsp_data2;
    wire [6:0]   img_rows_avail;
    wire         img_loaded;
    wire         img_load_done;

    wire        arr_en;
    wire [63:0] arr_w_in;
    wire [7:0]  arr_w_valid;
    wire [7:0]  arr_w_clr;
    wire [7:0]  arr_w_sw;
    wire [63:0] arr_s_in;
    wire [7:0]  arr_s_en;
    wire [63:0] arr_p_in;
    wire [7:0]  arr_p_valid;
    wire        drain_start;
    wire        arr_run;
    wire        feeder_busy;

    wire [95:0] drain_acc;
    wire        drain_valid;
    wire        drain_done;
    wire        rescale_in_ready;

    wire [31:0] rescaled_pix;
    wire        rescaled_valid;

    wire        obuf_wr_done;
    wire [31:0] obuf_pix_data;
    wire [2:0]  obuf_pix_cnt;
    wire        obuf_pix_valid;
    wire        obuf_band_done;
    wire        opack_pix_ready;

    wire        tile_start;
    wire [5:0]  tile_oy0;
    wire [5:0]  tile_ox0;
    wire [1:0]  tile_pk;
    wire        band_start;
    wire [3:0]  band_rows;

    // -------------------------------------------------------------------------
    // Sub-module instantiations
    // -------------------------------------------------------------------------
    in_unpack u_in_unpack (
        .clk           (clk),
        .rst_n         (rst_n),
        .job_start     (accept),
        .cfg_n         (cfg_image_size),
        .cfg_k         (cfg_kernel_size),
        .in_data       (in_data),
        .in_valid      (in_valid),
        .in_ready      (in_ready),
        .kern_wr_data  (kern_wr_data),
        .kern_wr_be    (kern_wr_be),
        .kern_wr_last  (kern_wr_last),
        .kern_wr_valid (kern_wr_valid),
        .kern_wr_ready (kern_wr_ready),
        .img_wr_data   (img_wr_data),
        .img_wr_be     (img_wr_be),
        .img_wr_last   (img_wr_last),
        .img_wr_valid  (img_wr_valid),
        .img_wr_ready  (img_wr_ready),
        .busy          (unpack_busy)
    );

    kern_mem u_kern_mem (
        .clk       (clk),
        .rst_n     (rst_n),
        .job_start (accept),
        .wr_data   (kern_wr_data),
        .wr_be     (kern_wr_be),
        .wr_last   (kern_wr_last),
        .wr_valid  (kern_wr_valid),
        .wr_ready  (kern_wr_ready),
        .rd_req    (kern_rd_req),
        .rd_idx    (kern_rd_idx),
        .rd_valid  (kern_rd_valid),
        .rd_wgt    (kern_rd_wgt),
        .loaded    (kern_loaded)
    );

    img_mem u_img_mem (
        .clk         (clk),
        .rst_n       (rst_n),
        .job_start   (accept),
        .cfg_n       (cfg_image_size),
        .wr_data     (img_wr_data),
        .wr_be       (img_wr_be),
        .wr_last     (img_wr_last),
        .wr_valid    (img_wr_valid),
        .wr_ready    (img_wr_ready),
        .rq_valid    (img_rq_valid),
        .rq_y        (img_rq_y),
        .rq_wx       (img_rq_wx),
        .rq_urgent   (img_rq_urgent),
        .rsp_take    (img_rsp_take),
        .rsp_take2   (img_rsp_take2),
        .rq_ready    (img_rq_ready),
        .rsp_valid   (img_rsp_valid),
        .rsp_data    (img_rsp_data),
        .rsp_data2   (img_rsp_data2),
        .rows_avail  (img_rows_avail),
        .row_release (1'b0),
        .loaded      (img_loaded),
        .load_done   (img_load_done)
    );

    tile_feeder u_tile_feeder (
        .clk         (clk),
        .rst_n       (rst_n),
        .tile_start  (tile_start),
        .tile_oy0    (tile_oy0),
        .tile_ox0    (tile_ox0),
        .tile_pk     (tile_pk),
        .cfg_n       (cfg_n_r),
        .cfg_k       (cfg_k_r),
        .rd_req      (kern_rd_req),
        .rd_idx      (kern_rd_idx),
        .rd_wgt      (kern_rd_wgt),
        .rq_valid    (img_rq_valid),
        .rq_y        (img_rq_y),
        .rq_wx       (img_rq_wx),
        .rq_urgent   (img_rq_urgent),
        .rsp_take    (img_rsp_take),
        .rsp_take2   (img_rsp_take2),
        .rq_ready    (img_rq_ready),
        .rsp_data    (img_rsp_data),
        .rsp_data2   (img_rsp_data2),
        .arr_en      (arr_en),
        .arr_w_in    (arr_w_in),
        .arr_w_valid (arr_w_valid),
        .arr_w_clr   (arr_w_clr),
        .arr_w_sw    (arr_w_sw),
        .arr_s_in    (arr_s_in),
        .arr_s_en    (arr_s_en),
        .arr_p_in    (arr_p_in),
        .arr_p_valid (arr_p_valid),
        .drain_start (drain_start),
        .arr_run     (arr_run),
        .busy        (feeder_busy)
    );

    sys_array u_sys_array (
        .clk         (clk),
        .rst_n       (rst_n),
        .en          (arr_en),
        .run         (arr_run),
        .w_in        (arr_w_in),
        .w_valid     (arr_w_valid),
        .w_clr       (arr_w_clr),
        .w_sw        (arr_w_sw),
        .s_in        (arr_s_in),
        .s_en        (arr_s_en),
        .p_in        (arr_p_in),
        .p_valid     (arr_p_valid),
        .drain_start (drain_start),
        .drain_ready (rescale_in_ready),
        .drain_acc   (drain_acc),
        .drain_valid (drain_valid),
        .drain_done  (drain_done)
    );

    rescale u_rescale (
        .clk       (clk),
        .rst_n     (rst_n),
        .acc_in    (drain_acc),
        .cfg_m     (cfg_m_r),
        .cfg_s     (cfg_s_r),
        .in_valid  (drain_valid),
        .in_ready  (rescale_in_ready),
        .pix_out   (rescaled_pix),
        .out_valid (rescaled_valid),
        .out_ready (1'b1)
    );

    out_buf u_out_buf (
        .clk        (clk),
        .rst_n      (rst_n),
        .drain_start(drain_start),
        .tile_ox0   (tile_ox0),
        .tile_pk    (tile_pk),
        .wr_data    (rescaled_pix),
        .wr_valid   (rescaled_valid),
        .wr_done    (obuf_wr_done),
        .band_start (band_start),
        .band_rows  (band_rows),
        .o_cols     (cfg_o_r),
        .pix_data   (obuf_pix_data),
        .pix_cnt    (obuf_pix_cnt),
        .pix_valid  (obuf_pix_valid),
        .pix_ready  (opack_pix_ready),
        .band_done  (obuf_band_done)
    );

   out_pack u_out_pack (
        .clk       (clk),
        .rst_n     (rst_n),
        .job_start (pack_start),
        .cfg_o     (pack_o),
        .pix_data  (obuf_pix_data),
        .pix_cnt   (obuf_pix_cnt),
        .pix_valid (obuf_pix_valid),
        .pix_ready (opack_pix_ready),
        .out_data  (out_data),
        .out_valid (out_valid),
        .out_ready (out_ready),
        .pack_done (opack_done)
    );

    ctrl_job u_ctrl_job (
        .clk         (clk),
        .rst_n       (rst_n),
        .accept      (accept),
        .job_n       (cfg_n_r),
        .job_k       (cfg_k_r),
        .job_o       (cfg_o_r),
        .kern_loaded (kern_loaded),
        .rows_avail  (img_rows_avail),
        .drain_start (drain_start),
        .wr_done     (obuf_wr_done),
        .band_done   (obuf_band_done),
        .pack_done   (opack_done),
        .ready       (ctrl_ready),
        .done        (done),
        .tile_start  (tile_start),
        .tile_oy0    (tile_oy0),
        .tile_ox0    (tile_ox0),
        .tile_pk     (tile_pk),
        .band_start  (band_start),
        .band_rows   (band_rows)
    );

endmodule