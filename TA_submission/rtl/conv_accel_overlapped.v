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
    // Reset bridge & job acceptance
    // -------------------------------------------------------------------------
    wire       sync_rst_n;
    rst_sync u_rst_sync (
        .clk        (clk),
        .rst_n      (rst_n),
        .sync_rst_n (sync_rst_n)
    );

    wire       ctrl_ready;
    wire       accept;
    wire [6:0] o_calc;
    wire [5:0] o_next;

    wire       pack_pend;
    assign accept = start & ready;
    assign o_calc = cfg_image_size - {2'b00, cfg_kernel_size} + 7'd1;
    assign o_next = o_calc[5:0];

    reg [6:0] cfg_n_r;
    reg [4:0] cfg_k_r;
    reg [5:0] cfg_o_r;
    reg [7:0] cfg_m_r;
    reg [4:0] cfg_s_r;

    always @(posedge clk) begin
        if (!sync_rst_n) begin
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

    assign ready = ctrl_ready & ~pack_pend;

    // -------------------------------------------------------------------------
    // Output-side job queue (overlapped jobs)
    // -------------------------------------------------------------------------
    wire       opack_done;
    reg        pack_busy;
    reg        pack_pend_r;
    reg  [5:0] o_pend;
    wire       pack_free  = ~pack_busy | opack_done;
    wire       pack_now   = accept & pack_free;
    wire       pack_queue = accept & ~pack_free;
    wire       pack_deq   = pack_pend_r & pack_free;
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
    wire        kern_rd_ready;
    wire        kern_rd_valid;
    wire [7:0]  kern_rd_wgt;
    wire        kern_loaded;

    wire        sm_k_wr_req, sm_k_wr_gnt;
    wire [5:0]  sm_k_wr_addr;
    wire [31:0] sm_k_wr_data;
    wire [3:0]  sm_k_wr_wmask;
    wire        sm_k_rd_req, sm_k_rd_gnt;
    wire [5:0]  sm_k_rd_addr;
    wire [31:0] sm_k_rd_data;

    wire        sm_ob_wr_req;
    wire [8:0]  sm_ob_wr_addr;
    wire [31:0] sm_ob_wr_data;
    wire [3:0]  sm_ob_wr_wmask;
    wire        sm_ob_rd_req;
    wire [8:0]  sm_ob_rd_addr;
    wire [31:0] sm_ob_rd_data;

    wire        sm_img_wr_req, sm_img_wr_gnt;
    wire [7:0]  sm_img_wr_addr;
    wire [31:0] sm_img_wr_data;
    wire [3:0]  sm_img_wr_wmask;
    wire        sm_img_rd0_req, sm_img_rd0_gnt;
    wire [7:0]  sm_img_rd0_addr;
    wire [31:0] sm_img_rd0_data;
    wire        sm_img_rd1_req, sm_img_rd1_gnt;
    wire [7:0]  sm_img_rd1_addr;
    wire [31:0] sm_img_rd1_data;

    wire [6:0]  img_rows_avail;
    wire        img_row_release;
    wire [3:0]  img_row_rel_cnt;
    wire        img_loaded;
    wire        img_load_done;

    wire        arr_en;
    wire [7:0]  arr_w_in;
    wire        arr_w_valid;
    wire        arr_w_clr;
    wire        arr_w_last;
    wire        arr_w_lane;
    wire [63:0] arr_p0_in;
    wire [63:0] arr_p1_in;
    wire        feeder_busy;

    wire [95:0] drain_acc;
    wire        drain_valid;
    wire        drain_done;
    wire        drain_busy;
    wire        rescale_in_ready;

    wire [31:0] rescaled_pix;
    wire        rescaled_valid;
    wire        obuf_wr_ready;

    wire        obuf_wr_done;
    wire        obuf_band_wr_done;
    wire [31:0] obuf_pix_data;
    wire [2:0]  obuf_pix_cnt;
    wire        obuf_pix_valid;
    wire        obuf_band_done;
    wire        opack_pix_ready;

    wire        tile_req;
    wire        tile_ack;
    wire [5:0]  tile_oy0;
    wire [5:0]  tile_ox0;
    wire        tile_fold;
    wire        tile_last_in_band;
    wire [3:0]  tile_band_rows;
    wire        band_start;
    wire [3:0]  band_rows;

    // -------------------------------------------------------------------------
    // Sub-module instantiations
    // -------------------------------------------------------------------------
    in_unpack u_in_unpack (
        .clk           (clk),
        .rst_n         (rst_n),
        .srst_n        (sync_rst_n),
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

    shared_mem u_shared_mem (
        .clk          (clk),
        .rst_n        (rst_n),
        .ob_wr_req    (sm_ob_wr_req),
        .ob_wr_addr   (sm_ob_wr_addr),
        .ob_wr_data   (sm_ob_wr_data),
        .ob_wr_wmask  (sm_ob_wr_wmask),
        .img_wr_req   (sm_img_wr_req),
        .img_wr_addr  (sm_img_wr_addr),
        .img_wr_data  (sm_img_wr_data),
        .img_wr_wmask (sm_img_wr_wmask),
        .img_wr_gnt   (sm_img_wr_gnt),
        .k_wr_req     (sm_k_wr_req),
        .k_wr_addr    (sm_k_wr_addr),
        .k_wr_data    (sm_k_wr_data),
        .k_wr_wmask   (sm_k_wr_wmask),
        .k_wr_gnt     (sm_k_wr_gnt),
        .ob_rd_req    (sm_ob_rd_req),
        .ob_rd_addr   (sm_ob_rd_addr),
        .ob_rd_data   (sm_ob_rd_data),
        .k_rd_req     (sm_k_rd_req),
        .k_rd_addr    (sm_k_rd_addr),
        .k_rd_gnt     (sm_k_rd_gnt),
        .k_rd_data    (sm_k_rd_data),
        .img_rd0_req  (sm_img_rd0_req),
        .img_rd0_addr (sm_img_rd0_addr),
        .img_rd0_gnt  (sm_img_rd0_gnt),
        .img_rd0_data (sm_img_rd0_data),
        .img_rd1_req  (sm_img_rd1_req),
        .img_rd1_addr (sm_img_rd1_addr),
        .img_rd1_gnt  (sm_img_rd1_gnt),
        .img_rd1_data (sm_img_rd1_data)
    );

    kern_mem u_kern_mem (
        .clk        (clk),
        .rst_n      (rst_n),
        .srst_n     (sync_rst_n),
        .job_start  (accept),
        .wr_data    (kern_wr_data),
        .wr_be      (kern_wr_be),
        .wr_last    (kern_wr_last),
        .wr_valid   (kern_wr_valid),
        .wr_ready   (kern_wr_ready),
        .rd_req     (kern_rd_req),
        .rd_idx     (kern_rd_idx),
        .rd_ready   (kern_rd_ready),
        .rd_valid   (kern_rd_valid),
        .rd_wgt     (kern_rd_wgt),
        .loaded     (kern_loaded),
        .k_wr_req   (sm_k_wr_req),
        .k_wr_addr  (sm_k_wr_addr),
        .k_wr_data  (sm_k_wr_data),
        .k_wr_wmask (sm_k_wr_wmask),
        .k_wr_gnt   (sm_k_wr_gnt),
        .k_rd_req   (sm_k_rd_req),
        .k_rd_addr  (sm_k_rd_addr),
        .k_rd_gnt   (sm_k_rd_gnt),
        .k_rd_data  (sm_k_rd_data)
    );

    img_mem u_img_mem (
        .clk          (clk),
        .rst_n        (rst_n),
        .srst_n       (sync_rst_n),
        .job_start    (accept),
        .cfg_n        (cfg_image_size),
        .wr_data      (img_wr_data),
        .wr_be        (img_wr_be),
        .wr_last      (img_wr_last),
        .wr_valid     (img_wr_valid),
        .wr_ready     (img_wr_ready),
        .img_wr_req   (sm_img_wr_req),
        .img_wr_addr  (sm_img_wr_addr),
        .img_wr_data  (sm_img_wr_data),
        .img_wr_wmask (sm_img_wr_wmask),
        .img_wr_gnt   (sm_img_wr_gnt),
        .rows_avail   (img_rows_avail),
        .row_release  (img_row_release),
        .row_rel_cnt  (img_row_rel_cnt),
        .loaded       (img_loaded),
        .load_done    (img_load_done)
    );

    tile_feeder u_tile_feeder (
        .clk               (clk),
        .rst_n             (rst_n),
        .srst_n            (sync_rst_n),
        .job_start         (accept),
        .cfg_n             (cfg_image_size),
        .cfg_k             (cfg_kernel_size),
        .cfg_o             (o_next),
        .kern_loaded       (kern_loaded),
        .tile_req          (tile_req),
        .tile_oy0          (tile_oy0),
        .tile_ox0          (tile_ox0),
        .tile_fold         (tile_fold),
        .tile_last_in_band (tile_last_in_band),
        .tile_ack          (tile_ack),
        .band_rd_done      (img_row_release),
        .band_rd_cnt       (img_row_rel_cnt),
        .drain_done        (drain_done),
        .kern_rd_req       (kern_rd_req),
        .kern_rd_idx       (kern_rd_idx),
        .kern_rd_ready     (kern_rd_ready),
        .kern_rd_valid     (kern_rd_valid),
        .kern_rd_wgt       (kern_rd_wgt),
        .img_rd0_req       (sm_img_rd0_req),
        .img_rd0_addr      (sm_img_rd0_addr),
        .img_rd0_gnt       (sm_img_rd0_gnt),
        .img_rd0_data      (sm_img_rd0_data),
        .img_rd1_req       (sm_img_rd1_req),
        .img_rd1_addr      (sm_img_rd1_addr),
        .img_rd1_gnt       (sm_img_rd1_gnt),
        .img_rd1_data      (sm_img_rd1_data),
        .arr_en            (arr_en),
        .arr_w_in          (arr_w_in),
        .arr_w_valid       (arr_w_valid),
        .arr_w_clr         (arr_w_clr),
        .arr_w_last        (arr_w_last),
        .arr_w_lane        (arr_w_lane),
        .arr_p0_in         (arr_p0_in),
        .arr_p1_in         (arr_p1_in),
        .drain_valid       (drain_valid),
        .drain_ready       (rescale_in_ready),
        .busy              (feeder_busy)
    );

    sys_array u_sys_array (
        .clk         (clk),
        .rst_n       (rst_n),
        .srst_n      (sync_rst_n),
        .en          (arr_en),
        .w_in        (arr_w_in),
        .w_valid     (arr_w_valid),
        .w_clr       (arr_w_clr),
        .w_last      (arr_w_last),
        .w_lane      (arr_w_lane),
        .p0_in       (arr_p0_in),
        .p1_in       (arr_p1_in),
        .drain_acc   (drain_acc),
        .drain_valid (drain_valid),
        .drain_ready (rescale_in_ready),
        .drain_done  (drain_done),
        .drain_busy  (drain_busy)
    );

    rescale #(.HALF_LANE(1)) u_rescale (
        .clk       (clk),
        .rst_n     (rst_n),
        .srst_n    (sync_rst_n),
        .acc_in    (drain_acc),
        .cfg_m     (cfg_m_r),
        .cfg_s     (cfg_s_r),
        .in_valid  (drain_valid),
        .in_ready  (rescale_in_ready),
        .pix_out   (rescaled_pix),
        .out_valid (rescaled_valid),
        .out_ready (obuf_wr_ready)
    );

    out_buf u_out_buf (
        .clk               (clk),
        .rst_n             (rst_n),
        .srst_n            (sync_rst_n),
        .tile_ack          (tile_ack),
        .tile_ox0          (tile_ox0),
        .tile_fold         (tile_fold),
        .tile_last_in_band (tile_last_in_band),
        .tile_band_rows    (tile_band_rows),
        .tile_o_cols       (cfg_o_r),
        .wr_data           (rescaled_pix),
        .wr_valid          (rescaled_valid),
        .wr_ready          (obuf_wr_ready),
        .wr_done           (obuf_wr_done),
        .band_wr_done      (obuf_band_wr_done),
        .band_start        (band_start),
        .band_rows         (band_rows),
        .o_cols            (cfg_o_r),
        .pix_data          (obuf_pix_data),
        .pix_cnt           (obuf_pix_cnt),
        .pix_valid         (obuf_pix_valid),
        .pix_ready         (opack_pix_ready),
        .band_done         (obuf_band_done),
        .ob_wr_req         (sm_ob_wr_req),
        .ob_wr_addr        (sm_ob_wr_addr),
        .ob_wr_data        (sm_ob_wr_data),
        .ob_wr_wmask       (sm_ob_wr_wmask),
        .ob_rd_req         (sm_ob_rd_req),
        .ob_rd_addr        (sm_ob_rd_addr),
        .ob_rd_data        (sm_ob_rd_data)
    );

    out_pack u_out_pack (
        .clk       (clk),
        .rst_n     (rst_n),
        .srst_n    (sync_rst_n),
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
        .clk               (clk),
        .rst_n             (rst_n),
        .srst_n            (sync_rst_n),
        .accept            (accept),
        .job_n             (cfg_n_r),
        .job_k             (cfg_k_r),
        .job_o             (cfg_o_r),
        .kern_loaded       (kern_loaded),
        .rows_avail        (img_rows_avail),
        .tile_ack          (tile_ack),
        .band_wr_done      (obuf_band_wr_done),
        .band_done         (obuf_band_done),
        .pack_done         (opack_done),
        .ready             (ctrl_ready),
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

endmodule
