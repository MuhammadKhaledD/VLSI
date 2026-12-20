// ============================================================================
// kern_mem.v  --  kernel weight controller + 4-byte word cache (Verilog-2005)
//
// Backed by shared_mem words 192..255 (64 words = 256 bytes, K <= 16).
//   * Write side: 1-word input skid isolates in_data/in_valid from SRAM pins;
//     streams at 1 word/cycle unless out_buf writes simultaneously on Port 0.
//   * Read side: 1-word (32-bit) cache eliminates 75% of SRAM reads during
//     sequential kernel streaming (miss on idx%4==0, cache hit on idx%4==1..3),
//     plus same-cycle forwarding from miss response on back-to-back reads.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module kern_mem (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 srst_n,
    input  wire                 job_start,
    // write side (from in_unpack kern_wr_*)
    input  wire [`WORD_W-1:0]   wr_data,
    input  wire [3:0]           wr_be,
    input  wire                 wr_last,
    input  wire                 wr_valid,
    output wire                 wr_ready,
    // read side (from tile_feeder)
    input  wire                 rd_req,
    input  wire [7:0]           rd_idx,
    output wire                 rd_ready,
    output wire                 rd_valid,
    output wire [`WGT_W-1:0]    rd_wgt,
    // status
    output wire                 loaded,
    // shared_mem interface
    output wire                 k_wr_req,
    output wire [5:0]           k_wr_addr,
    output wire [31:0]          k_wr_data,
    output wire [3:0]           k_wr_wmask,
    input  wire                 k_wr_gnt,
    output wire                 k_rd_req,
    output wire [5:0]           k_rd_addr,
    input  wire                 k_rd_gnt,
    input  wire [31:0]          k_rd_data
);

    // ---- 1-word write skid buffer ------------------------------------------
    reg        sk_v, sk_last;
    reg [31:0] sk_data;
    reg [3:0]  sk_be;
    reg [5:0]  waddr;
    reg        loaded_r;

    wire wr_consume = sk_v & k_wr_gnt;
    assign wr_ready = ~loaded_r & (~sk_v | (~sk_last & k_wr_gnt));
    wire wr_take    = wr_valid & wr_ready;

    assign k_wr_req   = sk_v;
    assign k_wr_addr  = waddr;
    assign k_wr_data  = sk_data;
    assign k_wr_wmask = sk_be;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) loaded_r <= 1'b0;
        else if (job_start) loaded_r <= 1'b0;
        else if (wr_consume && sk_last) loaded_r <= 1'b1;
    end

    always @(posedge clk) begin
        if (!srst_n) begin
            sk_v    <= 1'b0;
            sk_last <= 1'b0;
            waddr   <= 6'd0;
        end else if (job_start) begin
            sk_v    <= 1'b0;
            sk_last <= 1'b0;
            waddr   <= 6'd0;
        end else begin
            if (wr_consume)
                waddr <= waddr + 6'd1;
            if (wr_take) begin
                sk_v    <= 1'b1;
                sk_last <= wr_last;
            end else if (wr_consume) begin
                sk_v    <= 1'b0;
                sk_last <= 1'b0;
            end
        end
        if (wr_take) begin
            sk_data <= wr_data;
            sk_be   <= wr_be;
        end
    end

    assign loaded = loaded_r;

    // ---- 1-word (4-byte) read cache + same-word forwarding -----------------
    reg        cache_v;
    reg [5:0]  cache_tag;
    reg [31:0] cache_data;

    reg        hit_q, miss_q;
    reg [1:0]  sel_q;
    reg [5:0]  miss_tag_q;
    reg [31:0] hit_word_q;

    wire       miss_fwd  = miss_q & (rd_idx[7:2] == miss_tag_q);
    wire       cache_hit = (cache_v & (rd_idx[7:2] == cache_tag)) | miss_fwd;
    wire [31:0] fwd_word = miss_fwd ? k_rd_data : cache_data;

    assign k_rd_req  = rd_req & ~cache_hit;
    assign k_rd_addr = rd_idx[7:2];
    assign rd_ready  = ~rd_req | cache_hit | k_rd_gnt;

    wire rd_take_hit  = rd_req & cache_hit;
    wire rd_take_miss = k_rd_req & k_rd_gnt;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            hit_q  <= 1'b0;
            miss_q <= 1'b0;
        end else if (job_start) begin
            hit_q  <= 1'b0;
            miss_q <= 1'b0;
        end else begin
            hit_q  <= rd_take_hit;
            miss_q <= rd_take_miss;
        end
    end

    always @(posedge clk) begin
        if (!srst_n || job_start) begin
            cache_v <= 1'b0;
        end else if (miss_q) begin
            cache_v    <= 1'b1;
            cache_tag  <= miss_tag_q;
            cache_data <= k_rd_data;
        end
        if (rd_take_hit)  hit_word_q <= fwd_word;
        if (rd_take_miss) miss_tag_q <= rd_idx[7:2];
        if (rd_take_hit || rd_take_miss) sel_q <= rd_idx[1:0];
    end

    wire [31:0] out_word = miss_q ? k_rd_data : hit_word_q;
    assign rd_valid = hit_q | miss_q;
    assign rd_wgt   = (sel_q == 2'd0) ? out_word[7:0]   :
                      (sel_q == 2'd1) ? out_word[15:8]  :
                      (sel_q == 2'd2) ? out_word[23:16] : out_word[31:24];

endmodule
