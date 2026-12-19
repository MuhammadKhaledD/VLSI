// ============================================================================
// in_unpack.v  --  input stream router / unpacker (Verilog-2005)
//
// After job_start (the accept cycle) the first ceil(K^2/4) words of the input
// stream go to the kernel write port, the next ceil(N^2/4) words go to the
// image write port.  Words are forwarded unchanged (little-endian, byte 0 in
// [7:0]) with one exception: in the last word of a block the unused bytes are
// forced to 0, and a byte-enable (*_wr_be) and *_wr_last flag are provided so
// the memory wrapper can use wmask / know where a block ends.
//
// N^2 (and K^2) mod 4 is 0 for even sizes and 1 for odd sizes, so the last
// word of a block has either 4 valid bytes (be = 4'b1111) or 1 (4'b0001).
//
// Pure pass-through: no data register, zero added latency.
//   *_wr_valid = in_valid & active & (phase select)      (no ready dependency)
//   in_ready   = active & (selected *_wr_ready)
// job_start must be a 1-cycle pulse while the unit is idle; cfg_n / cfg_k are
// sampled on that edge.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module in_unpack (
    input  wire                 clk,
    input  wire                 rst_n,
    // job start (accept pulse) and configuration
    input  wire                 job_start,
    input  wire [`N_W-1:0]      cfg_n,
    input  wire [`K_W-1:0]      cfg_k,
    // input stream
    input  wire [`WORD_W-1:0]   in_data,
    input  wire                 in_valid,
    output wire                 in_ready,
    // kernel write interface
    output wire [`WORD_W-1:0]   kern_wr_data,
    output wire [3:0]           kern_wr_be,
    output wire                 kern_wr_last,
    output wire                 kern_wr_valid,
    input  wire                 kern_wr_ready,
    // image write interface
    output wire [`WORD_W-1:0]   img_wr_data,
    output wire [3:0]           img_wr_be,
    output wire                 img_wr_last,
    output wire                 img_wr_valid,
    input  wire                 img_wr_ready,
    // status
    output wire                 busy
);

    // ---- word counts, computed from the configuration pins at job_start -------
    wire [9:0]  k_sq   = cfg_k * cfg_k;                         // <= 961
    wire [13:0] n_sq   = cfg_n * cfg_n;                         // <= 16129
    wire [11:0] kw_m1  = (({2'b00, k_sq} + 12'd3) >> 2) - 12'd1;  // ceil(K^2/4) - 1
    wire [13:0] n_sq3  = n_sq + 14'd3;
    wire [11:0] iw_m1  = n_sq3[13:2] - 12'd1;                   // ceil(N^2/4) - 1

    // ---- state ------------------------------------------------------------------
    reg        active;      // a job is being streamed in
    reg        in_img;      // 0: kernel block, 1: image block
    reg [11:0] wrem;        // words remaining in the current block, minus 1
    reg        last_q;      // wrem == 0, kept as a register (write-path timing)
    // per-job configuration (no reset needed: only used while active)
    reg [11:0] iw_m1_q;
    reg        k_odd_q;
    reg        n_odd_q;

    always @(posedge clk) begin
        if (job_start) begin
            iw_m1_q <= iw_m1;
            k_odd_q <= cfg_k[0];
            n_odd_q <= cfg_n[0];
        end
    end

    // ---- handshake ---------------------------------------------------------------
    wire dst_ready = in_img ? img_wr_ready : kern_wr_ready;
    assign in_ready      = active & dst_ready;
    assign kern_wr_valid = active & in_valid & ~in_img;
    assign img_wr_valid  = active & in_valid &  in_img;

    wire xfer = in_valid & in_ready;
    wire last = last_q;
`ifndef SYNTHESIS
    always @(posedge clk)
        if (rst_n && (last_q !== (wrem == 12'd0)))
            $display("ERROR t=%0t: in_unpack last_q=%b, wrem=%0d", $time, last_q, wrem);
`endif
    wire pad  = last & (in_img ? n_odd_q : k_odd_q);   // last word has 1 valid byte

    wire [3:0]          be_w   = pad ? 4'b0001 : 4'b1111;
    wire [`WORD_W-1:0]  data_w = pad ? {24'd0, in_data[7:0]} : in_data;

    assign kern_wr_data = data_w;
    assign kern_wr_be   = be_w;
    assign kern_wr_last = last;
    assign img_wr_data  = data_w;
    assign img_wr_be    = be_w;
    assign img_wr_last  = last;
    assign busy         = active;

    // ---- sequencing --------------------------------------------------------------
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            active <= 1'b0;
            in_img <= 1'b0;
            wrem   <= 12'd0;
            last_q <= 1'b1;
        end else if (job_start) begin
            active <= 1'b1;
            in_img <= 1'b0;
            wrem   <= kw_m1;
            last_q <= (kw_m1 == 12'd0);
        end else if (xfer) begin
            if (last) begin
                if (in_img) begin
                    active <= 1'b0;             // image block finished: job input done
                end else begin
                    in_img <= 1'b1;             // kernel block finished: image next
                    wrem   <= iw_m1_q;
                    last_q <= (iw_m1_q == 12'd0);
                end
            end else begin
                wrem   <= wrem - 12'd1;
                last_q <= (wrem == 12'd1);
            end
        end
    end

endmodule
