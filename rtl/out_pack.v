// ============================================================================
// out_pack.v  --  output pixel packer (Verilog-2005)
//
// Input beats carry up to 4 pixels (pix_data, pixel 0 in [7:0]) and a count
// pix_cnt (0..4) of valid low pixels.  rescale.v always delivers full 4-pixel
// beats, so wire  pix_cnt = 3'd4  there; the count makes the packer also work
// with ragged beats (tile edges, partial rows).
//
// Pixels are merged in arrival order (row-major) into 32-bit words, little
// endian (first pixel in [7:0]).  The packer knows the total P = O*O from
// cfg_o, so
//   * pixels beyond P in the last beat are dropped,
//   * the last word is zero padded when P mod 4 != 0,
//   * exactly ceil(P/4) words are produced.
// pack_done is a 1-cycle pulse in the cycle after the last word was accepted
// (out_valid && out_ready), i.e. it can drive the accelerator's `done`.
//
// Internal state is small: one 32-bit output word register and a 3-byte
// residual register (no bulk storage).
//
// Usage: pulse job_start for one cycle (cfg_o sampled) while idle; beats may
// be offered from the next cycle on.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module out_pack (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 srst_n,
    // job start and configuration
    input  wire                 job_start,
    input  wire [`O_W-1:0]      cfg_o,
    // pixel beats in
    input  wire [`WORD_W-1:0]   pix_data,
    input  wire [2:0]           pix_cnt,       // valid pixels in this beat, 0..4
    input  wire                 pix_valid,
    output wire                 pix_ready,
    // word stream out
    output wire [`WORD_W-1:0]   out_data,
    output wire                 out_valid,
    input  wire                 out_ready,
    // completion pulse
    output wire                 pack_done
);

    // ---- state -----------------------------------------------------------------
    reg        active;
    reg [11:0] rem;          // pixels still expected (O*O <= 3969)
    reg [1:0]  res_cnt;      // residual bytes held (0..3)
    reg        flush_pend;   // residual must be flushed as a final partial word
    reg        ow_valid;     // output word register
    reg        ow_last;
    reg        done_r;
    reg [23:0] res_data;     // residual bytes, byte 0 in [7:0], unused bytes = 0
    reg [31:0] ow_data;

    // ---- byte mask for a beat with c pixels --------------------------------------
    function [31:0] bytemask;
        input [2:0] c;
        begin
            case (c)
                3'd0:    bytemask = 32'h00000000;
                3'd1:    bytemask = 32'h000000FF;
                3'd2:    bytemask = 32'h0000FFFF;
                3'd3:    bytemask = 32'h00FFFFFF;
                default: bytemask = 32'hFFFFFFFF;
            endcase
        end
    endfunction

    // ---- handshake -------------------------------------------------------------------
    wire out_free  = ~ow_valid | out_ready;
    assign pix_ready = active & ~flush_pend & (rem != 12'd0) & out_free;
    wire take = pix_valid & pix_ready;

    assign out_data  = ow_data;
    assign out_valid = ow_valid;
    assign pack_done = done_r;

    // ---- merge logic (combinational) ------------------------------------------------------
    wire [2:0]  cin    = (pix_cnt > 3'd4) ? 3'd4 : pix_cnt;          // clamp
    wire [2:0]  c_eff  = ({9'd0, cin} <= rem) ? cin : rem[2:0];      // drop overrun
    wire [31:0] pix_m  = pix_data & bytemask(c_eff);
    wire [55:0] shifted = {24'd0, pix_m} << {res_cnt, 3'b000};       // << 8*res_cnt
    wire [55:0] merged  = shifted | {32'd0, res_data};
    wire [2:0]  total   = {1'b0, res_cnt} + c_eff;                   // 0..7 bytes
    wire        have_word = (total >= 3'd4);
    wire [2:0]  new_cnt   = have_word ? (total - 3'd4) : total;      // 0..3
    wire [11:0] rem_n     = rem - {9'd0, c_eff};
    wire        last_beat = (rem_n == 12'd0);

    // ---- sequential ----------------------------------------------------------------------------
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            active   <= 1'b0;
            ow_valid <= 1'b0;
            done_r   <= 1'b0;
        end else begin
            done_r <= 1'b0;
            if (job_start) begin
                active <= 1'b1;
            end else begin
                if (ow_valid && out_ready) begin
                    ow_valid <= 1'b0;
                    if (ow_last) begin
                        done_r <= 1'b1;
                        active <= 1'b0;
                    end
                end
                if (take && have_word) begin
                    ow_valid <= 1'b1;
                end else if (!take && flush_pend && out_free) begin
                    ow_valid <= 1'b1;
                end
            end
        end
    end

    always @(posedge clk) begin
        if (!srst_n) begin
            rem        <= 12'd0;
            res_cnt    <= 2'd0;
            flush_pend <= 1'b0;
            ow_last    <= 1'b0;
        end else if (job_start) begin
            rem        <= cfg_o * cfg_o;
            res_cnt    <= 2'd0;
            flush_pend <= 1'b0;
        end else begin
            if (take) begin
                rem     <= rem_n;
                res_cnt <= new_cnt[1:0];
                if (have_word)
                    ow_last <= last_beat & (new_cnt == 3'd0);
                if (last_beat && (new_cnt != 3'd0))
                    flush_pend <= 1'b1;          // partial residual still to send
            end else if (flush_pend && out_free) begin
                ow_last    <= 1'b1;
                flush_pend <= 1'b0;
                res_cnt    <= 2'd0;
            end
        end
    end

    // data registers (no reset)
    always @(posedge clk) begin
        if (job_start) begin
            res_data <= 24'd0;
        end else if (take) begin
            res_data <= have_word ? merged[55:32] : merged[23:0];
            if (have_word) ow_data <= merged[31:0];
        end else if (flush_pend && out_free) begin
            ow_data  <= {8'd0, res_data};
            res_data <= 24'd0;
        end
    end

endmodule
