// ============================================================================
// ctrl_job.v  --  central job FSM + lookahead tile issuer (Verilog-2005)
//
// Decouples lookahead tile issuing (tile_req/tile_ack) from band streaming
// (band_wr_done -> S_BWAIT/S_BSTART -> S_WPACK):
//   * Tile issuer feeds consecutive tiles & bands into tile_feeder without
//     inter-band drain bubbles once kern_loaded & band image rows arrive (S5).
//   * Band-output FSM waits for each band's out_buf writes (band_wr_done),
//     waits in S_BWAIT if the previous band is still streaming, then pulses
//     band_start (S6).  After the last band's BSTART, S_WPACK waits for
//     pack_done and pulses done.
// ready is 1 only in IDLE (base design: no overlap) and 0 during reset.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module ctrl_job (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 srst_n,
    input  wire                 accept,          // start & ready
    input  wire [`N_W-1:0]      job_n,           // N of the accepted job
    input  wire [`K_W-1:0]      job_k,           // K of the accepted job
    input  wire [`O_W-1:0]      job_o,           // O of the accepted job
    input  wire                 kern_loaded,
    input  wire [`N_W-1:0]      rows_avail,
    input  wire                 tile_ack,        // tile_feeder accepted tile_req
    input  wire                 band_wr_done,    // out_buf finished writing 1 band
    input  wire                 band_done,       // out_buf finished streaming 1 band
    input  wire                 pack_done,       // out_pack accepted last output word
    output wire                 ready,
    output wire                 done,
    output wire                 tile_req,
    output wire [5:0]           tile_oy0,
    output wire [5:0]           tile_ox0,
    output wire                 tile_fold,
    output wire                 tile_last_in_band,
    output wire [3:0]           tile_band_rows,
    output wire                 band_start,
    output wire [3:0]           band_rows
);

    localparam [2:0] S_IDLE   = 3'd0;
    localparam [2:0] S_TWAIT  = 3'd3;
    localparam [2:0] S_BSTART = 3'd4;
    localparam [2:0] S_BWAIT  = 3'd5;
    localparam [2:0] S_WPACK  = 3'd6;

    reg [2:0] st;
    reg       issue_act;
    reg [5:0] ty;
    reg [3:0] tx;
    reg [5:0] b_rd_idx;
    reg [5:0] b_wr_done_cnt;
    reg       out_busy;
    reg       pack_done_q;

    wire [3:0] nt        = job_o[5:3] + {3'b000, (job_o[2:0] != 3'b000)}; // ceil(O/8), 1..8
    wire       b_is_1row = (job_k > 5'd9) && (job_o > 6'd1); // 16-row img ring: K>=10, O>1 uses 1-row folds
    wire [5:0] n_bands   = b_is_1row ? job_o : {2'b00, nt};
    wire [7:0] o_rem_t   = {2'b00, job_o} - (b_is_1row ? {2'b00, ty} : {1'b0, ty[3:0], 3'b000});
    wire [3:0] t_brows   = b_is_1row ? 4'd1 : ((o_rem_t >= 8'd8) ? 4'd8 : o_rem_t[3:0]);
    wire       t_fold    = b_is_1row || ((t_brows == 4'd1) && (nt > 4'd1));
    wire [3:0] t_bnt     = t_fold ? 4'd1 : nt;

    wire [5:0] cur_oy0       = b_is_1row ? ty : {ty[2:0], 3'b000};
    wire [6:0] band_need_raw = t_fold ? ({1'b0, cur_oy0} + {2'b00, job_k})
                                      : ({1'b0, cur_oy0} + {2'b00, job_k} + 7'd7);
    wire [6:0] band_req_rows = (band_need_raw < job_n) ? band_need_raw : job_n;
    wire       band_ready    = kern_loaded & (rows_avail >= band_req_rows);

    // Registered tile launch interface (breaks img_rows_avail -> tile_req -> tile_ack critical path)
    reg       tile_req_r;
    reg [5:0] tile_oy0_r;
    reg [5:0] tile_ox0_r;
    reg       tile_fold_r;
    reg       tile_last_r;
    reg [3:0] tile_brows_r;

    assign tile_req          = tile_req_r;
    assign tile_oy0          = tile_oy0_r;
    assign tile_ox0          = tile_ox0_r;
    assign tile_fold         = tile_fold_r;
    assign tile_last_in_band = tile_last_r;
    assign tile_band_rows    = tile_brows_r;

    wire [7:0] o_rem_b   = {2'b00, job_o} - (b_is_1row ? {2'b00, b_rd_idx} : {1'b0, b_rd_idx[3:0], 3'b000});
    wire [3:0] b_rd_rows = b_is_1row ? 4'd1 : ((o_rem_b >= 8'd8) ? 4'd8 : o_rem_b[3:0]);
    wire       last_band = (b_rd_idx == (n_bands - 6'd1));
    wire       pack_fin  = pack_done | pack_done_q;

    (* keep *) reg ready_r;
    wire next_idle = ((st == S_IDLE) & ~accept) | ((st == S_WPACK) & pack_fin);
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) ready_r <= 1'b0;
        else        ready_r <= next_idle;
    end
    assign ready      = ready_r;
    assign done       = (st == S_WPACK) & pack_fin;
    assign band_start = (st == S_BSTART);
    assign band_rows  = b_rd_rows;

    // ---- Async reset for Band-Output FSM -----------------------------------
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            st          <= S_IDLE;
            out_busy    <= 1'b0;
            pack_done_q <= 1'b0;
        end else begin
            if (st == S_BSTART)
                out_busy <= 1'b1;
            else if (band_done)
                out_busy <= 1'b0;

            if (pack_done && (st != S_WPACK))
                pack_done_q <= 1'b1;

            case (st)
                S_IDLE: begin
                    if (accept) begin
                        st          <= S_TWAIT;
                        out_busy    <= 1'b0;
                        pack_done_q <= 1'b0;
                    end
                end
                S_TWAIT: begin
                    if (b_wr_done_cnt > b_rd_idx) begin
                        if (out_busy && !band_done) st <= S_BWAIT;
                        else                        st <= S_BSTART;
                    end
                end
                S_BWAIT: begin
                    if (band_done || !out_busy) st <= S_BSTART;
                end
                S_BSTART: begin
                    if (last_band) st <= S_WPACK;
                    else           st <= S_TWAIT;
                end
                S_WPACK: begin
                    if (pack_fin) begin
                        st          <= S_IDLE;
                        pack_done_q <= 1'b0;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end

    // ---- Synchronous counters & lookahead tile issuer ----------------------
    always @(posedge clk) begin
        if (!srst_n) begin
            issue_act     <= 1'b0;
            ty            <= 6'd0;
            tx            <= 4'd0;
            b_rd_idx      <= 6'd0;
            b_wr_done_cnt <= 6'd0;
            tile_req_r    <= 1'b0;
            tile_oy0_r    <= 6'd0;
            tile_ox0_r    <= 6'd0;
            tile_fold_r   <= 1'b0;
            tile_last_r   <= 1'b0;
            tile_brows_r  <= 4'd0;
        end else begin
            if (accept) begin
                issue_act     <= 1'b1;
                ty            <= 6'd0;
                tx            <= 4'd0;
                b_rd_idx      <= 6'd0;
                b_wr_done_cnt <= 6'd0;
                tile_req_r    <= 1'b0;
            end else begin
                if (band_wr_done)
                    b_wr_done_cnt <= b_wr_done_cnt + 6'd1;

                if (st == S_BSTART && !last_band)
                    b_rd_idx <= b_rd_idx + 6'd1;

                if (tile_req_r && tile_ack) begin
                    tile_req_r <= 1'b0;
                    if (tile_last_r) begin
                        if (ty == (n_bands - 6'd1)) begin
                            issue_act <= 1'b0;
                        end else begin
                            ty <= ty + 6'd1;
                            tx <= 4'd0;
                        end
                    end else begin
                        tx <= tx + 4'd1;
                    end
                end else if (!tile_req_r && issue_act && band_ready) begin
                    tile_req_r   <= 1'b1;
                    tile_oy0_r   <= cur_oy0;
                    tile_ox0_r   <= {tx[2:0], 3'b000};
                    tile_fold_r  <= t_fold;
                    tile_last_r  <= (tx == (t_bnt - 4'd1));
                    tile_brows_r <= t_brows;
                end
            end
        end
    end

endmodule
