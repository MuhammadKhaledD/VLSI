// ============================================================================
// out_buf.v  --  single-band latch-SCM output buffer, 4 pixels/cycle read
//                (Verilog-2005)
//
// Replaces the 1 KB sky130_sram_1kbyte_1rw1r_32x256_8 macro (190,713 um2,
// 2.95 mW clock-pin power) with a 126 x 32-bit (504 B, 8 rows x 63 cols)
// latch-based standard-cell memory (4,032 dlxtp_1 + 126 dlclkp_4 ICGs).
//
// Storage layout (identical column-major beat format to the SRAM version):
//   mem[ox][bh] holds output rows 4*bh + 0..3 of column ox (ox = 0..62, bh = 0..1).
//   Columns ox == 63 are out-of-bounds (O <= 63) and dropped at write time.
//
// Read side (4 row-major pixels per cycle directly to out_pack):
//   Because rcol starts at 0 and steps by 4 each beat, rcol[1:0] is always 2'b00,
//   so each of the 4 output lanes reads only a 16:1 (or 15:1) mux of columns.
//   A 1-beat output register isolates the read mux from out_pack.
//   Outputs up to 4x faster than the 1-pixel/cycle SRAM version, cutting p6
//   cycles even with a single band buffer (no ping-pong needed).
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module out_buf (
    input  wire                 clk,
    input  wire                 rst_n,
    // tile write side
    input  wire                 tile_start,
    input  wire [5:0]           tile_ox0,        // 8 * tile column (0..56)
    input  wire [`WORD_W-1:0]   wr_data,         // 4 pixels from rescale
    input  wire                 wr_valid,
    output wire                 wr_done,
    // band read side
    input  wire                 band_start,
    input  wire [3:0]           band_rows,       // 1..8
    input  wire [`O_W-1:0]      o_cols,          // O (1..63)
    output wire [`WORD_W-1:0]   pix_data,
    output wire [2:0]           pix_cnt,
    output wire                 pix_valid,
    input  wire                 pix_ready,
    output wire                 band_done
);

    // ---- write side ----------------------------------------------------------------
    reg [4:0]  bc;                 // beats written in the current tile (0..16)
    reg [5:0]  ox0_q;
    reg        wr_done_r;

    // 1-cycle write pipeline for glitch-free latch capture
    reg        wr_en_q;
    reg [6:0]  wr_addr_q;          // {ox[5:0], bh}
    reg [31:0] wr_data_q;

    wire [2:0] bi = bc[3:1];
    wire       bh = bc[0];
    wire [5:0] ox = ox0_q + 6'd7 - {3'b000, bi};
    wire       wr_in_bounds = wr_valid & (ox != 6'd63);

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            bc        <= 5'd0;
            wr_done_r <= 1'b0;
            wr_en_q   <= 1'b0;
            wr_addr_q <= 7'd0;
        end else begin
            wr_done_r <= 1'b0;
            wr_en_q   <= wr_in_bounds;
            if (wr_in_bounds) wr_addr_q <= {ox, bh};
            if (tile_start) begin
                bc <= 5'd0;
            end else if (wr_valid) begin
                bc <= bc + 5'd1;
                if (bc == 5'd15) wr_done_r <= 1'b1;
            end
        end
    end
    always @(posedge clk) begin
        if (tile_start) ox0_q <= tile_ox0;
        if (wr_in_bounds) wr_data_q <= wr_data;
    end

    assign wr_done = wr_done_r;

    // ---- 126 x 32-bit latch SCM (63 columns x 2 row-halves) -------------------------
`ifdef SYNTHESIS
    // Negative-phase clock avoids latch time-borrowing (positive setup/hold slack)
    wire clk_n = ~clk;
    wire [31:0] mem [0:125];
    genvar col, h, b;
    generate
        for (col = 0; col < 63; col = col + 1) begin : g_c
            for (h = 0; h < 2; h = h + 1) begin : g_h
                localparam integer IDX = col*2 + h;
                wire [6:0] my_addr = {col[5:0], h[0]};
                wire en_w = wr_en_q & (wr_addr_q == my_addr);
                wire gclk_w;
                (* keep *) sky130_fd_sc_hd__dlclkp_4 u_icg (
                    .CLK  (clk_n),
                    .GATE (en_w),
                    .GCLK (gclk_w)
                );
                for (b = 0; b < 32; b = b + 1) begin : g_b
                    (* keep *) sky130_fd_sc_hd__dlxtp_1 u_lat (
                        .GATE (gclk_w),
                        .D    (wr_data_q[b]),
                        .Q    (mem[IDX][b])
                    );
                end
            end
        end
    endgenerate
`else
    reg [31:0] mem [0:125];
    always @* begin
        if (!clk && wr_en_q && (wr_addr_q[6:1] < 6'd63))
            mem[{wr_addr_q[6:1], wr_addr_q[0]}] = wr_data_q;
    end
`endif

    // ---- read side (4 row-major pixels / beat, aligned to rcol[1:0] == 2'b00) -------
    reg        rd_act;
    reg [2:0]  ro;
    reg [3:0]  rgrp;               // column group = rcol / 4 (0..15)
    reg [3:0]  rows_q;
    reg [5:0]  oc_q;
    reg        pv_r;
    reg [2:0]  pcnt_r;
    reg [31:0] pdata_r;
    reg        plast_r;
    reg        band_done_r;

    wire [5:0] rcol = {rgrp, 2'b00};
    wire [6:0] rem_col = {1'b0, oc_q} - {1'b0, rcol};
    wire [2:0] cur_cnt = (rem_col >= 7'd4) ? 3'd4 : rem_col[2:0];
    wire       last_col_beat = (rem_col <= 7'd4);
    wire       last_row      = ({1'b0, ro} + 4'd1 >= rows_q);
    wire       last_beat     = last_col_beat & last_row;

    // 4-lane read mux: each lane l reads column 4*rgrp + l, row ro
    function [7:0] sel_byte;
        input [31:0] w;
        input [1:0]  bs;
        begin
            case (bs)
                2'd0: sel_byte = w[7:0];
                2'd1: sel_byte = w[15:8];
                2'd2: sel_byte = w[23:16];
                2'd3: sel_byte = w[31:24];
            endcase
        end
    endfunction

    wire [5:0] c0 = {rgrp, 2'd0};
    wire [5:0] c1 = {rgrp, 2'd1};
    wire [5:0] c2 = {rgrp, 2'd2};
    wire [5:0] c3 = (rgrp < 4'd15) ? {rgrp, 2'd3} : 6'd0;

    wire [31:0] w0 = mem[{c0, ro[2]}];
    wire [31:0] w1 = mem[{c1, ro[2]}];
    wire [31:0] w2 = mem[{c2, ro[2]}];
    wire [31:0] w3 = mem[{c3, ro[2]}];

    wire [7:0] b0 = sel_byte(w0, ro[1:0]);
    wire [7:0] b1 = sel_byte(w1, ro[1:0]);
    wire [7:0] b2 = sel_byte(w2, ro[1:0]);
    wire [7:0] b3 = (rgrp < 4'd15) ? sel_byte(w3, ro[1:0]) : 8'd0;

    wire pop   = pv_r & pix_ready;
    wire issue = rd_act & (~pv_r | pix_ready);

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            rd_act      <= 1'b0;
            ro          <= 3'd0;
            rgrp        <= 4'd0;
            rows_q      <= 4'd0;
            oc_q        <= 6'd0;
            pv_r        <= 1'b0;
            pcnt_r      <= 3'd0;
            plast_r     <= 1'b0;
            band_done_r <= 1'b0;
        end else begin
            band_done_r <= 1'b0;
            if (band_start) begin
                rd_act  <= 1'b1;
                ro      <= 3'd0;
                rgrp    <= 4'd0;
                rows_q  <= band_rows;
                oc_q    <= o_cols;
                pv_r    <= 1'b0;
                plast_r <= 1'b0;
            end else begin
                if (pop && plast_r) begin
                    band_done_r <= 1'b1;
                    pv_r        <= 1'b0;
                    plast_r     <= 1'b0;
                end else if (issue) begin
                    pv_r    <= 1'b1;
                    pcnt_r  <= cur_cnt;
                    plast_r <= last_beat;
                    if (last_beat) begin
                        rd_act <= 1'b0;
                    end else if (last_col_beat) begin
                        rgrp <= 4'd0;
                        ro   <= ro + 3'd1;
                    end else begin
                        rgrp <= rgrp + 4'd1;
                    end
                end else if (pop) begin
                    pv_r    <= 1'b0;
                    plast_r <= 1'b0;
                end
            end
        end
    end

    always @(posedge clk) begin
        if (issue) pdata_r <= {b3, b2, b1, b0};
    end

    assign pix_data  = pdata_r;
    assign pix_cnt   = pcnt_r;
    assign pix_valid = pv_r;
    assign band_done = band_done_r;

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n) begin
            if (wr_valid && (rd_act || pv_r))
                $display("ERROR t=%0t: out_buf: write collides with active read", $time);
            if (band_start && (rd_act || pv_r))
                $display("ERROR t=%0t: out_buf: band_start while previous band still streaming", $time);
        end
    end
`endif

endmodule
