// ============================================================================
// img_mem.v  --  16-row rolling ring image writer for shared 2 KB SRAM
//
// Backed by shared_mem words 0..255 (16 rows x 16 words/row = 1,024 B):
//   Row y maps to ring slot y[3:0]; word wx = x[5:2] -> addr {y[3:0], wx[3:0]}.
//
// Ultra-compact shifting 1-word skid writer:
//   * Common aligned case (N%4==0): writes 4 bytes/cycle at full 1 word/cycle.
//   * Unaligned / row-wrapping case (N%4!=0): writes chunk A (up to end of
//     current 4-byte word or row), shifts remaining bytes right, continues on
//     next cycle — zero b_pend/c_pend registers or 2-bank muxes.
//   * Ring backpressure pauses writes when wy - row_base >= 16 (prevents
//     overwriting unread rows; supports K<=9 8-row bands & K>=10 1-row folds).
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module img_mem (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 srst_n,
    input  wire                 job_start,
    input  wire [`N_W-1:0]      cfg_n,
    // write side (in_unpack img_wr_*)
    input  wire [`WORD_W-1:0]   wr_data,
    input  wire [3:0]           wr_be,
    input  wire                 wr_last,
    input  wire                 wr_valid,
    output wire                 wr_ready,
    // shared_mem write port (words 0..255)
    output wire                 img_wr_req,
    output wire [7:0]           img_wr_addr,
    output wire [31:0]          img_wr_data,
    output wire [3:0]           img_wr_wmask,
    input  wire                 img_wr_gnt,
    // status & ring release (+1 row if fold, +8 rows if normal band)
    output wire [`N_W-1:0]      rows_avail,
    input  wire                 row_release,
    input  wire [3:0]           row_rel_cnt,
    output wire                 loaded,
    output wire                 load_done
);

    reg [`N_W-1:0] n_q;
    reg [6:0]      wy;           // current write row 0..64
    reg [5:0]      wx;           // current write col 0..63
    reg [`N_W-1:0] row_base;     // oldest unreleased row 0..64
    reg [`N_W-1:0] rows_avail_r;
    reg            ring_full_r;
    reg            loaded_r;
    reg            ld_pulse;

    reg            sk_v, sk_last;
    reg [31:0]     sk_data;
    reg [2:0]      sk_nb;        // remaining valid bytes in sk_data (1..4)
    reg            n_align4_r;   // cfg_n % 4 == 0 (full 1 word/cycle, zero room path)

    function [3:0] mask_n;
        input [2:0] n;
        begin
            case (n)
                3'd0:    mask_n = 4'b0000;
                3'd1:    mask_n = 4'b0001;
                3'd2:    mask_n = 4'b0011;
                3'd3:    mask_n = 4'b0111;
                default: mask_n = 4'b1111;
            endcase
        end
    endfunction

    wire [6:0]  room   = n_q - {1'b0, wx};
    wire [2:0]  n1     = ({4'd0, sk_nb} <= room) ? sk_nb : room[2:0];
    wire [1:0]  lane0  = wx[1:0];
    wire [2:0]  space  = 3'd4 - {1'b0, lane0};
    wire [2:0]  nA     = (n1 <= space) ? n1 : space;
    wire [2:0]  nb_rem = sk_nb - nA;

    wire        req_w  = sk_v & ~ring_full_r & ~loaded_r;
    wire        fire   = req_w & img_wr_gnt;
    wire        sk_fin = fire & (nb_rem == 3'd0);

    assign img_wr_req   = req_w;
    assign img_wr_addr  = {wy[3:0], wx[5:2]};
    assign img_wr_data  = sk_data << {lane0, 3'b000};
    assign img_wr_wmask = mask_n(nA) << lane0;

    assign wr_ready = ~loaded_r & (~sk_v | (~sk_last & fire & n_align4_r));
    wire   sk_take  = wr_valid & wr_ready;

    wire [2:0]  wr_nb_in = {2'b00, wr_be[0]} + {2'b00, wr_be[1]} +
                           {2'b00, wr_be[2]} + {2'b00, wr_be[3]};
    wire [6:0]  xn_a     = {1'b0, wx} + {4'd0, nA};
    wire        row_done = fire && (xn_a >= n_q);

    wire [6:0]  wy_nxt        = row_done ? (wy + 7'd1) : wy;
    wire [6:0]  row_base_nxt  = row_release ? (row_base + {3'd0, row_rel_cnt}) : row_base;
    wire        ring_full_nxt = ((wy_nxt - row_base_nxt) >= 7'd16);

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            loaded_r <= 1'b0;
            ld_pulse <= 1'b0;
        end else begin
            ld_pulse <= 1'b0;
            if (job_start) begin
                loaded_r <= 1'b0;
            end else if (sk_fin && sk_last) begin
                loaded_r <= 1'b1;
                ld_pulse <= 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (!srst_n || job_start) begin
            wy           <= 7'd0;
            wx           <= 6'd0;
            row_base     <= {`N_W{1'b0}};
            rows_avail_r <= {`N_W{1'b0}};
            ring_full_r  <= 1'b0;
            sk_v         <= 1'b0;
            sk_last      <= 1'b0;
            sk_nb        <= 3'd0;
        end else begin
            if (row_release)
                row_base <= row_base + {3'd0, row_rel_cnt};
            ring_full_r <= ring_full_nxt;

            if (fire) begin
                if (xn_a >= n_q) begin
                    wy           <= wy + 7'd1;
                    wx           <= 6'd0;
                    rows_avail_r <= rows_avail_r + {{(`N_W-1){1'b0}}, 1'b1};
                end else begin
                    wx <= xn_a[5:0];
                end
            end

            if (sk_take) begin
                sk_v    <= 1'b1;
                sk_last <= wr_last;
                sk_nb   <= wr_nb_in;
            end else if (fire) begin
                if (nb_rem == 3'd0) begin
                    sk_v    <= 1'b0;
                    sk_last <= 1'b0;
                    sk_nb   <= 3'd0;
                end else begin
                    sk_nb   <= nb_rem;
                end
            end
        end

        if (job_start) begin
            n_q        <= cfg_n;
            n_align4_r <= (cfg_n[1:0] == 2'd0);
        end
        if (sk_take)       sk_data <= wr_data;
        else if (fire && (nb_rem != 3'd0)) sk_data <= sk_data >> {nA, 3'b000};
    end

    assign loaded     = loaded_r;
    assign load_done  = ld_pulse;
    assign rows_avail = rows_avail_r;

endmodule
