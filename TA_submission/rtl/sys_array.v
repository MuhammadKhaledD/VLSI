// ============================================================================
// sys_array.v  --  8x8 output-stationary systolic array (Verilog-2005)
//
// PE(r,c): r = row 0..7 (top to bottom), c = column 0..7 (left to right).
//   weights enter at the LEFT edge  (one lane per row)    and hop West -> East
//   pixels  enter at the TOP edge   (one lane per column) and hop North -> South
//   PE(r,c) accumulates output pixel  (oy0 + c, ox0 + r):
//        column c  = output ROW offset,   row r = output COLUMN offset
// Only edge PEs see external data; every other connection is one register.
//
// Edge vectors are flattened: lane r (or c) occupies bits [8*lane +: 8].
//
// Feeding schedule (see tb_sys_array.v, task set_edges), L = K + 7, tap order
// kr outer / kc inner, t = cycle counted in `en` cycles:
//   column c, t = kr*L + x + c        : pixel I[oy0+c+kr][ox0+x], x = 0..L-1
//   row    r, t = kr*L + (r+kc) + r   : weight W[kr][kc], w_clr when kr=kc=0
// i.e. pixels are delayed c cycles per column, weights 2r cycles per row.
//
// Drain (after all MACs are done; edge inputs idle):
//   drain_start pulse -> 16 beats of 4 x 24-bit values.  Each array row is read
//   at the bottom edge as two beats (columns 0..3, then 4..7), then the whole
//   array shifts one row down.  Bottom row is PE row 7 first, so beat b carries
//        shift i = b/2, half h = b%2, lane l :  acc of PE(7-i, 4*h + l)
//        = output (oy0 + 4*h + l, ox0 + 7 - i)
//   (column-major with descending column offset; out_buf addressing re-orders)
// The shift only happens on the cycle the second beat of a row is accepted, so
// drain_ready can stall at any time without losing data.  drain_done is a
// 1-cycle pulse in the cycle after the 16th beat was accepted.
// While draining, the global `en` is ignored (the array shifts only on accept).
//
// Clock gating: each PE row has its own integrated clock gate.  The row clock
// has an edge exactly when the PEs advance: a compute step (`en`), an accepted
// drain beat, or reset.  The PEs have no enable input of their own, so `en` only
// drives the 8 gate cells.  The drain sequencer below stays on the free-running clk.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module sys_array (
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         en,            // compute advance / stall
    // left edge: one weight lane per row
    input  wire [8*`WGT_W-1:0]          w_in,
    input  wire [7:0]                   w_valid,
    input  wire [7:0]                   w_clr,
    // top edge: one pixel lane per column
    input  wire [8*`PIX_W-1:0]          p_in,
    input  wire [7:0]                   p_valid,
    // drain
    input  wire                         drain_start,
    output wire [`LANES*`ACC_W-1:0]     drain_acc,
    output wire                         drain_valid,
    input  wire                         drain_ready,
    output wire                         drain_done,
    output wire                         drain_busy
);

    localparam ROWS = 8;
    localparam COLS = 8;

    // ---- drain sequencer ----------------------------------------------------------
    // drain_active drives the PE array (pe_drain, pe_en: ~1,600 loads).  drain_busy_q is a
    // second flop with the same D, clock and reset that only feeds the feeder (drain_busy),
    // so the feeder's control logic does not wait for the high-fanout net.  (* keep *) on
    // both stops Yosys from merging the two identical registers.
    (* keep *) reg drain_active;
    (* keep *) reg drain_busy_q;
    reg       half;            // 0: columns 0..3, 1: columns 4..7
    reg [2:0] row_cnt;         // rows already shifted out
    reg       done_r;

    wire beat_acc   = drain_active & drain_ready;
    wire shift_now  = beat_acc & half;                // second beat of a row accepted
    wire pe_en      = drain_active ? shift_now : en;
    wire pe_drain   = drain_active;

    assign drain_valid = drain_active;
    assign drain_done  = done_r;
    assign drain_busy  = drain_busy_q;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            drain_active <= 1'b0;
            drain_busy_q <= 1'b0;
            half         <= 1'b0;
            row_cnt      <= 3'd0;
            done_r       <= 1'b0;
        end else begin
            done_r <= 1'b0;
            if (drain_start && !drain_active) begin
                drain_active <= 1'b1;
                drain_busy_q <= 1'b1;
                half         <= 1'b0;
                row_cnt      <= 3'd0;
            end else if (beat_acc) begin
                half <= ~half;
                if (half) begin
                    row_cnt <= row_cnt + 3'd1;
                    if (row_cnt == 3'd7) begin
                        drain_active <= 1'b0;
                        drain_busy_q <= 1'b0;
                        done_r       <= 1'b1;
                    end
                end
            end
        end
    end

    // enable of the row clock gates: exactly the cycles in which the PEs advance
    // (compute step or an accepted drain beat); the PEs have no enable of their own.
    // No reset term: the only PE registers that need reset (valid/clear bits) reset
    // asynchronously and need no clock edge.
    wire cg_en = pe_en;

    // ---- interconnect (flattened) ------------------------------------------------------
    // horizontal: node (r,c) = input of PE(r,c); node (r,COLS) is the unused east end
    wire [ROWS*(COLS+1)*`WGT_W-1:0] wh_d;
    wire [ROWS*(COLS+1)-1:0]        wh_v;
    wire [ROWS*(COLS+1)-1:0]        wh_c;
    // vertical: node (r,c) = input of PE(r,c); node (ROWS,c) is the south end
    wire [(ROWS+1)*COLS*`PIX_W-1:0] pv_d;
    wire [(ROWS+1)*COLS-1:0]        pv_v;
    wire [(ROWS+1)*COLS*`ACC_W-1:0] av;        // node 0 = zero, node r+1 = acc_r of row r

    genvar r, c, l;
    generate
        for (r = 0; r < ROWS; r = r + 1) begin : g_left
            assign wh_d[(r*(COLS+1))*`WGT_W +: `WGT_W] = w_in[r*`WGT_W +: `WGT_W];
            assign wh_v[r*(COLS+1)]                    = w_valid[r];
            assign wh_c[r*(COLS+1)]                    = w_clr[r];
        end
        for (c = 0; c < COLS; c = c + 1) begin : g_top
            assign pv_d[c*`PIX_W +: `PIX_W] = p_in[c*`PIX_W +: `PIX_W];
            assign pv_v[c]                  = p_valid[c];
            assign av[c*`ACC_W +: `ACC_W]   = {`ACC_W{1'b0}};
        end

        for (r = 0; r < ROWS; r = r + 1) begin : g_row
            // latch-based clock gate: the enable is captured while clk is low
            wire row_clk;
`ifdef SYNTHESIS
            (* keep *) sky130_fd_sc_hd__dlclkp_1 u_icg (
                .CLK(clk), .GATE(cg_en), .GCLK(row_clk)
            );
`else
            reg cg_lat;
            always @* if (!clk) cg_lat = cg_en;
            assign row_clk = clk & cg_lat;
`endif

            for (c = 0; c < COLS; c = c + 1) begin : g_col
                pe u_pe (
                    .clk         (row_clk),
                    .rst_n       (rst_n),
                    .drain_en    (pe_drain),
                    .w_in        (wh_d[(r*(COLS+1)+c)*`WGT_W +: `WGT_W]),
                    .w_valid     (wh_v[r*(COLS+1)+c]),
                    .w_clr       (wh_c[r*(COLS+1)+c]),
                    .p_in        (pv_d[(r*COLS+c)*`PIX_W +: `PIX_W]),
                    .p_valid     (pv_v[r*COLS+c]),
                    .acc_n       (av[(r*COLS+c)*`ACC_W +: `ACC_W]),
                    .w_out       (wh_d[(r*(COLS+1)+c+1)*`WGT_W +: `WGT_W]),
                    .w_valid_out (wh_v[r*(COLS+1)+c+1]),
                    .w_clr_out   (wh_c[r*(COLS+1)+c+1]),
                    .p_out       (pv_d[((r+1)*COLS+c)*`PIX_W +: `PIX_W]),
                    .p_valid_out (pv_v[(r+1)*COLS+c]),
                    .acc_r       (av[((r+1)*COLS+c)*`ACC_W +: `ACC_W])
                );
            end
        end

        // bottom edge: PE row 7, columns 0..3 or 4..7 -> 4 rescale lanes
        for (l = 0; l < `LANES; l = l + 1) begin : g_lane
            assign drain_acc[l*`ACC_W +: `ACC_W] =
                half ? av[(ROWS*COLS + 4 + l)*`ACC_W +: `ACC_W]
                     : av[(ROWS*COLS     + l)*`ACC_W +: `ACC_W];
        end
    endgenerate

endmodule
