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
// Feeding schedule (tile_feeder.v, L = K + 7, t counts `en` cycles): every row
// sees the same weight stream and column c is delayed c cycles, so all eight
// PEs of column c take their taps in the same cycles:
//   first tap (w_clr) of column c at t = 7 + c,  last tap at t = K*L - 1 + c.
//
// Drain, east (after the last tap of column 7, t = K*L + 6):
//   drain_start pulse -> 16 beats of 4 x 24-bit values, read at the RIGHT edge
//   (column 7).  Beat b = 2*s + h: rows 4h .. 4h+3 of column 7, after s shifts,
//        lane l :  acc of PE(4h + l, 7-s)  =  output (oy0 + 7 - s, ox0 + 4h + l)
//   so every beat is 4 consecutive pixels of ONE output row (row-major word).
//   After the second beat of a column (b odd) the sums move one column east;
//   column c takes its western neighbour's sum only for shifts 1..c (then it
//   holds only junk), so column 0 never shifts.
//
// Overlap with the next tile: the drain does not stop the array.  A drain step
// (one beat) happens in every cycle while the feeder is idle (run = 0) and in
// every `en` cycle while the next tile runs (run = 1; a stalled array also
// stalls the drain, a step is always one edge of the row clocks).  Column c is
// last read at beat 2c+1 (by column c+1, or by the right edge for c = 7), and
// the next tile's first tap reaches column c at its t = 7 + c.  The next tile's
// t = 0 comes at the earliest with beat 1 (beat 0 is always a free step: run
// is still 0 in the first drain cycle), so its first tap in column c comes at
// beat >= 8 + c >= 2c+1 for every c <= 7: a sum is always read before the
// next tile overwrites it (checked below in simulation).  A tile lasts at
// least K*L + 7 = 25 steps, so a drain (16 steps) always ends before the next
// drain_start.  drain_ready must be 1 on every step (rescale has no back
// pressure); simulation checks it.
//
// Clock gating: each PE row has its own integrated clock gate.  The row clock
// has an edge exactly when the PEs advance: a compute step (`en`) or a drain
// step.  The PEs have no enable input of their own.  The drain sequencer below
// stays on the free-running clk.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module sys_array (
    input  wire                         clk,
    input  wire                         rst_n,
    input  wire                         en,            // compute advance (feeder)
    input  wire                         run,           // feeder is in a tile (en may stall)
    // left edge: one weight lane per row
    input  wire [8*`WGT_W-1:0]          w_in,
    input  wire [7:0]                   w_valid,
    input  wire [7:0]                   w_clr,
    input  wire [7:0]                   w_sw,          // swap (fast schedule), with the weights
    // top edge: one pixel lane per column
    input  wire [8*`PIX_W-1:0]          p_in,
    input  wire [7:0]                   p_valid,
    input  wire [8*`PIX_W-1:0]          s_in,          // shadow pixel lane per column
    input  wire [COLS-1:0]          s_en,        // per column: shift the shadow chain
    // drain
    input  wire                         drain_start,
    output wire [`LANES*`ACC_W-1:0]     drain_acc,
    output wire                         drain_valid,
    input  wire                         drain_ready,   // must be 1 (checked in simulation)
    output wire                         drain_done
);

    localparam ROWS = 8;
    localparam COLS = 8;

    // ---- drain sequencer ----------------------------------------------------------
    reg       drain_active;
    reg [3:0] b;               // beat 0..15: s = b[3:1] shifts done, h = b[0] row half
    reg       done_r;

    wire dstep = drain_active & (en | ~run);          // one beat in this cycle

    assign drain_valid = dstep;
    assign drain_done  = done_r;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            drain_active <= 1'b0;
            b            <= 4'd0;
            done_r       <= 1'b0;
        end else begin
            done_r <= 1'b0;
            if (drain_start) begin
                drain_active <= 1'b1;
                b            <= 4'd0;
            end else if (dstep) begin
                b <= b + 4'd1;
                if (b == 4'd15) begin
                    drain_active <= 1'b0;
                    done_r       <= 1'b1;
                end
            end
        end
    end

    // shift enables: after the second beat of a column (b odd) column c takes the
    // sum of column c-1 for shifts s+1 <= c, i.e. b[3:1] < c.  Column 0 never shifts.
    wire [COLS-1:0] col_shift;
    genvar r, c, l;
    generate
        for (c = 0; c < COLS; c = c + 1) begin : g_sh
            if (c == 0) begin : g_c0
                assign col_shift[c] = 1'b0;
            end else begin : g_cn
                assign col_shift[c] = dstep & b[0] & (b[3:1] < c);
            end
        end
    endgenerate

    // enable of the row clock gates: exactly the cycles in which the PEs advance
    // (compute step or drain step); the PEs have no enable of their own.  No reset
    // term: the only PE registers that need reset (valid/clear bits) reset
    // asynchronously and need no clock edge.
    wire cg_en = en | (drain_active & ~run);

    // ---- interconnect (flattened) ------------------------------------------------------
    // horizontal: node (r,c) = input of PE(r,c); node (r,COLS) is the east end
    wire [ROWS*(COLS+1)*`WGT_W-1:0] wh_d;
    wire [ROWS*(COLS+1)-1:0]        wh_v;
    wire [ROWS*(COLS+1)-1:0]        wh_c;
    wire [ROWS*(COLS+1)-1:0]        wh_s;
    wire [ROWS*(COLS+1)*`ACC_W-1:0] ah;        // node (r,0) = zero, node (r,c+1) = acc_r of PE(r,c)
    // vertical: node (r,c) = input of PE(r,c); node (ROWS,c) is the south end
    wire [(ROWS+1)*COLS*`PIX_W-1:0] pv_d;
    wire [(ROWS+1)*COLS-1:0]        pv_v;
    wire [(ROWS+1)*COLS*`PIX_W-1:0] sv_d;      // shadow chain

    generate
        for (r = 0; r < ROWS; r = r + 1) begin : g_left
            assign wh_d[(r*(COLS+1))*`WGT_W +: `WGT_W] = w_in[r*`WGT_W +: `WGT_W];
            assign wh_v[r*(COLS+1)]                    = w_valid[r];
            assign wh_c[r*(COLS+1)]                    = w_clr[r];
            assign wh_s[r*(COLS+1)]                    = w_sw[r];
            assign ah[(r*(COLS+1))*`ACC_W +: `ACC_W]   = {`ACC_W{1'b0}};
        end
        for (c = 0; c < COLS; c = c + 1) begin : g_top
            assign pv_d[c*`PIX_W +: `PIX_W] = p_in[c*`PIX_W +: `PIX_W];
            assign pv_v[c]                  = p_valid[c];
            assign sv_d[c*`PIX_W +: `PIX_W] = s_in[c*`PIX_W +: `PIX_W];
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
                    .shift       (col_shift[c]),
                    .w_in        (wh_d[(r*(COLS+1)+c)*`WGT_W +: `WGT_W]),
                    .w_valid     (wh_v[r*(COLS+1)+c]),
                    .w_clr       (wh_c[r*(COLS+1)+c]),
                    .w_sw        (wh_s[r*(COLS+1)+c]),
                    .s_en        (s_en[c]),
                    .acc_w       (ah[(r*(COLS+1)+c)*`ACC_W +: `ACC_W]),
                    .p_in        (pv_d[(r*COLS+c)*`PIX_W +: `PIX_W]),
                    .p_valid     (pv_v[r*COLS+c]),
                    .s_in        (sv_d[(r*COLS+c)*`PIX_W +: `PIX_W]),
                    .w_out       (wh_d[(r*(COLS+1)+c+1)*`WGT_W +: `WGT_W]),
                    .w_valid_out (wh_v[r*(COLS+1)+c+1]),
                    .w_clr_out   (wh_c[r*(COLS+1)+c+1]),
                    .w_sw_out    (wh_s[r*(COLS+1)+c+1]),
                    .acc_r       (ah[(r*(COLS+1)+c+1)*`ACC_W +: `ACC_W]),
                    .p_out       (pv_d[((r+1)*COLS+c)*`PIX_W +: `PIX_W]),
                    .p_valid_out (pv_v[(r+1)*COLS+c]),
                    .s_out       (sv_d[((r+1)*COLS+c)*`PIX_W +: `PIX_W])
                );
            end
        end

        // right edge: column 7, rows 0..3 or 4..7 -> 4 rescale lanes
        for (l = 0; l < `LANES; l = l + 1) begin : g_lane
            assign drain_acc[l*`ACC_W +: `ACC_W] =
                b[0] ? ah[((4 + l)*(COLS+1) + COLS)*`ACC_W +: `ACC_W]
                     : ah[(l      *(COLS+1) + COLS)*`ACC_W +: `ACC_W];
        end
    endgenerate

`ifndef SYNTHESIS
    // ---- simulation-only checks of the overlap contract ----------------------------------
    // A tap (MAC) in column c is legal only once column c's sum has been read by the
    // drain: at beat 2c+1 or later (same edge allowed: the reader samples first).
    integer rr, cc;
    reg     tap;
    always @(posedge clk) begin
        if (rst_n) begin
            if (drain_start && drain_active)
                $display("ERROR t=%0t: sys_array: drain_start while a drain is active", $time);
            if (dstep && drain_ready !== 1'b1)
                $display("ERROR t=%0t: sys_array: drain step without drain_ready", $time);
            if (cg_en && drain_active) begin
                for (cc = 0; cc < COLS; cc = cc + 1) begin
                    tap = 1'b0;
                    for (rr = 0; rr < ROWS; rr = rr + 1)
                        tap = tap | (wh_v[rr*(COLS+1)+cc] & pv_v[rr*COLS+cc]);
                    if (tap && (b < 2*cc + 1))
                        $display("ERROR t=%0t: sys_array: tap in column %0d at drain beat %0d", $time, cc, b);
                end
            end
        end
    end
`endif

endmodule
