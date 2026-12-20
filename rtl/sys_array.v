// ============================================================================
// sys_array.v  --  8x8 dual-lane 2D output-stationary systolic array (Verilog-2005)
//
// PE(r,c): r = row 0..7 (top to bottom), c = col 0..7 (left to right).
//   PE(r,c) accumulates output pixel (oy0 + r, ox0 + c) [normal], or
//   (oy0, ox0 + 8*r + c) [bottom-only fold].
//
// Data movement (1 PE per cycle):
//   * Pixels enter at the LEFT edge (two 8-bit lanes p0, p1 per row r) and
//     hop West -> East.
//   * A single weight stream enters at the top-left of W_pipe and shifts East
//     by 2 cycles per column along the top edge (2*c skew, 14 pipeline stages),
//     then enters the TOP edge of each column c and hops North -> South.
//   * Shadow drain registers shd_r hop North -> South and leave at the BOTTOM
//     edge in two 4-lane halves:
//       - Left half  (c=0..3): triggered when PE(7,3) captures last tap,
//         8 beats from row 7 down to row 0.
//       - Right half (c=4..7): triggered when PE(7,7) captures last tap,
//         8 beats from row 7 down to row 0.
//
// Clock gating:
//   * One shared compute ICG (u_comp_icg) gated by (en | ~srst_n) drives all
//     64 PEs + W_pipe -> eliminates inter-row CTS skew and holds state on stall.
//   * Two shadow-drain ICGs (u_shd_icg_L, u_shd_icg_R) drive shd_r only during
//     capture cycles (w_last_out in that half) and active drain shifts.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module sys_array (
    input  wire                         clk,
    input  wire                         rst_n,         // async reset for drain FSM outputs
    input  wire                         srst_n,        // sync reset for array / W_pipe
    input  wire                         en,            // compute advance / stall
    // top-left weight input (enters W_pipe[0], skewed 2*c across columns)
    input  wire [`WGT_W-1:0]            w_in,
    input  wire                         w_valid,
    input  wire                         w_clr,
    input  wire                         w_last,
    input  wire                         w_lane,
    // left edge: two pixel lanes per row
    input  wire [8*`PIX_W-1:0]          p0_in,
    input  wire [8*`PIX_W-1:0]          p1_in,
    // drain interface (4 x 24-bit lanes to rescale)
    output wire [`LANES*`ACC_W-1:0]     drain_acc,
    output wire                         drain_valid,
    input  wire                         drain_ready,
    output wire                         drain_done,
    output wire                         drain_busy
);

    localparam ROWS = 8;
    localparam COLS = 8;

    // ---- compute clock gate (1 shared ICG for W_pipe + all 64 PEs) ----------
    // Valid flops use async rst_n, so comp_cg_en gates purely on en (no ~srst_n).
    wire comp_clk;
    wire comp_cg_en = en;
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_4 u_comp_icg (
        .CLK(clk), .GATE(comp_cg_en), .GCLK(comp_clk)
    );
`else
    reg cg_comp_lat;
    always @* if (!clk) cg_comp_lat = comp_cg_en;
    assign comp_clk = clk & cg_comp_lat;
`endif

    // ---- W_pipe along top edge: 2*c cycles delay for column c ---------------
    // Column 0 gets w_* directly; columns 1..7 pass through 2*c stages on comp_clk.
    reg  [`WGT_W-1:0] wp_d [0:13];
    reg               wp_v [0:13];
    reg               wp_c [0:13];
    reg               wp_l [0:13];
    reg               wp_n [0:13];
    integer wi, wi2;

    always @(posedge comp_clk or negedge rst_n) begin
        if (!rst_n) begin
            for (wi = 0; wi < 14; wi = wi + 1)
                wp_v[wi] <= 1'b0;
        end else begin
            wp_v[0] <= w_valid;
            for (wi = 1; wi < 14; wi = wi + 1)
                wp_v[wi] <= wp_v[wi-1];
        end
    end

    always @(posedge comp_clk) begin
        wp_c[0] <= w_clr;
        wp_l[0] <= w_last;
        wp_n[0] <= w_lane;
        wp_d[0] <= w_in;
        for (wi2 = 1; wi2 < 14; wi2 = wi2 + 1) begin
            wp_c[wi2] <= wp_c[wi2-1];
            wp_l[wi2] <= wp_l[wi2-1];
            wp_n[wi2] <= wp_n[wi2-1];
            wp_d[wi2] <= wp_d[wi2-1];
        end
    end

    // ---- PE array interconnect (unpacked per-hop nets -> 0 concat chains) --
    // Vertical (North -> South): node idx = r*COLS + c, r=0..ROWS, c=0..COLS-1
    wire [`WGT_W-1:0] wv_d [0:(ROWS+1)*COLS-1];
    wire              wv_v [0:(ROWS+1)*COLS-1];
    wire              wv_c [0:(ROWS+1)*COLS-1];
    wire              wv_l [0:(ROWS+1)*COLS-1];
    wire              wv_n [0:(ROWS+1)*COLS-1];
    wire [`ACC_W-1:0] sv_d [0:(ROWS+1)*COLS-1];

    // Horizontal (West -> East): node idx = r*(COLS+1) + c, r=0..ROWS-1, c=0..COLS
    wire [`PIX_W-1:0] ph_0 [0:ROWS*(COLS+1)-1];
    wire [`PIX_W-1:0] ph_1 [0:ROWS*(COLS+1)-1];

    // ---- Drain sequencer (Left half c=0..3, then Right half c=4..7) ---------
    // Triggered when bottom row PE(7,3) / PE(7,7) captures its last tap (en && wv_v && wv_l).
    reg       drain_L_act, drain_R_act;
    reg       drain_L_pend, drain_R_pend;
    reg [2:0] drain_cnt;
    reg       done_r;

    wire fin_L = en & wv_v[(ROWS-1)*COLS + 3] & wv_l[(ROWS-1)*COLS + 3];
    wire fin_R = en & wv_v[(ROWS-1)*COLS + 7] & wv_l[(ROWS-1)*COLS + 7];

    wire beat_acc    = (drain_L_act | drain_R_act) & drain_ready;
    wire shd_shift_L = drain_L_act & drain_ready;
    wire shd_shift_R = drain_R_act & drain_ready;

    // Detect if any PE in left/right half is capturing mac_w into shd_r this cycle
    // (tracked externally from top-edge inputs on comp_clk so inner PEs have 0 non-neighbour links)
    reg [6:0] cap_sr_L, cap_sr_R;
    wire top_last_L = (wv_v[0] & wv_l[0]) | (wv_v[1] & wv_l[1]) |
                      (wv_v[2] & wv_l[2]) | (wv_v[3] & wv_l[3]);
    wire top_last_R = (wv_v[4] & wv_l[4]) | (wv_v[5] & wv_l[5]) |
                      (wv_v[6] & wv_l[6]) | (wv_v[7] & wv_l[7]);

    always @(posedge comp_clk or negedge rst_n) begin
        if (!rst_n) begin
            cap_sr_L <= 7'd0;
            cap_sr_R <= 7'd0;
        end else begin
            cap_sr_L <= {cap_sr_L[5:0], top_last_L};
            cap_sr_R <= {cap_sr_R[5:0], top_last_R};
        end
    end
    wire cap_any_L = top_last_L | (|cap_sr_L);
    wire cap_any_R = top_last_R | (|cap_sr_R);
    genvar r, c, l;

    // Shadow clock gates: active only on capture cycles or active drain shifts
    wire shd_clk_L, shd_clk_R;
    wire shd_cg_L = (en & cap_any_L) | shd_shift_L;
    wire shd_cg_R = (en & cap_any_R) | shd_shift_R;

`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_4 u_shd_icg_L (
        .CLK(clk), .GATE(shd_cg_L), .GCLK(shd_clk_L)
    );
    (* keep *) sky130_fd_sc_hd__dlclkp_4 u_shd_icg_R (
        .CLK(clk), .GATE(shd_cg_R), .GCLK(shd_clk_R)
    );
`else
    reg cg_shd_L_lat, cg_shd_R_lat;
    always @* if (!clk) cg_shd_L_lat = shd_cg_L;
    always @* if (!clk) cg_shd_R_lat = shd_cg_R;
    assign shd_clk_L = clk & cg_shd_L_lat;
    assign shd_clk_R = clk & cg_shd_R_lat;
`endif

    // Drain state machine (async rst_n on active/done flags for standalone TB compatibility)
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            drain_L_act  <= 1'b0;
            drain_R_act  <= 1'b0;
            drain_L_pend <= 1'b0;
            drain_R_pend <= 1'b0;
            drain_cnt    <= 3'd0;
            done_r       <= 1'b0;
        end else begin
            done_r <= 1'b0;

            // Default pending captures if respective channel cannot start immediately
            if (fin_L) drain_L_pend <= 1'b1;
            if (fin_R) drain_R_pend <= 1'b1;

            if (drain_L_act) begin
                if (drain_ready) begin
                    if (drain_cnt == 3'd7) begin
                        drain_L_act <= 1'b0;
                        drain_cnt   <= 3'd0;
                        if (drain_R_pend || fin_R) begin
                            drain_R_act  <= 1'b1;
                            drain_R_pend <= 1'b0;
                        end
                    end else begin
                        drain_cnt <= drain_cnt + 3'd1;
                    end
                end
            end else if (drain_R_act) begin
                if (drain_ready) begin
                    if (drain_cnt == 3'd7) begin
                        drain_R_act <= 1'b0;
                        drain_cnt   <= 3'd0;
                        done_r      <= 1'b1;
                        if (drain_L_pend || fin_L) begin
                            drain_L_act  <= 1'b1;
                            drain_L_pend <= 1'b0;
                        end
                    end else begin
                        drain_cnt <= drain_cnt + 3'd1;
                    end
                end
            end else begin
                // Idle: start L immediately if ready (prioritize L before R)
                if (drain_L_pend || fin_L) begin
                    drain_L_act  <= 1'b1;
                    drain_L_pend <= 1'b0;
                    drain_cnt    <= 3'd0;
                end else if (drain_R_pend || fin_R) begin
                    drain_R_act  <= 1'b1;
                    drain_R_pend <= 1'b0;
                    drain_cnt    <= 3'd0;
                end
            end
        end
    end

    assign drain_valid = drain_L_act | drain_R_act;
    assign drain_done  = done_r;
    assign drain_busy  = drain_L_act | drain_R_act | drain_L_pend | drain_R_pend;

    // ---- Wire up edges and 8x8 PEs ------------------------------------------
    generate
        // Top edge weights from W_pipe
        assign wv_d[0] = w_in;
        assign wv_v[0] = w_valid;
        assign wv_c[0] = w_clr;
        assign wv_l[0] = w_last;
        assign wv_n[0] = w_lane;
        assign sv_d[0] = {`ACC_W{1'b0}};

        for (c = 1; c < COLS; c = c + 1) begin : g_top_w
            assign wv_d[c] = wp_d[2*c - 1];
            assign wv_v[c] = wp_v[2*c - 1];
            assign wv_c[c] = wp_c[2*c - 1];
            assign wv_l[c] = wp_l[2*c - 1];
            assign wv_n[c] = wp_n[2*c - 1];
            assign sv_d[c] = {`ACC_W{1'b0}};
        end

        // Left edge pixels
        for (r = 0; r < ROWS; r = r + 1) begin : g_left_p
            assign ph_0[r*(COLS+1)] = p0_in[r*`PIX_W +: `PIX_W];
            assign ph_1[r*(COLS+1)] = p1_in[r*`PIX_W +: `PIX_W];
        end

        // 8x8 PE grid
        for (r = 0; r < ROWS; r = r + 1) begin : g_row
            for (c = 0; c < COLS; c = c + 1) begin : g_col
                wire pe_shd_clk   = (c < 4) ? shd_clk_L   : shd_clk_R;
                wire pe_shd_shift = (c < 4) ? shd_shift_L : shd_shift_R;
                pe u_pe (
                    .clk         (comp_clk),
                    .shd_clk     (pe_shd_clk),
                    .rst_n       (rst_n),
                    .shd_shift   (pe_shd_shift),
                    .w_in        (wv_d[r*COLS + c]),
                    .w_valid     (wv_v[r*COLS + c]),
                    .w_clr       (wv_c[r*COLS + c]),
                    .w_last      (wv_l[r*COLS + c]),
                    .w_lane      (wv_n[r*COLS + c]),
                    .shd_n       (sv_d[r*COLS + c]),
                    .p0_in       (ph_0[r*(COLS+1) + c]),
                    .p1_in       (ph_1[r*(COLS+1) + c]),
                    .w_out       (wv_d[(r+1)*COLS + c]),
                    .w_valid_out (wv_v[(r+1)*COLS + c]),
                    .w_clr_out   (wv_c[(r+1)*COLS + c]),
                    .w_last_out  (wv_l[(r+1)*COLS + c]),
                    .w_lane_out  (wv_n[(r+1)*COLS + c]),
                    .shd_r       (sv_d[(r+1)*COLS + c]),
                    .p0_out      (ph_0[r*(COLS+1) + c + 1]),
                    .p1_out      (ph_1[r*(COLS+1) + c + 1])
                );
            end
        end

        // Bottom edge drain output (row 7, c=0..3 when L, c=4..7 when R)
        for (l = 0; l < `LANES; l = l + 1) begin : g_lane
            assign drain_acc[l*`ACC_W +: `ACC_W] =
                drain_R_act ? sv_d[ROWS*COLS + 4 + l] : sv_d[ROWS*COLS + l];
        end
    endgenerate

endmodule
