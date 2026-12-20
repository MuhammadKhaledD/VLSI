// ============================================================================
// tile_feeder.v  --  unified 32-word shared-line dual-lane feeder (Verilog-2005)
//
// Backed by shared_mem's single 2 KB SRAM (img_rd0 / img_rd1, 1-cycle latency):
//   * 2 x 16-word line buffer lbuf[0:1][0:15] (1,024 FFs, 32 per-word dlclkp_2
//     ICGs -> ~6% active duty per word, zero cur_d/nxt_d/cap_r duplication).
//   * Mode 1 (fold=1, K>=10 or bottom single row): lbuf[l][wx] caches the full
//     row oy0+kr for lane l; even-first fetch order (0,2,..,14,1,3,..,15) matches
//     all 8 rows' staggered start with 0 stalls & 100% horizontal word reuse.
//   * Mode 0 (fold=0, normal 8x8 tiles K<=9): lbuf[l][2*r + widx[0]] is a 2-word
//     ping-pong buffer per row r, with cross-row/cross-lane SRAM read broadcast
//     (16-bit e1_mask) so overlapping rows share each fetched word in 1 cycle.
//   * 4-entry clock-gated tile metadata ring (tq) + 4-entry clock-gated weight
//     prefetch FIFO (wf).
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module tile_feeder (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 srst_n,
    input  wire                 job_start,
    input  wire [`N_W-1:0]      cfg_n,
    input  wire [`K_W-1:0]      cfg_k,
    input  wire [`O_W-1:0]      cfg_o,
    input  wire                 kern_loaded,
    // Lookahead tile launch interface from ctrl_job
    input  wire                 tile_req,
    input  wire [5:0]           tile_oy0,
    input  wire [5:0]           tile_ox0,
    input  wire                 tile_fold,
    input  wire                 tile_last_in_band,
    output wire                 tile_ack,
    // Completion pulses
    output wire                 band_rd_done,
    output wire [3:0]           band_rd_cnt,
    input  wire                 drain_done,
    // kern_mem read interface
    output wire                 kern_rd_req,
    output wire [7:0]           kern_rd_idx,
    input  wire                 kern_rd_ready,
    input  wire                 kern_rd_valid,
    input  wire [`WGT_W-1:0]    kern_rd_wgt,
    // shared_mem direct 2-port image read interface (1-cycle latency)
    output wire                 img_rd0_req,
    output wire [7:0]           img_rd0_addr,
    input  wire                 img_rd0_gnt,
    input  wire [31:0]          img_rd0_data,
    output wire                 img_rd1_req,
    output wire [7:0]           img_rd1_addr,
    input  wire                 img_rd1_gnt,
    input  wire [31:0]          img_rd1_data,
    // sys_array interface
    output wire                 arr_en,
    output wire [`WGT_W-1:0]    arr_w_in,
    output wire                 arr_w_valid,
    output wire                 arr_w_clr,
    output wire                 arr_w_last,
    output wire                 arr_w_lane,
    output wire [8*`PIX_W-1:0]  arr_p0_in,
    output wire [8*`PIX_W-1:0]  arr_p1_in,
    input  wire                 drain_valid,
    input  wire                 drain_ready,
    output wire                 busy
);

    // ---- Job configuration registers ---------------------------------------
    reg [`N_W-1:0] n_q;
    reg [`K_W-1:0] k_q;
    reg [4:0]      nwpr_q;        // ceil(N/4) (4..16)
    reg [7:0]      row_fold_oob_q;
    reg [4:0]      lphase_q;      // K<=9 normal tile lane phase
    reg [4:0]      lphase_fold_q; // fold=1 lane phase (guarantees 2*L >= xlen+7)
    reg [8:0]      stile_q;       // normal tile length
    reg [8:0]      stile_fold_q;  // fold=1 tile length
    reg [4:0]      xlen_q;        // K + 7 (9..23)
    reg [2:0]      wpr_q;         // ceil((K+7)/4) (3..6)
    reg [8:0]      ksq_q;         // K*K (4..256)

    wire [5:0] k_p8        = {1'b0, cfg_k} + 6'd8;
    wire [4:0] lphase_w    = (cfg_k >= 5'd7) ? cfg_k : k_p8[5:1];
    wire [5:0] k_p16       = {1'b0, cfg_k} + 6'd16;
    wire [4:0] lphase_fw   = (cfg_k >= 5'd14) ? cfg_k : k_p16[5:1];
    wire [9:0] kl_prod     = cfg_k * lphase_w;
    wire [9:0] klf_prod    = cfg_k * lphase_fw;
    wire [8:0] stile_w     = (kl_prod  < 10'd22) ? 9'd22 : kl_prod[8:0];
    wire [8:0] stile_fw    = (klf_prod < 10'd22) ? 9'd22 : klf_prod[8:0];
    wire [4:0] xlen_w      = cfg_k + 5'd7;
    wire [5:0] xlen_p3     = {1'b0, xlen_w} + 6'd3;
    wire [6:0] n_p3        = cfg_n + 7'd3;
    wire [8:0] ksq_w       = cfg_k * cfg_k;

    integer ri_cfg;
    always @(posedge clk) begin
        if (job_start) begin
            n_q            <= cfg_n;
            k_q            <= cfg_k;
            nwpr_q         <= n_p3[6:2];
            for (ri_cfg = 0; ri_cfg < 8; ri_cfg = ri_cfg + 1)
                row_fold_oob_q[ri_cfg] <= ({ri_cfg[2:0], 3'b000} >= cfg_o);
            lphase_q       <= lphase_w;
            lphase_fold_q  <= lphase_fw;
            stile_q        <= stile_w;
            stile_fold_q   <= stile_fw;
            xlen_q         <= xlen_w;
            wpr_q          <= xlen_p3[4:2];
            ksq_q          <= ksq_w;
        end
    end

    // ---- Shared tile metadata ring (4 slots, clock-gated) ------------------
    reg [5:0] tq_oy0   [0:3];
    reg [5:0] tq_ox0   [0:3];
    reg       tq_fold  [0:3];
    reg       tq_lane0 [0:3];
    reg [3:0] tiles_ack_cnt;
    reg [1:0] tiles_started_mod;
    reg [1:0] tq_unstarted;
    reg       next_lane0;

    wire tq_meta_clk;
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_2 u_tq_meta_icg (
        .CLK(clk), .GATE(tile_ack), .GCLK(tq_meta_clk)
    );
`else
    reg cg_tqm_lat;
    always @* if (!clk) cg_tqm_lat = tile_ack;
    assign tq_meta_clk = clk & cg_tqm_lat;
`endif

    // ---- Top compute sequencer ---------------------------------------------
    reg       top_busy;
    reg       top_fold;
    reg [8:0] top_cyc;
    reg [3:0] top_kr;
    reg [4:0] top_kc;
    reg       top_kc_eq0_r;
    reg       top_kc_lt_k_r;
    reg       top_kr_lt_k_r;
    reg       top_lane0;
    reg [2:0] tiles_in_flight;

    wire [8:0] cur_stile     = top_fold ? stile_fold_q  : stile_q;
    wire [4:0] cur_lphase    = top_fold ? lphase_fold_q : lphase_q;
    wire       top_finishing = top_busy && (top_cyc == cur_stile - 9'd1);
    wire       stall_drain   = drain_valid & ~drain_ready;

    // ---- 4-entry weight prefetch FIFO (clock-gated) ------------------------
    reg        wf_active;
    reg [7:0]  wf_idx;
    reg [8:0]  wf_rem;
    reg [3:0]  wf_tiles_fetched;
    reg        wf_e1;
    reg [3:0]  wf_e1_seq;
    reg [7:0]  wf_d0, wf_d1, wf_d2, wf_d3;
    reg [2:0]  wf_cnt;

    wire       arr_adv;
    wire       wf_pop       = arr_adv & top_busy & top_kr_lt_k_r & top_kc_lt_k_r;
    wire       wf_push      = wf_e1 & kern_rd_valid;
    wire [3:0] wf_occ       = {1'b0, wf_cnt} + {3'b000, wf_e1};
    wire       wf_need_more = wf_active && (wf_occ < 4'd4);
    assign     kern_rd_req  = wf_need_more;
    assign     kern_rd_idx  = wf_idx;
    wire       wf_req_go    = wf_need_more & kern_rd_ready;
    wire       wf_can_start = kern_loaded && (wf_tiles_fetched[2:0] != tiles_ack_cnt[2:0]);
    wire       wf_d_en      = wf_active | wf_e1 | (top_busy & (wf_cnt != 3'd0));
    wire       wf_d_clk;
`ifdef SYNTHESIS
    (* keep *) sky130_fd_sc_hd__dlclkp_2 u_wf_d_icg (
        .CLK(clk), .GATE(wf_d_en), .GCLK(wf_d_clk)
    );
`else
    reg cg_wfd_lat;
    always @* if (!clk) cg_wfd_lat = wf_d_en;
    assign wf_d_clk = clk & cg_wfd_lat;
`endif

    always @(posedge wf_d_clk) begin
        case ({wf_push, wf_pop})
            2'b10: begin
                case (wf_cnt)
                    3'd0:    wf_d0 <= kern_rd_wgt;
                    3'd1:    wf_d1 <= kern_rd_wgt;
                    3'd2:    wf_d2 <= kern_rd_wgt;
                    default: wf_d3 <= kern_rd_wgt;
                endcase
            end
            2'b01: begin
                wf_d0 <= wf_d1;
                wf_d1 <= wf_d2;
                wf_d2 <= wf_d3;
            end
            2'b11: begin
                case (wf_cnt)
                    3'd1:    wf_d0 <= kern_rd_wgt;
                    3'd2: begin wf_d0 <= wf_d1; wf_d1 <= kern_rd_wgt; end
                    3'd3: begin wf_d0 <= wf_d1; wf_d1 <= wf_d2; wf_d2 <= kern_rd_wgt; end
                    default: begin wf_d0 <= wf_d1; wf_d1 <= wf_d2; wf_d2 <= wf_d3; wf_d3 <= kern_rd_wgt; end
                endcase
            end
            default: ;
        endcase
    end

    always @(posedge clk) begin
        if (!srst_n || job_start) begin
            wf_active        <= 1'b0;
            wf_idx           <= 8'd0;
            wf_rem           <= 9'd0;
            wf_tiles_fetched <= 4'd0;
            wf_e1            <= 1'b0;
            wf_cnt           <= 3'd0;
        end else begin
            wf_e1 <= wf_req_go;
            case ({wf_push, wf_pop})
                2'b10: wf_cnt <= wf_cnt + 3'd1;
                2'b01: wf_cnt <= wf_cnt - 3'd1;
                default: ;
            endcase
            if (wf_req_go) begin
                wf_e1_seq <= wf_tiles_fetched;
                if (wf_rem == 9'd1) begin
                    wf_tiles_fetched <= wf_tiles_fetched + 4'd1;
                    wf_idx           <= 8'd0;
                    if (kern_loaded && ((wf_tiles_fetched[2:0] + 3'd1) != tiles_ack_cnt[2:0])) begin
                        wf_active <= 1'b1;
                        wf_rem    <= ksq_q;
                    end else begin
                        wf_active <= 1'b0;
                        wf_rem    <= 9'd0;
                    end
                end else begin
                    wf_idx <= wf_idx + 8'd1;
                    wf_rem <= wf_rem - 9'd1;
                end
            end else if (!wf_active && wf_can_start) begin
                wf_active <= 1'b1;
                wf_idx    <= 8'd0;
                wf_rem    <= ksq_q;
            end
        end
    end

    // ---- Phase pipe (1 stage/row) ------------------------------------------
    reg       p_pipe_v [1:7];
    reg       p_pipe_l [1:7];
    reg       p_pipe_f [1:7];
    wire      top_phase_v = top_busy & top_kr_lt_k_r & top_kc_eq0_r;
    wire      top_phase_l = top_lane0 ^ top_kr[0];
    wire      has_queued  = (tq_unstarted != 2'd0);
    wire      active_compute = (tiles_in_flight != 3'd0);

    wire [7:0] ph_v_bus, ph_l_bus, ph_f_bus;
    assign ph_v_bus[0] = top_phase_v;
    assign ph_l_bus[0] = top_phase_l;
    assign ph_f_bus[0] = top_fold;
    genvar gp;
    generate
        for (gp = 1; gp < 8; gp = gp + 1) begin : g_phb
            assign ph_v_bus[gp] = p_pipe_v[gp];
            assign ph_l_bus[gp] = p_pipe_l[gp];
            assign ph_f_bus[gp] = p_pipe_f[gp];
        end
    endgenerate

    // ---- Unified 2 x 16-word clock-gated line buffer -----------------------
    reg [31:0] lbuf0 [0:15];
    reg [31:0] lbuf1 [0:15];

    // Per-lane state for fold=1 mode + mode synchronization
    reg [15:0] lv0, lv1;
    reg        f1_busy0, f1_busy1;
    reg [4:0]  f1_pos0,  f1_pos1;
    reg [3:0]  f1_seq0,  f1_seq1;
    reg [4:0]  f1_kr0,   f1_kr1;

    // Per-row, per-lane state for fold=0 mode
    reg [7:0]  r0_busy, r1_busy;
    reg [4:0]  r0_k    [0:7];
    reg [4:0]  r1_k    [0:7];
    reg [2:0]  r0_ld   [0:7];
    reg [2:0]  r1_ld   [0:7];
    reg [3:0]  r0_seq  [0:7];
    reg [3:0]  r1_seq  [0:7];
    reg [4:0]  r0_kr   [0:7];
    reg [4:0]  r1_kr   [0:7];

    // Registered SRAM request stage (1-entry skid per port; breaks rq->sram path)
    reg        rq0_r_v, rq1_r_v;
    reg [5:0]  rq0_r_y, rq1_r_y;
    reg [3:0]  rq0_r_wx, rq1_r_wx;
    reg        rq0_r_f, rq1_r_f;
    reg        rq0_r_fl, rq1_r_fl;
    reg [3:0]  rq0_r_seq, rq1_r_seq;
    reg [15:0] rq0_r_m_l0, rq0_r_m_l1, rq1_r_m_l0, rq1_r_m_l1;
    reg [7:0]  rq0_r_ld_l0, rq0_r_ld_l1, rq1_r_ld_l0, rq1_r_ld_l1;

    // 1-cycle in-flight SRAM read descriptors (Port 1/0 -> lbuf)
    reg        e1_v0, e1_v1;
    reg [3:0]  e1_wx0, e1_wx1;
    reg [15:0] e1_m0_l0, e1_m0_l1; // target lbuf slot mask for read 0
    reg [15:0] e1_m1_l0, e1_m1_l1; // target lbuf slot mask for read 1
    reg [7:0]  e1_ld0_l0, e1_ld0_l1; // fold=0 rows incremented on read 0
    reg [7:0]  e1_ld1_l0, e1_ld1_l1; // fold=0 rows incremented on read 1
    reg        e1_f0, e1_f1;         // 1 if read was fold=1
    reg        e1_fl0, e1_fl1;       // lane for fold=1 read
    reg [3:0]  e1_seq0, e1_seq1;

    // Mask out-of-bounds bytes (x >= N) on both SRAM return ports
    wire [6:0] r0_xb = {1'b0, e1_wx0, 2'b00};
    wire [6:0] r1_xb = {1'b0, e1_wx1, 2'b00};
    wire [31:0] rd0_masked = {
        ((r0_xb + 7'd3) < n_q) ? img_rd0_data[31:24] : 8'd0,
        ((r0_xb + 7'd2) < n_q) ? img_rd0_data[23:16] : 8'd0,
        ((r0_xb + 7'd1) < n_q) ? img_rd0_data[15: 8] : 8'd0,
        ( r0_xb         < n_q) ? img_rd0_data[ 7: 0] : 8'd0
    };
    wire [31:0] rd1_masked = {
        ((r1_xb + 7'd3) < n_q) ? img_rd1_data[31:24] : 8'd0,
        ((r1_xb + 7'd2) < n_q) ? img_rd1_data[23:16] : 8'd0,
        ((r1_xb + 7'd1) < n_q) ? img_rd1_data[15: 8] : 8'd0,
        ( r1_xb         < n_q) ? img_rd1_data[ 7: 0] : 8'd0
    };

    // Per-word dlclkp_2 clock-gated lbuf writes
    genvar gw;
    generate
        for (gw = 0; gw < 16; gw = gw + 1) begin : g_lbuf
            wire en0 = (e1_v0 & e1_m0_l0[gw]) | (e1_v1 & e1_m1_l0[gw]);
            wire en1 = (e1_v0 & e1_m0_l1[gw]) | (e1_v1 & e1_m1_l1[gw]);
            wire s1_0 = e1_v1 & e1_m1_l0[gw];
            wire s1_1 = e1_v1 & e1_m1_l1[gw];
            wire clk_w0, clk_w1;
`ifdef SYNTHESIS
            (* keep *) sky130_fd_sc_hd__dlclkp_2 u_lb0_icg (.CLK(clk), .GATE(en0), .GCLK(clk_w0));
            (* keep *) sky130_fd_sc_hd__dlclkp_2 u_lb1_icg (.CLK(clk), .GATE(en1), .GCLK(clk_w1));
`else
            reg lat0, lat1;
            always @* if (!clk) lat0 = en0;
            always @* if (!clk) lat1 = en1;
            assign clk_w0 = clk & lat0;
            assign clk_w1 = clk & lat1;
`endif
            always @(posedge clk_w0) begin
                if (en0) lbuf0[gw] <= s1_0 ? rd1_masked : rd0_masked;
            end
            always @(posedge clk_w1) begin
                if (en1) lbuf1[gw] <= s1_1 ? rd1_masked : rd0_masked;
            end
        end
    endgenerate

    // ---- Lane readiness & pixel muxes --------------------------------------
    wire f1_start0 = ph_v_bus[0] & ~ph_l_bus[0] &  ph_f_bus[0];
    wire f1_start1 = ph_v_bus[0] &  ph_l_bus[0] &  ph_f_bus[0];
    wire f1_act0   = f1_start0 | f1_busy0;
    wire f1_act1   = f1_start1 | f1_busy1;
    wire [4:0] f1_p0 = f1_start0 ? 5'd0 : f1_pos0;
    wire [4:0] f1_p1 = f1_start1 ? 5'd0 : f1_pos1;

    wire [7:0] rdy0, rdy1;
    wire [63:0] p0_mux_w, p1_mux_w;
    genvar gr;
    generate
        for (gr = 0; gr < 8; gr = gr + 1) begin : g_pix
            localparam [4:0] GR = gr;
            // Mode 0 consumer signals
            wire m0_st0 = ph_v_bus[gr] & ~ph_l_bus[gr] & ~ph_f_bus[gr];
            wire m0_st1 = ph_v_bus[gr] &  ph_l_bus[gr] & ~ph_f_bus[gr];
            wire m0_a0  = m0_st0 | r0_busy[gr];
            wire m0_a1  = m0_st1 | r1_busy[gr];
            wire [4:0] m0_k0 = m0_st0 ? 5'd0 : r0_k[gr];
            wire [4:0] m0_k1 = m0_st1 ? 5'd0 : r1_k[gr];

            // Mode 1 consumer signals (offset by row gr from row 0)
            wire m1_a0 = f1_act0 && (f1_p0 >= GR) && ((f1_p0 - GR) < xlen_q);
            wire m1_a1 = f1_act1 && (f1_p1 >= GR) && ((f1_p1 - GR) < xlen_q);
            wire [4:0] m1_k0 = f1_p0 - GR;
            wire [4:0] m1_k1 = f1_p1 - GR;

            wire       use_m1_0 = f1_act0 & ~m0_a0;
            wire       use_m1_1 = f1_act1 & ~m0_a1;
            wire [4:0] k0 = use_m1_0 ? m1_k0 : m0_k0;
            wire [4:0] k1 = use_m1_1 ? m1_k1 : m0_k1;

            // Word index into lbuf: fold=0 uses 2*gr + k[2]; fold=1 uses 2*gr + k[4:2] (clamped <=15)
            wire [4:0] wx1_0 = {1'b0, GR[2:0], 1'b0} + {2'b00, k0[4:2]};
            wire [4:0] wx1_1 = {1'b0, GR[2:0], 1'b0} + {2'b00, k1[4:2]};
            wire       oob1_0 = row_fold_oob_q[gr] | (wx1_0 >= nwpr_q);
            wire       oob1_1 = row_fold_oob_q[gr] | (wx1_1 >= nwpr_q);

            assign rdy0[gr] = m0_a0 ? ({1'b0, m0_k0[4:2]} < {1'b0, r0_ld[gr]}) :
                              (m1_a0 ? (oob1_0 | lv0[wx1_0[3:0]]) : 1'b1);
            assign rdy1[gr] = m0_a1 ? ({1'b0, m0_k1[4:2]} < {1'b0, r1_ld[gr]}) :
                              (m1_a1 ? (oob1_1 | lv1[wx1_1[3:0]]) : 1'b1);

            // Unified 6:1 word mux (Mode 0 uses slots 0..1; Mode 1 uses slots 0..5)
            wire [2:0] wsel0 = use_m1_0 ? k0[4:2] : {2'b00, k0[2]};
            wire [2:0] wsel1 = use_m1_1 ? k1[4:2] : {2'b00, k1[2]};

            wire [31:0] w0_mux = (wsel0 == 3'd0) ? lbuf0[2*gr] :
                                 (wsel0 == 3'd1) ? lbuf0[2*gr + 1] :
                                 (wsel0 == 3'd2 && 2*gr+2 < 16) ? lbuf0[(2*gr+2 < 16) ? (2*gr+2) : 15] :
                                 (wsel0 == 3'd3 && 2*gr+3 < 16) ? lbuf0[(2*gr+3 < 16) ? (2*gr+3) : 15] :
                                 (wsel0 == 3'd4 && 2*gr+4 < 16) ? lbuf0[(2*gr+4 < 16) ? (2*gr+4) : 15] :
                                 (2*gr+5 < 16) ? lbuf0[(2*gr+5 < 16) ? (2*gr+5) : 15] : 32'd0;
            wire [31:0] w1_mux = (wsel1 == 3'd0) ? lbuf1[2*gr] :
                                 (wsel1 == 3'd1) ? lbuf1[2*gr + 1] :
                                 (wsel1 == 3'd2 && 2*gr+2 < 16) ? lbuf1[(2*gr+2 < 16) ? (2*gr+2) : 15] :
                                 (wsel1 == 3'd3 && 2*gr+3 < 16) ? lbuf1[(2*gr+3 < 16) ? (2*gr+3) : 15] :
                                 (wsel1 == 3'd4 && 2*gr+4 < 16) ? lbuf1[(2*gr+4 < 16) ? (2*gr+4) : 15] :
                                 (2*gr+5 < 16) ? lbuf1[(2*gr+5 < 16) ? (2*gr+5) : 15] : 32'd0;

            wire [31:0] wd0 = (use_m1_0 & oob1_0) ? 32'd0 : w0_mux;
            wire [31:0] wd1 = (use_m1_1 & oob1_1) ? 32'd0 : w1_mux;

            assign p0_mux_w[8*gr +: 8] = (k0[1:0] == 2'd0) ? wd0[7:0]   :
                                         (k0[1:0] == 2'd1) ? wd0[15:8]  :
                                         (k0[1:0] == 2'd2) ? wd0[23:16] : wd0[31:24];
            assign p1_mux_w[8*gr +: 8] = (k1[1:0] == 2'd0) ? wd1[7:0]   :
                                         (k1[1:0] == 2'd1) ? wd1[15:8]  :
                                         (k1[1:0] == 2'd2) ? wd1[23:16] : wd1[31:24];
        end
    endgenerate

    // Registered array output stage (isolates tile_feeder from PE(r,0) & comp ICG)
    reg        arr_en_r;
    reg [7:0]  arr_w_in_r;
    reg        arr_w_valid_r, arr_w_clr_r, arr_w_last_r, arr_w_lane_r;
    reg [63:0] arr_p0_r, arr_p1_r;

    wire arr_pipe_en = ~arr_en_r | ~stall_drain;
    wire w_need      = top_busy & top_kr_lt_k_r & top_kc_lt_k_r;
    wire w_rdy       = ~w_need | (wf_cnt != 3'd0);

    assign arr_adv  = active_compute & (&rdy0) & (&rdy1) & w_rdy & arr_pipe_en;
    assign arr_en   = arr_en_r & ~stall_drain;
    assign tile_ack = tile_req & (~tiles_in_flight[2]) & (~tq_unstarted[1]);

    // ---- Fetcher candidate generation (fold=1 even-first & fold=0 broadcast)
    wire f1_have0 = (f1_seq0[2:0] != tiles_ack_cnt[2:0]);
    wire f1_have1 = (f1_seq1[2:0] != tiles_ack_cnt[2:0]);
    wire f1_mode0 = f1_have0 && tq_fold[f1_seq0[1:0]] && (r0_busy == 8'd0);
    wire f1_mode1 = f1_have1 && tq_fold[f1_seq1[1:0]] && (r1_busy == 8'd0);

    // Ensure all fold=0 rows on lane l have caught up to f1_seq before fold=1 starts
    wire [7:0] r0_at_f1, r1_at_f1;
    genvar gc;
    generate
        for (gc = 0; gc < 8; gc = gc + 1) begin : g_atf1
            assign r0_at_f1[gc] = (r0_seq[gc] == f1_seq0);
            assign r1_at_f1[gc] = (r1_seq[gc] == f1_seq1);
        end
    endgenerate
    wire f1_on0 = f1_mode0 & (&r0_at_f1);
    wire f1_on1 = f1_mode1 & (&r1_at_f1);

    // Even-first priority index picker (low->high) and alternate (high->low) for fold=1
    function [4:0] pick_ev_first; // returns {found, wx[3:0]}
        input [15:0] need;
        integer k;
        begin
            pick_ev_first = 5'd0;
            for (k = 14; k >= 0; k = k - 2)
                if (need[k]) pick_ev_first = {1'b1, k[3:0]};
            if (!pick_ev_first[4]) begin
                for (k = 15; k >= 1; k = k - 2)
                    if (need[k]) pick_ev_first = {1'b1, k[3:0]};
            end
        end
    endfunction

    function [4:0] pick_ev_alt; // returns {found, wx[3:0]} independent of pick_ev_first
        input [15:0] need;
        integer k;
        begin
            pick_ev_alt = 5'd0;
            for (k = 0; k <= 14; k = k + 2)
                if (need[k]) pick_ev_alt = {1'b1, k[3:0]};
            if (!pick_ev_alt[4]) begin
                for (k = 1; k <= 15; k = k + 2)
                    if (need[k]) pick_ev_alt = {1'b1, k[3:0]};
            end
        end
    endfunction

    wire [15:0] nwpr_mask;
    generate
        for (gc = 0; gc < 16; gc = gc + 1) begin : g_nwm
            assign nwpr_mask[gc] = (gc < nwpr_q);
        end
    endgenerate

    wire [15:0] f1_infl0 = ((e1_v0   && e1_f0   && !e1_fl0)   ? e1_m0_l0   : 16'd0) |
                           ((e1_v1   && e1_f1   && !e1_fl1)   ? e1_m1_l0   : 16'd0) |
                           ((rq0_r_v && rq0_r_f && !rq0_r_fl) ? rq0_r_m_l0 : 16'd0) |
                           ((rq1_r_v && rq1_r_f && !rq1_r_fl) ? rq1_r_m_l0 : 16'd0);
    wire [15:0] f1_infl1 = ((e1_v0   && e1_f0   &&  e1_fl0)   ? e1_m0_l1   : 16'd0) |
                           ((e1_v1   && e1_f1   &&  e1_fl1)   ? e1_m1_l1   : 16'd0) |
                           ((rq0_r_v && rq0_r_f &&  rq0_r_fl) ? rq0_r_m_l1 : 16'd0) |
                           ((rq1_r_v && rq1_r_f &&  rq1_r_fl) ? rq1_r_m_l1 : 16'd0);

    // Avoid prefetching next kr while fold=1 consumer is still running old kr
    wire [6:0] f1_y0 = {1'b0, tq_oy0[f1_seq0[1:0]]} + {2'b00, f1_kr0};
    wire [6:0] f1_y1 = {1'b0, tq_oy0[f1_seq1[1:0]]} + {2'b00, f1_kr1};
    wire f1_y0_oob = (f1_y0 >= n_q);
    wire f1_y1_oob = (f1_y1 >= n_q);

    wire [15:0] f1_need0 = (f1_on0 && !f1_y0_oob) ? (nwpr_mask & ~lv0 & ~f1_infl0) : 16'd0;
    wire [15:0] f1_need1 = (f1_on1 && !f1_y1_oob) ? (nwpr_mask & ~lv1 & ~f1_infl1) : 16'd0;

    wire [4:0] f1_pk0     = pick_ev_first(f1_need0);
    wire [4:0] f1_pk1     = pick_ev_first(f1_need1);
    wire [4:0] f1_pk0_alt = pick_ev_alt(f1_need0);
    wire [4:0] f1_pk1_alt = pick_ev_alt(f1_need1);

    // Mode 0 eligible rows (16 candidates: [7:0] lane 0, [15:8] lane 1)
    wire [15:0] m0_elig;
    wire [15:0] m0_oob;
    wire [15:0] m0_urg;
    wire [6:0]  m0_y  [0:15];
    wire [4:0]  m0_wx [0:15];
    wire [3:0]  m0_seq[0:15];
    wire [15:0] m0_slot_odd;

    generate
        for (gc = 0; gc < 8; gc = gc + 1) begin : g_m0c
            localparam [4:0] GR = gc;
            wire [3:0] s0 = r0_seq[gc];
            wire [3:0] s1 = r1_seq[gc];
            wire hv0 = (s0[2:0] != tiles_ack_cnt[2:0]) && !tq_fold[s0[1:0]];
            wire hv1 = (s1[2:0] != tiles_ack_cnt[2:0]) && !tq_fold[s1[1:0]];
            wire in0 = (e1_v0 && e1_ld0_l0[gc]) || (e1_v1 && e1_ld1_l0[gc]) ||
                       (rq0_r_v && rq0_r_ld_l0[gc]) || (rq1_r_v && rq1_r_ld_l0[gc]);
            wire in1 = (e1_v0 && e1_ld0_l1[gc]) || (e1_v1 && e1_ld1_l1[gc]) ||
                       (rq0_r_v && rq0_r_ld_l1[gc]) || (rq1_r_v && rq1_r_ld_l1[gc]);
            wire [4:0] r0_free_k = {r0_ld[gc] - 3'd1, 2'b00};
            wire [4:0] r1_free_k = {r1_ld[gc] - 3'd1, 2'b00};
            wire ok0 = (r0_ld[gc] < 3'd2) || (r0_busy[gc] && (r0_k[gc] >= r0_free_k));
            wire ok1 = (r1_ld[gc] < 3'd2) || (r1_busy[gc] && (r1_k[gc] >= r1_free_k));
            assign m0_elig[gc]     = hv0 && (r0_ld[gc] < wpr_q) && !in0 && ok0;
            assign m0_elig[gc + 8] = hv1 && (r1_ld[gc] < wpr_q) && !in1 && ok1;
            assign m0_y[gc]        = {1'b0, tq_oy0[s0[1:0]]} + GR + {2'b00, r0_kr[gc]};
            assign m0_y[gc + 8]    = {1'b0, tq_oy0[s1[1:0]]} + GR + {2'b00, r1_kr[gc]};
            assign m0_wx[gc]       = {1'b0, tq_ox0[s0[1:0]][5:2]} + {2'b00, r0_ld[gc]};
            assign m0_wx[gc + 8]   = {1'b0, tq_ox0[s1[1:0]][5:2]} + {2'b00, r1_ld[gc]};
            assign m0_oob[gc]      = (m0_y[gc]     >= n_q) || (m0_wx[gc]     >= nwpr_q);
            assign m0_oob[gc + 8]  = (m0_y[gc + 8] >= n_q) || (m0_wx[gc + 8] >= nwpr_q);
            wire m0_rdy_reg0 = r0_busy[gc] ? ({1'b0, r0_k[gc][4:2]} < {1'b0, r0_ld[gc]}) : (r0_ld[gc] != 3'd0);
            wire m0_rdy_reg1 = r1_busy[gc] ? ({1'b0, r1_k[gc][4:2]} < {1'b0, r1_ld[gc]}) : (r1_ld[gc] != 3'd0);
            assign m0_urg[gc]      = m0_elig[gc]     && !m0_rdy_reg0;
            assign m0_urg[gc + 8]  = m0_elig[gc + 8] && !m0_rdy_reg1;
            assign m0_seq[gc]      = s0;
            assign m0_seq[gc + 8]  = s1;
            assign m0_slot_odd[gc]     = r0_ld[gc][0];
            assign m0_slot_odd[gc + 8] = r1_ld[gc][0];
        end
    endgenerate

    // Independent parallel per-lane request generation (0 rq0->rq1 cascade!)
    reg        rq0_v, rq1_v;
    reg [5:0]  rq0_y, rq1_y;
    reg [3:0]  rq0_wx, rq1_wx;
    reg        rq0_f, rq1_f;
    reg        rq0_fl, rq1_fl;
    reg [3:0]  rq0_seq, rq1_seq;
    reg [15:0] rq0_m_l0, rq0_m_l1, rq1_m_l0, rq1_m_l1;
    reg [7:0]  rq0_ld_l0, rq0_ld_l1, rq1_ld_l0, rq1_ld_l1;
    reg        m0_f0, m0_f1;
    reg [2:0]  m0_p0, m0_p1;
    integer    mi0, mi1;

    // Lane 0 picker -> Port 0 (independent of Lane 1)
    always @* begin
        m0_f0 = 1'b0; m0_p0 = 3'd0;
        rq0_v = 1'b0; rq0_y = 6'd0; rq0_wx = 4'd0; rq0_f = 1'b0; rq0_fl = 1'b0; rq0_seq = 4'd0;
        rq0_m_l0 = 16'd0; rq0_m_l1 = 16'd0; rq0_ld_l0 = 8'd0; rq0_ld_l1 = 8'd0;

        if (f1_pk0[4]) begin
            rq0_v = 1'b1; rq0_y = f1_y0[5:0]; rq0_wx = f1_pk0[3:0];
            rq0_f = 1'b1; rq0_fl = 1'b0; rq0_seq = f1_seq0;
            rq0_m_l0 = 16'd1 << f1_pk0[3:0];
        end else if (f1_pk1[4] && f1_pk1_alt[4] && (f1_pk1_alt[3:0] != f1_pk1[3:0])) begin
            // Lane 0 idle in fold=1: steal spare port for Lane 1's alternate word
            rq0_v = 1'b1; rq0_y = f1_y1[5:0]; rq0_wx = f1_pk1_alt[3:0];
            rq0_f = 1'b1; rq0_fl = 1'b1; rq0_seq = f1_seq1;
            rq0_m_l1 = 16'd1 << f1_pk1_alt[3:0];
        end else begin
            for (mi0 = 7; mi0 >= 0; mi0 = mi0 - 1)
                if (m0_urg[mi0] && !m0_oob[mi0]) begin m0_f0 = 1'b1; m0_p0 = mi0[2:0]; end
            if (!m0_f0)
                for (mi0 = 7; mi0 >= 0; mi0 = mi0 - 1)
                    if (m0_elig[mi0] && !m0_oob[mi0]) begin m0_f0 = 1'b1; m0_p0 = mi0[2:0]; end
            if (m0_f0) begin
                rq0_v = 1'b1; rq0_y = m0_y[m0_p0][5:0]; rq0_wx = m0_wx[m0_p0][3:0];
                rq0_f = 1'b0; rq0_seq = m0_seq[m0_p0];
                for (mi0 = 0; mi0 < 8; mi0 = mi0 + 1) begin
                    if (m0_elig[mi0] && !m0_oob[mi0] &&
                        (m0_y[mi0][5:0] == rq0_y) && (m0_wx[mi0][3:0] == rq0_wx)) begin
                        rq0_m_l0[2*mi0 + m0_slot_odd[mi0]] = 1'b1;
                        rq0_ld_l0[mi0] = 1'b1;
                    end
                end
            end
        end
    end

    // Lane 1 picker -> Port 1 (independent of Lane 0)
    always @* begin
        m0_f1 = 1'b0; m0_p1 = 3'd0;
        rq1_v = 1'b0; rq1_y = 6'd0; rq1_wx = 4'd0; rq1_f = 1'b0; rq1_fl = 1'b0; rq1_seq = 4'd0;
        rq1_m_l0 = 16'd0; rq1_m_l1 = 16'd0; rq1_ld_l0 = 8'd0; rq1_ld_l1 = 8'd0;

        if (f1_pk1[4]) begin
            rq1_v = 1'b1; rq1_y = f1_y1[5:0]; rq1_wx = f1_pk1[3:0];
            rq1_f = 1'b1; rq1_fl = 1'b1; rq1_seq = f1_seq1;
            rq1_m_l1 = 16'd1 << f1_pk1[3:0];
        end else if (f1_pk0[4] && f1_pk0_alt[4] && (f1_pk0_alt[3:0] != f1_pk0[3:0])) begin
            // Lane 1 idle in fold=1: steal spare port for Lane 0's alternate word
            rq1_v = 1'b1; rq1_y = f1_y0[5:0]; rq1_wx = f1_pk0_alt[3:0];
            rq1_f = 1'b1; rq1_fl = 1'b0; rq1_seq = f1_seq0;
            rq1_m_l0 = 16'd1 << f1_pk0_alt[3:0];
        end else begin
            for (mi1 = 7; mi1 >= 0; mi1 = mi1 - 1)
                if (m0_urg[mi1 + 8] && !m0_oob[mi1 + 8]) begin m0_f1 = 1'b1; m0_p1 = mi1[2:0]; end
            if (!m0_f1)
                for (mi1 = 7; mi1 >= 0; mi1 = mi1 - 1)
                    if (m0_elig[mi1 + 8] && !m0_oob[mi1 + 8]) begin m0_f1 = 1'b1; m0_p1 = mi1[2:0]; end
            if (m0_f1) begin
                rq1_v = 1'b1; rq1_y = m0_y[m0_p1 + 8][5:0]; rq1_wx = m0_wx[m0_p1 + 8][3:0];
                rq1_f = 1'b0; rq1_seq = m0_seq[m0_p1 + 8];
                for (mi1 = 0; mi1 < 8; mi1 = mi1 + 1) begin
                    if (m0_elig[mi1 + 8] && !m0_oob[mi1 + 8] &&
                        (m0_y[mi1 + 8][5:0] == rq1_y) && (m0_wx[mi1 + 8][3:0] == rq1_wx)) begin
                        rq1_m_l1[2*mi1 + m0_slot_odd[mi1 + 8]] = 1'b1;
                        rq1_ld_l1[mi1] = 1'b1;
                    end
                end
            end
        end
    end

    wire rq0_can_load = ~rq0_r_v | img_rd0_gnt;
    wire rq1_can_load = ~rq1_r_v | img_rd1_gnt;

    assign img_rd0_req  = rq0_r_v;
    assign img_rd0_addr = {rq0_r_y[3:0], rq0_r_wx};
    assign img_rd1_req  = rq1_r_v;
    assign img_rd1_addr = {rq1_r_y[3:0], rq1_r_wx};

    // ---- Band read-completion tracking (+1 row for fold, +8 for normal) ----
    reg [3:0] rel_end_q  [0:3];
    reg       rel_fold_q [0:3];
    reg [1:0] rel_wr, rel_rd;
    reg [2:0] rel_cnt;
    reg       rel_early_done;
    reg       band_rd_done_r;
    reg [3:0] band_rd_cnt_r;

    wire [3:0] tgt_seq = rel_end_q[rel_rd];
    wire [3:0] wf_le_d = tgt_seq - wf_e1_seq;
    wire       wf_pend = wf_e1 && !wf_le_d[3];
    wire [3:0] wf_gt_d = wf_tiles_fetched - tgt_seq;
    wire [3:0] f1_0_gd = f1_seq0 - tgt_seq;
    wire [3:0] f1_1_gd = f1_seq1 - tgt_seq;
    wire [3:0] e1_0_ld = tgt_seq - e1_seq0;
    wire [3:0] e1_1_ld = tgt_seq - e1_seq1;
    wire [3:0] rq0_r_ld_d = tgt_seq - rq0_r_seq;
    wire [3:0] rq1_r_ld_d = tgt_seq - rq1_r_seq;

    wire [7:0] r0_past_t, r1_past_t;
    generate
        for (gc = 0; gc < 8; gc = gc + 1) begin : g_past
            wire [3:0] d0 = r0_seq[gc] - tgt_seq;
            wire [3:0] d1 = r1_seq[gc] - tgt_seq;
            assign r0_past_t[gc] = (d0 != 4'd0) && !d0[3];
            assign r1_past_t[gc] = (d1 != 4'd0) && !d1[3];
        end
    endgenerate

    wire band_rd_done_w = (rel_cnt != 3'd0) &&
                          (f1_0_gd != 4'd0) && !f1_0_gd[3] &&
                          (f1_1_gd != 4'd0) && !f1_1_gd[3] &&
                          (&r0_past_t) && (&r1_past_t) &&
                          (wf_gt_d != 4'd0) && !wf_gt_d[3] && ~wf_pend &&
                          !(e1_v0   && !e1_0_ld[3])    && !(e1_v1   && !e1_1_ld[3]) &&
                          !(rq0_r_v && !rq0_r_ld_d[3]) && !(rq1_r_v && !rq1_r_ld_d[3]);

    // Early row release for fold=1: row oy0 is never read again after kr=0 finishes
    wire f1_fin0 = arr_adv && f1_act0 && (f1_p0 == xlen_q + 5'd6);
    wire f1_fin1 = arr_adv && f1_act1 && (f1_p1 == xlen_q + 5'd6);
    wire f1_tlast0 = (f1_kr0 + 5'd2 >= k_q);
    wire f1_tlast1 = (f1_kr1 + 5'd2 >= k_q);

    wire early_rel_w = (rel_cnt != 3'd0) && rel_fold_q[rel_rd] && !rel_early_done &&
                       ((f1_fin0 && (f1_kr0 == 5'd0) && (f1_seq0 == tgt_seq)) ||
                        (f1_fin1 && (f1_kr1 == 5'd0) && (f1_seq1 == tgt_seq)));

    assign band_rd_done = band_rd_done_r;
    assign band_rd_cnt  = band_rd_cnt_r;

    // ---- Clock-gated shared tile metadata ring -----------------------------
    always @(posedge tq_meta_clk) begin
        if (tile_ack) begin
            tq_oy0[tiles_ack_cnt[1:0]]   <= tile_oy0;
            tq_ox0[tiles_ack_cnt[1:0]]   <= tile_ox0;
            tq_fold[tiles_ack_cnt[1:0]]  <= tile_fold;
            tq_lane0[tiles_ack_cnt[1:0]] <= next_lane0;
        end
    end

    // ---- Sequential state --------------------------------------------------
    integer pi, rj;
    wire next_is_fold  = has_queued ? tq_fold[tiles_started_mod] : tile_fold;
    wire mode_chg_busy = (next_is_fold != top_fold) && (|r0_busy || |r1_busy || f1_busy0 || f1_busy1);
    wire top_launch    = !mode_chg_busy &&
                         ((!top_busy && (has_queued || tile_ack)) ||
                          (top_busy && top_finishing && arr_adv && has_queued));

    always @(posedge clk) begin
        if (!srst_n || job_start) begin
            arr_en_r          <= 1'b0;
            arr_w_valid_r     <= 1'b0;
            tiles_ack_cnt     <= 4'd0;
            tiles_started_mod <= 2'd0;
            tq_unstarted      <= 2'd0;
            next_lane0        <= 1'b0;
            top_busy          <= 1'b0;
            top_fold          <= 1'b0;
            top_cyc           <= 9'd0;
            top_kr            <= 4'd0;
            top_kc            <= 5'd0;
            top_kc_eq0_r      <= 1'b1;
            top_kc_lt_k_r     <= 1'b1;
            top_kr_lt_k_r     <= 1'b1;
            top_lane0         <= 1'b0;
            tiles_in_flight   <= 3'd0;
            rel_wr            <= 2'd0;
            rel_rd            <= 2'd0;
            rel_cnt           <= 3'd0;
            rel_early_done    <= 1'b0;
            band_rd_done_r    <= 1'b0;
            band_rd_cnt_r     <= 4'd8;
            rq0_r_v           <= 1'b0; rq1_r_v <= 1'b0;
            rq0_r_f           <= 1'b0; rq1_r_f <= 1'b0;
            rq0_r_fl          <= 1'b0; rq1_r_fl <= 1'b0;
            rq0_r_m_l0        <= 16'd0; rq0_r_m_l1 <= 16'd0;
            rq1_r_m_l0        <= 16'd0; rq1_r_m_l1 <= 16'd0;
            rq0_r_ld_l0       <= 8'd0;  rq0_r_ld_l1 <= 8'd0;
            rq1_r_ld_l0       <= 8'd0;  rq1_r_ld_l1 <= 8'd0;
            e1_v0             <= 1'b0; e1_v1 <= 1'b0;
            e1_f0             <= 1'b0; e1_f1 <= 1'b0;
            e1_m0_l0          <= 16'd0; e1_m0_l1 <= 16'd0;
            e1_m1_l0          <= 16'd0; e1_m1_l1 <= 16'd0;
            e1_ld0_l0         <= 8'd0;  e1_ld0_l1 <= 8'd0;
            e1_ld1_l0         <= 8'd0;  e1_ld1_l1 <= 8'd0;
            lv0               <= 16'd0; lv1 <= 16'd0;
            f1_busy0          <= 1'b0;  f1_busy1 <= 1'b0;
            f1_pos0           <= 5'd0;  f1_pos1 <= 5'd0;
            f1_seq0           <= 4'd0;  f1_seq1 <= 4'd0;
            f1_kr0            <= 5'd0;  f1_kr1 <= 5'd1;
            r0_busy           <= 8'd0;  r1_busy <= 8'd0;
            for (pi = 1; pi < 8; pi = pi + 1) begin
                p_pipe_v[pi] <= 1'b0;
                p_pipe_l[pi] <= 1'b0;
                p_pipe_f[pi] <= 1'b0;
            end
            for (rj = 0; rj < 8; rj = rj + 1) begin
                r0_k[rj] <= 5'd0; r1_k[rj] <= 5'd0;
                r0_ld[rj] <= 3'd0; r1_ld[rj] <= 3'd0;
                r0_seq[rj] <= 4'd0; r1_seq[rj] <= 4'd0;
                r0_kr[rj] <= 5'd0; r1_kr[rj] <= 5'd1;
            end
        end else begin
            // ---- Tile ack & queue counters ----
            if (tile_ack) begin
                tiles_ack_cnt <= tiles_ack_cnt + 4'd1;
                next_lane0    <= next_lane0 ^ k_q[0];
            end
            if (top_launch)
                tiles_started_mod <= tiles_started_mod + 2'd1;
            tq_unstarted    <= tq_unstarted + {1'b0, tile_ack} - {1'b0, top_launch};
            tiles_in_flight <= tiles_in_flight + {2'd0, tile_ack} - {2'd0, drain_done};

            // ---- Band release queue (with early kr=0 release for fold=1) ----
            band_rd_done_r <= early_rel_w || (band_rd_done_w && !rel_early_done);
            if (early_rel_w) begin
                band_rd_cnt_r  <= 4'd1;
                rel_early_done <= 1'b1;
            end
            if (band_rd_done_w) begin
                if (!rel_early_done)
                    band_rd_cnt_r <= rel_fold_q[rel_rd] ? 4'd1 : 4'd8;
                rel_early_done <= 1'b0;
                rel_rd         <= rel_rd + 2'd1;
            end
            if (tile_ack && tile_last_in_band) begin
                rel_end_q[rel_wr]  <= tiles_ack_cnt;
                rel_fold_q[rel_wr] <= tile_fold;
                rel_wr             <= rel_wr + 2'd1;
            end
            rel_cnt <= rel_cnt + {2'b00, (tile_ack & tile_last_in_band)} - {2'b00, band_rd_done_w};

            // ---- Registered array output stage ----
            if (arr_pipe_en) begin
                arr_en_r      <= arr_adv;
                arr_w_valid_r <= w_need & arr_adv;
                if (arr_adv) begin
                    arr_w_in_r   <= wf_d0;
                    arr_w_clr_r  <= top_busy & (top_kr == 4'd0) & (top_kc == 5'd0);
                    arr_w_last_r <= top_busy & ({1'b0, top_kr} == k_q - 5'd1) & ({1'b0, top_kc} == k_q - 5'd1);
                    arr_w_lane_r <= top_lane0 ^ top_kr[0];
                    arr_p0_r     <= p0_mux_w;
                    arr_p1_r     <= p1_mux_w;
                end
            end

            // ---- Top tile sequencer ----
            if (!top_busy) begin
                if (has_queued && !mode_chg_busy) begin
                    top_busy  <= 1'b1;
                    top_fold  <= tq_fold[tiles_started_mod];
                    top_cyc   <= 9'd0; top_kr <= 4'd0; top_kc <= 5'd0;
                    top_kc_eq0_r <= 1'b1; top_kc_lt_k_r <= 1'b1; top_kr_lt_k_r <= 1'b1;
                    top_lane0 <= tq_lane0[tiles_started_mod];
                end else if (tile_ack && !mode_chg_busy) begin
                    top_busy  <= 1'b1;
                    top_fold  <= tile_fold;
                    top_cyc   <= 9'd0; top_kr <= 4'd0; top_kc <= 5'd0;
                    top_kc_eq0_r <= 1'b1; top_kc_lt_k_r <= 1'b1; top_kr_lt_k_r <= 1'b1;
                    top_lane0 <= next_lane0;
                end
            end else if (arr_adv) begin
                if (top_finishing) begin
                    if (has_queued && !mode_chg_busy) begin
                        top_busy  <= 1'b1;
                        top_fold  <= tq_fold[tiles_started_mod];
                        top_cyc   <= 9'd0; top_kr <= 4'd0; top_kc <= 5'd0;
                        top_kc_eq0_r <= 1'b1; top_kc_lt_k_r <= 1'b1; top_kr_lt_k_r <= 1'b1;
                        top_lane0 <= tq_lane0[tiles_started_mod];
                    end else begin
                        top_busy <= 1'b0;
                        top_cyc  <= 9'd0;
                    end
                end else begin
                    top_cyc <= top_cyc + 9'd1;
                    if (top_kc == cur_lphase - 5'd1) begin
                        top_kc        <= 5'd0;
                        top_kc_eq0_r  <= 1'b1;
                        top_kc_lt_k_r <= 1'b1;
                        top_kr        <= top_kr + 4'd1;
                        top_kr_lt_k_r <= (({1'b0, top_kr} + 5'd1) < k_q);
                    end else begin
                        top_kc        <= top_kc + 5'd1;
                        top_kc_eq0_r  <= 1'b0;
                        top_kc_lt_k_r <= ((top_kc + 5'd1) < k_q);
                    end
                end
            end

            if (arr_adv) begin
                p_pipe_v[1] <= top_phase_v;
                p_pipe_l[1] <= top_phase_l;
                p_pipe_f[1] <= top_fold;
                for (pi = 2; pi < 8; pi = pi + 1) begin
                    p_pipe_v[pi] <= p_pipe_v[pi-1];
                    p_pipe_l[pi] <= p_pipe_l[pi-1];
                    p_pipe_f[pi] <= p_pipe_f[pi-1];
                end
            end

            // ---- Registered SRAM request stage -> E1 response tracking ----
            if (rq0_can_load) begin
                rq0_r_v     <= rq0_v;
                rq0_r_y     <= rq0_y;
                rq0_r_wx    <= rq0_wx;
                rq0_r_f     <= rq0_f;
                rq0_r_fl    <= rq0_fl;
                rq0_r_seq   <= rq0_seq;
                rq0_r_m_l0  <= rq0_m_l0;
                rq0_r_m_l1  <= rq0_m_l1;
                rq0_r_ld_l0 <= rq0_ld_l0;
                rq0_r_ld_l1 <= rq0_ld_l1;
            end
            if (rq1_can_load) begin
                rq1_r_v     <= rq1_v;
                rq1_r_y     <= rq1_y;
                rq1_r_wx    <= rq1_wx;
                rq1_r_f     <= rq1_f;
                rq1_r_fl    <= rq1_fl;
                rq1_r_seq   <= rq1_seq;
                rq1_r_m_l0  <= rq1_m_l0;
                rq1_r_m_l1  <= rq1_m_l1;
                rq1_r_ld_l0 <= rq1_ld_l0;
                rq1_r_ld_l1 <= rq1_ld_l1;
            end

            e1_v0     <= rq0_r_v & img_rd0_gnt;
            e1_wx0    <= rq0_r_wx;
            e1_f0     <= rq0_r_f;
            e1_fl0    <= rq0_r_fl;
            e1_seq0   <= rq0_r_seq;
            e1_m0_l0  <= rq0_r_m_l0;
            e1_m0_l1  <= rq0_r_m_l1;
            e1_ld0_l0 <= rq0_r_ld_l0;
            e1_ld0_l1 <= rq0_r_ld_l1;

            e1_v1     <= rq1_r_v & img_rd1_gnt;
            e1_wx1    <= rq1_r_wx;
            e1_f1     <= rq1_r_f;
            e1_fl1    <= rq1_r_fl;
            e1_seq1   <= rq1_r_seq;
            e1_m1_l0  <= rq1_r_m_l0;
            e1_m1_l1  <= rq1_r_m_l1;
            e1_ld1_l0 <= rq1_r_ld_l0;
            e1_ld1_l1 <= rq1_r_ld_l1;

            // ---- Fold=1 lv[] updates & tap progression ----
            lv0 <= lv0 | ((e1_v0 && e1_f0 && !e1_fl0) ? e1_m0_l0 : 16'd0)
                       | ((e1_v1 && e1_f1 && !e1_fl1) ? e1_m1_l0 : 16'd0);
            lv1 <= lv1 | ((e1_v0 && e1_f0 &&  e1_fl0) ? e1_m0_l1 : 16'd0)
                       | ((e1_v1 && e1_f1 &&  e1_fl1) ? e1_m1_l1 : 16'd0);

            // Skip fold=1 OOB kernel taps immediately (kr >= K or y >= N)
            if (f1_on0 && f1_y0_oob && !f1_busy0 && !f1_start0)
                lv0 <= nwpr_mask;
            if (f1_on1 && f1_y1_oob && !f1_busy1 && !f1_start1)
                lv1 <= nwpr_mask;

            if (f1_fin0) begin
                f1_busy0 <= 1'b0;
                lv0      <= 16'd0;
                if (f1_tlast0) begin
                    f1_seq0 <= f1_seq0 + 4'd1;
                    f1_kr0  <= {4'd0, tq_lane0[f1_seq0[1:0]] ^ k_q[0]};
                    for (rj = 0; rj < 8; rj = rj + 1) begin
                        r0_seq[rj] <= f1_seq0 + 4'd1;
                        r0_kr[rj]  <= {4'd0, tq_lane0[f1_seq0[1:0]] ^ k_q[0]};
                        r0_ld[rj]  <= 3'd0;
                    end
                end else begin
                    f1_kr0 <= f1_kr0 + 5'd2;
                end
            end else if (arr_adv && f1_act0) begin
                f1_busy0 <= 1'b1;
                f1_pos0  <= f1_p0 + 5'd1;
            end

            if (f1_fin1) begin
                f1_busy1 <= 1'b0;
                lv1      <= 16'd0;
                if (f1_tlast1) begin
                    f1_seq1 <= f1_seq1 + 4'd1;
                    f1_kr1  <= {4'd0, 1'b1 ^ tq_lane0[f1_seq1[1:0]] ^ k_q[0]};
                    for (rj = 0; rj < 8; rj = rj + 1) begin
                        r1_seq[rj] <= f1_seq1 + 4'd1;
                        r1_kr[rj]  <= {4'd0, 1'b1 ^ tq_lane0[f1_seq1[1:0]] ^ k_q[0]};
                        r1_ld[rj]  <= 3'd0;
                    end
                end else begin
                    f1_kr1 <= f1_kr1 + 5'd2;
                end
            end else if (arr_adv && f1_act1) begin
                f1_busy1 <= 1'b1;
                f1_pos1  <= f1_p1 + 5'd1;
            end

            // Sync f1_seq/f1_kr when all 8 rows finish a fold=0 tile
            if (!f1_mode0 && (&r0_at_f1) == 1'b0 && !f1_busy0 && !f1_start0 &&
                f1_have0 && !tq_fold[f1_seq0[1:0]]) begin
                // Check if every row has moved past f1_seq0
                if ((r0_seq[0] != f1_seq0) && (r0_seq[1] != f1_seq0) &&
                    (r0_seq[2] != f1_seq0) && (r0_seq[3] != f1_seq0) &&
                    (r0_seq[4] != f1_seq0) && (r0_seq[5] != f1_seq0) &&
                    (r0_seq[6] != f1_seq0) && (r0_seq[7] != f1_seq0)) begin
                    f1_seq0 <= f1_seq0 + 4'd1;
                    f1_kr0  <= {4'd0, tq_lane0[f1_seq0[1:0]] ^ k_q[0]};
                end
            end
            if (!f1_mode1 && (&r1_at_f1) == 1'b0 && !f1_busy1 && !f1_start1 &&
                f1_have1 && !tq_fold[f1_seq1[1:0]]) begin
                if ((r1_seq[0] != f1_seq1) && (r1_seq[1] != f1_seq1) &&
                    (r1_seq[2] != f1_seq1) && (r1_seq[3] != f1_seq1) &&
                    (r1_seq[4] != f1_seq1) && (r1_seq[5] != f1_seq1) &&
                    (r1_seq[6] != f1_seq1) && (r1_seq[7] != f1_seq1)) begin
                    f1_seq1 <= f1_seq1 + 4'd1;
                    f1_kr1  <= {4'd0, 1'b1 ^ tq_lane0[f1_seq1[1:0]] ^ k_q[0]};
                end
            end

            // ---- Fold=0 per-row load & consumer updates ----
            for (rj = 0; rj < 8; rj = rj + 1) begin
                // Increment r_ld on OOB fill OR SRAM return (mutually exclusive: oob doesn't issue rq)
                if (m0_elig[rj] && m0_oob[rj])
                    r0_ld[rj] <= r0_ld[rj] + 3'd1;
                else if ((e1_v0 && e1_ld0_l0[rj]) || (e1_v1 && e1_ld1_l0[rj]))
                    r0_ld[rj] <= r0_ld[rj] + 3'd1;

                if (m0_elig[rj + 8] && m0_oob[rj + 8])
                    r1_ld[rj] <= r1_ld[rj] + 3'd1;
                else if ((e1_v0 && e1_ld0_l1[rj]) || (e1_v1 && e1_ld1_l1[rj]))
                    r1_ld[rj] <= r1_ld[rj] + 3'd1;

                // Consumer advance (mode 0 only)
                if (arr_adv && ( (ph_v_bus[rj] & ~ph_l_bus[rj] & ~ph_f_bus[rj]) | r0_busy[rj] )) begin
                    if (( (ph_v_bus[rj] & ~ph_l_bus[rj] & ~ph_f_bus[rj]) ? 5'd0 : r0_k[rj] ) == xlen_q - 5'd1) begin
                        r0_busy[rj] <= 1'b0;
                        r0_ld[rj]   <= 3'd0;
                        if (r0_kr[rj] + 5'd2 < k_q) begin
                            r0_kr[rj] <= r0_kr[rj] + 5'd2;
                        end else begin
                            r0_seq[rj] <= r0_seq[rj] + 4'd1;
                            r0_kr[rj]  <= {4'd0, tq_lane0[r0_seq[rj][1:0]] ^ k_q[0]};
                        end
                    end else begin
                        r0_busy[rj] <= 1'b1;
                        r0_k[rj]    <= ( (ph_v_bus[rj] & ~ph_l_bus[rj] & ~ph_f_bus[rj]) ? 5'd0 : r0_k[rj] ) + 5'd1;
                    end
                end

                if (arr_adv && ( (ph_v_bus[rj] &  ph_l_bus[rj] & ~ph_f_bus[rj]) | r1_busy[rj] )) begin
                    if (( (ph_v_bus[rj] &  ph_l_bus[rj] & ~ph_f_bus[rj]) ? 5'd0 : r1_k[rj] ) == xlen_q - 5'd1) begin
                        r1_busy[rj] <= 1'b0;
                        r1_ld[rj]   <= 3'd0;
                        if (r1_kr[rj] + 5'd2 < k_q) begin
                            r1_kr[rj] <= r1_kr[rj] + 5'd2;
                        end else begin
                            r1_seq[rj] <= r1_seq[rj] + 4'd1;
                            r1_kr[rj]  <= {4'd0, 1'b1 ^ tq_lane0[r1_seq[rj][1:0]] ^ k_q[0]};
                        end
                    end else begin
                        r1_busy[rj] <= 1'b1;
                        r1_k[rj]    <= ( (ph_v_bus[rj] &  ph_l_bus[rj] & ~ph_f_bus[rj]) ? 5'd0 : r1_k[rj] ) + 5'd1;
                    end
                end
            end
        end
    end

    assign arr_w_in    = arr_w_in_r;
    assign arr_w_valid = arr_w_valid_r;
    assign arr_w_clr   = arr_w_clr_r;
    assign arr_w_last  = arr_w_last_r;
    assign arr_w_lane  = arr_w_lane_r;
    assign arr_p0_in   = arr_p0_r;
    assign arr_p1_in   = arr_p1_r;
    assign busy        = active_compute | arr_en_r;

endmodule
