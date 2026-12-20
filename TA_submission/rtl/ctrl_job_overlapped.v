// ============================================================================
// ctrl_job_overlapped.v  --  central job FSM, S5 + S6, overlapped jobs (Verilog-2005)
//
// Overlapped-jobs version (bonus), selected by rtl/files_overlapped.f; the base design uses
// rtl/ctrl_job.v (rtl/files.f).  Same module name and ports: exactly one of the two is compiled.
//
// S5 (compute during image load): each band ty starts as soon as the kernel
//   is loaded and img_mem reports enough complete rows for all 8 columns of
//   the band: rows_avail >= min(N, oy0 + K + 7).  If in_valid gaps cause
//   compute to catch up with loading, the FSM waits in WLOAD before the next
//   band until its rows arrive.
//
// Tile overlap: a tile's sums leave the array in a 16-beat drain that runs
//   while the next tile computes (sys_array.v), so the next tile of the band
//   starts as soon as the feeder reports the last tap (drain_start).  Before a
//   band is handed to the out_buf reader, every drain of the band must have
//   been written (drains started minus wr_done pulses = 0).
//
// Packed last band: a band of rows <= 4 output rows (O mod 8) runs 2^pk x-segments
//   of 8 output columns in one tile (pk = 1, 2, 3 for <= 4, 2, 1 rows): tile_ox0
//   steps by 8 << pk and the band has ceil(O / (8 << pk)) tiles (ntb).  The feeder
//   and out_buf map column c to row c mod rows of segment c / rows.
//
// S6 (overlap band output): out_buf holds two band halves in ping-pong.  When
//   a band's last tile is written, if the previous band is still streaming out
//   (out_busy) we wait in BWAIT; otherwise we pulse band_start in BSTART and
//   immediately advance to the next band's tiles while the current band
//   streams out.
//
// Overlapped jobs (bonus): after the last band's BSTART the compute side is
//   finished with the job, so the FSM returns to IDLE at once and raises ready
//   while that band still streams out.  The next job loads its kernel and image
//   and computes its first band into the other out_buf half meanwhile (BWAIT
//   keeps the band order).  done no longer comes from this FSM: it is
//   out_pack's pack_done, one pulse per job, in job order.
//
//   IDLE   : ready = 1.  accept (start & ready) -> WLOAD
//   WLOAD  : wait band_ready (kern_loaded & rows_avail >= req) -> TSTART
//   TSTART : 1-cycle tile_start pulse (feeder)                 -> TWAIT
//   TWAIT  : wait drain_start (the tile's last tap is done)
//              more tiles in band -> TSTART (tx+1)
//              else                                            -> TLAST
//   TLAST  : wait until the band's drains are all in out_buf (no drain pending)
//              out_busy & !band_done -> BWAIT, else            -> BSTART
//   BWAIT  : wait band_done (previous band finished streaming) -> BSTART
//   BSTART : 1-cycle band_start pulse (out_buf reader)
//              last band -> IDLE, else (next_band_ready ? TSTART : WLOAD)
// ready is 1 in IDLE (also while the previous job's last band streams out)
// and 0 during reset; the top level also holds it low while out_pack has a
// queued job start (at most one job waits for the output side).
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module ctrl_job (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 accept,        // start & ready
    input  wire [`N_W-1:0]      job_n,         // N of the accepted job
    input  wire [`K_W-1:0]      job_k,         // K of the accepted job
    input  wire [`O_W-1:0]      job_o,         // O of the accepted job (stable after accept)
    input  wire                 kern_loaded,   // kern_mem.loaded
    input  wire [`N_W-1:0]      rows_avail,    // img_mem.rows_avail
    input  wire                 drain_start,   // feeder: a tile's last tap is done, its drain starts
    input  wire                 wr_done,       // out_buf: one tile written
    input  wire                 band_done,     // out_buf: one band streamed
    input  wire                 pack_done,     // out_pack: last word accepted
    output wire                 ready,
    output wire                 done,
    output wire                 tile_start,
    output wire [5:0]           tile_oy0,
    output wire [5:0]           tile_ox0,
    output wire [1:0]           tile_pk,       // packed band: 2^pk segments per tile
    output wire                 band_start,
    output wire [3:0]           band_rows
);

    localparam [2:0] S_IDLE   = 3'd0;
    localparam [2:0] S_WLOAD  = 3'd1;
    localparam [2:0] S_TSTART = 3'd2;
    localparam [2:0] S_TWAIT  = 3'd3;
    localparam [2:0] S_BSTART = 3'd4;
    localparam [2:0] S_BWAIT  = 3'd5;
    localparam [2:0] S_TLAST  = 3'd6;

    reg [2:0] st;
    reg [3:0] ty, tx;                           // band and tile index (0..7)
    reg [3:0] rows_q;                           // rows of the current band
    reg       out_busy;                         // out_buf is streaming a band (any job)
    reg [1:0] dpend;                            // drains started, not yet written to out_buf

    wire [3:0] nt     = job_o[5:3] + {3'b000, (job_o[2:0] != 3'b000)}; // ceil(O/8), 1..8
    wire [7:0] o_rem  = {2'b00, job_o} - {1'b0, ty, 3'b000};          // rows left from this band
    wire [3:0] rows_w = (o_rem >= 8'd8) ? 4'd8 : o_rem[3:0];

    // Packed band: a band of 1, 2 or 3..4 output rows (the last band when O mod 8 is
    // 1..4) runs 2^pk segments of 8 output columns per tile, one array column per
    // (row, segment) pair (tile_feeder.v, out_buf.v).  The band then needs
    // ceil(O / 2^(3+pk)) tiles instead of ceil(O/8); tile x origins step by 8 * 2^pk.
    wire [1:0] pk_w = (rows_w == 4'd1) ? 2'd3 :
                      (rows_w == 4'd2) ? 2'd2 :
                      (rows_w <= 4'd4) ? 2'd1 : 2'd0;
    wire [3:0] ntb  = (pk_w == 2'd0) ? nt :
                      (pk_w == 2'd1) ? {2'b00, job_o[5:4]} + {3'b000, (job_o[3:0] != 4'd0)} :
                      (pk_w == 2'd2) ? {3'b000, job_o[5]}  + {3'b000, (job_o[4:0] != 5'd0)} :
                                       4'd1;

    // S5 per-band image row readiness: column 7 reads up to oy0 + K + 6, so
    // rows_avail >= min(N, oy0 + K + 7) guarantees all rows for the band exist.
    wire [5:0] cur_oy0        = {ty[2:0], 3'b000};
    wire [6:0] band_need_raw  = {1'b0, cur_oy0} + {2'b00, job_k} + 7'd7;
    wire [6:0] band_req_rows  = (band_need_raw < job_n) ? band_need_raw : job_n;
    wire       band_ready     = kern_loaded & (rows_avail >= band_req_rows);

    wire [5:0] next_oy0       = {ty[2:0] + 3'd1, 3'b000};
    wire [6:0] next_need_raw  = {1'b0, next_oy0} + {2'b00, job_k} + 7'd7;
    wire [6:0] next_req_rows  = (next_need_raw < job_n) ? next_need_raw : job_n;
    wire       next_band_ready = kern_loaded & (rows_avail >= next_req_rows);

    // ready is a flip-flop: it is 1 exactly when the next state is IDLE, so the
    // input rst_n has no combinational path to the output.  It resets to 0 and
    // rises one cycle after reset release; it falls on the edge that accepts a job.
    (* keep *) reg ready_r;     // keep: this register is the isolation between rst_n and the ready port
    wire last_band = (ty == nt - 4'd1);
    wire next_idle = ((st == S_IDLE) & ~accept) | ((st == S_BSTART) & last_band);
    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) ready_r <= 1'b0;
        else        ready_r <= next_idle;
    end
    assign ready      = ready_r;
    assign done       = pack_done;                // out_pack: last word of the oldest job
    assign tile_start = (st == S_TSTART);
    assign band_start = (st == S_BSTART);
    assign tile_oy0   = cur_oy0;
    assign tile_ox0   = {tx[2:0], 3'b000} << pk_w;
    assign tile_pk    = pk_w;
    assign band_rows  = rows_q;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            st          <= S_IDLE;
            ty          <= 4'd0;
            tx          <= 4'd0;
            out_busy    <= 1'b0;
            dpend       <= 2'd0;
        end else begin
            // drains in flight: at most one (a tile is longer than a drain), counted
            // anyway so that the band hand-over never depends on that timing
            dpend <= dpend + {1'b0, drain_start} - {1'b0, wr_done};

            // track out_buf reader occupancy (kept across jobs)
            if (st == S_BSTART)
                out_busy <= 1'b1;
            else if (band_done)
                out_busy <= 1'b0;

            case (st)
                S_IDLE: begin
                    if (accept) begin
                        st          <= S_WLOAD;
                        ty          <= 4'd0;
                        tx          <= 4'd0;
                    end
                end
                S_WLOAD: begin
                    if (band_ready) st <= S_TSTART;
                end
                S_TSTART: begin
                    st <= S_TWAIT;
                end
                S_TWAIT: begin
                    if (drain_start) begin
                        if (tx == ntb - 4'd1) begin
                            st <= S_TLAST;
                        end else begin
                            tx <= tx + 4'd1;
                            st <= S_TSTART;
                        end
                    end
                end
                S_TLAST: begin
                    if ((dpend == 2'd0) || ((dpend == 2'd1) && wr_done)) begin
                        if (out_busy && !band_done) st <= S_BWAIT;
                        else                        st <= S_BSTART;
                    end
                end
                S_BWAIT: begin
                    if (band_done || !out_busy) st <= S_BSTART;
                end
                S_BSTART: begin
                    if (last_band) begin
                        st <= S_IDLE;
                    end else begin
                        ty <= ty + 4'd1;
                        tx <= 4'd0;
                        st <= next_band_ready ? S_TSTART : S_WLOAD;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end

    // rows of the band to stream (ty is constant until BSTART)
    always @(posedge clk) begin
        if (st == S_TWAIT) rows_q <= rows_w;
    end

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && wr_done && dpend == 2'd0 && !drain_start)
            $display("ERROR t=%0t: ctrl_job: wr_done without a pending drain", $time);
        if (rst_n && drain_start && !wr_done && dpend == 2'd2)
            $display("ERROR t=%0t: ctrl_job: more than two drains pending", $time);
    end
`endif

endmodule
