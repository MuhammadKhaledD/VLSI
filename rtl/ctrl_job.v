// ============================================================================
// ctrl_job.v  --  central job FSM, S1 baseline (Verilog-2005)
//
// One job: wait until kernel and image are stored, then for every band
// (8 output rows) and every tile of the band run the array, collect the tile in
// out_buf, and after the last tile of the band stream the band out.  When the
// last band was streamed, wait for out_pack to finish and pulse done.
//
//   IDLE   : ready = 1.  accept (start & ready) -> WLOAD
//   WLOAD  : wait kern_mem and img_mem loaded            -> TSTART (tile 0,0)
//   TSTART : 1-cycle tile_start pulse (feeder, out_buf)  -> TWAIT
//   TWAIT  : wait wr_done (16 drain beats are in out_buf)
//              more tiles in the band -> TSTART (tx+1), else -> BSTART
//   BSTART : 1-cycle band_start pulse (out_buf reader)   -> BWAIT
//   BWAIT  : wait band_done; last band -> WPACK else next band -> TSTART
//   WPACK  : wait pack_done (last output word accepted): done pulse -> IDLE
// ready is 1 only in IDLE (base design: no overlap) and 0 during reset.
// done is the pack_done pulse, so it is one cycle, after the last output word.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`include "accel_defs.vh"
`endif

module ctrl_job (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 accept,        // start & ready
    input  wire [`O_W-1:0]      job_o,         // O of the accepted job (stable after accept)
    input  wire                 mem_loaded,    // kern_mem.loaded & img_mem.loaded
    input  wire                 wr_done,       // out_buf: one tile written
    input  wire                 band_done,     // out_buf: one band streamed
    input  wire                 pack_done,     // out_pack: last word accepted
    output wire                 ready,
    output wire                 done,
    output wire                 tile_start,
    output wire [5:0]           tile_oy0,
    output wire [5:0]           tile_ox0,
    output wire                 band_start,
    output wire [3:0]           band_rows
);

    localparam [2:0] S_IDLE   = 3'd0;
    localparam [2:0] S_WLOAD  = 3'd1;
    localparam [2:0] S_TSTART = 3'd2;
    localparam [2:0] S_TWAIT  = 3'd3;
    localparam [2:0] S_BSTART = 3'd4;
    localparam [2:0] S_BWAIT  = 3'd5;
    localparam [2:0] S_WPACK  = 3'd6;

    reg [2:0] st;
    reg [3:0] ty, tx;                           // band and tile index (0..7)
    reg [3:0] rows_q;                           // rows of the current band

    wire [3:0] nt   = job_o[5:3] + {3'b000, (job_o[2:0] != 3'b000)};   // ceil(O/8), 1..8
    wire [7:0] o_rem = {2'b00, job_o} - {1'b0, ty, 3'b000};            // rows left from this band
    wire [3:0] rows_w = (o_rem >= 8'd8) ? 4'd8 : o_rem[3:0];

    assign ready      = (st == S_IDLE) & rst_n;
    assign done       = (st == S_WPACK) & pack_done;
    assign tile_start = (st == S_TSTART);
    assign band_start = (st == S_BSTART);
    assign tile_oy0   = {ty[2:0], 3'b000};
    assign tile_ox0   = {tx[2:0], 3'b000};
    assign band_rows  = rows_q;

    always @(`ACCEL_RST_SENS) begin
        if (!rst_n) begin
            st <= S_IDLE;
            ty <= 4'd0;
            tx <= 4'd0;
        end else begin
            case (st)
                S_IDLE: begin
                    if (accept) begin
                        st <= S_WLOAD;
                        ty <= 4'd0;
                        tx <= 4'd0;
                    end
                end
                S_WLOAD: begin
                    if (mem_loaded) st <= S_TSTART;
                end
                S_TSTART: begin
                    st <= S_TWAIT;
                end
                S_TWAIT: begin
                    if (wr_done) begin
                        if (tx == nt - 4'd1) st <= S_BSTART;
                        else begin
                            tx <= tx + 4'd1;
                            st <= S_TSTART;
                        end
                    end
                end
                S_BSTART: begin
                    st <= S_BWAIT;
                end
                S_BWAIT: begin
                    if (band_done) begin
                        if (ty == nt - 4'd1) st <= S_WPACK;
                        else begin
                            ty <= ty + 4'd1;
                            tx <= 4'd0;
                            st <= S_TSTART;
                        end
                    end
                end
                S_WPACK: begin
                    if (pack_done) st <= S_IDLE;
                end
                default: st <= S_IDLE;
            endcase
        end
    end

    // rows of the band to stream: latched while the last tile of the band is written
    always @(posedge clk) begin
        if (st == S_TWAIT) rows_q <= rows_w;
    end

endmodule
