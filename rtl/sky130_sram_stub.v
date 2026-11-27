// ============================================================================
// sky130_sram_stub.v  --  SIMULATION-ONLY behavioural models of two PDK macros
//   sky130_sram_1kbyte_1rw1r_32x256_8   (256 x 32,  8-bit address)
//   sky130_sram_2kbyte_1rw1r_32x512_8   (512 x 32,  9-bit address)
//
// Written to mimic the OpenRAM-generated PDK models (check the port list and
// timing against $PDK_ROOT/sky130A/libs.ref/sky130_sram_macros/verilog/ before
// relying on it):
//   * port 0 is read/write, port 1 is read only; csb* and web0 are active low
//   * wmask0[k] enables byte k of the word (byte 0 = bits 7:0)
//   * inputs are sampled at the rising edge; a write is committed and a read is
//     performed at the following FALLING edge; dout appears DELAY ns later, so
//     the data of a read requested at edge E0 can be captured at edge E1
//     (needs clock period > 2*DELAY)
//   * memory is not initialised: unwritten bytes read as X
//
// Do NOT list this file in rtl/files.f: the grader adds the real PDK models, and
// a second definition of the same module name would be a duplicate.  It is
// compiled only by the testbenches (sim/run_all.sh).  `ifndef SYNTHESIS keeps it
// away from Yosys; LibreLane then maps the instances to the hard macros.
// ============================================================================
`ifndef SYNTHESIS

module sky130_sram_1kbyte_1rw1r_32x256_8 (
    input  wire        clk0,
    input  wire        csb0,
    input  wire        web0,
    input  wire [3:0]  wmask0,
    input  wire [7:0]  addr0,
    input  wire [31:0] din0,
    output reg  [31:0] dout0,
    input  wire        clk1,
    input  wire        csb1,
    input  wire [7:0]  addr1,
    output reg  [31:0] dout1
);
    parameter DELAY = 3;

    reg [31:0] mem [0:255];
    reg        csb0_r, web0_r, csb1_r;
    reg [3:0]  wmask0_r;
    reg [7:0]  addr0_r, addr1_r;
    reg [31:0] din0_r;

    always @(posedge clk0) begin
        csb0_r   <= csb0;
        web0_r   <= web0;
        wmask0_r <= wmask0;
        addr0_r  <= addr0;
        din0_r   <= din0;
    end
    always @(posedge clk1) begin
        csb1_r   <= csb1;
        addr1_r  <= addr1;
    end

    always @(negedge clk0) begin
        if (!csb0_r && !web0_r) begin
            if (wmask0_r[0]) mem[addr0_r][7:0]   = din0_r[7:0];
            if (wmask0_r[1]) mem[addr0_r][15:8]  = din0_r[15:8];
            if (wmask0_r[2]) mem[addr0_r][23:16] = din0_r[23:16];
            if (wmask0_r[3]) mem[addr0_r][31:24] = din0_r[31:24];
        end
        if (!csb0_r && web0_r)
            dout0 <= #(DELAY) mem[addr0_r];
    end
    always @(negedge clk1) begin
        if (!csb1_r)
            dout1 <= #(DELAY) mem[addr1_r];
    end
endmodule

module sky130_sram_2kbyte_1rw1r_32x512_8 (
    input  wire        clk0,
    input  wire        csb0,
    input  wire        web0,
    input  wire [3:0]  wmask0,
    input  wire [8:0]  addr0,
    input  wire [31:0] din0,
    output reg  [31:0] dout0,
    input  wire        clk1,
    input  wire        csb1,
    input  wire [8:0]  addr1,
    output reg  [31:0] dout1
);
    parameter DELAY = 3;

    reg [31:0] mem [0:511];
    reg        csb0_r, web0_r, csb1_r;
    reg [3:0]  wmask0_r;
    reg [8:0]  addr0_r, addr1_r;
    reg [31:0] din0_r;

    always @(posedge clk0) begin
        csb0_r   <= csb0;
        web0_r   <= web0;
        wmask0_r <= wmask0;
        addr0_r  <= addr0;
        din0_r   <= din0;
    end
    always @(posedge clk1) begin
        csb1_r   <= csb1;
        addr1_r  <= addr1;
    end

    always @(negedge clk0) begin
        if (!csb0_r && !web0_r) begin
            if (wmask0_r[0]) mem[addr0_r][7:0]   = din0_r[7:0];
            if (wmask0_r[1]) mem[addr0_r][15:8]  = din0_r[15:8];
            if (wmask0_r[2]) mem[addr0_r][23:16] = din0_r[23:16];
            if (wmask0_r[3]) mem[addr0_r][31:24] = din0_r[31:24];
        end
        if (!csb0_r && web0_r)
            dout0 <= #(DELAY) mem[addr0_r];
    end
    always @(negedge clk1) begin
        if (!csb1_r)
            dout1 <= #(DELAY) mem[addr1_r];
    end
endmodule

`endif
