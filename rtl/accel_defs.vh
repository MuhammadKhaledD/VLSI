// ============================================================================
// accel_defs.vh  --  shared widths and job-descriptor layout (Verilog-2005)
// CMPG307 convolution accelerator.  Include with:  `include "accel_defs.vh"
// rtl/files.f lists this header first, so the kit command compiles without -I.
// Each RTL file also includes it under `ifndef, for single-file compiles and for
// the synthesis flow, which looks next to the including file.
// ============================================================================
`ifndef ACCEL_DEFS_VH
`define ACCEL_DEFS_VH

// ---- data widths -----------------------------------------------------------
`define PIX_W     8          // pixel width
`define WGT_W     8          // weight width
`define ACC_W     24         // accumulator: 256 * 255 * 255 = 16,646,400 < 2^24
`define WORD_W    32         // SRAM / stream word width
`define PPW       4          // pixels (or weights) per word
`define LANES     4          // rescale lanes (= pixels per output word)

// ---- job descriptor field widths ------------------------------------------
`define N_W       7          // N = image size, 16..64  (64 needs 7 bits)
`define K_W       5          // K = kernel size, 2..16
`define O_W       6          // O = N - K + 1, 1..63
`define M_W       8          // M = cfg_scale, 1..255
`define S_W       5          // s = cfg_shift, 0..31

// ---- packed job descriptor {N, K, O, M, s} = 31 bits -----------------------
`define JOB_W     31
`define JOB_N_HI  30
`define JOB_N_LO  24
`define JOB_K_HI  23
`define JOB_K_LO  19
`define JOB_O_HI  18
`define JOB_O_LO  13
`define JOB_M_HI  12
`define JOB_M_LO  5
`define JOB_S_HI  4
`define JOB_S_LO  0

// ---- rescale arithmetic widths ----------------------------------------------
`define PROD_W    32         // acc * M  <= 24'hFFFFFF * 255 < 2^32
`define SUM_W     33         // acc * M + 2^(s-1)  < 2^33

// ---- legal ranges (for testbenches / assertions) ---------------------------
`define N_MIN     16
`define N_MAX     64
`define K_MIN     2
`define K_MAX     16

// ---- reset style -------------------------------------------------------------
// The spec says rst_n is asynchronous, active low.  All control registers use
//   always @(`ACCEL_RST_SENS) if (!rst_n) ... else ...
// To get a purely synchronous reset instead, change the macro to: posedge clk
`define ACCEL_RST_SENS posedge clk or negedge rst_n

`endif
