import numpy as np


def gold_conv2d(image: np.ndarray, kernel: np.ndarray, M: int, s: int) -> np.ndarray:
    """Reference golden model matching the project specification."""
    N, K = image.shape[0], kernel.shape[0]
    O = N - K + 1
    out = np.zeros((O, O), dtype=np.uint8)
    for r in range(O):
        for c in range(O):
            acc = int(np.sum(image[r:r+K, c:c+K].astype(np.int64) * kernel.astype(np.int64)))
            scaled = (acc * M) if s == 0 else ((acc * M + (1 << (s - 1))) >> s)
            out[r, c] = min(scaled, 255)
    return out


def hw_rescale(acc: int, M: int, s: int) -> int:
    """Hardware output rescaling: min(round(acc * M / 2^s), 255), round-half-up."""
    if s == 0:
        scaled = acc * M
    else:
        scaled = (acc * M + (1 << (s - 1))) >> s
    return min(scaled, 255)


class SystolicArray8x8_OS_Legal:
    """
    100% Rule-Compliant Output-Stationary 8x8 Systolic Array:
    - Every PE owns 1 output pixel accumulator (24-bit) for the entire K^2 window.
    - Weights flow West -> East (1 register hop per cycle).
    - Pixels flow North -> South (1 register hop per cycle).
    - Strictly edge-fed, zero broadcast, zero per-PE delay buffers, zero psum SRAM!
    """
    def __init__(self):
        self.acc   = np.zeros((8, 8), dtype=np.int64)
        self.w_reg = np.zeros((8, 8), dtype=np.int64)
        self.p_reg = np.zeros((8, 8), dtype=np.int64)
        self.vw    = np.zeros((8, 8), dtype=bool)
        self.vp    = np.zeros((8, 8), dtype=bool)
        self.clr_r = np.zeros((8, 8), dtype=bool)

    def clear_array(self):
        self.acc.fill(0)
        self.w_reg.fill(0)
        self.p_reg.fill(0)
        self.vw.fill(False)
        self.vp.fill(False)
        self.clr_r.fill(False)

    def step_cycle(self, left_w, left_vw, left_clr, top_p, top_vp):
        next_w, next_p = np.zeros_like(self.w_reg), np.zeros_like(self.p_reg)
        next_vw, next_vp, next_clr = np.zeros_like(self.vw), np.zeros_like(self.vp), np.zeros_like(self.clr_r)

        for r in range(8):
            for c in range(8):
                in_w   = left_w[r]   if c == 0 else self.w_reg[r, c - 1]
                in_vw  = left_vw[r]  if c == 0 else self.vw[r, c - 1]
                in_clr = left_clr[r] if c == 0 else self.clr_r[r, c - 1]

                in_p   = top_p[c]    if r == 0 else self.p_reg[r - 1, c]
                in_vp  = top_vp[c]   if r == 0 else self.vp[r - 1, c]

                if in_vw and in_vp:
                    prod = in_w * in_p
                    self.acc[r, c] = prod if in_clr else (self.acc[r, c] + prod)

                next_w[r, c], next_p[r, c] = in_w, in_p
                next_vw[r, c], next_vp[r, c], next_clr[r, c] = in_vw, in_vp, in_clr

        self.w_reg, self.p_reg = next_w, next_p
        self.vw, self.vp, self.clr_r = next_vw, next_vp, next_clr


def run_legal_os_conv2d(image: np.ndarray, kernel: np.ndarray, M: int, s: int):
    """
    Legal Output-Stationary Mapping via Sliding-Window 1D-Reuse:
    - Columns c=0..7 compute up to 8 output rows (r_base + c).
    - Rows    r=0..7 compute up to 8 horizontally adjacent outputs (c_base + r).
    """
    N, K = image.shape[0], kernel.shape[0]
    O = N - K + 1
    hw_out = np.zeros((O, O), dtype=np.uint8)
    array = SystolicArray8x8_OS_Legal()
    total_compute_cycles = 0

    for r_base in range(0, O, 8):
        active_out_rows = min(8, O - r_base)  # Maps to array columns c
        for c_base in range(0, O, 8):
            active_out_cols = min(8, O - c_base)  # Maps to array rows r
            array.clear_array()

            # Horizontal pixel strip length needed for active_out_cols outputs
            row_stride = K + active_out_cols - 1
            total_steps = K * row_stride
            sim_cycles = total_steps + (active_out_rows + active_out_cols - 1)
            total_compute_cycles += sim_cycles

            for t in range(sim_cycles):
                left_w   = np.zeros(8, dtype=np.int64)
                left_vw  = np.zeros(8, dtype=bool)
                left_clr = np.zeros(8, dtype=bool)
                top_p    = np.zeros(8, dtype=np.int64)
                top_vp   = np.zeros(8, dtype=bool)

                # Top edge: feed pixels into column c (delayed by c cycles for wavefront skew)
                for c in range(active_out_rows):
                    step = t - c
                    if 0 <= step < total_steps:
                        kr = step // row_stride
                        x  = step % row_stride
                        top_p[c]  = image[r_base + c + kr, c_base + x]
                        top_vp[c] = True

                # Left edge: feed weights into row r (no extra delay needed since x = r + kc)
                for r in range(active_out_cols):
                    step = t
                    if 0 <= step < total_steps:
                        kr = step // row_stride
                        x  = step % row_stride
                        kc = x - r
                        if 0 <= kc < K:
                            left_w[r]   = kernel[kr, kc]
                            left_vw[r]  = True
                            left_clr[r] = (kr == 0 and kc == 0)

                array.step_cycle(left_w, left_vw, left_clr, top_p, top_vp)

            # Read out completed accumulators
            for c in range(active_out_rows):
                for r in range(active_out_cols):
                    hw_out[r_base + c, c_base + r] = hw_rescale(int(array.acc[r, c]), M, s)

    return hw_out, total_compute_cycles


if __name__ == "__main__":
    np.random.seed(42)
    test_cases = [
        ("Small Edge Case (N=16, K=3)",  16,  3,  77,  9),
        ("Odd Dimension   (N=23, K=5)",  23,  5, 130, 10),
        ("Max Kernel      (N=16, K=16)", 16, 16, 255, 16),
        ("Reference Job 1 (N=64, K=3)",  64,  3,  77,  9),
        ("Reference Job 2 (N=64, K=16)", 64, 16, 120, 12),
    ]

    print("=== 100% Rule-Compliant Output-Stationary Verification (8x8) ===")
    total_ref_cycles = 0
    for name, N, K, M, s in test_cases:
        img = np.random.randint(0, 256, (N, N), dtype=np.uint8)
        ker = np.random.randint(0, 256, (K, K), dtype=np.uint8)

        hw_out, cycles = run_legal_os_conv2d(img, ker, M, s)
        gold_out = gold_conv2d(img, ker, M, s)

        assert np.array_equal(hw_out, gold_out), f"FAILED on {name}!"
        print(f"[PASS] {name:30s} | Output: {hw_out.shape} | Compute Cycles: {cycles:,}")
        if N == 64:
            total_ref_cycles += cycles

    print(f"\nGate GO PASSED! True Legal OS Reference Compute Cycles: {total_ref_cycles:,}")