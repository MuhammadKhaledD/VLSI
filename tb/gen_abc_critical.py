#!/usr/bin/env python3
"""Writes the scenario files of tb/tb_abc_critical.v with model/gold.py (bit-exact expectations).

    python3 tb/gen_abc_critical.py <out-dir>

One file per scenario, <out-dir>/<name>.dat, read by the testbench with +sc=<file>:
    njobs rst_job rst_at in_mode out_mode
    then per job:   N K M s nin nout
                    nin  input words (hex; kernel, then image)
                    nout expected output words (hex)
  rst_job : index of the job that is interrupted by an asynchronous reset (-1: none)
  rst_at  : cycles after that job's acceptance at which rst_n is pulled low
  in_mode : 0 no gaps | 1 random gaps | 2 bursty (long gap every 90 words)
            | 3 slow (one word every 8 cycles)
  out_mode: 0 out_ready = 1 | 1 random 50 % | 2 long stalls (800 cycles first, then
            700 cycles every 48 words) | 3 stall 500 cycles every 32 words
The interrupted job's output is not checked; every other job's output must match the gold
model word for word (X counts as a mismatch).  scenarios.txt lists the names.
"""
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
sys.path.insert(0, HERE)
import gold  # noqa: E402
from gen_tests import job  # noqa: E402


def main():
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    rng = random.Random(4242)
    names = []

    def write(name, jobs, rst_job=-1, rst_at=0, in_mode=0, out_mode=0):
        names.append(name)
        with open(os.path.join(out, name + ".dat"), "w", newline="\n") as f:
            f.write(f"{len(jobs)} {rst_job} {rst_at} {in_mode} {out_mode}\n")
            for j in jobs:
                N, K, M, s = j["N"], j["K"], j["M"], j["s"]
                win = gold.pack(j["kernel"]) + gold.pack(j["image"])
                wout = gold.pack(gold.job_output(N, K, M, s, j["kernel"], j["image"]))
                f.write(f"{N} {K} {M} {s} {len(win)} {len(wout)}\n")
                f.write("\n".join(f"{w:08x}" for w in win) + "\n")
                f.write("\n".join(f"{w:08x}" for w in wout) + "\n")

    # B + C: compute catches up with the image load (S5 vs the S3 prefetch)
    for N in (16, 17, 63, 64):
        for K in (2, 3, 15, 16):
            write(f"bc_n{N}_k{K}_burst", [job(rng, N, K)], in_mode=2, out_mode=1)
    for N, K in ((17, 2), (63, 16), (64, 3), (16, 15)):
        write(f"bc_n{N}_k{K}_slow", [job(rng, N, K)], in_mode=3)
    write("bc_random_gaps", [job(rng, 40, 5), job(rng, 33, 2), job(rng, 25, 16)],
          in_mode=1, out_mode=1)

    # A + B + C: ping-pong overlap and zero-slack done.  O = N - K + 1.
    #   O = 16, 24, 60: O*O multiple of 4;  O = 15, 49, 63: not
    shapes = {16: (17, 2), 24: (25, 2), 60: (63, 4), 15: (16, 2), 49: (64, 16), 63: (64, 2)}
    for O, (N, K) in shapes.items():
        write(f"pp_o{O}_free", [job(rng, N, K)], out_mode=0)
        write(f"pp_o{O}_stall800", [job(rng, N, K)], out_mode=2)
    write("pp_o63_stall500", [job(rng, 64, 2)], out_mode=3)
    # back to back, small after large, output always ready (zero-slack done every job)
    write("pp_backtoback", [job(rng, 40, 3), job(rng, 18, 2), job(rng, 20, 4), job(rng, 17, 2)],
          out_mode=0)

    # A + C: asynchronous reset in the middle of a job, next job launched at once
    #   (start is held high through reset and release)
    # Job 0 (N=24, K=3) without a reset: input done at +148 cycles, band_start at
    # +226 / +372 / +516, done at +556.  The reset points hit: the image load (and band 0
    # computing), band 1 computing while band 0 streams, band 2 computing, and the last
    # band streaming after compute.  tb_abc_critical fails a scenario whose reset finds
    # the job already finished.
    for at, tag in ((120, "load"), (300, "compute"), (440, "compute2"), (535, "stream")):
        write(f"rst_{tag}", [job(rng, 24, 3), job(rng, 20, 5), job(rng, 17, 2)],
              rst_job=0, rst_at=at, out_mode=0)
    write("rst_blocked_out", [job(rng, 24, 2), job(rng, 21, 3)], rst_job=0, rst_at=1100,
          out_mode=2)
    write("rst_bursty_in", [job(rng, 32, 4), job(rng, 16, 2)], rst_job=0, rst_at=900,
          in_mode=2)

    with open(os.path.join(out, "scenarios.txt"), "w", newline="\n") as f:
        f.write("\n".join(names) + "\n")
    print(len(names), "scenarios in", out)


if __name__ == "__main__":
    main()
