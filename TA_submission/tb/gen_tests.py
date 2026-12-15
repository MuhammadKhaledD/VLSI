#!/usr/bin/env python3
"""Writes corner-case tests for the top level with model/gold.py (kit format).

    python3 tb/gen_tests.py <out-dir> [--full]

Random data with random M, s mostly gives all-0 or all-255 outputs, which hides
errors.  Here s is chosen per job so that typical outputs land mid-range.
--full adds every image size 16..64.
"""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "model"))
import gold  # noqa: E402


def job(rng, N, K, M=None, s=None, data="random"):
    kernel = gold.make_data(data, K * K, rng)
    image = gold.make_data(data, N * N, rng)
    if M is None:
        M = rng.randrange(1, 256)
    if s is None:
        # sum of the first window is a good estimate of a typical sum
        acc = sum(image[i * N + j] * kernel[i * K + j] for i in range(K) for j in range(K))
        s = 0
        while s < 31 and (acc * M) >> s > 180:
            s += 1
    return dict(N=N, K=K, M=M, s=s, kernel=kernel, image=image)


def main():
    out = sys.argv[1]
    rng = random.Random(2026)

    def write(name, jobs, **kw):
        gold.write_test(os.path.join(out, name), jobs, **kw)

    # corner N x K, with the extremes of M and s spread over the jobs
    # (two files per N, so that the long jobs can be simulated in parallel)
    for N in (16, 17, 63, 64):
        a = [job(rng, N, 2, M=1), job(rng, N, 15)]
        b = [job(rng, N, 3, M=255), job(rng, N, 16)]
        for tag, jobs in (("a", a), ("b", b)):
            write(f"gen_corner_n{N}{tag}", jobs, stall_in=(10, 3), stall_out=(15, 6),
                  start_delay=3, seed=N)

    # every K, back to back, with stalls
    write("gen_all_k", [job(rng, 16 + (K * 3) % 11, K) for K in range(2, 17)],
          stall_in=(25, 5), stall_out=(30, 9), start_delay=2, seed=5)

    # arithmetic extremes
    write("gen_extremes",
          [job(rng, 16, 16, M=255, s=0, data="max"),   # saturate
           job(rng, 16, 16, M=1, s=17, data="max"),    # largest sum, result 127
           job(rng, 17, 16, M=255, s=31, data="max"),  # 255 * sum / 2^31
           job(rng, 16, 2, M=1, s=0, data="small"),    # no scaling
           job(rng, 18, 3, M=1, s=31),                 # all zero
           job(rng, 19, 2, M=1, s=1, data="ones"),     # exact value
           job(rng, 20, 3, M=1, s=1, data="ones")],    # 4.5 rounds to 5
          seed=9)

    # heavy and long stalls
    write("gen_stalls", [job(rng, 21, 5), job(rng, 18, 2), job(rng, 25, 7)],
          stall_in=(60, 40), stall_out=(70, 200), start_delay=20, seed=13)

    # overlapped jobs (bonus): own random stream, so the tests above do not change.
    #   mix  : large and small jobs alternate back to back, no stalls (a small job's
    #          output waits for the large job's last band; single-band jobs O <= 8)
    #   small: single-band jobs with a slow output side, so a second job waits for
    #          out_pack (ready held low) and the jobs pile up behind the output
    #   slowin: input stalls, every job ends while the next one still loads
    ro = random.Random(4242)
    write("gen_overlap_mix",
          [job(ro, 64, 2), job(ro, 16, 16), job(ro, 17, 2), job(ro, 64, 3),
           job(ro, 16, 15), job(ro, 20, 13), job(ro, 30, 3), job(ro, 16, 9),
           job(ro, 16, 10), job(ro, 40, 16), job(ro, 16, 2)],
          seed=21)
    write("gen_overlap_small",
          [job(ro, 16 + i % 4, 9 + i % 8) for i in range(12)],
          stall_out=(70, 20), seed=22)
    write("gen_overlap_slowin",
          [job(ro, 24, 4), job(ro, 16, 16), job(ro, 33, 2), job(ro, 16, 12), job(ro, 19, 3)],
          stall_in=(60, 12), stall_out=(20, 3), seed=23)

    if "--full" in sys.argv:
        for part in range(4):
            sizes = range(16 + part, 65, 4)
            write(f"gen_all_n{part}", [job(rng, N, 2 + N % 4) for N in sizes],
                  stall_in=(5, 2), stall_out=(10, 3), seed=part + 1)


if __name__ == "__main__":
    main()
