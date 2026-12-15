#!/usr/bin/env python3
"""Writes corner-case tests for the top level with model/gold.py (kit format).

    python3 tb/gen_tests.py <out-dir> [--full] [--stress]

Random data with random M, s mostly gives all-0 or all-255 outputs, which hides
errors.  Here s is chosen per job so that typical outputs land mid-range.
--full adds every image size 16..64.
--stress adds the hardening tests of stress() (long: about 250k cycles in all).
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

    if "--stress" in sys.argv:
        stress(write)


def sat_job(rng, N, K, data="random"):
    """s chosen so that the upper quarter of the sums lands just above 255: saturated
    outputs, outputs near 255 and ordinary ones in the same job."""
    j = job(rng, N, K, data=data)
    sums = sorted(gold.conv_sums(N, K, j["kernel"], j["image"]))
    big = sums[len(sums) * 3 // 4]
    s = 0
    while s < 31 and (big * j["M"]) >> s > 255:
        s += 1
    j["s"] = s
    return j


def half_job(rng, N, K):
    """Small data, odd M and s = 1 or 2: many sums end in an exact half (round half up)."""
    return job(rng, N, K, M=rng.choice((1, 3, 5)), s=rng.choice((1, 2)), data="small")


def stress(write):
    """Hardening tests (python3 tb/gen_tests.py <dir> --stress; sim/run_all.sh with STRESS=1).
    Own random stream: the tests above do not change."""
    rng = random.Random(7307)

    # every K = 2..16 at an odd and an even N (N >= K, so O >= 1), random M, mid-range s
    for tag, ks in (("k2_7", range(2, 8)), ("k8_12", range(8, 13)), ("k13_16", range(13, 17))):
        jobs = []
        for K in ks:
            lo = max(16, K)
            jobs.append(job(rng, rng.choice([n for n in range(lo, 41) if n % 2 == 1]), K))
            jobs.append(job(rng, rng.choice([n for n in range(lo, 41) if n % 2 == 0]), K))
        write(f"stress_allk_{tag}", jobs, stall_in=(20, 6), stall_out=(20, 6), start_delay=4,
              seed=31 + len(jobs))

    # N = K = 16 (O = 1) with extreme M and s, and data kinds
    write("stress_o1",
          [job(rng, 16, 16, M=255, s=0),                    # saturates
           job(rng, 16, 16, M=1, s=31),                     # rounds to 0
           job(rng, 16, 16, M=255, s=31, data="max"),       # 255 * 16129 * 255 / 2^31 -> 0
           job(rng, 16, 16, M=1, s=0, data="small"),        # no scaling (saturates above 255)
           job(rng, 16, 16, M=255, s=17, data="max"),
           job(rng, 16, 16, M=1, s=1, data="ones"),         # 256 / 2 = 128 exactly
           job(rng, 16, 16, M=3, s=3, data="ones"),         # 768 / 8 = 96
           sat_job(rng, 16, 16),
           job(rng, 16, 16, data="ramp"),
           job(rng, 16, 16)],
          stall_in=(40, 6), stall_out=(40, 6), seed=41)

    # rounding and saturation at 255 over many sizes
    write("stress_sat_round",
          [sat_job(rng, 16 + 3 * i, 2 + (5 * i) % 15) for i in range(8)]
          + [half_job(rng, 17 + 2 * i, 2 + i % 3) for i in range(6)],
          stall_in=(10, 3), stall_out=(10, 3), seed=43)

    # fully random jobs (N 16..40, every legal K, M and s mid-range, saturating or extreme)
    for part in range(2):
        jobs = []
        for _ in range(10):
            N = rng.randrange(16, 41)
            K = rng.randrange(2, 17)
            kind = rng.randrange(4)
            data = rng.choice(("random", "random", "small", "max", "ramp"))
            if kind == 0:
                jobs.append(sat_job(rng, N, K, data=data))
            elif kind == 1:
                jobs.append(job(rng, N, K, M=rng.choice((1, 255)), s=rng.choice((0, 31)), data=data))
            else:
                jobs.append(job(rng, N, K, data=data))
        write(f"stress_random_{part}", jobs, stall_in=(30, 8), stall_out=(30, 10),
              start_delay=5, seed=51 + part)

    # heavy input gaps and long out_ready = 0 stalls (1 to 900 cycles, so many of 500+)
    write("stress_long_stall_a",
          [job(rng, 21, 5), job(rng, 16, 16), job(rng, 30, 3), job(rng, 17, 2), job(rng, 16, 9)],
          stall_in=(50, 40), stall_out=(4, 900), start_delay=30, seed=61)
    write("stress_long_stall_b",
          [job(rng, 64, 3), job(rng, 16, 16), job(rng, 33, 12), job(rng, 16, 16)],
          stall_in=(50, 40), stall_out=(3, 900), start_delay=10, seed=62)

    # back-to-back chain: N = 64, K = 16 and O = 1 jobs alternating, start as early as allowed
    chain = []
    for i in range(5):
        chain.append(job(rng, 64, 16))
        chain.append(job(rng, 16, 16, M=rng.choice((1, 255)), s=rng.randrange(0, 32)))
    write("stress_chain", chain, stall_out=(10, 4), seed=71)


if __name__ == "__main__":
    main()
