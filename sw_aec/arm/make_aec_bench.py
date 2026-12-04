"""
Writes aec_bench_<taps>.c: the same LMS echo canceller run three ways on the board and timed
(ARM plain C, ARM NEON, SIMD hardware as a JUMP loop). One file per filter length, because the hardware
loop never ends and can therefore be started only once per run.

    python make_aec_bench.py                        # 64, 256 and 1024 taps
    python make_aec_bench.py --taps 128
    python make_aec_bench.py --prefix aec_prof       # the timing breakdown instead of the benchmark

Expected e[n] is computed here with the hardware arithmetic (round half up, g = mu*e in 16 bits, wrap).
"""
import argparse, os
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--taps", type=int, nargs="+", default=[64, 256, 1024])
ap.add_argument("--data", default="../data_echo_1")
ap.add_argument("--start", type=int, default=174000)
ap.add_argument("--samples", type=int, default=2000)
ap.add_argument("--mu", type=int, default=1638)
ap.add_argument("--prefix", default="aec_bench", help="reads <prefix>_template.c, writes <prefix>_<taps>.c (aec_bench or aec_prof)")
a = ap.parse_args()
here = os.path.dirname(os.path.abspath(__file__))
D = os.path.normpath(os.path.join(here, a.data))
x = np.loadtxt(f"{D}/x_q.txt").astype(np.int64)
d = np.loadtxt(f"{D}/d_q.txt").astype(np.int64)
fz = np.loadtxt(f"{D}/freeze.txt").astype(int)
sat = lambda v: max(-32768, min(32767, int(v)))
wrap = lambda v: ((v + 32768) & 0xFFFF) - 32768
arr = lambda v: ", ".join(str(int(t)) for t in v)
template = open(os.path.join(here, f"{a.prefix}_template.c")).read()
N0, N, MU = a.start, a.samples, a.mu

for L in a.taps:
    assert L % 8 == 0 and 8 <= L <= 1360, "taps: a multiple of 8, and three vectors must fit a 1024-word buffer"
    w = np.zeros(L, np.int64); xb = np.zeros(L, np.int64); e = np.zeros(N, np.int64)
    for k in range(N0 + N):
        if k == N0:
            w0, xwin0 = w.copy(), xb.copy()
        xb[1:] = xb[:-1]; xb[0] = x[k]
        y = wrap((int(np.dot(w, xb)) + 16384) >> 15)
        ek = sat(d[k] - y)
        if k >= N0:
            e[k - N0] = ek
        if not fz[k]:
            g = sat((MU * ek + 16384) >> 15)
            w = wrap(w + ((g * xb + 16384) >> 15))
    src = template
    for key, val in {"@TAPS@": str(L), "@N@": str(N), "@MU@": str(MU), "@START@": str(N0), "@W0@": arr(w0),
                     "@XWIN0@": arr(xwin0), "@XS@": arr(x[N0:N0 + N]), "@DS@": arr(d[N0:N0 + N]),
                     "@FZ@": arr(fz[N0:N0 + N]), "@EPY@": arr(e)}.items():
        src = src.replace(key, val)
    name = f"{a.prefix}_{L}.c"
    open(os.path.join(here, name), "w").write(src)
    print(f"wrote {name}: {N} samples, {int(fz[N0:N0+N].sum())} frozen, mean |e| {np.mean(np.abs(e)):.0f}")
