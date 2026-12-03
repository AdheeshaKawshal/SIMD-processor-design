"""
Writes aec_loop.c: the LMS echo canceller running sample after sample on the SIMD hardware (VDOT, VMUL.S, VADD),
with the ARM doing e, g and the loop. Data comes from the audio test set.

    python make_aec_loop.py [--data ../data_audio64_t07] [--start 100000] [--samples 2000]

The expected error e[n] of every sample is computed here in Python with exactly the hardware arithmetic
(dot product and g*x truncated, 16-bit wrap), and the C program compares the hardware against it.
"""
import argparse, os
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--data", default="../data_audio64_t07")
ap.add_argument("--start", type=int, default=100000)
ap.add_argument("--samples", type=int, default=2000)
ap.add_argument("--mu", type=int, default=1638)
a = ap.parse_args()
L, MU, N0, N = 64, a.mu, a.start, a.samples
here = os.path.dirname(os.path.abspath(__file__))
D = os.path.normpath(os.path.join(here, a.data))
x = np.loadtxt(f"{D}/x_q.txt").astype(np.int64)
d = np.loadtxt(f"{D}/d_q.txt").astype(np.int64)
fz = np.loadtxt(f"{D}/freeze.txt").astype(int)
sat = lambda v: max(-32768, min(32767, int(v)))
wrap = lambda v: ((int(v) + 32768) & 0xFFFF) - 32768

# 1. weights the (rounding, Q1.15) filter has reached at sample N0, and the window just before it
w = np.zeros(L, np.int64); xb = np.zeros(L, np.int64)
for k in range(N0):
    xb[1:] = xb[:-1]; xb[0] = x[k]
    y = sat((int(np.dot(w, xb)) + 16384) >> 15); e = sat(d[k] - y)
    if not fz[k]:
        w = np.clip(w + ((MU * e * xb + (1 << 29)) >> 30), -32768, 32767)
w0, xwin0 = w.copy(), xb.copy()

# 2. the hardware arithmetic, sample by sample
e_py = np.zeros(N, np.int64); w_last = None
for i in range(N):
    k = N0 + i
    xb[1:] = xb[:-1]; xb[0] = x[k]
    y = wrap(int(np.dot(w, xb)) >> 15)
    e = sat(d[k] - y); e_py[i] = e
    w_last = w.copy()                              # weights used by this sample (what the hardware holds in DDR)
    g = 0 if fz[k] else sat((MU * e + 16384) >> 15)
    w = np.array([wrap(int(p) + ((g * int(q)) >> 15)) for p, q in zip(w, xb)], np.int64)

arr = lambda v: ", ".join(str(int(t)) for t in v)
src = open(os.path.join(here, "aec_loop_template.c")).read()
for key, val in {"@N@": str(N), "@MU@": str(MU), "@START@": str(N0), "@W0@": arr(w0), "@XWIN0@": arr(xwin0),
                 "@XS@": arr(x[N0:N0 + N]), "@DS@": arr(d[N0:N0 + N]), "@FZ@": arr(fz[N0:N0 + N]),
                 "@EPY@": arr(e_py), "@WLAST@": arr(w_last)}.items():
    src = src.replace(key, val)
open(os.path.join(here, "aec_loop.c"), "w").write(src)
print(f"{N} samples from {N0}: {int(fz[N0:N0+N].sum())} frozen, mean |e| {np.mean(np.abs(e_py)):.1f}; wrote aec_loop.c")
