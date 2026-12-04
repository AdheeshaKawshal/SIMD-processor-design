"""
Writes aec_loop.c: the LMS echo canceller on the SIMD hardware as a JUMP loop (the weights stay inside the
processor), with the ARM doing e and g. Data comes from the audio test set.

    python make_aec_loop.py [--data ../data_echo_1] [--start 174000] [--samples 2000]

The expected error e[n] of every sample is computed here with the arithmetic of the hardware (and of the C model
run with --round up --gshift 15): y and g*x rounded half up, g = mu*e rounded to 16 bits.
"""
import argparse, os
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--data", default="../data_echo_1")
ap.add_argument("--start", type=int, default=174000)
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
wrap = lambda v: ((v + 32768) & 0xFFFF) - 32768

w = np.zeros(L, np.int64); xb = np.zeros(L, np.int64)
e_all = np.zeros(N0 + N, np.int64)
for k in range(N0 + N):
    if k == N0:
        w0, xwin0 = w.copy(), xb.copy()            # state before the first sample of the test
    xb[1:] = xb[:-1]; xb[0] = x[k]
    y = wrap((int(np.dot(w, xb)) + 16384) >> 15)   # VDOT
    e = sat(d[k] - y); e_all[k] = e                # ARM
    if not fz[k]:
        g = sat((MU * e + 16384) >> 15)            # ARM
        w = wrap(w + ((g * xb + 16384) >> 15))     # VMUL.S, VADD
e_py = e_all[N0:]

arr = lambda v: ", ".join(str(int(t)) for t in v)
src = open(os.path.join(here, "aec_loop_template.c")).read()
for key, val in {"@N@": str(N), "@MU@": str(MU), "@START@": str(N0), "@W0@": arr(w0), "@XWIN0@": arr(xwin0),
                 "@XS@": arr(x[N0:N0 + N]), "@DS@": arr(d[N0:N0 + N]), "@FZ@": arr(fz[N0:N0 + N]),
                 "@EPY@": arr(e_py)}.items():
    src = src.replace(key, val)
open(os.path.join(here, "aec_loop.c"), "w").write(src)
print(f"{N} samples from {N0}: {int(fz[N0:N0+N].sum())} frozen, mean |e| {np.mean(np.abs(e_py)):.1f}; wrote aec_loop.c")
