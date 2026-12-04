"""
Writes aec_once.c: one iteration of the LMS echo canceller on the SIMD hardware, in three steps
(vector dot product, scalar x vector, vector add), with real data taken from the audio test set.

    python make_aec_once.py [--data ../data_echo_1] [--n 100000]

The weights are the ones the filter has reached at sample n (computed here with the Q1.15 model), x is the
64 newest far-end samples at n and d the microphone sample at n.  Copy aec_once.c into a Vitis application.
"""
import argparse, os
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--data", default="../data_echo_1")
ap.add_argument("--n", type=int, default=100000)
ap.add_argument("--mu", type=int, default=1638)
a = ap.parse_args()
L, MU = 64, a.mu
here = os.path.dirname(os.path.abspath(__file__))
D = os.path.normpath(os.path.join(here, a.data))
x = np.loadtxt(f"{D}/x_q.txt").astype(np.int64)
d = np.loadtxt(f"{D}/d_q.txt").astype(np.int64)
fz = np.loadtxt(f"{D}/freeze.txt").astype(int)
sat = lambda v: max(-32768, min(32767, int(v)))

# weights reached at sample n (Q1.15 model, rounding, same as the C model)
w = np.zeros(L, np.int64); xb = np.zeros(L, np.int64)
for k in range(a.n + 1):
    xb[1:] = xb[:-1]; xb[0] = x[k]
    if k == a.n: break
    y = sat((int(np.dot(w, xb)) + 16384) >> 15); e = sat(d[k] - y)
    if not fz[k]:
        gk = sat((MU * e + 16384) >> 15)
        w = np.clip(w + ((gk * xb + 16384) >> 15), -32768, 32767)

# what the hardware has to produce, step by step (VDOT / VMUL.S round half up, VADD wraps)
wrap = lambda v: ((v + 32768) & 0xFFFF) - 32768
acc = int(np.dot(w, xb)); y_hw = wrap((acc + 16384) >> 15)
e_hw = sat(d[a.n] - y_hw)
g_hw = sat((MU * e_hw + 16384) >> 15)
upd = np.array([wrap((g_hw * int(v) + 16384) >> 15) for v in xb])
wnew = np.array([wrap(int(p) + int(q)) for p, q in zip(w, upd)])

arr = lambda v: ", ".join(str(int(t)) for t in v)
src = open(os.path.join(here, "aec_once_template.c")).read()
for key, val in {"@W@": arr(w), "@X@": arr(xb), "@D@": str(int(d[a.n])), "@MU@": str(MU), "@N@": str(a.n),
                 "@Y@": str(y_hw), "@E@": str(e_hw), "@G@": str(g_hw), "@UPD@": arr(upd), "@WNEW@": arr(wnew)}.items():
    src = src.replace(key, val)
open(os.path.join(here, "aec_once.c"), "w").write(src)
print(f"sample {a.n}: y={y_hw} e={e_hw} g={g_hw}; wrote aec_once.c  (max |w| {np.max(np.abs(w))}, nonzero update taps {int(np.count_nonzero(upd))}/{L})")
