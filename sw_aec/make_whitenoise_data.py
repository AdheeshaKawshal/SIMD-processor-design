"""
Cleanest test of the adaptive filter: white-noise far end, no near-end voice, no microphone noise, a known room.

    x = white noise, echo = h * x, d = echo          (so the filter can in principle reach a perfect copy of h)

The Q1.15 filter should then converge to h, limited only by the Q1.15 resolution. Writes the same files as
make_audio_data.py (data_white<taps>/), with its own independent Python reference (golden y, e, w), so the C model
can be checked bit for bit too. Freeze flags are all 0 (nothing to protect against).

Run:  python make_whitenoise_data.py [--taps 256] [--seconds 20]
"""
import argparse
import os

import numpy as np
from scipy.signal import lfilter

ap = argparse.ArgumentParser()
ap.add_argument("--taps", type=int, default=256)
ap.add_argument("--seconds", type=float, default=20.0)
ap.add_argument("--sigma", type=float, default=0.2, help="standard deviation of the far-end noise")
ap.add_argument("--mu", type=float, default=0.05)
ap.add_argument("--room-delay-ms", type=float, default=3.0)
ap.add_argument("--room-decay", type=float, default=400.0)
ap.add_argument("--seed", type=int, default=7)
args = ap.parse_args()

FS, Q, L = 8000, 32768.0, args.taps
N = int(args.seconds * FS)
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, f"data_white{L}")
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(args.seed)


def q15(v):
    return np.clip(np.round(np.asarray(v) * Q) / Q, -1.0, 1.0 - 1.0 / Q)


x = np.clip(rng.standard_normal(N) * args.sigma, -0.9, 0.9)

h = np.zeros(L)                                       # same recipe as the audio tests
delay = int(args.room_delay_ms * FS / 1000)
h[delay:] = rng.standard_normal(L - delay) * np.exp(-args.room_decay * np.arange(L - delay) / FS)
h = h / (np.max(np.abs(h)) + 1e-9) * 0.6
echo = lfilter(h, [1.0], x)
gain = min(1.0, 0.4 / np.max(np.abs(echo)))
h, echo = h * gain, echo * gain

x_q, d_q = q15(x), q15(echo)
mu_q = float(q15(args.mu))
freeze = np.zeros(N, dtype=bool)

w, xb = np.zeros(L), np.zeros(L)
y, e = np.zeros(N), np.zeros(N)
for k in range(N):
    xb[1:] = xb[:-1]
    xb[0] = x_q[k]
    y[k] = q15(w @ xb)
    e[k] = q15(d_q[k] - y[k])
    w = q15(w + mu_q * e[k] * xb)


def last_second(n_sig, d_sig):
    win, hop = 800, 200
    out = np.full(N, np.nan)
    for k in range(win, N, hop):
        out[k - hop:k] = 10 * np.log10(np.mean(n_sig[k - win:k] ** 2) / (np.mean(d_sig[k - win:k] ** 2) + 1e-12))
    return float(np.nanmean(out[-FS:]))


erle = last_second(echo, echo - y)
mismatch = float(np.linalg.norm(w - h) / np.linalg.norm(h))
print(f"white noise far end, {L} taps, mu {args.mu}, {args.seconds:.0f} s: Q1.15 reference gives echo cancelled "
      f"{erle:.1f} dB, tap mismatch {mismatch:.2e} ({20 * np.log10(mismatch):.1f} dB)")


def save_int(name, arr):
    ints = np.round(np.asarray(arr) * Q)
    assert np.max(np.abs(ints / Q - arr)) < 1e-12
    np.savetxt(os.path.join(OUT, name), ints.astype(np.int64), fmt="%d")


save_int("x_q.txt", x_q)
save_int("d_q.txt", d_q)
np.savetxt(os.path.join(OUT, "freeze.txt"), freeze.astype(np.int64), fmt="%d")
save_int("y_mit.txt", y)
save_int("e_mit.txt", e)
save_int("w_mit.txt", w)
np.savetxt(os.path.join(OUT, "h_true.txt"), h, fmt="%.17g")
np.savetxt(os.path.join(OUT, "echo.txt"), echo, fmt="%.17g")
params = {"N": N, "FS": FS, "TAPS": L, "ROOM_TAPS": L, "PE_COUNT": 4, "MU_Q15": int(round(mu_q * Q)),
          "DTD_THR_NUM": 1400, "DTD_THR_DEN": 1000, "DTD_WINDOW": 200, "DTD_HANGOVER": 600, "DTD_FLOOR": 328,
          "SINGLE_TALK_END": 0, "PY_TAP_MISMATCH_MIT": mismatch, "PY_ERLE_MIT_FINAL": 0.0,
          "PY_ECHO_ERLE_END": erle, "PY_ECHO_ERLE_SINGLE": -1000.0}
with open(os.path.join(OUT, "params.txt"), "w") as f:
    for key, val in params.items():
        f.write(f"{key} {val!r}\n" if isinstance(val, float) else f"{key} {val}\n")
print("wrote", OUT)
