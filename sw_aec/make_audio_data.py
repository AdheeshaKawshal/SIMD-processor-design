"""
Build AEC test data from two real audio files, in the format the C model reads.

    far-end file  -> x[n]   (what the loudspeaker plays)
    near-end file -> s[n]   (the person next to the microphone), starting --near-start seconds in
    simulated room h         (delay + decaying random reflections, same recipe as the Python AEC script)
    echo = h * x,   d = echo + s + noise   (the microphone)

Both inputs must be mono 8 kHz WAV (see README: ffmpeg -i in.mp3 -ac 1 -ar 8000 out.wav).

It also runs an INDEPENDENT Python reference of the Q1.15 filter and the Geigel detector (the same
"mitigated" arithmetic as aec_single_mic_sim_fixedpoint.py) and saves the golden y, e and final weights,
so the C model can be checked bit for bit on this audio. SIMD_AEC/ is only read, never edited.

Output directory (default data_audio<taps>/) has the same files as export_golden.py, plus
    wav/x_far.wav  wav/d_mic.wav  wav/e_python.wav    for listening

Run:  python make_audio_data.py --taps 64
"""
import argparse
import os

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
from scipy.io import wavfile
from scipy.signal import lfilter

HERE = os.path.dirname(os.path.abspath(__file__))

ap = argparse.ArgumentParser()
ap.add_argument("--far", default=os.path.join(HERE, "audio_src", "far", "far_8k.wav"))
ap.add_argument("--near", default=os.path.join(HERE, "audio_src", "near", "near_8k.wav"))
ap.add_argument("--seconds", type=float, default=60.0, help="length of the test signal")
ap.add_argument("--near-start", type=float, default=20.0, help="the near-end voice starts here (s); before that: far-end only")
ap.add_argument("--taps", type=int, default=64, help="adaptive filter length (multiple of 4)")
ap.add_argument("--room-taps", type=int, default=256, help="length of the simulated echo path")
ap.add_argument("--room-delay-ms", type=float, default=3.0)
ap.add_argument("--room-decay", type=float, default=400.0, help="exponential decay rate (1/s) of the reflections")
ap.add_argument("--mu", type=float, default=0.02)
ap.add_argument("--echo-scale", type=float, default=1.0,
                help="multiply the echo by this factor (0.5 = 6 dB quieter, 0 = no echo): a linearity check of the filter")
ap.add_argument("--dtd-threshold", type=float, default=1.4)
ap.add_argument("--dtd-window", type=int, default=200)
ap.add_argument("--dtd-hangover", type=int, default=600)
ap.add_argument("--dtd-floor", type=float, default=0.01,
                help="minimum far-end level used by the detector (0 = none). Real speech has pauses where max|x| is ~0 "
                     "and the microphone noise alone would trigger the detector")
ap.add_argument("--seed", type=int, default=7)
ap.add_argument("--out", default=None, help="output directory (default data_audio<taps>)")
args = ap.parse_args()

FS = 8000
PE_COUNT = 4
assert args.taps % PE_COUNT == 0, "taps must be a multiple of 4"
OUT = os.path.join(HERE, args.out if args.out else f"data_audio{args.taps}")
os.makedirs(os.path.join(OUT, "wav"), exist_ok=True)
rng = np.random.default_rng(args.seed)

# ------------------------------------------------------------------ the two voices
def load_wav(path):
    rate, data = wavfile.read(path)
    if rate != FS:
        raise SystemExit(f"{path}: sample rate is {rate}, expected {FS} (convert with ffmpeg first)")
    data = np.asarray(data)
    if data.ndim > 1:
        data = data.mean(axis=1)
    if data.dtype != np.int16:
        raise SystemExit(f"{path}: expected 16-bit PCM, got {data.dtype}")
    return data.astype(np.float64) / 32768.0


N = int(args.seconds * FS)
start = int(args.near_start * FS)
far, near = load_wav(args.far), load_wav(args.near)
if len(far) < N:
    raise SystemExit(f"far-end file is shorter than {args.seconds} s")
x = far[:N]
x = x / np.max(np.abs(x)) * 0.7                      # same peak levels as the synthetic script
seg = near[: max(0, N - start)]
s = np.zeros(N)
s[start:start + len(seg)] = seg / np.max(np.abs(seg)) * 0.55
print(f"far end {len(far)/FS:.1f} s -> using {N/FS:.1f} s; near end {len(near)/FS:.1f} s, "
      f"starts at {args.near_start:.1f} s, {len(seg)/FS:.1f} s of it used")

# ------------------------------------------------------------------ simulated room, echo, microphone
def room_impulse_response(num_taps, delay_ms, decay):
    """same recipe as generate_room_impulse_response in the Python AEC script"""
    h = np.zeros(num_taps)
    delay = int(delay_ms * FS / 1000)
    tail = num_taps - delay
    env = np.exp(-decay * np.arange(tail) / FS)
    h[delay:] = rng.standard_normal(tail) * env
    return h / (np.max(np.abs(h)) + 1e-9) * 0.6


h = room_impulse_response(args.room_taps, args.room_delay_ms, args.room_decay)
echo = lfilter(h, [1.0], x)
gain = min(1.0, 0.4 / np.max(np.abs(echo)))          # keep d inside the Q1.15 range
h, echo = h * gain, echo * gain
h, echo = h * args.echo_scale, echo * args.echo_scale         # only the echo changes: x, s and the noise stay the same
noise = rng.standard_normal(N) * 0.003
d = echo + s + noise
assert np.max(np.abs(d)) < 1.0, "microphone signal would clip"
print(f"room: {args.room_taps} taps, delay {args.room_delay_ms} ms, decay {args.room_decay}/s, echo gain {gain:.2f}; "
      f"peaks: x {np.max(np.abs(x)):.2f} echo {np.max(np.abs(echo)):.2f} s {np.max(np.abs(s)):.2f} d {np.max(np.abs(d)):.2f}")

# ------------------------------------------------------------------ Q1.15 helpers (as in the Python AEC script)
Q = 32768.0


def q15(v):
    return np.clip(np.round(np.asarray(v) * Q) / Q, -1.0, 1.0 - 1.0 / Q)


x_q, d_q = q15(x), q15(d)
mu_q = float(q15(args.mu))

# ------------------------------------------------------------------ double-talk detector (float, as in the script)
W = args.dtd_window
padded = np.concatenate([np.zeros(W), np.abs(x_q)])
xmax = sliding_window_view(padded, W + 1).max(axis=1)          # max |x| over x[n-W .. n]
floor_q15 = int(round(args.dtd_floor * Q))                      # the C detector takes the floor in Q1.15 units
flag = np.abs(d_q) > args.dtd_threshold * np.maximum(xmax, floor_q15 / Q)
freeze = np.zeros(N, dtype=bool)
counter = 0
for k in range(N):
    if flag[k]:
        counter = args.dtd_hangover
    elif counter > 0:
        counter -= 1
    freeze[k] = counter > 0
print(f"detector: frozen on {freeze.mean()*100:.1f}% of samples "
      f"({freeze[:start].mean()*100:.1f}% while the far end talks alone, {freeze[start:].mean()*100:.1f}% after the near end joins)")

# ------------------------------------------------------------------ Q1.15 LMS reference ("mitigated": wide accumulate, narrow once)
L = args.taps
w = np.zeros(L)
xb = np.zeros(L)
y = np.zeros(N)
e = np.zeros(N)
for k in range(N):
    xb[1:] = xb[:-1]
    xb[0] = x_q[k]
    y[k] = q15(w @ xb)               # the sum is exact in float64: every product is a multiple of 2^-30
    e[k] = q15(d_q[k] - y[k])
    if not freeze[k]:
        w = q15(w + mu_q * e[k] * xb)

# ------------------------------------------------------------------ metrics
def ratio_db(num_sig, den_sig, end, win=800, hop=200):
    """mean over the last second before `end` of the windowed power ratio, as in the Python script"""
    out = np.full(N, np.nan)
    for k in range(win, N, hop):
        npow = np.mean(num_sig[k - win:k] ** 2)
        if npow < 1e-8:
            continue
        out[k - hop:k] = 10 * np.log10(npow / (np.mean(den_sig[k - win:k] ** 2) + 1e-12))
    return float(np.nanmean(out[end - FS:end]))


erle_orig = ratio_db(d_q, e, N)
erle_echo_end = ratio_db(echo, echo - y, N)
erle_echo_single = ratio_db(echo, echo - y, start)
mismatch = float(np.linalg.norm(w - h[:L]) / np.linalg.norm(h[:L])) if args.room_taps == L else -1.0
print(f"reference: echo cancelled {erle_echo_single:.2f} dB at the end of far-end-only speech, "
      f"{erle_echo_end:.2f} dB at the end of the run; orig ERLE {erle_orig:.2f} dB")

# ------------------------------------------------------------------ save
def to_int(arr, name):
    ints = np.round(np.asarray(arr) * Q)
    if np.max(np.abs(ints / Q - arr)) > 1e-12:
        raise SystemExit(f"{name}: not on the Q1.15 grid")
    return ints.astype(np.int64)


def save_int(name, arr):
    np.savetxt(os.path.join(OUT, name), arr, fmt="%d")


save_int("x_q.txt", to_int(x_q, "x_q"))
save_int("d_q.txt", to_int(d_q, "d_q"))
save_int("freeze.txt", freeze.astype(np.int64))
save_int("y_mit.txt", to_int(y, "y"))
save_int("e_mit.txt", to_int(e, "e"))
save_int("w_mit.txt", to_int(w, "w"))
np.savetxt(os.path.join(OUT, "h_true.txt"), h, fmt="%.17g")
np.savetxt(os.path.join(OUT, "echo.txt"), echo, fmt="%.17g")

params = {
    "N": N, "FS": FS, "TAPS": L, "ROOM_TAPS": args.room_taps, "PE_COUNT": PE_COUNT,
    "MU_Q15": int(round(mu_q * Q)),
    "DTD_THR_NUM": int(round(args.dtd_threshold * 1000)), "DTD_THR_DEN": 1000,
    "DTD_WINDOW": W, "DTD_HANGOVER": args.dtd_hangover, "DTD_FLOOR": floor_q15,
    "SINGLE_TALK_END": start,
    "PY_TAP_MISMATCH_MIT": mismatch, "PY_ERLE_MIT_FINAL": erle_orig,
    "PY_ECHO_ERLE_END": erle_echo_end if np.isfinite(erle_echo_end) else -1000.0,        # -1000 = not defined (no echo)
    "PY_ECHO_ERLE_SINGLE": erle_echo_single if np.isfinite(erle_echo_single) else -1000.0,
}
with open(os.path.join(OUT, "params.txt"), "w") as f:
    for key, val in params.items():
        f.write(f"{key} {val!r}\n" if isinstance(val, float) else f"{key} {val}\n")


def save_wav(name, sig):
    # Q1.15 value * 32768 = the 16-bit sample itself (same scaling as txt_to_wav.py)
    wavfile.write(os.path.join(OUT, "wav", name), FS, np.clip(np.round(sig * Q), -32768, 32767).astype(np.int16))


save_wav("x_far.wav", x_q)
save_wav("d_mic.wav", d_q)
save_wav("e_python.wav", e)
print(f"\nwrote {OUT}")
