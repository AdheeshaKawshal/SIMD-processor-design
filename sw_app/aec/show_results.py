"""
PC side, after the board run: turns run/audio_out.bin (read from the board) into cancelled.wav,
a graph (aec_result.png) and a table of how much the level dropped.

    python show_results.py
"""
import argparse
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.io import wavfile

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.join(HERE, "run")
FS = 8000

ap = argparse.ArgumentParser()
ap.add_argument("--near-start", type=float, default=20.0,
                help="time (s) at which the near-end voice starts, marked in the graph; 0 = no mark")
ap.add_argument("--echo", default=os.path.join(HERE, "data", "echo.wav"),
                help="WAV file with the true echo of the simulated room (only known for generated data)")
a = ap.parse_args()

raw = np.fromfile(os.path.join(RUN, "audio_in.bin"), dtype="<u4", count=8)
n = int(raw[1])
pairs = np.fromfile(os.path.join(RUN, "audio_in.bin"), dtype="<i2", offset=32).reshape(-1, 2)
d = pairs[:n, 1]
e = np.fromfile(os.path.join(RUN, "audio_outv2.bin"), dtype="<i2")[:n]
if len(e) != n:
    raise SystemExit(f"audio_out.bin has {len(e)} samples, expected {n}: read it from the board again")

wavfile.write(os.path.join(RUN, "cancelled.wav"), FS, e)

print("  time (s)     microphone / output level (dB)")
step = 5 * FS
for k in range(0, n, step):
    pd = np.mean(d[k:k + step].astype(float) ** 2)
    pe = np.mean(e[k:k + step].astype(float) ** 2)
    print(f"  {k // FS:3d} - {min(n, k + step) // FS:3d}     {10 * np.log10((pd + 1e-9) / (pe + 1e-9)):6.1f}")

# The echo and the near-end signal are only known when the microphone signal was generated from them.
# near end = microphone - echo (so it includes the microphone noise)
echo = near = None
if os.path.exists(a.echo):
    echo = wavfile.read(a.echo)[1][:n].astype(np.float64) * 32768.0
    quiet = int(max(a.near_start, 1.0) * FS)       # before the near-end voice, microphone - echo is only noise
    if len(echo) == n and np.mean((d[:quiet] - echo[:quiet]) ** 2) < 0.1 * np.mean(d[:quiet].astype(float) ** 2):
        near = d - echo
    else:
        echo = None
if echo is None:
    print("the echo of this recording is not known: the graph shows microphone, output and level only")

# the graph for the report: the waveforms and the level over time
t = np.arange(n) / FS
win = FS // 2                                      # level over half a second


def level(signal):
    blocks = signal[:n - n % win].astype(float).reshape(-1, win) / 32768.0
    return 10 * np.log10(np.mean(blocks ** 2, axis=1) + 1e-10)


waves = [(d, "Microphone signal (near-end speech + echo)", "C0")]
if echo is not None:
    waves += [(echo, "Echo", "C3"), (near, "Near-end speech (with microphone noise)", "C2")]
waves += [(e, "Output of the echo canceller", "C1")]

tl = (np.arange(n // win) + 0.5) * win / FS
count = len(waves) + 1
fig, axes = plt.subplots(count, 1, figsize=(8, 1.7 * count + 1.2), sharex=True,
                         gridspec_kw={"height_ratios": [1] * len(waves) + [1.8]})
top = 1.05 * max(np.max(np.abs(signal)) for signal, _, _ in waves) / 32768.0
for ax, (signal, title, colour), letter in zip(axes, waves, "abcd"):
    ax.plot(t, signal / 32768.0, linewidth=0.4, color=colour)
    ax.set_title(f"({letter}) {title}", fontsize=10)
    ax.set_ylabel("amplitude")
    ax.set_ylim(-top, top)

last = axes[-1]
last.plot(tl, level(d), color="C0", label="microphone")
if near is not None:
    last.plot(tl, level(near), color="C2", label="near-end speech", linestyle=":", linewidth=2)
last.plot(tl, level(e), color="C1", label="output", linewidth=1)
last.set_title(f"({'abcde'[len(waves)]}) Signal level", fontsize=10)
last.set_ylabel("level (dB)")
last.set_xlabel("time (s)")
last.legend(loc="lower right", fontsize=8, ncol=3)
last.set_ylim(bottom=-62)                          # room for the legend under the curves
if 0 < a.near_start < n / FS:
    for ax in axes:
        ax.axvline(a.near_start, color="black", linestyle="--", linewidth=0.8)
    last.annotate("near-end voice starts", (a.near_start, 1), xycoords=("data", "axes fraction"),
                  xytext=(4, -12), textcoords="offset points", fontsize=8)
last.set_xlim(0, n / FS)
fig.tight_layout()
fig.savefig(os.path.join(RUN, "aec_result.png"), dpi=200)
print("wrote cancelled.wav and aec_result.png in", RUN)
