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
a = ap.parse_args()

raw = np.fromfile(os.path.join(RUN, "audio_in.bin"), dtype="<u4", count=8)
n = int(raw[1])
pairs = np.fromfile(os.path.join(RUN, "audio_in.bin"), dtype="<i2", offset=32).reshape(-1, 2)
d = pairs[:n, 1]
e = np.fromfile(os.path.join(RUN, "audio_out.bin"), dtype="<i2")[:n]
if len(e) != n:
    raise SystemExit(f"audio_out.bin has {len(e)} samples, expected {n}: read it from the board again")

wavfile.write(os.path.join(RUN, "cancelled.wav"), FS, e)

print("  time (s)     microphone / output level (dB)")
step = 5 * FS
for k in range(0, n, step):
    pd = np.mean(d[k:k + step].astype(float) ** 2)
    pe = np.mean(e[k:k + step].astype(float) ** 2)
    print(f"  {k // FS:3d} - {min(n, k + step) // FS:3d}     {10 * np.log10((pd + 1e-9) / (pe + 1e-9)):6.1f}")

# the graph for the report: two waveforms and the level over time
t = np.arange(n) / FS
win = FS // 2                                      # level over half a second


def level(signal):
    blocks = signal[:n - n % win].astype(float).reshape(-1, win) / 32768.0
    return 10 * np.log10(np.mean(blocks ** 2, axis=1) + 1e-10)


tl = (np.arange(n // win) + 0.5) * win / FS
fig, axes = plt.subplots(3, 1, figsize=(8, 7), sharex=True)
for ax, signal, title, colour in zip(axes, (d, e), ("(a) Microphone signal (with echo)",
                                                     "(b) Output of the echo canceller"), ("C0", "C1")):
    ax.plot(t, signal / 32768.0, linewidth=0.4, color=colour)
    ax.set_title(title, fontsize=10)
    ax.set_ylabel("amplitude")
top = 1.05 * max(np.max(np.abs(d)), np.max(np.abs(e))) / 32768.0
for ax in axes[:2]:
    ax.set_ylim(-top, top)
axes[2].plot(tl, level(d), color="C0", label="microphone")
axes[2].plot(tl, level(e), color="C1", label="output")
axes[2].set_title("(c) Signal level", fontsize=10)
axes[2].set_ylabel("level (dB)")
axes[2].set_xlabel("time (s)")
axes[2].legend(loc="lower right", fontsize=9)
if 0 < a.near_start < n / FS:
    for ax in axes:
        ax.axvline(a.near_start, color="black", linestyle="--", linewidth=0.8)
    axes[2].annotate("near-end voice starts", (a.near_start, 1), xycoords=("data", "axes fraction"),
                     xytext=(4, -12), textcoords="offset points", fontsize=8)
axes[2].set_xlim(0, n / FS)
fig.tight_layout()
fig.savefig(os.path.join(RUN, "aec_result.png"), dpi=200)
print("wrote cancelled.wav and aec_result.png in", RUN)
