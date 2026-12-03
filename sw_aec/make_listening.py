"""
Run the C model once per method and write one WAV per method (8 kHz, mono, 16-bit), plus the input signals, two
comparison tracks and a table of measurements.

All methods use the same signals (data_audio64_t07: 64 taps, fixed mu = 0.05, Q1.15) and the C double-talk detector.

    A  baseline, old detector (threshold 1.4, window 200)
    B  retuned detector (threshold 0.7, window 400)
    C  B + 32-bit weights (23 fraction bits)
    D  C + residual echo suppressor (-4 dB)
    E  two filters (foreground / background), copy when the background error power < 60% of the foreground's
    F  E + 32-bit weights
    G  F + suppressor

Needs the C model built as lms_all.exe:
    gcc -std=c11 -O2 -o lms_all.exe main_pc.c lms.c dtd.c suppress.c dual.c -lm

Run:  python make_listening.py
"""
import glob
import os
import re
import subprocess

import numpy as np
from scipy.io import wavfile

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(HERE, "lms_all.exe")
DATA = "data_audio64_t07"
D = os.path.join(HERE, DATA)
OUT = os.path.join(HERE, "listening")
FS, Q = 8000, 32768.0

METHODS = [
    ("A_baseline_old_detector",          "baseline, old detector (T 1.4, window 200)",     ["--dtd-thr", "1400", "--dtd-win", "200"]),
    ("B_retuned_detector",               "retuned detector (T 0.7, window 400)",           []),
    ("C_retuned_plus_32bit_weights",     "B + 32-bit weights",                             ["--wide", "23"]),
    ("D_retuned_32bit_plus_suppressor",  "C + residual echo suppressor (-4 dB)",           ["--wide", "23", "--suppress"]),
    ("E_two_filters",                    "two filters (foreground / background)",         ["--dual"]),
    ("F_two_filters_32bit",              "E + 32-bit weights",                             ["--dual", "--wide", "23"]),
    ("G_two_filters_32bit_suppressor",   "F + suppressor (all of it)",                     ["--dual", "--wide", "23", "--suppress"]),
]

os.makedirs(OUT, exist_ok=True)
for old in glob.glob(os.path.join(OUT, "*")):
    os.remove(old)                                    # the folder is rebuilt from scratch


def write(name, ints):
    ints = np.clip(np.round(np.asarray(ints)), -32768, 32767).astype(np.int16)
    wavfile.write(os.path.join(OUT, name), FS, ints)
    return ints


db = lambda v: 10 * np.log10(np.mean(np.asarray(v, dtype=float) ** 2) + 1e-20)

x = np.loadtxt(f"{D}/x_q.txt")
d = np.loadtxt(f"{D}/d_q.txt")
echo = np.loadtxt(f"{D}/echo.txt")                    # float, +-1 scale
N = len(x)
start = 20 * FS
sn = d / Q - echo                                     # near-end voice + microphone noise

rate, near = wavfile.read(os.path.join(HERE, "audio_src", "near", "near_8k.wav"))
assert rate == FS
near = near.astype(np.float64) / Q
seg = near[: N - start]
s = np.zeros(N)
s[start:start + len(seg)] = seg / np.max(np.abs(seg)) * 0.55          # the clean near-end voice, +-1 scale

write("1_far_end_x.wav", x)
write("2_near_end_s_ideal.wav", s * Q)
write("3_echo_alone.wav", echo * Q)
write("4_microphone_d.wav", d)

FR = 160
nf = N // FR
pdb = 10 * np.log10(np.mean(s[: nf * FR].reshape(nf, FR) ** 2, axis=1) + 1e-20)
active = np.zeros(N, dtype=bool)
active[: nf * FR] = np.repeat((pdb > -40) & (np.arange(nf) >= start // FR), FR)
near_talk = np.zeros(N, dtype=bool)
near_talk[start:] = np.abs(sn[start:]) > 0.02
a6, b20 = 6 * FS, 20 * FS
n10 = (b20 - a6) // 80

outputs, rows = {}, []
for tag, desc, extra in METHODS:
    e_file, o_file = os.path.join(D, "e_m.txt"), os.path.join(D, "o_m.txt")
    cmd = [EXE, "--data", DATA, "--dtd", "--out-e", e_file, "--out-sup", o_file] + extra
    txt = subprocess.run(cmd, capture_output=True, text=True, cwd=HERE).stdout
    e = np.loadtxt(e_file) / Q                         # the filter output
    o = np.loadtxt(o_file)                             # the final output (= e unless the suppressor is on)
    outputs[tag] = write(f"5_{tag}.wav", o)
    out = o / Q
    res = e - sn                                       # the filter's leftover echo
    sdr = 10 * np.log10(np.mean(s[active] ** 2) / np.mean((out[active] - s[active]) ** 2))
    env = 10 * np.log10(np.mean(out[a6:b20].reshape(n10, 80) ** 2, axis=1) + 1e-20)
    m = re.search(r"copied into the foreground (\d+) times", txt)
    rows.append((tag, desc, db(res[5 * FS:20 * FS]), db(res[start:]), db(res[near_talk]), db(out[5 * FS:20 * FS]),
                 sdr, float(np.std(env)), int(m.group(1)) if m else None))

# ---- comparison tracks
beep = 0.3 * Q * np.sin(2 * np.pi * 1000 * np.arange(int(0.15 * FS)) / FS)
gap = np.zeros(int(0.25 * FS))


def chain(*parts):
    seq = []
    for i, p in enumerate(parts):
        if i:
            seq += [gap, beep, gap]
        seq.append(p)
    return np.concatenate(seq)


a, b = 30 * FS, 38 * FS
write("6_compare_both_talking.wav",
      chain(d[a:b], outputs["A_baseline_old_detector"][a:b], outputs["B_retuned_detector"][a:b],
            outputs["E_two_filters"][a:b], outputs["G_two_filters_32bit_suppressor"][a:b], s[a:b] * Q))
a, b = 0, 8 * FS
write("7_compare_start_far_end_only.wav",
      chain(d[a:b], outputs["A_baseline_old_detector"][a:b], outputs["B_retuned_detector"][a:b],
            outputs["E_two_filters"][a:b], outputs["G_two_filters_32bit_suppressor"][a:b]))

# ---- table and README
table = [f"{'method':<34} {'leftover echo, dBFS':>26} {'output':>8} {'near-end':>9} {'roughness':>10}",
         f"{'':<34} {'5-20 s':>8}{'20-60 s':>9}{'near talks':>9} {'5-20 s':>8} {'SDR dB':>9} {'(dB)':>10}"]
for tag, desc, l1, l2, l3, o1, sdr, rough, cp in rows:
    table.append(f"{tag:<34} {l1:>8.1f}{l2:>9.1f}{l3:>9.1f} {o1:>8.1f} {sdr:>9.1f} {rough:>10.2f}" + (f"   {cp} copies" if cp else ""))
print("\n".join(table))

with open(os.path.join(OUT, "README.txt"), "w") as f:
    f.write("""8 kHz mono 16-bit WAV, 60 s. Outputs are from the C implementation (Q1.15, 64 taps, fixed mu = 0.05).
The far end talks alone for the first 20 s, then the near-end voice joins.

INPUTS
1_far_end_x.wav            far-end voice (what the loudspeaker plays)
2_near_end_s_ideal.wav     near-end voice alone: the perfect answer
3_echo_alone.wav           the echo as the microphone receives it
4_microphone_d.wav         microphone = echo, plus the near-end voice from 20 s

OUTPUTS, one file per method (same names as below)
""")
    for tag, desc, *_ in rows:
        f.write(f"5_{tag}.wav\n      {desc}\n")
    f.write("""
COMPARISON TRACKS (a beep separates the parts)
6_compare_both_talking.wav       30-38 s: microphone | A | B | E | G | ideal near-end voice
7_compare_start_far_end_only.wav first 8 s:  microphone | A | B | E | G

MEASUREMENTS (dBFS, lower leftover echo is better; roughness = std of the 10 ms output level)
""" + "\n".join(table) + "\n")
print(f"\nwrote {len(os.listdir(OUT))} files to {OUT}")
