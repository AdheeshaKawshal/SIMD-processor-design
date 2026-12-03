"""
WAV files for the echo scaling test: for three echo levels (full, quarter = -12 dB, none) the microphone and the
output of the baseline C filter (old detector, fixed mu 0.05, 64 taps), so the echo can be heard shrinking.

Needs data_echo_*/e_c.txt, written by the scaling test (lms_all.exe --out-e). Output: listening_echo_test/
Run:  python make_echo_test_wavs.py
"""
import os

import numpy as np
from scipy.io import wavfile

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "listening_echo_test")
os.makedirs(OUT, exist_ok=True)
FS = 8000

for tag, label in (("1", "echo_full"), ("0p25", "echo_minus12dB"), ("0", "echo_none")):
    D = os.path.join(HERE, f"data_echo_{tag}")
    d = np.loadtxt(os.path.join(D, "d_q.txt"))
    e = np.loadtxt(os.path.join(D, "e_c.txt"))
    wavfile.write(os.path.join(OUT, f"{label}_microphone.wav"), FS, d.astype(np.int16))
    wavfile.write(os.path.join(OUT, f"{label}_output_baseline.wav"), FS, e.astype(np.int16))

with open(os.path.join(OUT, "README.txt"), "w") as f:
    f.write("""8 kHz mono 16-bit, 60 s. Same far-end voice, same near-end voice (from 20 s) and same noise in all files;
only the level of the echo changes. The output is from the baseline C filter (old detector, fixed mu 0.05, 64 taps).

echo_full_*          echo as in the other tests
echo_minus12dB_*     echo 12 dB quieter (scale 0.25)
echo_none_*          no echo at all: the output should sound the same as the microphone

*_microphone.wav     what the microphone picks up
*_output_baseline.wav   the filter output

In the first 20 s only the far end talks, so the microphone holds only echo and hiss: this is where to hear whether the
echo is removed and whether it gets quieter with the echo level.
""")
print("wrote", OUT, os.listdir(OUT))
