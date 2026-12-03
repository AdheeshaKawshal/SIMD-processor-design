"""
Turn a list of Q1.15 integers (one per line, e.g. the file written by  lms_pc.exe --out-e ...) into an 8 kHz WAV.

Run:  python txt_to_wav.py data_audio64/e_c.txt data_audio64/wav/e_c.wav
"""
import sys

import numpy as np
from scipy.io import wavfile

if len(sys.argv) != 3:
    raise SystemExit("usage: python txt_to_wav.py <input.txt> <output.wav>")

samples = np.loadtxt(sys.argv[1]).astype(np.int16)       # Q1.15 integers are already 16-bit PCM values
wavfile.write(sys.argv[2], 8000, samples)
print(f"wrote {sys.argv[2]}: {len(samples)} samples, {len(samples) / 8000:.1f} s")
