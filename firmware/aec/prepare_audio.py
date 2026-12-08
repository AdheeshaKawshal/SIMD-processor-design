"""
PC side, before the board run: makes audio_in.bin (what aec_main.c expects in DDR) and WAV files to listen to.

    python prepare_audio.py                                     # the test data in data/, 60 s, 64 taps
    python prepare_audio.py --taps 256 --mu 0.02
    python prepare_audio.py --far far.wav --mic mic.wav         # your own pair of recordings

--far is what the loudspeaker plays, --mic is what the microphone records at the same time.
Output goes to the folder run/ next to this script.
"""
import argparse
import os
import struct

import numpy as np
from scipy.io import wavfile
from scipy.signal import resample_poly

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.join(HERE, "run")
FS = 8000

ap = argparse.ArgumentParser()
ap.add_argument("--data", default=os.path.join(HERE, "data"),
                help="folder with far_end.wav and microphone.wav")
ap.add_argument("--far", help="far-end WAV file (use together with --mic)")
ap.add_argument("--mic", help="microphone WAV file")
ap.add_argument("--seconds", type=float, default=60.0, help="how much of the recording to use (at most 120)")
ap.add_argument("--taps", type=int, default=64, help="filter length, a multiple of 16, at most 1024")
ap.add_argument("--mu", type=float, default=0.05, help="step size")
ap.add_argument("--eg-on-simd", action="store_true",
                help="compute e = d - y and g = mu * e in the processor instead of on the ARM")
a = ap.parse_args()


def load_wav(path):
    """any WAV file -> mono, 8 kHz, 16 bit"""
    rate, data = wavfile.read(path)
    full = {np.int16: 32768.0, np.int32: 2147483648.0}.get(data.dtype.type, 1.0)
    data = (data.astype(np.float64) - 128) / 128 if data.dtype == np.uint8 else data.astype(np.float64) / full
    if data.ndim > 1:
        data = data.mean(axis=1)
    if rate != FS:
        data = resample_poly(data, FS, rate)
    return np.clip(np.round(data * 32768), -32768, 32767).astype(np.int16)


if bool(a.far) != bool(a.mic):
    ap.error("--far and --mic go together")
if a.far:
    x, d = load_wav(a.far), load_wav(a.mic)
else:
    x = load_wav(os.path.join(a.data, "far_end.wav"))
    d = load_wav(os.path.join(a.data, "microphone.wav"))

n = min(len(x), len(d), int(a.seconds * FS), 120 * FS) & ~1
mu = int(round(a.mu * 32768))
if a.taps % 16 or not 16 <= a.taps <= 1024:
    ap.error("--taps must be a multiple of 16 from 16 to 1024")
if n < 2 or not 0 < mu < 32768:
    ap.error("nothing to process, or --mu out of range")

os.makedirs(RUN, exist_ok=True)
header = struct.pack("<8I", 0x31434541, n, a.taps, mu, int(a.eg_on_simd), 0, 0, 0)
pairs = np.stack([x[:n], d[:n]], axis=1).astype("<i2")
with open(os.path.join(RUN, "audio_in.bin"), "wb") as f:
    f.write(header + pairs.tobytes())
wavfile.write(os.path.join(RUN, "far_end.wav"), FS, x[:n])
wavfile.write(os.path.join(RUN, "microphone.wav"), FS, d[:n])
print(f"{n} samples ({n / FS:.1f} s), {a.taps} taps, mu = {mu}/32768, e and g on the {'SIMD processor' if a.eg_on_simd else 'ARM'}")
print("wrote audio_in.bin, far_end.wav, microphone.wav in", RUN)
