"""
PC side: makes the echo and the microphone signal from the far-end and near-end speech.

    echo = room * far end            (simulated room: 256 taps, 3 ms delay, decay 400/s)
    microphone = echo + near end + noise

    python make_test_data.py         # reads data/far_end.wav and data/near_end.wav

The results go to run/test_data/, so the files in data/ (used for the board runs) are not overwritten.
They match the files in data/ to within one 16-bit step. To use them:

    python prepare_audio.py --data run/test_data
"""
import os
import shutil

import numpy as np
from scipy.io import wavfile
from scipy.signal import lfilter

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "data")
OUT = os.path.join(HERE, "run", "test_data")
FS = 8000

x = wavfile.read(os.path.join(DATA, "far_end.wav"))[1] / 32768.0
s = wavfile.read(os.path.join(DATA, "near_end.wav"))[1].astype(np.float64)
n = len(x)

# room impulse response: a delay, then decaying random reflections
rng = np.random.default_rng(7)
taps, delay, decay = 256, 3 * FS // 1000, 400.0
h = np.zeros(taps)
h[delay:] = rng.standard_normal(taps - delay) * np.exp(-decay * np.arange(taps - delay) / FS)
h = h / (np.max(np.abs(h)) + 1e-9) * 0.6

echo = lfilter(h, [1.0], x)
echo *= min(1.0, 0.4 / np.max(np.abs(echo)))          # keep the microphone signal inside the 16-bit range
noise = rng.standard_normal(n) * 0.003
mic = np.clip(np.round((echo + s + noise) * 32768), -32768, 32767).astype(np.int16)

os.makedirs(OUT, exist_ok=True)
shutil.copy(os.path.join(DATA, "far_end.wav"), OUT)
wavfile.write(os.path.join(OUT, "echo.wav"), FS, echo.astype(np.float32))
wavfile.write(os.path.join(OUT, "microphone.wav"), FS, mic)
print("wrote far_end.wav, echo.wav, microphone.wav in", OUT)
