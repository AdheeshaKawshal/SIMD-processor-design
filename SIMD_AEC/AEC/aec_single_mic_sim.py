"""
=============================================================================
 SINGLE-MICROPHONE ACOUSTIC ECHO CANCELLATION (AEC) -- SOFTWARE REFERENCE MODEL
=============================================================================

This script is a *software* (floating-point) simulation of the exact DSP
algorithm block diagram we designed:

        x[n] --------------------------------------> Adaptive FIR Filter --> y[n]
          |                                                    ^
          v                                                    |
     Echo Path h[n]                                     LMS Weight Update
          |                                                    ^
          v                                                    |
        (+)  <---- s[n] (near-end speech)                      |
          |                                                    |
          v                                                    |
        d[n] ----------------------------> (-) ---- e[n] ------+---> output
                                             ^
                                        y[n] (subtracted here)

                    x[n], d[n] --> Double-Talk Detector --> freeze/enable
                                          (gates the LMS Weight Update)

Its purpose is to let us *see* the algorithm work correctly in software,
with real numbers we can inspect and plot, before committing anything to
RTL. It is NOT the hardware algorithm itself -- the hardware uses plain LMS
with fixed-point (Q1.15) arithmetic, which this script approximates using
ordinary floating point for clarity. Every section below is commented to
explain *why* it exists, not just what it does, so this script also serves
as a working companion to the design-decision markdown files.

Run it with:  python3 aec_single_mic_sim.py
Outputs land in ./aec_single_mic_output/  (WAV files + plots)
=============================================================================
"""

import os
import numpy as np
import matplotlib
matplotlib.use("Agg")             # render plots to files, no display needed
import matplotlib.pyplot as plt
from scipy.io import wavfile
from scipy.signal import lfilter, iirpeak

# =============================================================================
# 1. CONFIGURATION -- all the "knobs" of the simulation live here
# =============================================================================

FS = 8000                  # Sample rate in Hz. 8 kHz is a common choice for
                            # voice-band telephony/AEC work (it's also what
                            # TI's SPRA063 reference design assumes).

DURATION = 6.0              # Length of the simulated call, in seconds.
N = int(FS * DURATION)      # Total number of samples we will simulate.

FILTER_TAPS = 256           # Number of adaptive filter weights (w_0 ... w_255).
                            # At 8 kHz, 256 taps covers a 256/8000 = 32 ms
                            # echo tail -- long enough for a typical room.

MU = 0.02                   # LMS step size (µ). Controls how fast the filter
                            # adapts. Too large -> unstable/noisy weights.
                            # Too small -> slow convergence. This is plain
                            # (non-normalized) LMS, so mu must be small and
                            # fixed -- unlike NLMS, there is no automatic
                            # scaling by signal power.

RNG_SEED = 7                 # Fixed seed so the simulation is repeatable.
rng = np.random.default_rng(RNG_SEED)

# ---- Double-Talk Detector (Geigel algorithm) settings ----------------------
DTD_THRESHOLD = 1.4          # T in:  |d[n]| > T * max(|x[n-W..n]|)
                              # NOTE: this can't safely be 1.0. Because the
                              # echo is a SUM over many taps (a convolution),
                              # its instantaneous peaks can occasionally
                              # exceed the single loudest recent x[n] sample
                              # even with NO near-end speech at all -- pure
                              # echo alone was measured (empirically, on this
                              # simulation's signals) to peak around 1.08x
                              # of max(|x_recent|). T=1.4 gives safety margin
                              # above that so the detector doesn't fire on
                              # echo alone, while still catching genuine
                              # near-end speech (which adds substantial extra
                              # energy on top of the echo).
DTD_WINDOW = 200              # W: how many recent x[n] samples we look back
                              # over when computing max(|x|). Covers the
                              # possibility that the echo of a loud moment
                              # arrives slightly delayed.
DTD_HANGOVER = 600             # H: once double-talk is flagged, keep the
                              # freeze active for this many extra samples
                              # (600 samples / 8000 Hz = 75 ms), so a brief
                              # dip mid-sentence doesn't immediately re-enable
                              # adaptation.


# =============================================================================
# 2. SIGNAL GENERATION -- building x[n], the echo path, and s[n]
# =============================================================================

def generate_speech_like_signal(n_samples, fs, rng, amplitude=0.7,
                                 formant_hz=800.0, formant_q=2.5):
    """
    Real speech is not white noise -- it has structure (formants) and it is
    NOT continuous (people pause between phrases). We fake both properties
    here so the simulation behaves like a real call instead of hissing
    static the whole time:

      1. Colour white noise with a resonant ("formant-ish") filter centered at
         formant_hz -- a crude stand-in for the resonances of a vocal tract.
         This is what makes it "speech-like" rather than flat noise, and
         choosing a different formant_hz per call gives two independently
         generated signals a distinctly different pitch/timbre, so a human
         ear can actually tell them apart (two calls with the *same*
         formant_hz sound like "the same kind of noise" even though the
         underlying random numbers are completely independent).
      2. Multiply by an on/off envelope with random burst/pause lengths, so
         there are silent gaps just like real conversation.
    """
    noise = rng.standard_normal(n_samples)

    # A resonant coloring filter centered at formant_hz (guaranteed stable by
    # construction, unlike hand-picked AR coefficients).
    b, a = iirpeak(formant_hz, formant_q, fs=fs)
    colored = lfilter(b, a, noise)

    # Build a burst/pause envelope: random speech-burst length, then a pause,
    # repeated until we've filled the whole signal.
    envelope = np.zeros(n_samples)
    t = 0
    while t < n_samples:
        burst_len = int(rng.uniform(0.4, 1.5) * fs)   # 0.4-1.5s of "talking"
        pause_len = int(rng.uniform(0.2, 0.6) * fs)   # 0.2-0.6s of silence
        end = min(t + burst_len, n_samples)

        # Fade the burst in/out at its edges instead of switching abruptly,
        # which avoids introducing clicks that aren't part of the real signal.
        ramp = np.ones(end - t)
        fade = min(200, (end - t) // 4)
        if fade > 0:
            ramp[:fade] = np.linspace(0, 1, fade)
            ramp[-fade:] = np.linspace(1, 0, fade)
        envelope[t:end] = ramp
        t = end + pause_len

    sig = colored * envelope
    # Normalize so the loudest sample is at our target amplitude.
    return sig / (np.max(np.abs(sig)) + 1e-9) * amplitude


def generate_room_impulse_response(num_taps, fs, rng, delay_ms=3.0, decay=1000.0):
    """
    Models the acoustic path the loudspeaker's sound travels before it
    reaches the microphone: a direct-path delay, followed by an
    exponentially-decaying tail of reflections (echoes off walls/furniture
    getting progressively quieter). This h[n] is the "Echo Path" box in the
    block diagram -- echo[n] = h[n] convolved with x[n].
    """
    h = np.zeros(num_taps)
    delay_samples = int(delay_ms * fs / 1000)
    tail = num_taps - delay_samples
    if tail <= 0:
        return h
    envelope = np.exp(-decay * np.arange(tail) / fs)   # decaying reflections
    h[delay_samples:] = rng.standard_normal(tail) * envelope
    # Normalize so the echo is a plausible fraction of the original loudness
    # (real echoes are always QUIETER than the original -- see the DTD math).
    return h / (np.max(np.abs(h)) + 1e-9) * 0.6


# ---- Build the three "real world" signals in the block diagram -------------

# x[n]: far-end reference signal (what the loudspeaker plays out).
# Given a low-pitched "voice" (formant_hz=500) so it's audibly distinct from
# s[n] below -- two independent noise signals colored by the *same* filter
# are statistically independent but sound identical to a human ear; giving
# them different formant_hz makes the difference audible, not just numeric.
x = generate_speech_like_signal(N, FS, rng, amplitude=0.7, formant_hz=500.0)

# h[n]: the room's echo path (fixed for the whole call -- a static room)
h_true = generate_room_impulse_response(FILTER_TAPS, FS, rng, delay_ms=3.0, decay=1000.0)

# echo[n] = h[n] * x[n]  (convolution -- exactly what the adaptive filter
# is trying to learn and reproduce as y[n])
echo = lfilter(h_true, [1.0], x)

# s[n]: near-end speech, generated independently of x[n] (a different call
# to generate_speech_like_signal with a different, unrelated noise
# realisation) -- this independence is exactly the physical assumption
# behind the uncorrelation argument: s[n] does not come from x[n] at all.
# Given a much higher-pitched "voice" (formant_hz=3000, close to Nyquist/2
# at FS=8000) purely so it's clearly, unmistakably distinguishable from
# x[n]/echo[n]'s 500 Hz -- this does not affect independence, since each is
# still built from its own separate white-noise draw; only the per-signal
# spectral shaping differs.
s = generate_speech_like_signal(N, FS, rng, amplitude=0.55, formant_hz=3000.0)

# small amount of sensor/electrical noise, always present in real hardware
noise = rng.standard_normal(N) * 0.003

# d[n]: what the microphone actually picks up (see block diagram "Sigma" box)
d = echo + s + noise


# =============================================================================
# 3. DOUBLE-TALK DETECTOR (Geigel algorithm + hangover counter)
# =============================================================================

def geigel_double_talk_detector(x, d, threshold, window, hangover):
    """
    Implements exactly the math we derived:

        flag[n] = 1  if  |d[n]| > threshold * max(|x[n-window..n]|)

        counter <- hangover   if flag[n] == 1
        counter <- counter-1  otherwise (floored at 0)

        freeze[n] = 1 if counter > 0 else 0

    Returns a boolean array freeze[] the same length as x/d: True means
    "near-end speech likely present this sample -- do NOT update weights".
    """
    n = len(x)
    freeze = np.zeros(n, dtype=bool)
    counter = 0

    for k in range(n):
        # max(|x|) over the last `window` samples (including this one).
        lo = max(0, k - window)
        x_recent_max = np.max(np.abs(x[lo:k + 1]))

        # The core Geigel inequality.
        flagged = np.abs(d[k]) > threshold * x_recent_max

        if flagged:
            counter = hangover          # (re)trigger the hangover period
        elif counter > 0:
            counter -= 1                # count down toward re-enabling

        freeze[k] = counter > 0

    return freeze


# =============================================================================
# 4. PLAIN LMS ADAPTIVE FILTER, with the double-talk freeze wired in
# =============================================================================

def lms_aec(x, d, freeze, num_taps, mu):
    """
    This is the "Adaptive FIR Filter" + "LMS Weight Update" pair from the
    block diagram, running sample-by-sample exactly like the hardware will:

        y[n]     = sum_i  w_i[n] * x[n-i]              (dot product)
        e[n]     = d[n] - y[n]                          (subtraction)
        w_i[n+1] = w_i[n] + (1-freeze[n]) * mu * e[n] * x[n-i]   (gated update)

    The (1-freeze[n]) factor is the direct hardware/software expression of
    "skip issuing the weight-update instructions this sample" -- when
    freeze[n] is True, the weights literally do not change.
    """
    n = len(x)
    w = np.zeros(num_taps)          # filter weights, all start at zero
    x_buf = np.zeros(num_taps)      # sliding window of the last N input samples
    y = np.zeros(n)                 # predicted echo, sample by sample
    e = np.zeros(n)                 # error / cancelled output, sample by sample

    for k in range(n):
        # Shift the tap-delay line and insert the newest sample at the front.
        # x_buf[0] = x[n], x_buf[1] = x[n-1], ..., x_buf[N-1] = x[n-N+1]
        x_buf[1:] = x_buf[:-1]
        x_buf[0] = x[k]

        # ---- y[n] = dot product of weights and the delayed input samples ----
        y[k] = np.dot(w, x_buf)

        # ---- e[n] = d[n] - y[n]  (this is both the output AND the error) ----
        e[k] = d[k] - y[k]

        # ---- LMS weight update, gated by the double-talk freeze signal ----
        if not freeze[k]:
            w += mu * e[k] * x_buf
        # else: weights are left completely unchanged this sample.

    return y, e, w


# =============================================================================
# 5. RUN THE SIMULATION
# =============================================================================

print("Running Geigel double-talk detector...")
freeze = geigel_double_talk_detector(x, d, DTD_THRESHOLD, DTD_WINDOW, DTD_HANGOVER)
print(f"  -> weight updates frozen on {freeze.mean()*100:.1f}% of samples")

print("Running plain LMS adaptive filter...")
y, e, w_final = lms_aec(x, d, freeze, FILTER_TAPS, MU)

# ---- Tap mismatch: how close did the learned weights get to the *true*
#      echo path h_true? (0 = perfect, 1 = as bad as an all-zero filter) ----
tap_mismatch = np.linalg.norm(w_final - h_true) / (np.linalg.norm(h_true) + 1e-9)
print(f"  -> final tap mismatch vs. true echo path: {tap_mismatch:.3f}")


# =============================================================================
# 6. METRICS: windowed ERLE (Echo Return Loss Enhancement, in dB)
# =============================================================================
#
# ERLE measures how much the echo was reduced:
#     ERLE(dB) = 10 * log10( power(d[n]) / power(e[n]) )
# Bigger is better -- it means e[n] is much quieter than d[n] was.
# We compute it over short sliding windows so we can see it change over
# time (e.g. dip during double-talk, then recover).

def windowed_erle(d, e, win, hop, silence_floor=1e-8):
    n = len(d)
    erle = np.full(n, np.nan)
    for k in range(win, n, hop):
        d_pow = np.mean(d[k - win:k] ** 2)
        if d_pow < silence_floor:
            continue   # skip near-silent windows -- avoids meaningless 0/0 spikes
        e_pow = np.mean(e[k - win:k] ** 2) + 1e-12
        erle[k - hop:k] = 10 * np.log10(d_pow / e_pow)
    return erle


erle = windowed_erle(d, e, win=800, hop=200)
final_second = erle[-FS:]
final_erle_db = np.nanmean(final_second) if np.any(~np.isnan(final_second)) else float("nan")
print(f"  -> average ERLE over final second: {final_erle_db:.2f} dB")


# =============================================================================
# 7. SAVE OUTPUTS: audio (WAV) and plots (PNG)
# =============================================================================

OUT_DIR = "aec_single_mic_output"
os.makedirs(OUT_DIR, exist_ok=True)


def save_wav(path, sig, fs):
    sig = np.clip(sig, -1.0, 1.0)                       # avoid int16 overflow
    wavfile.write(path, fs, (sig * 32767).astype(np.int16))


save_wav(f"{OUT_DIR}/x_farend_reference.wav", x, FS)
save_wav(f"{OUT_DIR}/s_nearend_speech.wav", s, FS)
save_wav(f"{OUT_DIR}/d_mic_with_echo.wav", d, FS)
save_wav(f"{OUT_DIR}/e_cancelled_output.wav", e, FS)

# ---- Bonus: a single "before / after" listening demo -----------------------
# The three WAVs above are separate files, which makes it hard to judge the
# cancellation effect by ear -- you have to manually switch between them. This
# stitches x[n] (reference), d[n] (before cancellation) and e[n] (after
# cancellation) back-to-back into one track, each independently loudness-
# normalized so they're directly comparable, with a short marker beep between
# segments so it's unambiguous where one ends and the next begins. Uses the
# last few seconds of the run, which includes both a quiet (single-talk)
# stretch and a double-talk stretch, so both effects are audible.

def _peak_normalize(sig, target=0.8):
    peak = np.max(np.abs(sig)) + 1e-9
    return sig / peak * target


def _tone_marker(fs, duration=0.15, freq=1000.0, amplitude=0.3):
    tt = np.arange(int(fs * duration)) / fs
    return amplitude * np.sin(2 * np.pi * freq * tt)


DEMO_SECONDS = 2.0
demo_len = int(DEMO_SECONDS * FS)
demo_x = _peak_normalize(x[-demo_len:])
demo_d = _peak_normalize(d[-demo_len:])
demo_e = _peak_normalize(e[-demo_len:])

marker = _tone_marker(FS)
gap = np.zeros(int(0.2 * FS))

demo_track = np.concatenate([
    demo_x, gap, marker, gap,   # 1. reference: what the loudspeaker played (x[n])
    demo_d, gap, marker, gap,   # 2. before cancellation: mic signal with echo (d[n])
    demo_e,                     # 3. after cancellation: what actually goes to the far end (e[n])
])

save_wav(f"{OUT_DIR}/before_after_listen_demo.wav", demo_track, FS)
print(f"  -> before/after listening demo written: {OUT_DIR}/before_after_listen_demo.wav")
print("     (order: reference x[n] -> beep -> before d[n] -> beep -> after e[n])")

t = np.arange(N) / FS

# ---- Plot 1: waveforms -- d[n] vs e[n], with double-talk periods shaded ----
fig, ax = plt.subplots(figsize=(11, 5))
ax.plot(t, d, label="d[n]  (mic, echo + near-end speech)", alpha=0.6)
ax.plot(t, e, label="e[n]  (after AEC)", alpha=0.85)
# Shade the regions where the double-talk detector froze the weight update.
in_dt = False
for k in range(N):
    if freeze[k] and not in_dt:
        start = t[k]; in_dt = True
    elif not freeze[k] and in_dt:
        ax.axvspan(start, t[k], color="red", alpha=0.08)
        in_dt = False
if in_dt:
    ax.axvspan(start, t[-1], color="red", alpha=0.08)
ax.set_xlabel("Time (s)")
ax.set_ylabel("Amplitude")
ax.set_title("AEC waveforms  (red shading = double-talk detected, weights frozen)")
ax.legend(loc="upper right")
plt.tight_layout()
plt.savefig(f"{OUT_DIR}/waveforms.png", dpi=140)
plt.close(fig)

# ---- Plot 2: ERLE over time ----
fig2, ax2 = plt.subplots(figsize=(11, 4))
ax2.plot(t, erle, color="#2f855a")
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("ERLE (dB)")
ax2.set_title("Echo Return Loss Enhancement over time (higher = more echo removed)")
plt.tight_layout()
plt.savefig(f"{OUT_DIR}/erle.png", dpi=140)
plt.close(fig2)

# ---- Plot 3: learned filter weights vs. the true echo path ----
fig3, ax3 = plt.subplots(figsize=(11, 4))
ax3.plot(h_true, label="true echo path  h[n]", linewidth=2)
ax3.plot(w_final, label="learned filter weights  w_i", linestyle="--")
ax3.set_xlabel("Tap index i")
ax3.set_ylabel("Coefficient value")
ax3.set_title(f"Learned weights vs. true echo path  (tap mismatch = {tap_mismatch:.3f})")
ax3.legend()
plt.tight_layout()
plt.savefig(f"{OUT_DIR}/weights_vs_true_path.png", dpi=140)
plt.close(fig3)

# ---- Plot 4: full-signal dashboard -- every signal stacked in one window ----
# The three plots above each show one thing well, but you have to flip between
# files to see how they relate. This puts every signal in the pipeline into
# one figure, stacked vertically and sharing the same time axis, so you can
# trace a single moment in time straight down the column and see exactly what
# every stage of the pipeline was doing at that instant.

def _double_talk_spans(freeze, t):
    """Collapse the per-sample freeze[] boolean array into a list of
    (start_time, end_time) spans, computed once and reused on every subplot
    below instead of re-scanning freeze[] once per axis."""
    spans = []
    in_dt = False
    start = 0.0
    for k in range(len(freeze)):
        if freeze[k] and not in_dt:
            start = t[k]; in_dt = True
        elif not freeze[k] and in_dt:
            spans.append((start, t[k])); in_dt = False
    if in_dt:
        spans.append((start, t[-1]))
    return spans


def _shade_double_talk(ax, spans):
    for start, end in spans:
        ax.axvspan(start, end, color="red", alpha=0.08)


dt_spans = _double_talk_spans(freeze, t)

fig_all = plt.figure(figsize=(12, 24))
gs = fig_all.add_gridspec(9, 1, hspace=0.55)

ax_x = fig_all.add_subplot(gs[0])
ax_x.plot(t, x, color="#1f77b4", linewidth=0.6)
_shade_double_talk(ax_x, dt_spans)
ax_x.set_ylabel("x[n]")
ax_x.set_title("Far-end reference  x[n]  (loudspeaker playback)")

ax_s = fig_all.add_subplot(gs[1], sharex=ax_x)
ax_s.plot(t, s, color="#9467bd", linewidth=0.6)
_shade_double_talk(ax_s, dt_spans)
ax_s.set_ylabel("s[n]")
ax_s.set_title("Near-end speech  s[n]  (independent of x[n])")

ax_echo = fig_all.add_subplot(gs[2], sharex=ax_x)
ax_echo.plot(t, echo, color="#8c564b", linewidth=0.6)
_shade_double_talk(ax_echo, dt_spans)
ax_echo.set_ylabel("echo[n]")
ax_echo.set_title("Echo path output  echo[n] = h[n] * x[n]")

ax_d = fig_all.add_subplot(gs[3], sharex=ax_x)
ax_d.plot(t, d, color="#7f7f7f", linewidth=0.6)
_shade_double_talk(ax_d, dt_spans)
ax_d.set_ylabel("d[n]")
ax_d.set_title("Microphone signal  d[n] = echo[n] + s[n] + noise")

ax_y = fig_all.add_subplot(gs[4], sharex=ax_x)
ax_y.plot(t, y, color="#2ca02c", linewidth=0.6)
_shade_double_talk(ax_y, dt_spans)
ax_y.set_ylabel("y[n]")
ax_y.set_title("Adaptive filter's predicted echo  y[n]")

ax_e = fig_all.add_subplot(gs[5], sharex=ax_x)
ax_e.plot(t, e, color="#d62728", linewidth=0.6)
_shade_double_talk(ax_e, dt_spans)
ax_e.set_ylabel("e[n]")
ax_e.set_title("Cancelled output / error  e[n] = d[n] - y[n]")

ax_fz = fig_all.add_subplot(gs[6], sharex=ax_x)
ax_fz.plot(t, freeze.astype(int), color="black", drawstyle="steps-post", linewidth=0.8)
ax_fz.set_ylim(-0.2, 1.2)
ax_fz.set_yticks([0, 1])
ax_fz.set_ylabel("freeze[n]")
ax_fz.set_title("Double-talk freeze flag  (1 = weight update skipped this sample)")

ax_erle = fig_all.add_subplot(gs[7], sharex=ax_x)
ax_erle.plot(t, erle, color="#2f855a", linewidth=0.8)
_shade_double_talk(ax_erle, dt_spans)
ax_erle.set_xlabel("Time (s)")
ax_erle.set_ylabel("ERLE (dB)")
ax_erle.set_title("Echo Return Loss Enhancement over time")

# Weight comparison has a different x-axis (tap index, not time) -- deliberately
# not sharex'd with the panels above.
ax_w = fig_all.add_subplot(gs[8])
ax_w.plot(h_true, label="true echo path  h[n]", linewidth=2)
ax_w.plot(w_final, label="learned weights  w_i", linestyle="--")
ax_w.set_xlabel("Tap index i")
ax_w.set_ylabel("Coefficient")
ax_w.set_title(f"Learned filter weights vs. true echo path  (tap mismatch = {tap_mismatch:.3f})")
ax_w.legend(loc="upper right", fontsize=8)

fig_all.suptitle("AEC single-mic simulation -- all signals  (red shading = double-talk freeze)",
                 fontsize=13, y=0.995)
fig_all.savefig(f"{OUT_DIR}/all_signals_dashboard.png", dpi=130)
plt.close(fig_all)

print(f"\nDone. WAV files and plots written to ./{OUT_DIR}/")
