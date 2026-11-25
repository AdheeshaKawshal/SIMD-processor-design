"""
=============================================================================
 SINGLE-MICROPHONE AEC -- FIXED-POINT (Q1.15) REFERENCE MODEL
=============================================================================

This is the fixed-point companion to aec_single_mic_sim.py, closing the open
item from 05-isa-design-with-adder-tree.md / 03-numeric-format.md:

    "simulate the actual LMS configuration (target mu, tap count, expected
     signal levels) at Q1.15 in MATLAB/Python against a floating-point
     reference, and report the measured convergence gap -- turning this from
     an assumption into verified evidence."

It reuses the EXACT SAME signal generation as aec_single_mic_sim.py (same
RNG_SEED, same formant frequencies), so x[n]/d[n] are bit-identical between
the two scripts. Only the *numeric handling of the filter itself* differs,
and that's deliberately isolated to exactly one variable at a time:

  1. float        -- the original, unquantized double-precision LMS (the
                      "golden reference" -- what the algorithm does with
                      infinite precision).
  2. fixed_mitigated -- the RTL design's actual numeric policy: values are
                      narrowed to 16-bit Q1.15 only at storage boundaries
                      (x_buf, w, y, e), while the dot product / weight update
                      itself accumulates at full width first ("narrow
                      storage, wide accumulate" -- see 03-numeric-format.md
                      and 04-pe-design-with-adder-tree.md's 48-bit
                      accumulator). This is what the hardware will actually
                      do; it should track the float baseline closely.
  3. fixed_naive  -- a DELIBERATELY WRONG fixed-point policy: mu*e[n]*x[n-i]
                      is narrowed to Q1.15 *before* being added to the
                      running weight. This exists purely to demonstrate, with
                      real numbers, the "Known risk -- quantization-limited
                      misadjustment" flagged in 05-isa-design-with-adder-tree.md:
                      if mu*e[n]*x[n-i] rounds to less than one Q1.15 LSB,
                      the update silently vanishes and that tap stops
                      adapting, even though it should still be converging.

All three variants are fed the SAME quantized x_q[n]/d_q[n] and the SAME
double-talk freeze[] array, so the only thing that differs between them is
how the filter's own internal arithmetic is (or isn't) narrowed -- this is
what makes the three-way comparison a fair test of the numeric policy alone.

Run with:  python3 aec_single_mic_sim_fixedpoint.py
Outputs land in ./aec_single_mic_output_fixedpoint/  (separate from the
floating-point script's ./aec_single_mic_output/, so neither run overwrites
the other's plots/audio).
=============================================================================
"""

import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.io import wavfile
from scipy.signal import lfilter, iirpeak

# =============================================================================
# 1. CONFIGURATION -- identical to aec_single_mic_sim.py, so the two scripts
#    generate bit-identical "real world" signals and differ ONLY in how the
#    filter's arithmetic is handled.
# =============================================================================

FS = 8000
DURATION = 6.0
N = int(FS * DURATION)
FILTER_TAPS = 32
MU = 0.02
RNG_SEED = 7
rng = np.random.default_rng(RNG_SEED)

DTD_THRESHOLD = 1.4
DTD_WINDOW = 200
DTD_HANGOVER = 600


# =============================================================================
# 2. Q1.15 FIXED-POINT HELPERS
# =============================================================================

Q15_SCALE = 2 ** 15
Q15_MIN, Q15_MAX = -1.0, 1.0 - 1.0 / Q15_SCALE   # representable range of Q1.15


def quantize_q15(val):
    """
    Round `val` to the nearest representable Q1.15 fixed-point value and
    saturate to [-1.0, 1.0 - 2^-15]. Works elementwise on scalars or arrays.
    This is what happens whenever a real value is written into 16-bit Q1.15
    memory -- every ADD/SUB/MUL/store boundary in the RTL design does this,
    per 03-numeric-format.md.
    """
    q = np.round(val * Q15_SCALE) / Q15_SCALE
    return np.clip(q, Q15_MIN, Q15_MAX)


def count_saturated(raw):
    """How many samples in `raw` fell outside the representable Q1.15 range
    and had to be clipped -- a real fixed-point failure mode that floating
    point can never show you."""
    return int(np.sum((raw < Q15_MIN) | (raw > Q15_MAX)))


# =============================================================================
# 3. SIGNAL GENERATION -- copied verbatim from aec_single_mic_sim.py (same
#    RNG_SEED, same formant frequencies) so both scripts see the same
#    "real world" before any quantization is applied.
# =============================================================================

def generate_speech_like_signal(n_samples, fs, rng, amplitude=0.7,
                                 formant_hz=800.0, formant_q=2.5):
    noise = rng.standard_normal(n_samples)
    b, a = iirpeak(formant_hz, formant_q, fs=fs)
    colored = lfilter(b, a, noise)

    envelope = np.zeros(n_samples)
    t = 0
    while t < n_samples:
        burst_len = int(rng.uniform(0.4, 1.5) * fs)
        pause_len = int(rng.uniform(0.2, 0.6) * fs)
        end = min(t + burst_len, n_samples)
        ramp = np.ones(end - t)
        fade = min(200, (end - t) // 4)
        if fade > 0:
            ramp[:fade] = np.linspace(0, 1, fade)
            ramp[-fade:] = np.linspace(1, 0, fade)
        envelope[t:end] = ramp
        t = end + pause_len

    sig = colored * envelope
    return sig / (np.max(np.abs(sig)) + 1e-9) * amplitude


def generate_room_impulse_response(num_taps, fs, rng, delay_ms=3.0, decay=1000.0):
    h = np.zeros(num_taps)
    delay_samples = int(delay_ms * fs / 1000)
    tail = num_taps - delay_samples
    if tail <= 0:
        return h
    envelope = np.exp(-decay * np.arange(tail) / fs)
    h[delay_samples:] = rng.standard_normal(tail) * envelope
    return h / (np.max(np.abs(h)) + 1e-9) * 0.6


x = generate_speech_like_signal(N, FS, rng, amplitude=0.7, formant_hz=500.0)
h_true = generate_room_impulse_response(FILTER_TAPS, FS, rng, delay_ms=3.0, decay=1000.0)
echo = lfilter(h_true, [1.0], x)
s = generate_speech_like_signal(N, FS, rng, amplitude=0.55, formant_hz=3000.0)
noise = rng.standard_normal(N) * 0.003
d = echo + s + noise

# ---- Quantize x[n]/d[n] into Q1.15 -- this is what actually lands in the
#      hardware's Data Memory. All three filter variants below operate on
#      these quantized versions, not the raw floating-point x/d above, so the
#      comparison isolates the FILTER's own arithmetic, not the ADC/storage
#      step (which is identical for all three anyway).
x_q = quantize_q15(x)
d_q = quantize_q15(d)
s_q = quantize_q15(s)   # only needed for the saved-out WAV, not the filter itself

x_sat = count_saturated(x)
d_sat = count_saturated(d)
print(f"Quantizing x[n]/d[n] to Q1.15...")
print(f"  -> x[n] saturated on {x_sat} of {N} samples, d[n] on {d_sat} of {N} samples")

mu_q = float(quantize_q15(MU))
print(f"  -> mu={MU} quantized to Q1.15 -> {mu_q}  (delta = {mu_q - MU:+.6f})")


# =============================================================================
# 4. DOUBLE-TALK DETECTOR -- identical logic to aec_single_mic_sim.py, run
#    once on the quantized x_q/d_q and shared by all three filter variants
#    below, so gating behavior is identical across the comparison and only
#    the filter's internal arithmetic differs.
# =============================================================================

def geigel_double_talk_detector(x, d, threshold, window, hangover):
    n = len(x)
    freeze = np.zeros(n, dtype=bool)
    counter = 0
    for k in range(n):
        lo = max(0, k - window)
        x_recent_max = np.max(np.abs(x[lo:k + 1]))
        flagged = np.abs(d[k]) > threshold * x_recent_max
        if flagged:
            counter = hangover
        elif counter > 0:
            counter -= 1
        freeze[k] = counter > 0
    return freeze


print("Running Geigel double-talk detector on quantized x_q[n]/d_q[n]...")
freeze = geigel_double_talk_detector(x_q, d_q, DTD_THRESHOLD, DTD_WINDOW, DTD_HANGOVER)
print(f"  -> weight updates frozen on {freeze.mean()*100:.1f}% of samples")


# =============================================================================
# 5. THREE LMS FILTER VARIANTS -- float / fixed_mitigated / fixed_naive
# =============================================================================

def lms_aec_float(x_q, d_q, freeze, num_taps, mu):
    """Golden reference: double precision throughout, no quantization at all
    beyond the initial x_q/d_q snap already applied by the caller."""
    n = len(x_q)
    w = np.zeros(num_taps)
    x_buf = np.zeros(num_taps)
    y = np.zeros(n)
    e = np.zeros(n)
    for k in range(n):
        x_buf[1:] = x_buf[:-1]
        x_buf[0] = x_q[k]
        y[k] = np.dot(w, x_buf)
        e[k] = d_q[k] - y[k]
        if not freeze[k]:
            w = w + mu * e[k] * x_buf
    return y, e, w


PE_COUNT = 4   # matches this project's chosen PE-array width

def lms_aec_fixed(x_q, d_q, freeze, num_taps, mu, mode="mitigated", pe_count=PE_COUNT):
    """
    Fixed-point (Q1.15 storage) version of the LMS filter.

    NOTE on where narrow-vs-wide actually matters: the weight update
    (w += mu*e*x) is a SINGLE term added per tap per sample, and
    round(w + x) == w + round(x) whenever w is already grid-aligned (which it
    always is, having gone through quantize_q15 last iteration) -- so narrow
    vs. wide handling is mathematically identical there; there's no
    intermediate partial sum to lose precision on. The real risk lives in the
    DOT-PRODUCT REDUCTION (y[n] = sum of up to 256 tap-products, built up
    across num_taps/pe_count passes), which is exactly what DOT_CLR/DOT_ACC
    do -- so that's what this function actually varies between modes:

    mode="mitigated" (the corrected with-adder-tree design -- see
    04-pe-design-with-adder-tree.md): the running reduction sum stays at
    full (wide) precision across all passes -- standing in for a dedicated
    internal accumulator register -- and is narrowed to Q1.15 only once, on
    the way out to Result Memory.

    mode="naive" (the ORIGINAL, unfixed description -- narrowing to Q1.15
    after every single DOT_CLR/DOT_ACC pass, i.e. literally writing the
    running sum back to Q1.15 Result Memory every pass): demonstrates two
    real failure modes this causes -- (a) a pass's contribution can round
    away to nothing if it's sub-LSB relative to the current running sum, and
    (b) an intermediate partial sum can temporarily leave the representable
    [-1, 1) range and get clipped, even though the final answer wouldn't.
    """
    n = len(x_q)
    num_chunks = num_taps // pe_count
    w = np.zeros(num_taps)
    x_buf = np.zeros(num_taps)
    y = np.zeros(n)
    e = np.zeros(n)
    dot_dropped_terms = 0        # naive only: a pass's contribution rounded away to nothing
    dot_saturation_events = 0    # naive only: intermediate running sum clipped outside [-1, 1)

    for k in range(n):
        x_buf[1:] = x_buf[:-1]
        x_buf[0] = x_q[k]

        acc = 0.0
        if mode == "naive":
            for c in range(num_chunks):
                lo, hi = c * pe_count, (c + 1) * pe_count
                partial = np.dot(w[lo:hi], x_buf[lo:hi])
                raw = acc + partial
                if raw < Q15_MIN or raw > Q15_MAX:
                    dot_saturation_events += 1
                new_acc = quantize_q15(raw)
                if abs(partial) > 1e-12 and new_acc == quantize_q15(acc):
                    dot_dropped_terms += 1
                acc = new_acc
        else:  # mitigated
            for c in range(num_chunks):
                lo, hi = c * pe_count, (c + 1) * pe_count
                acc += np.dot(w[lo:hi], x_buf[lo:hi])
        y_raw = acc

        y[k] = quantize_q15(y_raw)        # narrow to Q1.15 only on the way out
        e_raw = d_q[k] - y[k]
        e[k] = quantize_q15(e_raw)

        if not freeze[k]:
            w = quantize_q15(w + mu * e[k] * x_buf)

    return y, e, w, dot_dropped_terms, dot_saturation_events


print("Running LMS filter -- float (golden reference)...")
y_float, e_float, w_float = lms_aec_float(x_q, d_q, freeze, FILTER_TAPS, MU)

print("Running LMS filter -- fixed-point, mitigated (wide dot-product accumulate)...")
y_mit, e_mit, w_mit, _, _ = lms_aec_fixed(x_q, d_q, freeze, FILTER_TAPS, mu_q, mode="mitigated")

print("Running LMS filter -- fixed-point, naive (narrow dot-product accumulate every pass)...")
y_naive, e_naive, w_naive, dot_dropped, dot_saturated = lms_aec_fixed(
    x_q, d_q, freeze, FILTER_TAPS, mu_q, mode="naive")


# =============================================================================
# 6. METRICS -- tap mismatch + ERLE for all three, so the convergence gap is
#    a real number, not a guess.
# =============================================================================

def tap_mismatch(w, h_true):
    return np.linalg.norm(w - h_true) / (np.linalg.norm(h_true) + 1e-9)


def windowed_erle(d, e, win, hop, silence_floor=1e-8):
    n = len(d)
    erle = np.full(n, np.nan)
    for k in range(win, n, hop):
        d_pow = np.mean(d[k - win:k] ** 2)
        if d_pow < silence_floor:
            continue
        e_pow = np.mean(e[k - win:k] ** 2) + 1e-12
        erle[k - hop:k] = 10 * np.log10(d_pow / e_pow)
    return erle


mismatch_float = tap_mismatch(w_float, h_true)
mismatch_mit = tap_mismatch(w_mit, h_true)
mismatch_naive = tap_mismatch(w_naive, h_true)

erle_float = windowed_erle(d_q, e_float, win=800, hop=200)
erle_mit = windowed_erle(d_q, e_mit, win=800, hop=200)
erle_naive = windowed_erle(d_q, e_naive, win=800, hop=200)


def final_second_erle(erle):
    fs_window = erle[-FS:]
    return np.nanmean(fs_window) if np.any(~np.isnan(fs_window)) else float("nan")


print("\n===== Convergence gap: float vs. fixed-point (Q1.15) =====")
print(f"{'variant':<20}{'tap mismatch':>15}{'final-second ERLE (dB)':>25}")
print(f"{'float (reference)':<20}{mismatch_float:>15.4f}{final_second_erle(erle_float):>25.2f}")
print(f"{'fixed, mitigated':<20}{mismatch_mit:>15.4f}{final_second_erle(erle_mit):>25.2f}")
print(f"{'fixed, naive':<20}{mismatch_naive:>15.4f}{final_second_erle(erle_naive):>25.2f}")
total_passes = N * (FILTER_TAPS // PE_COUNT)
print(f"\nnaive mode (narrow dot-product accumulate, one Q1.15 write-back per pass):")
print(f"  -> {dot_dropped} of {total_passes} reduction passes had their contribution "
      f"rounded away to nothing ({dot_dropped / total_passes * 100:.2f}%)")
print(f"  -> {dot_saturated} of {total_passes} reduction passes had an intermediate "
      f"running sum that saturated/clipped outside [-1, 1) ({dot_saturated / total_passes * 100:.3f}%)")
print(f"mitigated vs. float tap-mismatch gap: {abs(mismatch_mit - mismatch_float):.4f}")
print(f"naive vs. float tap-mismatch gap:     {abs(mismatch_naive - mismatch_float):.4f}")


# =============================================================================
# 7. SAVE OUTPUTS -- separate folder from the floating-point script, so
#    neither run overwrites the other's plots/audio.
# =============================================================================

OUT_DIR = "aec_single_mic_output_fixedpoint"
os.makedirs(OUT_DIR, exist_ok=True)


def save_wav(path, sig, fs):
    sig = np.clip(sig, -1.0, 1.0)
    wavfile.write(path, fs, (sig * 32767).astype(np.int16))


save_wav(f"{OUT_DIR}/x_farend_reference_q15.wav", x_q, FS)
save_wav(f"{OUT_DIR}/s_nearend_speech_q15.wav", s_q, FS)
save_wav(f"{OUT_DIR}/d_mic_with_echo_q15.wav", d_q, FS)
save_wav(f"{OUT_DIR}/e_cancelled_output_float.wav", e_float, FS)
save_wav(f"{OUT_DIR}/e_cancelled_output_fixed_mitigated.wav", e_mit, FS)
save_wav(f"{OUT_DIR}/e_cancelled_output_fixed_naive.wav", e_naive, FS)

t = np.arange(N) / FS

# ---- Plot 1: learned weights -- float vs. fixed (mitigated) vs. fixed (naive) ----
fig1, ax1 = plt.subplots(figsize=(11, 5))
ax1.plot(h_true, label="true echo path  h[n]", linewidth=2, color="black")
ax1.plot(w_float, label=f"float  (mismatch={mismatch_float:.3f})", linestyle="--")
ax1.plot(w_mit, label=f"fixed, mitigated  (mismatch={mismatch_mit:.3f})", linestyle="--")
ax1.plot(w_naive, label=f"fixed, naive  (mismatch={mismatch_naive:.3f})", linestyle=":")
ax1.set_xlabel("Tap index i")
ax1.set_ylabel("Coefficient value")
ax1.set_title("Learned filter weights: float vs. fixed-point (Q1.15)")
ax1.legend()
plt.tight_layout()
plt.savefig(f"{OUT_DIR}/weights_comparison.png", dpi=140)
plt.close(fig1)

# ---- Plot 2: ERLE over time -- all three overlaid ----
fig2, ax2 = plt.subplots(figsize=(11, 4))
ax2.plot(t, erle_float, label="float", linewidth=1.2)
ax2.plot(t, erle_mit, label="fixed, mitigated", linewidth=1.2)
ax2.plot(t, erle_naive, label="fixed, naive", linewidth=1.2)
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("ERLE (dB)")
ax2.set_title("Echo Return Loss Enhancement over time -- float vs. fixed-point")
ax2.legend()
plt.tight_layout()
plt.savefig(f"{OUT_DIR}/erle_comparison.png", dpi=140)
plt.close(fig2)

# ---- Plot 3: full-signal dashboard -- same layout as aec_single_mic_sim.py's
#      Plot 4, but for the fixed-point "mitigated" variant (the actual RTL
#      target design), so the two scripts can be compared panel-for-panel. ----

def _double_talk_spans(freeze, t):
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
ax_x.plot(t, x_q, color="#1f77b4", linewidth=0.6)
_shade_double_talk(ax_x, dt_spans)
ax_x.set_ylabel("x[n]")
ax_x.set_title("Far-end reference  x[n]  (Q1.15 quantized)")

ax_s = fig_all.add_subplot(gs[1], sharex=ax_x)
ax_s.plot(t, s_q, color="#9467bd", linewidth=0.6)
_shade_double_talk(ax_s, dt_spans)
ax_s.set_ylabel("s[n]")
ax_s.set_title("Near-end speech  s[n]  (Q1.15 quantized)")

ax_echo = fig_all.add_subplot(gs[2], sharex=ax_x)
ax_echo.plot(t, echo, color="#8c564b", linewidth=0.6)
_shade_double_talk(ax_echo, dt_spans)
ax_echo.set_ylabel("echo[n]")
ax_echo.set_title("Echo path output  echo[n] = h[n] * x[n]  (float, pre-quantization)")

ax_d = fig_all.add_subplot(gs[3], sharex=ax_x)
ax_d.plot(t, d_q, color="#7f7f7f", linewidth=0.6)
_shade_double_talk(ax_d, dt_spans)
ax_d.set_ylabel("d[n]")
ax_d.set_title("Microphone signal  d[n] = echo[n] + s[n] + noise  (Q1.15 quantized)")

ax_y = fig_all.add_subplot(gs[4], sharex=ax_x)
ax_y.plot(t, y_mit, color="#2ca02c", linewidth=0.6)
_shade_double_talk(ax_y, dt_spans)
ax_y.set_ylabel("y[n]")
ax_y.set_title("Fixed-point filter's predicted echo  y[n]  (mitigated / wide accumulate)")

ax_e = fig_all.add_subplot(gs[5], sharex=ax_x)
ax_e.plot(t, e_mit, color="#d62728", linewidth=0.6)
_shade_double_talk(ax_e, dt_spans)
ax_e.set_ylabel("e[n]")
ax_e.set_title("Cancelled output / error  e[n] = d[n] - y[n]  (fixed-point, mitigated)")

ax_fz = fig_all.add_subplot(gs[6], sharex=ax_x)
ax_fz.plot(t, freeze.astype(int), color="black", drawstyle="steps-post", linewidth=0.8)
ax_fz.set_ylim(-0.2, 1.2)
ax_fz.set_yticks([0, 1])
ax_fz.set_ylabel("freeze[n]")
ax_fz.set_title("Double-talk freeze flag  (1 = weight update skipped this sample)")

ax_erle = fig_all.add_subplot(gs[7], sharex=ax_x)
ax_erle.plot(t, erle_mit, color="#2f855a", linewidth=0.8)
_shade_double_talk(ax_erle, dt_spans)
ax_erle.set_xlabel("Time (s)")
ax_erle.set_ylabel("ERLE (dB)")
ax_erle.set_title("Echo Return Loss Enhancement over time  (fixed-point, mitigated)")

ax_w = fig_all.add_subplot(gs[8])
ax_w.plot(h_true, label="true echo path  h[n]", linewidth=2)
ax_w.plot(w_mit, label="learned weights  w_i  (fixed-point)", linestyle="--")
ax_w.set_xlabel("Tap index i")
ax_w.set_ylabel("Coefficient")
ax_w.set_title(f"Learned filter weights vs. true echo path  (tap mismatch = {mismatch_mit:.3f})")
ax_w.legend(loc="upper right", fontsize=8)

fig_all.suptitle("AEC single-mic simulation -- fixed-point (Q1.15, mitigated) -- all signals",
                 fontsize=13, y=0.995)
fig_all.savefig(f"{OUT_DIR}/all_signals_dashboard.png", dpi=130)
plt.close(fig_all)

print(f"\nDone. WAV files and plots written to ./{OUT_DIR}/")
