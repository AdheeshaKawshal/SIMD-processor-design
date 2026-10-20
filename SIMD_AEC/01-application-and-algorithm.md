# Application and Algorithm — Single-Microphone Acoustic Echo Cancellation (LMS)

> **Status: deferred.** The hardware is currently being settled against the project
> requirements rather than this application (see `00-design-process-overview.md`). This
> document was written for a 4-PE design with 64 taps per PE, which is again the current
> configuration (`PE_COUNT = 4`; `taps / 4` taps per PE). The tap count itself is open for
> reconsideration — the simulated echo path only needs about 64 taps. The algorithm
> argument below is unaffected.

## Decision

The target application is **single-microphone Acoustic Echo Cancellation (AEC)** using
the **Least Mean Squares (LMS)** adaptive filtering algorithm.

## Why single-microphone, diverging from the lecturer's suggested model

The lecturer's suggested reference model runs **4 independent vector operations across
4 PEs** — i.e. 4 separate, unrelated filtering channels, each fully independent of the
others (no data sharing, no reduction needed across PEs). Call this **Model B**.

Single-microphone AEC does not naturally produce 4 independent channels. It produces
**one** adaptive filter whose length (256 taps in this design) must be split across the
PE array, with each PE handling a strided subset of taps and their partial sums
combined at the end. Call this **Model A**.

This is an intentional scope decision, not an oversight:

- Model A requires solving a genuinely harder architectural problem — **reduction
  across PEs** — that Model B does not, since Model B's channels never need to
  communicate.
- Model A is what real single-channel AEC hardware actually looks like (e.g. the
  structure described in TI's SPRA063 application report), giving this design a
  real-world precedent rather than an artificial 4-channel demo.
- The 4-PE array remains fully used and load-balanced (each PE owns 64 of the 256
  taps), rather than being an arbitrary parallelism choice with no data dependency
  between lanes.

This divergence from the suggested model is documented here explicitly so it reads as
a deliberate, justified design choice in the architecture writeup, not a deviation from
the assignment.

## The LMS signal model

For a loudspeaker reference signal `x[n]` and a microphone signal `d[n]` (echo + optional
near-end speech + noise):

```
y[n]        = Σ_{i=0}^{N-1}  w_i[n] · x[n-i]        (predicted echo)
e[n]        = d[n] - y[n]                            (system output / error)
w_i[n+1]    = w_i[n] + µ · e[n] · x[n-i]             (weight update)
```

`y[n]` is the filter's prediction of the echo currently present in `d[n]`. `e[n]` is
simultaneously the cancelled output signal sent onward *and* the error signal used to
adapt the filter — there is no separate computation for these two roles; the same value
serves both.

## Deriving the update rule (rebuildable, not memorized)

The weight update is not an arbitrary formula — it falls out of a fixed five-step
recipe that generalizes to any gradient-based adaptive filter (RLS, NLMS, etc.), so it
can be re-derived from scratch rather than recalled:

1. **Define the cost function** to minimize: `J = E[e[n]²]` — the expected squared
   error, since squaring gives a single, always-positive, differentiable measure of
   "how wrong" the filter currently is.
2. **Differentiate w.r.t. each filter weight**: `∂J/∂w_i = 2·E[e[n] · ∂e[n]/∂w_i]`.
3. **Expand `∂e[n]/∂w_i`** using `e[n] = d[n] - Σ_k w_k[n]·x[n-k]`, giving
   `∂e[n]/∂w_i = -x[n-i]`.
4. **Substitute back**: `∂J/∂w_i = -2·E[e[n]·x[n-i]]`.
5. **Apply gradient descent**: move each weight opposite the gradient,
   `w_i[n+1] = w_i[n] - µ'·∂J/∂w_i = w_i[n] + µ·e[n]·x[n-i]` (absorbing the constant
   factor of 2 into `µ`), then drop the expectation and use the *instantaneous* product
   `e[n]·x[n-i]` as a cheap, real-time stand-in for the true expectation — this
   instantaneous approximation is exactly what makes it "LMS" rather than a full
   statistical gradient method.

## Why minimizing `e[n]` removes echo and not near-end speech (required argument)

It is tempting to think minimizing `e[n]` is dangerous, since `e[n]` is also the final
output signal — surely the algorithm shouldn't try to drive its own output to zero. The
resolution is a **correlation argument**, not a coincidence:

Write the microphone signal as `d[n] = echo[n] + s[n]` where `echo[n]` is the true echo
component (built from `x[n]` via the physical echo path) and `s[n]` is near-end speech,
which originates from a completely different, independent physical source. Then:

```
e[n] = d[n] - y[n] = s[n] + (echo[n] - y[n])
```

The adaptive filter only has access to `x[n]` to build `y[n]` — it can only ever
construct a signal that is some linear combination of `x[n], x[n-1], …, x[n-N+1]`.
Because `s[n]` comes from a physically independent source, it is **uncorrelated** with
`x[n]` at every lag:

```
E[ s[n] · x[n-i] ] = 0   for all i
```

Now look at the gradient the algorithm actually follows:

```
∂J/∂w_i = -2·E[e[n]·x[n-i]]
        = -2·E[ (s[n] + echo[n] - y[n]) · x[n-i] ]
        = -2·E[s[n]·x[n-i]]  -  2·E[(echo[n]-y[n])·x[n-i]]
        =         0          -  2·E[(echo[n]-y[n])·x[n-i]]
```

The `s[n]` term vanishes identically because of the uncorrelation assumption. **The
gradient the filter follows is mathematically blind to near-end speech** — it only ever
responds to the mismatch between the true echo and the filter's current echo estimate.
Minimizing `E[e[n]²]` therefore converges to a solution that cancels only the
`x[n]`-correlated component of `d[n]` (the echo), and structurally cannot drive `s[n]`
toward zero, however long the filter adapts.

## Why double-talk detection is still needed in practice

The argument above is a **statistical / expected-value** argument: it describes where
the filter converges on average. Plain LMS does not compute a true expectation — it
uses the *instantaneous* product `e[n]·x[n-i]` as a noisy, single-sample stand-in for
`E[e[n]·x[n-i]]`. During a burst of near-end speech, that instantaneous product is not
zero even though its long-run average is — so an individual weight update during
double-talk can still push the filter weights in the wrong direction (verified in an
earlier multi-mic NLMS exploration: without protection, tap mismatch grew to ~26×
versus the true echo path).

This is why a **double-talk detector** is still required, even though the asymptotic
math says speech is never targeted. It runs as software on the ARM side, not as PE
hardware, and its job is to decide — every sample — whether the near-end side is
currently active, using only two inputs it has no way to look inside speech itself: the
far-end reference `x[n]` and the raw microphone signal `d[n]`.

### The detection rule (Geigel algorithm)

An echo is always **attenuated** relative to the original playback — it loses energy
bouncing around the room before reaching the microphone — so in the absence of near-end
speech, the following bound must hold:

```
|echo[n]|  ≤  G · max(|x[n]|, |x[n-1]|, ..., |x[n-W]|)          (G < 1, some room gain)
```

If there *is* no near-end speech, `d[n] = echo[n]`, so `d[n]` must obey the same bound.
The detector simply checks whether that bound has been broken:

```
flag[n] = 1   if   |d[n]|  >  T · max(|x[n]|, ..., |x[n-W]|)
```

If the inequality holds, `d[n]` contains more energy than the echo path could plausibly
have produced from `x[n]` alone — inferred to be near-end speech. This is a **level-based
proxy** for "is the near-end side active," not a literal speech detector: it has no
notion of voice at all, only relative loudness.

### Hangover counter

A raw per-sample `flag[n]` flickers at the edges of speech. A hangover counter holds the
freeze active for a fixed extra duration after the last trigger:

```
counter ← H              if flag[n] = 1
counter ← max(counter-1, 0)   otherwise

freeze[n] = 1   if counter > 0,  else 0
```

`H = 600` samples (75 ms at 8 kHz) is the value adapted from TI SPRA063's
far-end/double-talk/near-end state machine.

### How the freeze gates the update

```
w_i[n+1] = w_i[n] + (1 - freeze[n]) · µ · e[n] · x[n-i]
```

When `freeze[n] = 1`, the entire update term is multiplied by zero — weights simply do
not move that sample, whatever `e[n]` says — protecting the *instantaneous* update from
exactly the corruption case the *statistical* uncorrelation argument above doesn't cover.

### Threshold tuning — an empirical finding worth recording

`T` cannot safely be set to `1.0` ("mic louder than the loudest recent loudspeaker
sample"). Because `echo[n]` is a **sum over many taps** (a convolution, not a single
sample), its instantaneous peaks can exceed the single loudest recent `x[n]` sample even
with **no** near-end speech present at all — measured empirically in the single-mic
software reference model (`aec_single_mic_sim.py`), with `T = 1.0` freezing 88.9% of all
samples (essentially always-on, since near-pure-echo peaks alone routinely cross that
bar).

**Current measured margin is thin and needs attention.** With the present signal
generator (`x` centered at 500 Hz, `s` at 3000 Hz — chosen so the two are audibly
distinguishable in the listening demo, see "Software reference model" below), pure echo
alone now peaks at **~1.371×** of `max(|x_recent|)` — much higher than an earlier
measurement of ~1.08× taken before `x`'s coloring filter was changed. `x[n]`'s own
peak/average statistics feed directly into `echo[n] = h[n] * x[n]`, so changing `x`'s
spectral shape shifted this ratio along with it. At the current `T = 1.4`, that leaves
only about a **2% margin** above the pure-echo peak — far less comfortable than the
margin this section originally described, and closer to false-triggering on echo alone
than is safe. Freeze rate at `T = 1.4` is currently 60.8% of all samples, against 80.2%
actual near-end activity in the test signal (near-end speech is now more prevalent in
this signal set than in the ~50%-active set the original 1.08×/1.4 pairing was tuned
against).

**Open item**: `T` should be re-tuned against the current signal generator — either
raise `T` (e.g. to ~1.6–1.8, restoring a safer margin above the 1.371× pure-echo peak)
or adjust `DTD_WINDOW`/the signal generator's parameters and re-measure. This is exactly
the kind of tuning real Geigel-based systems need in practice, not a sign the algorithm
is wrong — but it should be closed before citing a specific `T` value as final.

## Plain LMS (hardware) vs. NLMS (early exploration only)

**Plain LMS** is the algorithm implemented in RTL, and is also what the current
single-microphone software reference model (`aec_single_mic_sim.py`) uses — its weight
update needs only a multiply-accumulate, no division. **NLMS** (which normalizes the
step size by the input signal's power, `µ / ‖x‖²`) was used only in an earlier,
now-superseded multi-microphone Python exploration, before the project's scope narrowed
to single-microphone AEC; it was useful there for validating the double-talk-protection
concept quickly, but a hardware NLMS implementation would need a divider, which is
disproportionately expensive for the benefit it provides in this application — so it was
never a candidate for the RTL target.

## Software reference model

`aec_single_mic_sim.py` is the current, heavily-commented floating-point reference
implementation of this entire section: signal generation (far-end reference, synthetic
room echo path, independent near-end speech), the Geigel double-talk detector with
hangover counter, and the gated plain-LMS filter above. It exists to let the algorithm be
inspected and validated in software — with real numbers, plots, and audio — before any
of it is committed to RTL, and its ERLE/tap-mismatch output is a first, informal check
that the design behaves as this document claims.

**Signal generation detail**: `x[n]` and `s[n]` are each built by
`generate_speech_like_signal(...)`, which colors independent white noise with a resonant
("formant-ish") filter before applying a burst/pause envelope. `x[n]` and `s[n]` use
*different* formant frequencies (500 Hz and 3000 Hz respectively) — purely so the two
are audibly distinguishable when listened to (two independently-drawn noise signals
colored by the *same* filter are statistically independent but sound identical to a
human ear). This has no effect on the independence assumption the uncorrelation argument
above relies on, since each signal is still built from its own separate white-noise draw
— only the per-signal spectral shaping differs. It does, however, shift the signal
statistics the DTD threshold was tuned against, as noted above.

**Outputs**: alongside the four WAV files (`x_farend_reference.wav`,
`s_nearend_speech.wav`, `d_mic_with_echo.wav`, `e_cancelled_output.wav`) and the three
original plots (waveforms, ERLE, weights-vs-true-path), the script also produces:
- `all_signals_dashboard.png` — every signal in the pipeline (`x`, `s`, `echo`, `d`, `y`,
  `e`, the `freeze` flag, ERLE, and the weight comparison) stacked in one figure sharing
  a common time axis, so cause-and-effect (e.g. `freeze[n]` going high and `e[n]`'s
  behavior) can be traced visually in one place instead of across separate files.
- `before_after_listen_demo.wav` — `x[n]`, `d[n]`, and `e[n]` stitched back-to-back
  (each independently loudness-normalized, separated by a marker beep) into one track,
  so the cancellation effect can be judged by ear without manually switching between
  three separate files.
