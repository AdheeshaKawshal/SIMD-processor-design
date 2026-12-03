# sw_aec: Q1.15 LMS and double-talk detector in C, checked against the Python model

A bit-accurate C model of the single-microphone AEC (plain LMS in Q1.15, plus the Geigel double-talk detector),
compared with `SIMD_AEC/AEC/aec_single_mic_sim_fixedpoint.py` ("fixed, mitigated" variant).
The Python script is never edited.

| File | Job |
|---|---|
| `export_golden.py` | runs the Python fixed-point model and saves its inputs and golden results to `data/` (`--taps N` patches the tap count in memory and writes `data<N>/`) |
| `fixed.h` | `shr_round` (shift with rounding, half even or half up) and `sat16` |
| `lms.h`, `lms.c` | the filter: dot product in chunks of 4 lanes into a wide accumulator, narrowed once; `g = mu*e` optionally narrowed; weight update summed wide and narrowed once |
| `dtd.h`, `dtd.c` | the double-talk detector, integer only (`T = thr_num / thr_den`, window maximum over a ring buffer, hangover counter) |
| `main_pc.c` | PC test: reads `data/`, runs detector and filter, compares with the golden results, prints metrics and numeric events |
| `test_round.c` | unit test of the rounding function |
| `make_header.py` | writes `arm/aec_test_data.h` (first N samples of x, d and the golden e) for the ARM test |
| `arm/main_arm.c` | bare-metal ARM test: runs detector and filter on the header data, checks every `e[n]`, times each sample |

Generated and git-ignored: `data*/`, `py_scratch/` (the Python script's own plots and WAV files), `arm/aec_test_data.h`, `*.exe`.

## Run on the PC

```
python export_golden.py                       # 32 taps, about 30 s
python export_golden.py --taps 256            # about 90 s
gcc -std=c11 -O2 -Wall -Wextra -o lms_pc.exe main_pc.c lms.c dtd.c -lm
./lms_pc.exe                                  # half even, g whole, Python's freeze flags: bit-exact with Python
./lms_pc.exe --dtd                            # the filter driven by the C detector instead
./lms_pc.exe --round up --gshift 15 --brief   # half up, g narrowed to Q1.15, one line
./lms_pc.exe --data data256
gcc -std=c11 -Wall -Wextra -o test_round.exe test_round.c && ./test_round.exe
```

On this machine `gcc` is the one bundled with Vitis, which is not on the PATH:
`C:\Xilinx\Vitis\2024.2\tps\mingw\10.0.0\win64.o\nt\bin`.

## Run on the ARM (Zybo Z7)

```
python make_header.py                         # 8000 samples of the 32-tap data into arm/aec_test_data.h
```

In Vitis, create a standalone application and add `arm/main_arm.c`, `lms.c`, `dtd.c`, `lms.h`, `dtd.h`, `fixed.h` and
`arm/aec_test_data.h`, with `sw_aec` on the include path. `lms.c` uses `calloc`, so the heap must hold
`2 x taps x 2` bytes (1 KB at 256 taps), which the default 8 KB covers. The program prints the number of outputs that
differ from the golden values, the average and worst time per sample against the 125 us budget (8 kHz), and PASS or FAIL.

`main_arm.c` ends in `while (1);`, as bare-metal programs do. Run on the PC with stub headers it never exits.

## Arithmetic

| Value | Format | Narrowing |
|---|---|---|
| x, d, w, y, e | Q1.15 (`int16_t`) | |
| `y` | dot product accumulates in Q2.30 (`int64_t`, 30 to 31 bits used) | shift 15, round, saturate |
| `e` | `d - y` | saturate |
| `g = mu * e` | Q30 | `--gshift N` drops N bits (0 = whole, 15 = Q1.15) |
| weight update | `w` aligned to `g * x`, summed wide (45 bits with g whole, 30 bits with `--gshift 15`) | shift `30 - N`, round, saturate |

With `--gshift 0` and half-even rounding the model equals the Python "mitigated" variant exactly.

## Metrics

| Name | Meaning |
|---|---|
| tap mismatch | `|w - h| / |h|`. A poor yardstick here: the input is narrowband (condition number of its autocorrelation about 41,000), so the slow taps never converge. |
| orig ERLE | `power(d) / power(e)`, the Python metric. Capped by the near-end speech inside `d` (a perfect canceller would score only 2.86 dB at 32 taps). |
| echo ERLE | `power(echo) / power(echo - y)`, the echo actually removed. Needs the true echo, exported as `echo.txt`. |

## Results (mu = 655/32768, 48,000 samples)

| Check | 32 taps | 256 taps |
|---|---|---|
| detector flags differing from Python | 0 of 48,000 | 0 of 48,000 |
| y, e, final weights, half even, g whole | bit-exact | bit-exact |
| same, filter driven by the C detector | bit-exact | bit-exact |
| ARM program logic, first 8000 samples | 0 differ | 0 differ |

| Rounding / `g` | Echo ERLE, 32 taps | Echo ERLE, 256 taps |
|---|---|---|
| half even, `g` whole (reference) | 14.80 dB | 15.64 dB |
| half up, `g` whole | 14.80 dB | 15.64 dB (ties occur, outputs differ sample by sample) |
| half even, g to Q1.15 | 14.81 dB (0.7% of `g` become 0) | 15.63 dB (1.3% become 0) |
| half even, g to 10 fractional bits | 14.73 dB (18% become 0) | 15.50 dB (31% become 0) |

Other numbers: no saturation of `y`, `e` or `w` in any run; about 12% (32 taps) to 18% (256 taps) of the non-zero
weight updates round away to nothing, with no visible cost in echo ERLE.

## Real audio instead of synthetic noise

`make_audio_data.py` builds the test data from two real recordings and writes the same files as `export_golden.py`
(into `data_audio<taps>/`), plus its own independent Python reference of the Q1.15 filter and detector (golden `y`, `e`,
`w`) and listening WAVs in `wav/`. Audio sources and generated data are git-ignored.

Sources used (public domain, LibriVox readings on the Internet Archive,
[Short Poetry Collection 160](https://archive.org/details/spc160_1610_librivox), 64 kbps MP3):

| Role | File | Length |
|---|---|---|
| far end `x[n]` | `spc160_autumn_ik_64kb.mp3`, "Autumn" | 81 s |
| near end `s[n]` | `spc160_crossofsnow_wt_64kb.mp3`, "The Cross of Snow" | 77 s |

```
mkdir -p audio_src/far audio_src/near
curl -L -o audio_src/far/autumn_ik_64kb.mp3  https://archive.org/download/spc160_1610_librivox/spc160_autumn_ik_64kb.mp3
curl -L -o audio_src/near/crossofsnow_wt_64kb.mp3 https://archive.org/download/spc160_1610_librivox/spc160_crossofsnow_wt_64kb.mp3
ffmpeg -i audio_src/far/autumn_ik_64kb.mp3 -ac 1 -ar 8000 -c:a pcm_s16le audio_src/far/far_8k.wav
ffmpeg -i audio_src/near/crossofsnow_wt_64kb.mp3 -ac 1 -ar 8000 -c:a pcm_s16le audio_src/near/near_8k.wav
python make_audio_data.py --taps 64           # data_audio64/
python make_audio_data.py --taps 256          # data_audio256/
./lms_pc.exe --data data_audio64 --dtd --out-e data_audio64/e_c.txt
```

Test signal: 60 s at 8 kHz. The far end talks alone for the first 20 s, then the near-end voice joins (double-talk).
Simulated room: 256 taps, 3 ms delay, decay 400/s, noise sigma 0.003. Settings are options of the script.

Detector floor: real speech has pauses where `max|x|` is close to zero, and then even the microphone noise exceeds
`1.4 * max|x|`. Without a floor the detector froze 36% of the samples while only the far end was talking; with a floor of
0.01 (`--dtd-floor`, 328 in Q1.15 units) it freezes none. The floor is a new optional `dtd_init` argument (default 0, so
the earlier synthetic-data results are unchanged).

Results, mu = 0.02. **The C model is bit-exact against the Python reference on both**: 0 of 480,000 `y[n]` and `e[n]`
differ, all final weights equal, and all 480,000 detector flags equal.

| Filter taps | Echo cancelled, far end alone (last second before 20 s) | Echo cancelled, end of run (double-talk) |
|---|---|---|
| 64 | 19.78 dB | 15.02 dB |
| 256 | 21.14 dB | 12.49 dB |

Q1.15 against an unquantized float filter on the same signals, and the effect of keeping the weights at higher
precision (Python experiments; the C model does not implement the wide weights):

| | 64 taps, far end alone / end | 256 taps, far end alone / end |
|---|---|---|
| float filter | 20.32 / 16.38 dB | 22.22 / 13.84 dB |
| Q1.15, 16-bit weights (what the C model does) | 19.78 / 15.02 dB | 21.14 / 12.49 dB |
| weights with 19 fraction bits (4 extra), top 16 bits multiplied | 20.30 / 16.14 dB | 22.20 / 13.75 dB |
| weights with 23 fraction bits | 20.32 / 16.16 dB | 22.22 / 13.77 dB |

On real speech about 87% of the tap updates are smaller than one Q1.15 step and round away to nothing (12 to 18% on the
synthetic noise), which costs 0.5 to 1.4 dB against float. Keeping the weights with a few extra low bits, and
multiplying only their top 16 bits in the dot product, recovers almost all of it. `--gshift 15` (g narrowed to Q1.15)
costs under 0.1 dB, and round half up is within 0.03 dB of half even, as before.

A short study on the 64-tap data (Python, float-free Q1.15 reference) also showed that in this test, never freezing at all
gave the best result at the end (17.0 dB against 15.0 dB with the detector). With a small `mu` and a static room, plain
LMS tolerates the near-end speech; this may change with a larger `mu`, a louder near end or a changing room.

## Step size sweep (real audio)

Echo cancelled in dB, "far end alone / end of run". The Q1.15 column is the C model (`--mu N`, N = mu * 32768); the
Python Q1.15 run gave the same numbers to two decimals at every step size. Float and wide weights (19 fraction bits) are
Python experiments.

| mu | 64 taps: float | 64 taps: Q1.15 (C) | 64 taps: wide weights | 256 taps: float | 256 taps: Q1.15 (C) | 256 taps: wide weights |
|---|---|---|---|---|---|---|
| 0.005 | 17.28 / 13.56 | 16.42 / 12.55 | 17.23 / 13.34 | 18.10 / 10.47 | 14.57 / 9.16 | 18.03 / 10.26 |
| 0.01 | 18.53 / 15.02 | 17.88 / 13.75 | 18.50 / 14.76 | 19.73 / 12.49 | 17.99 / 10.63 | 19.68 / 12.30 |
| 0.02 | 20.32 / 16.38 | 19.78 / 15.02 | 20.30 / 16.14 | 22.22 / 13.84 | 21.14 / 12.49 | 22.20 / 13.75 |
| **0.05** | 23.15 / **17.36** | 22.60 / **16.22** | 23.14 / 17.13 | 27.01 / 10.83 | 26.21 / 10.21 | 26.99 / 10.81 |
| 0.1 | 24.71 / 16.59 | 24.46 / 16.11 | 24.71 / 16.44 | 29.98 / 8.57 | 29.20 / 8.17 | 29.97 / 8.56 |
| 0.2 | 25.60 / 14.04 | 25.49 / 13.88 | 25.60 / 13.99 | diverges (float) | 21.46 / 2.87 | 21.62 / 2.91 |

- A larger step converges faster (far end alone keeps improving up to 0.1 to 0.2) but is disturbed more by the near-end
  voice (the end-of-run figure peaks and then falls): best around 0.05 at 64 taps, and 0.02 at 256 taps.
- The loss of Q1.15 against float shrinks as the step grows (share of updates rounded away: 95% at 0.005, 87% at 0.02,
  62% at 0.2) and is largest at small steps and long filters (3.5 dB at 256 taps, mu 0.005). Wide weights stay within
  about 0.1 to 0.25 dB of float everywhere.
- At 256 taps and mu = 0.2 the float filter diverges (overflow); the Q1.15 filter saturates and stays bounded, but is poor.
- mu = 0.02 (the value used in the Python models) is not the best here: at 64 taps mu = 0.05 gives about 1.2 dB more
  at the end and 2.8 dB more while the far end talks alone.

## Residual echo: variable step size and suppressor (ARM-side, filter untouched)

Listening to the outputs, the leftover echo is audible at the start and whenever the near end is silent. Two additions,
both off by default (so the bit-exact results above are unchanged); the filter arithmetic is not modified:

- **Step size schedule** (`--mu-init N --mu-ramp SECONDS`): the ARM sets `mu` per sample, falling linearly from `N/32768`
  to the final `mu` (`--mu`) over the given time.
- **Residual echo suppressor** (`--suppress`, `suppress.h/c`, `--out-sup FILE` for its output): compares the smoothed
  power of the output `e` with that of the echo estimate `y`. If `e` is more than 12 dB below `y` (only leftover echo
  and noise), the gain falls to 0.63 (-4 dB) over 50 ms. If not (the near-end voice is in `e`), the gain returns to 1 within 5 ms.
  Options `--sup-low N` (lowest gain, Q1.15) and `--sup-ratio N` change the depth and the threshold.

**The depth matters.** The first version cut by 20 dB and made the waveform look rough: the leftover echo is only a few
dB above the microphone's own noise, so a deep cut pushed the output below that noise whenever the far end talked, and the
noise came back during its pauses (the hiss "breathes"). Measured as the standard deviation of the 10 ms output level
while the far end talks and pauses (6 to 20 s): no suppressor 2.4 dB, -20 dB 9.3 dB, -10 dB 4.7 dB, -6 dB 3.1 dB,
**-4 dB 2.5 dB**, -3 dB 2.3 dB. The -20 dB version also cut 11% of the soft near-end speech frames by more than 6 dB;
-4 dB cuts none.

Output level in dBFS while only the far end talks (64 taps, final `mu = 0.05`; the microphone's own noise is -50.5):

| | 0 to 2 s | 2 to 4 s | 10 to 20 s |
|---|---|---|---|
| fixed `mu = 0.05` | -41.0 | -46.0 | -47.5 |
| `mu` 0.2 falling to 0.05 over 4 s | -44.0 | -46.9 | -47.8 |
| the same plus suppressor (-4 dB) | **-45.4** | **-49.4** | **-50.3** |

Near-end voice after 20 s, measured where it is speaking above -40 dBFS (86% of its 20 ms frames): similarity to the
clean voice (SDR) 16.7 dB with and without the suppressor. Most of the improvement at the start comes from the step
size schedule; the suppressor adds 1 to 3 dB.

Not tested: the near-end voice talking during the first seconds, when the step size is still large; other rooms and
voices. Listening files: `make_listening.py` writes `listening/` (git-ignored) with `README.txt`.

## Echo during double-talk: detector, 32-bit weights, two filters (fixed mu = 0.05, 64 taps)

With the original setup the leftover echo was about 10 dB louder after the near-end voice joined (-40.5 dBFS against
-50.2 before), because the detector (threshold 1.4) almost never recognised the near end in this room and the weights
were disturbed. New options of `main_pc` (all off by default, so the bit-exact results above are unchanged):

| Option | What it does |
|---|---|
| `--dtd-thr N` / `--dtd-win N` / `--dtd-hang N` | detector threshold (x1000), window and hangover (samples) |
| `--wide F` | keep the weights with F fraction bits (e.g. 23, a 32-bit value); the dot product multiplies their top 16 bits |
| `--dual` | foreground / background filters (`dual.h/c`); `--dual-pct N` copy threshold in percent (default 60), `--dual-shift N` error power smoothing (default 10), `--dual-always` lets the background filter adapt even when frozen |

`make_listening.py` runs the C model once per method on `data_audio64_t07` (its Python reference uses the retuned
detector and `mu = 0.05`, and the C model is bit-exact against it) and writes one WAV per method into `listening/`:

| Method | Leftover echo, dBFS: far end alone (5-20 s) | both talking (20-60 s) | where the near end talks | Near-end similarity SDR |
|---|---|---|---|---|
| A baseline, old detector | -50.2 | -40.5 | -38.0 | 16.7 dB |
| B retuned detector (T 0.7, window 400) | -48.6 | -45.0 | -43.3 | 21.0 dB |
| C B + 32-bit weights | -48.8 | -45.1 | -43.3 | 21.0 dB |
| D C + suppressor (-4 dB) | -48.8 | -45.1 | -43.3 | 21.0 dB |
| E two filters | -47.4 | -50.0 | -50.2 | 25.8 dB |
| F E + 32-bit weights | -47.6 | -50.4 | -50.5 | 25.9 dB |
| G F + suppressor | -47.6 | -50.4 | -50.5 | 25.8 dB |

(The microphone's own noise is -50.5 dBFS, so -50.4 is at the noise floor.)

- The detector retune gives 4.5 dB in double-talk and costs 1.6 dB while the far end talks alone (the filter is frozen
  on 47% of those samples). Its threshold depends on the room's echo level.
- The two-filter scheme gives another 5 dB. The background filter adapts (frozen by the detector); the foreground
  filter that makes the output only takes its weights when the background error power falls below 60% of its own
  (about 11 copies in 60 s). Letting the background filter always adapt is worse (-42.2 dBFS): it gets disturbed and
  its disturbed weights get copied. A threshold of 50 to 60% and smoothing 2^10 gave the best results; faster
  smoothing copies disturbed weights, and a threshold of 20 to 30% slows the start.
- 32-bit weights add only 0.1 to 0.4 dB once the two-filter scheme is used; the suppressor adds 2.4 dB of output level
  while the far end alone talks and nothing else. Output roughness (std of the 10 ms level, 6 to 20 s): A 2.6, B 3.2,
  E 3.5, G 3.2 dB.
- The cost of the two-filter scheme is two dot products and one weight update per sample.

## Does the filter really cancel the echo? Echo scaling and white-noise tests

Baseline filter (old detector, fixed `mu = 0.05`, 64 taps), real audio. `make_audio_data.py --echo-scale k` multiplies the
echo by `k` and leaves the far-end voice, near-end voice and noise unchanged; each dataset has its own Python reference and
the C model is bit-exact against it for every `k`. While only the far end talks (5 to 20 s; the microphone's noise floor
is -50.5 dBFS):

| Echo scale | Echo in mic (dB) | Leftover echo, Q1.15 C (dBFS) | float | Cancellation Q1.15 / float (dB) |
|---|---|---|---|---|
| 1 | -27.0 | -50.2 | -50.5 | 23.3 / 23.6 |
| 0.5 | -33.0 | -56.1 | -56.5 | 23.1 / 23.5 |
| 0.25 | -39.0 | -61.6 | -62.1 | 22.6 / 23.1 |
| 0.125 | -45.0 | -66.2 | -66.8 | 21.2 / 21.8 |
| 0.0625 | -51.1 | -69.2 | -69.7 | 18.1 / 18.6 |
| 0.03125 | -57.1 | -70.4 | -70.8 | 13.3 / 13.8 |
| 0 (none) | none | -70.8 | -71.3 | - |

- Each halving of the echo lowers the leftover by about 6 dB (5.9, 5.5, 4.6 dB) until it reaches a floor of about
  -70 dBFS, so the filter cancels the echo (it is linear in the echo level). The floor also exists in float, so it is
  the adaptation noise of the weights, not quantization. Q1.15 stays within 0.3 to 0.5 dB of float at every level.
- With **no echo at all** the filter must not add anything. While the far end talks alone it adds -70.8 dBFS (nothing
  audible). While the near-end voice talks, the baseline invents an "echo" of **-41.2 dBFS** (peaks of 5875 steps, 0.18
  of full scale), because the near-end voice keeps moving the weights. This is the echo heard during double-talk.
  Retuned detector: -42.4 dBFS. Two filters (E) and two filters + 32-bit + suppressor (G): exactly 0 (the foreground
  filter never copies weights, and the output equals the microphone).
- White-noise far end, no near-end voice, no microphone noise (`make_whitenoise_data.py`, 20 s, 256 taps, `mu = 0.05`,
  the echo path is a 256-tap room): the C filter, bit-exact against Python, cancels the echo by **55.8 dB** and its weights
  are within -56 dB of the true room response (64 taps with a 64-tap room: 57.2 dB, -57.2 dB). The limit is the Q1.15
  resolution of the weights.
- WAV files for three echo levels: `make_echo_test_wavs.py` writes `listening_echo_test/`.

## Not verified

The C model has now been run on all four datasets (synthetic 32 and 256 taps, real audio 64 and 256 taps) and is
bit-exact on each, with the detector flags also identical. (For a while the Windows Application Control policy on the
development laptop blocked newly built executables; they ran again later, built with the Strawberry Perl gcc 13.2. The
cause of the block and of its lifting were not investigated.)

The ARM program has not been run on the board. Its logic was checked on the PC with stub Xilinx headers (before the
detector floor was added); the 32-bit ARM compiler's syntax and `-Wconversion` check was repeated after the change. Its logic runs bit-exact on the PC (with stub Xilinx headers), and all
three ARM-side files pass the ARM compiler's syntax and `-Wconversion` check, but the full ARM build could not be done
here (the Vitis install is missing the assembler), and the timing per sample is only measured on the board.
