"""
Export the Q1.15 AEC test data from the existing Python model, for the C model.

It runs ../SIMD_AEC/AEC/aec_single_mic_sim_fixedpoint.py WITHOUT editing it (the file is only read).
With --taps N the line "FILTER_TAPS = 32" is replaced in memory before the script runs, so other tap
counts can be exported too.

Saved as plain integers / floats in ./data (32 taps) or ./data<N> :

    x_q.txt  d_q.txt     inputs, Q1.15 integers (value * 32768)
    freeze.txt           double-talk freeze flag per sample (0/1)
    y_mit.txt e_mit.txt  golden filter output y[n] and error / output e[n] (Q1.15 integers)
    w_mit.txt            golden final weights (Q1.15 integers)
    h_true.txt           true echo path (float)
    echo.txt             true echo component of d[n] (float, before quantisation)
    params.txt           N, TAPS, PE_COUNT, MU_Q15 and the metrics Python printed

The Python script writes its own plots / WAV files into its working directory, so it runs from
./py_scratch/taps<N>/ (git-ignored) and nothing lands in SIMD_AEC/.

Run:  python export_golden.py [--taps 32]
"""
import argparse
import os

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--taps", type=int, default=32, help="filter length (default 32, as in the Python script)")
args = ap.parse_args()

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.normpath(os.path.join(HERE, "..", "SIMD_AEC", "AEC", "aec_single_mic_sim_fixedpoint.py"))
SCRATCH = os.path.join(HERE, "py_scratch", f"taps{args.taps}")
DATA = os.path.join(HERE, "data" if args.taps == 32 else f"data{args.taps}")

os.makedirs(SCRATCH, exist_ok=True)
os.makedirs(DATA, exist_ok=True)

with open(SRC, "r", encoding="utf-8") as f:
    source = f.read()

if args.taps != 32:
    assert source.count("FILTER_TAPS = 32") == 1, "cannot find the FILTER_TAPS line to patch"
    source = source.replace("FILTER_TAPS = 32", f"FILTER_TAPS = {args.taps}")

os.chdir(SCRATCH)
print(f"running {SRC} with {args.taps} taps (outputs in {SCRATCH})")
g = {"__name__": "__main__", "__file__": SRC}
exec(compile(source, SRC, "exec"), g)


def to_q15_int(arr, name):
    """Q1.15 values -> integers. They are already on the grid, so this must be exact."""
    arr = np.asarray(arr, dtype=np.float64)
    ints = np.round(arr * 32768.0)
    err = np.max(np.abs(ints / 32768.0 - arr))
    if err > 1e-12:
        raise SystemExit(f"{name}: values are not on the Q1.15 grid (max error {err})")
    if ints.min() < -32768 or ints.max() > 32767:
        raise SystemExit(f"{name}: value outside the 16-bit range")
    return ints.astype(np.int64)


def save_int(name, arr):
    np.savetxt(os.path.join(DATA, name), arr, fmt="%d")


save_int("x_q.txt", to_q15_int(g["x_q"], "x_q"))
save_int("d_q.txt", to_q15_int(g["d_q"], "d_q"))
save_int("freeze.txt", g["freeze"].astype(np.int64))
save_int("y_mit.txt", to_q15_int(g["y_mit"], "y_mit"))
save_int("e_mit.txt", to_q15_int(g["e_mit"], "e_mit"))
save_int("w_mit.txt", to_q15_int(g["w_mit"], "w_mit"))
np.savetxt(os.path.join(DATA, "h_true.txt"), g["h_true"], fmt="%.17g")
np.savetxt(os.path.join(DATA, "echo.txt"), g["echo"], fmt="%.17g")

mu_q15 = int(round(g["mu_q"] * 32768.0))
assert abs(mu_q15 / 32768.0 - g["mu_q"]) < 1e-15

params = {
    "N": g["N"],
    "FS": g["FS"],
    "TAPS": g["FILTER_TAPS"],
    "PE_COUNT": g["PE_COUNT"],
    "MU_Q15": mu_q15,
    "DTD_THR_NUM": int(round(g["DTD_THRESHOLD"] * 1000)),   # threshold as a ratio num / 1000
    "DTD_THR_DEN": 1000,
    "DTD_WINDOW": g["DTD_WINDOW"],
    "DTD_HANGOVER": g["DTD_HANGOVER"],
    "PY_TAP_MISMATCH_MIT": repr(float(g["mismatch_mit"])),
    "PY_ERLE_MIT_FINAL": repr(float(g["final_second_erle"](g["erle_mit"]))),
    "PY_TAP_MISMATCH_FLOAT": repr(float(g["mismatch_float"])),
    "PY_ERLE_FLOAT_FINAL": repr(float(g["final_second_erle"](g["erle_float"]))),
}
with open(os.path.join(DATA, "params.txt"), "w") as f:
    for k, v in params.items():
        f.write(f"{k} {v}\n")

print("\nexported to", DATA)
for k, v in params.items():
    print(f"  {k} = {v}")
