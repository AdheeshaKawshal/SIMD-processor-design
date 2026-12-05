"""Writes benchmark_speedup.png and ../benchmark_table.tex from the board's serial output
(operation benchmark, ARM compiled without optimisation)."""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
VEC, MAT = [16, 64, 256, 1024, 4096], [4, 8, 16, 32, 64]
TRN = MAT + [128]                                   # transpose sizes

# per size: (ARM, SIMD run, SIMD total) in ns
DATA = {
    "VADD":   [(947, 4110, 11767), (3204, 4787, 13110), (12232, 6853, 18181), (48342, 14643, 38004), (193116, 45262, 116719)],
    "VSUB":   [(968, 4113, 11764), (3199, 4780, 13103), (12227, 6852, 18179), (48338, 14643, 38006), (193097, 45261, 116721)],
    "VMUL":   [(985, 4114, 11765), (3251, 4790, 13113), (12425, 6848, 18174), (49128, 14643, 38003), (196237, 45265, 116724)],
    "VMUL.S": [(824, 4110, 11761), (2809, 4786, 12862), (10655, 6825, 16697), (42040, 14640, 31713), (167896, 45246, 91092)],
    "VDOT":   [(1171, 4376, 12036), (4192, 4461, 12672), (16303, 5473, 16096), (64762, 9215, 29513), (258655, 24763, 83704)],
    "MADD":   [(1116, 4786, 13109), (3614, 5803, 15122), (13294, 6850, 18177), (51154, 14644, 38005), (196970, 45278, 116737)],
    "MSUB":   [(1176, 4788, 13111), (3727, 5803, 15121), (13738, 6856, 18183), (52055, 14645, 38005), (200337, 45282, 116740)],
    "MMUL":   [(5637, 5153, 13476), (37211, 7163, 16483), (297189, 12263, 23589), (2304382, 55674, 79036), (18746834, 373009, 444470)],
    "MTRANS": [(857, 5814, 11928), (3017, 7857, 14565), (11911, 11906, 19819), (46173, 34711, 49822), (182044, 126856, 170743),
               (729386, 495621, 654626)],
}


def figure():
    fig, axes = plt.subplots(1, 2, figsize=(9, 3.8))
    groups = [(axes[0], ["VADD", "VSUB", "VMUL", "VMUL.S", "VDOT"], VEC, [str(s) for s in VEC],
               "(a) Vector operations", "elements"),
              (axes[1], ["MADD", "MSUB", "MMUL", "MTRANS"], TRN, [f"{s}x{s}" for s in TRN],
               "(b) Matrix operations", "matrix size")]
    for ax, ops, sizes, labels, title, xlabel in groups:
        for op, marker in zip(ops, "os^Dv"):
            ax.plot(range(len(DATA[op])), [a / t for a, _, t in DATA[op]], marker=marker, markersize=4, label=op)
        ax.axhline(1, color="black", linestyle="--", linewidth=0.8)
        ax.set_yscale("log")
        ax.set_xticks(range(len(sizes)), labels, fontsize=8)
        ax.set_title(title, fontsize=10)
        ax.set_xlabel(xlabel)
        ticks = [0.1, 0.3, 1, 3] if ax is axes[0] else [0.1, 1, 10, 50]
        ax.set_yticks(ticks, [str(t) for t in ticks])
        ax.minorticks_off()
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    axes[0].set_ylabel("speed-up over the ARM")
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "benchmark_speedup.png"), dpi=200)


def table():
    lines = [r"{\renewcommand{\arraystretch}{1.15}", r"\begin{longtable}{|l|r|r|r|r|r|}", r"\hline",
             r"\textbf{Operation} & \textbf{Size} & \textbf{ARM ($\mu$s)} & \textbf{SIMD run ($\mu$s)} & "
             r"\textbf{SIMD total ($\mu$s)} & \textbf{Speed-up} \\ \hline", r"\endhead"]
    for op, rows in DATA.items():
        matrix = op.startswith("M")
        for size, (a, r, t) in zip(TRN if matrix else VEC, rows):
            label = rf"${size} \times {size}$" if matrix else str(size)
            lines.append(rf"\texttt{{{op}}} & {label} & {a / 1000:.2f} & {r / 1000:.2f} & {t / 1000:.2f} & "
                         rf"{a / t:.2f} \\ \hline")
    lines += [r"\caption{Measured execution times on the Zybo Z7-10 (ARM code compiled without optimisation).}",
              r"\label{tab:benchmark}", r"\end{longtable}}"]
    with open(os.path.join(HERE, "..", "benchmark_table.tex"), "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    figure()
    table()
    print("written benchmark_speedup.png and benchmark_table.tex")
