"""Writes benchmark_speedup.png and ../benchmark_table.tex from the board's serial output
(operation benchmark, ARM compiled without optimisation)."""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
VEC, MAT = [16, 64, 256, 1024, 4096], [4, 8, 16, 32, 64]

# per size: (ARM, SIMD run, SIMD total) in ns
DATA = {
    "VADD":   [(933, 3768, 11414), (3189, 4789, 13116), (12217, 6839, 18170), (48327, 15662, 39024), (192985, 50158, 121614)],
    "VSUB":   [(969, 3767, 11412), (3200, 4787, 13114), (12228, 6843, 18176), (48338, 15660, 39020), (192993, 50170, 121623)],
    "VMUL":   [(978, 3767, 11412), (3246, 4786, 13109), (12422, 6839, 18171), (49123, 15660, 39020), (193170, 50159, 121613)],
    "VMUL.S": [(816, 3767, 11413), (2804, 4786, 12840), (10651, 6879, 16744), (42035, 15666, 32727), (167081, 50018, 95864)],
    "VDOT":   [(1163, 4100, 11742), (4184, 4257, 12471), (16299, 5460, 16087), (64751, 10235, 30533), (258725, 29599, 88540)],
    "MADD":   [(1114, 4785, 13100), (3608, 5478, 14793), (13101, 6840, 18171), (50500, 15661, 39024), (197012, 50174, 121627)],
    "MSUB":   [(1172, 4788, 13117), (3723, 5477, 14793), (14333, 6839, 18170), (53208, 15660, 39020), (202671, 50174, 121626)],
    "MMUL":   [(5537, 4819, 13134), (37525, 6833, 16148), (295301, 11932, 23267), (2394774, 55410, 78770), (18678154, 372679, 444158)],
}


def figure():
    fig, axes = plt.subplots(1, 2, figsize=(9, 3.8))
    groups = [(axes[0], ["VADD", "VSUB", "VMUL", "VMUL.S", "VDOT"], VEC, [str(s) for s in VEC],
               "(a) Vector operations", "elements"),
              (axes[1], ["MADD", "MSUB", "MMUL"], MAT, [f"{s}x{s}" for s in MAT],
               "(b) Matrix operations", "matrix size")]
    for ax, ops, sizes, labels, title, xlabel in groups:
        for op, marker in zip(ops, "os^Dv"):
            ax.plot(range(len(sizes)), [a / t for a, _, t in DATA[op]], marker=marker, markersize=4, label=op)
        ax.axhline(1, color="black", linestyle="--", linewidth=0.8)
        ax.set_yscale("log")
        ax.set_xticks(range(len(sizes)), labels)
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
             r"\textbf{SIMD total ($\mu$s)} & \textbf{Speed-up} \ \hline", r"\endhead"]
    for op, rows in DATA.items():
        matrix = op.startswith("M")
        for size, (a, r, t) in zip(MAT if matrix else VEC, rows):
            label = rf"${size} \times {size}$" if matrix else str(size)
            lines.append(rf"\texttt{{{op}}} & {label} & {a / 1000:.2f} & {r / 1000:.2f} & {t / 1000:.2f} & "
                         rf"{a / t:.2f} \ \hline")
    lines += [r"\caption{Measured execution times on the Zybo Z7-10 (ARM code compiled without optimisation).}",
              r"\label{tab:benchmark}", r"\end{longtable}}"]
    with open(os.path.join(HERE, "..", "benchmark_table.tex"), "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    figure()
    table()
    print("written benchmark_speedup.png and benchmark_table.tex")
