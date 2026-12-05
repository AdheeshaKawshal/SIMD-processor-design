"""Draws tiling.png: how one result tile of a 256 x 256 matrix multiplication is formed from 64 x 64 tiles."""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
NT = 4                                              # tiles per side
I, J = 1, 2                                         # the result tile that is shown

fig, ax = plt.subplots(figsize=(10, 3.9))


def matrix(x0, title, marked, colour):
    for r in range(NT):
        for c in range(NT):
            text = marked.get((r, c))
            ax.add_patch(Rectangle((x0 + c, NT - 1 - r), 1, 1, facecolor=colour if text else "white",
                                   edgecolor="black", linewidth=1.0))
            if text:
                ax.text(x0 + c + 0.5, NT - 0.5 - r, text, ha="center", va="center", fontsize=11)
    ax.text(x0 + NT / 2, NT + 0.25, title, ha="center", va="bottom", fontsize=12)


matrix(0.0, "A (256 × 256)", {(I, k): f"$A_{{{I}{k}}}$" for k in range(NT)}, "#cfe2f3")
matrix(5.2, "B (256 × 256)", {(k, J): f"$B_{{{k}{J}}}$" for k in range(NT)}, "#d9ead3")
matrix(10.4, "C = A × B (256 × 256)", {(I, J): f"$C_{{{I}{J}}}$"}, "#fce5cd")
ax.text(4.6, NT / 2, "×", ha="center", va="center", fontsize=18)
ax.text(9.8, NT / 2, "=", ha="center", va="center", fontsize=18)

formula = " + ".join(f"$A_{{{I}{k}}}B_{{{k}{J}}}$" for k in range(NT))
ax.text(7.2, -0.55, f"One result tile:   $C_{{{I}{J}}}$ = {formula}        (each tile is 64 × 64)",
        ha="center", va="center", fontsize=12)

ax.set_xlim(-0.2, 14.6)
ax.set_ylim(-1.0, NT + 0.8)
ax.set_aspect("equal")
ax.axis("off")
fig.savefig(os.path.join(HERE, "tiling.png"), dpi=200, bbox_inches="tight")
print("wrote tiling.png")
