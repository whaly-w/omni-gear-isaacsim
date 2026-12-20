"""Generate exact-scale A4 calibration targets (vector PDF, units in mm).

Run: python3 make_targets.py [output_dir]   (needs opencv-contrib 4.6 API and matplotlib)
"""
import sys
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent
OUT.mkdir(parents=True, exist_ok=True)
MM = 1 / 25.4


def page(w, h):
    fig = plt.figure(figsize=(w * MM, h * MM))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, w)
    ax.set_ylim(0, h)
    ax.set_aspect("equal")
    ax.axis("off")
    return fig, ax


def black(ax, x, y, w, h):
    ax.add_patch(Rectangle((x, y), w, h, facecolor="black", edgecolor="none", linewidth=0))


def scale_bar(ax, x, y):
    """A 100 mm ruler to check the print scale."""
    ax.plot([x, x + 100], [y, y], color="black", linewidth=0.6)
    for i in range(0, 101, 10):
        t = 3 if i % 50 == 0 else 1.5
        ax.plot([x + i, x + i], [y, y + t], color="black", linewidth=0.6)
    ax.text(x + 50, y - 3, "Scale check: this line must measure exactly 100 mm", ha="center", va="top",
            fontsize=7)


def save(fig, name):
    fig.savefig(OUT / name, format="pdf")
    plt.close(fig)


# --- Checkerboard: 9 x 7 squares (8 x 6 inner corners), 25 mm, A4 landscape -----------------------
W, H, SQ, NX, NY = 297, 210, 25.0, 9, 7
fig, ax = page(W, H)
x0, y0 = (W - NX * SQ) / 2, (H - NY * SQ) / 2 + 4
for i in range(NX):
    for j in range(NY):
        if (i + j) % 2 == 0:
            black(ax, x0 + i * SQ, y0 + j * SQ, SQ, SQ)
ax.text(W / 2, y0 + NY * SQ + 3, "Checkerboard 9 x 7 squares = 8 x 6 inner corners, square 25 mm  "
        "(cameracalibrator --size 8x6 --square 0.025).  Print at 100% / actual size, A4 landscape.",
        ha="center", va="bottom", fontsize=7)
scale_bar(ax, 15, 10)
save(fig, "checkerboard_8x6_25mm_A4.pdf")

# --- ArUco DICT_4X4_50, ID 0, 100 mm black edge, A4 portrait ---------------------------------------
W, H, SIZE, MID = 210, 297, 100.0, 0
dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
cells = 4 + 2  # 4x4 data bits + 1-cell black border on each side
bits = cv2.aruco.drawMarker(dictionary, MID, cells)  # one pixel per cell
cell = SIZE / cells
fig, ax = page(W, H)
x0, y0 = (W - SIZE) / 2, (H - SIZE) / 2 + 15
for r in range(cells):
    for c in range(cells):
        if bits[r, c] == 0:
            black(ax, x0 + c * cell, y0 + (cells - 1 - r) * cell, cell, cell)
# Cut guide: keep at least one cell (16.7 mm) of white around the marker.
q = cell
ax.add_patch(Rectangle((x0 - q, y0 - q), SIZE + 2 * q, SIZE + 2 * q, facecolor="none",
                       edgecolor="0.6", linewidth=0.4, linestyle=(0, (2, 2))))
ax.text(W / 2, y0 - q - 6, f"ArUco DICT_4X4_50, ID {MID}, black edge {SIZE:.0f} mm  (marker_size 0.10)",
        ha="center", va="top", fontsize=9)
ax.text(W / 2, y0 - q - 12, "Print at 100% / actual size. Measure the black edge with calipers and use that "
        "value. Cut on the dashed line or outside it: keep the white border.", ha="center", va="top",
        fontsize=7)
scale_bar(ax, (W - 100) / 2, 25)
save(fig, "aruco_4x4_50_id0_100mm_A4.pdf")
print("written to", OUT)
