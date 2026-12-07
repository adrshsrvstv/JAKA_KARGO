#!/usr/bin/env python3
"""Diagram of study A's shell peeling (peel() in kargo50_reachability.py) on a 2-D toy grid.

The toy runs the same algorithm as the real study: occupied voxels from FK, outer shell = occupied voxels
touching empty space connected to the grid border, check the shell, delete failures, repeat."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "slides" / "kargo50_peel_algorithm.png"

INK, INK2 = "#191919", "#5b6578"
BLUE, ORANGE, GREEN, YELLOW = "#257de0", "#f47230", "#00b894", "#f2a600"
PALE_BLUE, PALE_ORANGE, GRID = "#cfe2f8", "#fbd9c8", "#e6e9ee"

from peel_toy import N, floor_y, fk, valid, rounds, kept_checked, interior, hidden_bad

# ----------------------------------------------------------------------------- drawing
fig = plt.figure(figsize=(20, 11.25), dpi=100)
bg = fig.add_axes([0, 0, 1, 1]); bg.set_xlim(0, 200); bg.set_ylim(0, 112.5); bg.axis("off")
T = lambda x, y, s, **k: bg.text(x, y, s, **{"color": INK, "fontsize": 12, "va": "top", **k})
T(4, 108.8, "Study A: peeling the reach envelope from the outside in", fontsize=26, fontweight="bold")
T(4, 102.4, "A 2-D slice of the 3-D voxel grid. Each voxel holds the sampled configurations whose flange landed in it; "
  "only the outer layer is sent to MoveIt,\nand every layer that fails exposes the next one. Toy example, same algorithm "
  "as peel() in kargo50_reachability.py.", fontsize=12.5, color=INK2, linespacing=1.4)


def panel(i, title, sub):
    x0, w = 4 + i * 48.5, 45
    ax = fig.add_axes([(x0) / 200, 31 / 112.5, w / 200, w * (20 / 11.25) / 200])
    ax.set_xlim(-0.5, N - 0.5); ax.set_ylim(-0.5, N - 0.5); ax.set_aspect("equal"); ax.axis("off")
    for k in range(N + 1):
        ax.plot([k - .5, k - .5], [-.5, N - .5], color=GRID, lw=.4, zorder=0)
        ax.plot([-.5, N - .5], [k - .5, k - .5], color=GRID, lw=.4, zorder=0)
    ax.add_patch(Rectangle((-.5, -.5), N, floor_y, fc="#eef0f3", ec="none", zorder=0))
    ax.plot([-.5, N - .5], [floor_y - .5] * 2, color=INK2, lw=1.6, zorder=3)
    ax.text(N - 1, floor_y - 1.2, "floor", ha="right", va="top", fontsize=10, color=INK2, zorder=6)
    ax.add_patch(FancyBboxPatch((11.6, 9.6), 6.8, 10.8, boxstyle="round,pad=0,rounding_size=1.2",
                                fc="none", ec=INK, lw=2, ls="--", zorder=5))
    ax.text(15, 15, "torso", ha="center", va="center", rotation=90, fontsize=10, color=INK, zorder=6)
    T(x0, 92, f"{i + 1}  {title}", fontsize=16, fontweight="bold")
    T(x0, 87.6, sub, fontsize=11.5, color=INK2, linespacing=1.35)
    return ax


def cells(ax, mask, fc, ec="white", lw=.6, z=2, **k):
    for y, x in zip(*np.nonzero(mask)):
        ax.add_patch(Rectangle((x - .5, y - .5), 1, 1, fc=fc, ec=ec, lw=lw, zorder=z, **k))


# 1: FK only
ax = panel(0, "Sample with FK", "Random poses → flange position → voxel.\nNo collision checks yet, so the blob\nalso holds poses through floor and body.")
cells(ax, fk, PALE_BLUE)

# 2: round 1
sh1, rem1 = rounds[0]
ax = panel(1, "Check the outer shell", "Shell = occupied voxels touching the\noutside. Try each one's poses in MoveIt\nuntil one is collision-free.")
cells(ax, fk & ~sh1, PALE_BLUE)
cells(ax, sh1 & ~rem1, GREEN)
cells(ax, rem1, ORANGE)

# 3: later rounds (cumulative up to the last round that removed something)
last = max(i for i, (_, r) in enumerate(rounds) if r.any())
ax = panel(2, f"Repeat on the exposed layer", f"Deleting a voxel exposes the one behind it.\nHere {len(rounds)} rounds; "
           "the last one deletes nothing.\n(The real 3-D run: 782,810 checks.)")
removed_before = np.zeros_like(fk); ok = np.zeros_like(fk)
for sh, rem in rounds[:last]:
    removed_before |= rem; ok |= sh & ~rem
sh_l, rem_l = rounds[last]
cur = fk & ~removed_before
cells(ax, cur & ~ok & ~sh_l, PALE_BLUE)
cells(ax, ok | (sh_l & ~rem_l), GREEN)
cells(ax, rem_l, ORANGE)
cells(ax, removed_before, PALE_ORANGE)

# 4: result
ax = panel(3, "Result", "Outer surface verified, so the extremes\nand shape are right. The inside is never\nchecked: volume is an upper bound.")
cells(ax, kept_checked, GREEN)
cells(ax, interior & valid, PALE_BLUE)
cells(ax, hidden_bad, PALE_BLUE)
for y, x in zip(*np.nonzero(hidden_bad)):
    ax.add_patch(Rectangle((x - .5, y - .5), 1, 1, fc="none", ec=YELLOW, lw=1.8, zorder=4, hatch="///"))

# legend
items = [(PALE_BLUE, "occupied, unchecked (FK only)"), (GREEN, "checked: a collision-free pose exists"),
         (ORANGE, "checked: every pose collides → deleted"), (PALE_ORANGE, "deleted in an earlier round")]
lx = 4
for c, s in items:
    bg.add_patch(Rectangle((lx, 24.2), 2.6, 2.6, fc=c, ec="white"))
    T(lx + 3.6, 27, s, fontsize=12)
    lx += 39
bg.add_patch(Rectangle((lx, 24.2), 2.6, 2.6, fc=PALE_BLUE, ec=YELLOW, lw=1.8, hatch="///"))
T(lx + 3.6, 27, "collides, never checked", fontsize=12)

# loop strip
steps = ["FK sample\n→ voxels", "find outer shell\n(border flood fill)", "check each shell voxel's\nposes in MoveIt",
         "delete voxels with\nno valid pose", "anything\ndeleted?"]
bx, by, bw, bh = 6, 6, 30, 11
xs = []
for k, s in enumerate(steps):
    x = bx + k * 38
    xs.append(x)
    col = YELLOW if k == 4 else BLUE
    bg.add_patch(FancyBboxPatch((x, by), bw, bh, boxstyle="round,pad=0,rounding_size=1.4", fc="white", ec=col, lw=2))
    bg.text(x + bw / 2, by + bh / 2, s, ha="center", va="center", fontsize=12, color=INK, linespacing=1.3)
    if k:
        bg.add_patch(FancyArrowPatch((xs[k - 1] + bw, by + bh / 2), (x, by + bh / 2), arrowstyle="-|>",
                                     mutation_scale=16, color=INK2, lw=1.6))
bg.add_patch(FancyArrowPatch((xs[4] + bw / 2, by + bh), (xs[1] + bw / 2, by + bh), connectionstyle="arc3,rad=0.12",
                             arrowstyle="-|>", mutation_scale=16, color=ORANGE, lw=1.8))
bg.text((xs[1] + xs[4]) / 2 + bw / 2, by + bh + 2.6, "yes: a new layer is exposed", ha="center", fontsize=11.5, color=ORANGE)
bg.text(xs[4] + bw / 2, by - 1.2, "no: done", ha="center", va="top", fontsize=11.5, color=GREEN, fontweight="bold")

fig.savefig(OUT, dpi=100, facecolor="white")
print(OUT, "rounds:", len(rounds), "removed per round:", [int(r.sum()) for _, r in rounds],
      "hidden bad:", int(hidden_bad.sum()))
