#!/usr/bin/env python3
"""Animated GIF of study A's shell peeling on the 2-D toy world in peel_toy.py."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import to_rgb
from matplotlib.patches import Rectangle
from PIL import Image
from peel_toy import N, floor_y, fk, rounds, interior, hidden_bad

OUT = Path(__file__).resolve().parents[2] / "slides" / "kargo50_peel_algorithm.gif"
INK, INK2 = "#191919", "#5b6578"
COL = {0: "#ffffff", 1: "#cfe2f8", 2: "#257de0", 3: "#00b894", 4: "#f47230", 5: "#fbd9c8"}
# 0 empty, 1 occupied unchecked, 2 being checked, 3 kept, 4 deleted now, 5 deleted earlier
LEGEND = [(1, "not checked"), (2, "checking"), (3, "collision-free pose"), (4, "all poses collide"), (5, "deleted")]


def frame(state, title, caption, hatch=None):
    fig = plt.figure(figsize=(8, 7.2), dpi=100)
    fig.text(.05, .955, title, fontsize=19, fontweight="bold", color=INK, va="top")
    fig.text(.05, .9, caption, fontsize=12.5, color=INK2, va="top", linespacing=1.4)
    ax = fig.add_axes([.12, .14, .76, .66])
    img = np.ones((N, N, 3))
    img[:floor_y] = to_rgb("#eef0f3")
    for k, c in COL.items():
        if k:
            img[state == k] = to_rgb(c)
    ax.imshow(img, origin="lower", interpolation="nearest", extent=(-.5, N - .5, -.5, N - .5))
    for k in range(N + 1):
        ax.axvline(k - .5, color="white", lw=.7); ax.axhline(k - .5, color="white", lw=.7)
    ax.axhline(floor_y - .5, color=INK2, lw=1.8)
    ax.text(N - 1, floor_y - 1.3, "floor", ha="right", va="top", fontsize=10, color=INK2)
    ax.add_patch(Rectangle((11.6, 9.6), 6.8, 10.8, fc="none", ec=INK, lw=2, ls="--", zorder=5))
    ax.text(15, 15, "torso", ha="center", va="center", rotation=90, fontsize=10, color=INK, zorder=6)
    if hatch is not None:
        for y, x in zip(*np.nonzero(hatch)):
            ax.add_patch(Rectangle((x - .5, y - .5), 1, 1, fc="none", ec="#f2a600", lw=1.6, hatch="///", zorder=4))
    ax.set_xlim(-.5, N - .5); ax.set_ylim(-.5, N - .5); ax.axis("off")
    lx = .05
    for k, s in LEGEND:
        fig.patches.append(Rectangle((lx, .05), .022, .025, fc=COL[k], ec="#aab", lw=.5, transform=fig.transFigure))
        fig.text(lx + .03, .062, s, fontsize=10, color=INK, va="center")
        lx += .03 + .0095 * len(s) + .035
    fig.canvas.draw()
    im = Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy())
    plt.close(fig)
    return im


frames, durations = [], []
add = lambda im, ms: (frames.append(im), durations.append(ms))

state = np.zeros((N, N), int)
cells = np.argwhere(fk)
np.random.default_rng(3).shuffle(cells)
for part in np.array_split(cells, 4):
    state[tuple(part.T)] = 1
    add(frame(state, "1. Sample random poses with FK", "Each pose's flange point marks one voxel.\n"
              "No collision checks yet: some land under the floor or in the torso."), 500)
durations[-1] = 1500

for r, (sh, rem) in enumerate(rounds, 1):
    state[state == 4] = 5
    state[sh] = 2
    add(frame(state, f"2. Round {r}: find the outer shell",
              "Shell = occupied voxels touching the outside.\nOnly these are sent to MoveIt."), 700)
    state[sh & ~rem] = 3
    state[rem] = 4
    if rem.any():
        add(frame(state, f"2. Round {r}: check each voxel's poses",
                  f"Keep if any pose is collision-free; delete if all collide.\n"
                  f"{int(rem.sum())} deleted, so the layer behind them becomes the new shell."), 1100)
    else:
        add(frame(state, f"3. Round {r}: nothing deleted, done",
                  "Every voxel on the outside has a collision-free pose."), 1800)
state[state == 4] = 5

add(frame(state, "4. Result", "Outer surface verified: extremes and shape are right.\n"
          "Hatched: would collide but sits inside, so it is never checked."), 1500)
add(frame(state, "4. Result", "Outer surface verified: extremes and shape are right.\n"
          "Hatched: would collide but sits inside, so it is never checked.", hatch=hidden_bad), 3500)

keys = [frames[4], frames[5], frames[-1]]   # shell (blue), first check (green/orange), result (hatch)
sheet = Image.new("RGB", (frames[0].width, frames[0].height * len(keys)))
for i, f in enumerate(keys):
    sheet.paste(f, (0, i * f.height))
ref = sheet.quantize(colors=64, method=Image.Quantize.MEDIANCUT)
pal = [f.quantize(palette=ref, dither=Image.Dither.NONE) for f in frames]
pal[0].save(OUT, save_all=True, append_images=pal[1:], duration=durations, loop=0, optimize=True)
print(OUT, len(frames), "frames", sum(durations) / 1000, "s", OUT.stat().st_size // 1024, "KB")
