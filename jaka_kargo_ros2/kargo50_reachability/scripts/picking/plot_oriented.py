#!/usr/bin/env python3
"""Study B figure: kargo50_rack_gap_check.png / .json, straight-in reach of the right arm (gripper level) vs. the
robot-to-rack gap, from the merged runs (merge_passes.py) of every gap."""
import argparse, json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Rectangle, FancyArrowPatch
HERE = Path(__file__).resolve().parent
PICK = HERE.parents[1] / "rack_qr_lab_mock" / "picking"
ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("--runs", type=Path, default=PICK / "runs", help="folder with one gap_<m> subfolder per gap (merged results)")
ap.add_argument("--out", type=Path, default=PICK, help="output folder")
a = ap.parse_args()
R = a.out
folders = [f"{p}/" for p in sorted((p for p in a.runs.glob("gap_*") if p.is_dir()), key=lambda p: float(p.name[4:]))]
assert folders, f"no gap_* folders in {a.runs}"
runs = [json.load(open(f + "oriented.json")) for f in folders]
Ps = [np.load(f + "oriented_poses.npz") for f in folders]
meta = json.load(open(folders[0] + "obstacle.json"))
FLOOR = meta["extent"]["min"][2]; RES = 0.05; NX = 12
gaps = np.array([d["gap_m"] * 100 for d in runs])
BAYS = [("Floor bay", "#257de0", "o"), ("Shelf 1", "#f47230", "s"), ("Shelf 2", "#00b894", "^"), ("Shelf 3", "#f2a600", "D")]
hgt = [f"{b['z_floor'] - FLOOR:.2f}–{b['z_ceiling'] - FLOOR:.2f} m" for b in meta["bays"][:4]]
def face(P, b): return P["depth"][:, P["zbay"] == b]
share = np.array([[d["bays"][b]["right"] * 100 for d in runs] for b in range(4)])
back = np.array([[(face(P, b) >= 11).mean() * 100 for P in Ps] for b in range(4)])
fits = np.array([[(face(P, b) >= 1).mean() * 100 for P in Ps] for b in range(4)])
best = int(np.argmax(back[:3].sum(0)))
NPASS = len(runs[0].get("passes", [1]))

INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.family": "DejaVu Sans", "axes.edgecolor": "#bbbbbb", "axes.labelcolor": INK2,
                     "xtick.color": INK2, "ytick.color": INK2})
fig = plt.figure(figsize=(15, 19.5))
gs = fig.add_gridspec(4, 2, height_ratios=[0.50, 0.95, 1.85, 0.05], hspace=0.42, wspace=0.18,
                      left=0.06, right=0.97, top=0.895, bottom=0.05)
tot = back[:3].sum(0); near = [g for g, t in zip(gaps, tot) if t >= tot.max() - 6]
head = f"{near[0]:.0f}–{near[-1]:.0f} cm" if len(near) > 1 else f"about {gaps[best]:.0f} cm"
fig.text(0.06, 0.972, f"Picking straight in, gripper level, with the right arm: {head} from the rack works best",
         fontsize=19, fontweight="bold", color=INK)
fig.text(0.06, 0.955, "Right arm (parallel gripper) going straight into the rack Rack_QR_lab_mock, flange face square to the rack face and gripper level "
         "(fingers in line with the flange arm, joint-7\naxis vertical; upside down allowed), for different gaps between the robot's base front edge and the rack. The robot may "
         "slide sideways along the rack;\nits distance stays fixed in each run. Collision-free against the rack's exact CAD mesh, the robot "
         "and the floor. TCP = centre of the flange face.",
         fontsize=11, color=INK2, va="top", linespacing=1.4)
fig.text(0.06, 0.912, "How to read it (illustrations, not measured data):", fontsize=10.5, color=INK2, style="italic")

# ---------------- explanation 1: side view of a bay, straight-in rows
ax = fig.add_subplot(gs[0, 0]); ax.set_xlim(-0.42, 1.75); ax.set_ylim(-0.17, 0.66); ax.set_aspect("equal"); ax.axis("off")
ax.set_title("Straight in, gripper level (bay from the side)", loc="left", fontsize=12, fontweight="bold", color=INK, pad=2)
DEP, H = 0.6, 0.5
ax.add_patch(Rectangle((0, 0), DEP, H, fill=False, ec="#8d96a3", lw=2.2, zorder=5))
for yy in (H + 0.012, -0.012):
    ax.plot([0, DEP], [yy] * 2, color="#8d96a3", lw=5, solid_capstyle="butt", zorder=5)
rows = [(0.06, 0.0), (0.14, 0.60), (0.22, 0.60), (0.30, 0.60), (0.38, 0.35), (0.46, 0.0)]
for z, d in rows:
    ax.plot([0, DEP], [z, z], color="#dddddd", lw=1, zorder=2)
    if d > 0:
        ax.add_patch(FancyArrowPatch((-0.12, z), (d, z), arrowstyle="-|>", mutation_scale=10, color="#257de0", lw=2.2, zorder=4))
    else:
        ax.plot([-0.02], [z], marker="x", color="#a2580b", ms=6, mew=2, zorder=4)
ax.plot([0.38, 0.38], [0.355, 0.405], color=INK, lw=4, solid_capstyle="butt", zorder=6)  # flange face at the tip of one row
ax.text(-0.25, 0.30, "robot\nside", ha="center", va="center", fontsize=9.5, color=INK2)
ax.text(0, -0.05, "front", ha="center", va="top", fontsize=8.5, color=INK2)
ax.text(DEP, -0.05, "back\n(0.60 m)", ha="center", va="top", fontsize=8.5, color=INK2)
TX = 0.72
ax.text(TX, 0.56, "Each row: the flange moves straight in,", fontsize=10.5, color=INK, va="center")
ax.text(TX, 0.48, "square to the rack face, gripper level", fontsize=10.5, color=INK, va="center")
ax.text(TX, 0.36, "A point counts only if the whole line\nfrom the front to it is reached", fontsize=10.5,
        color=INK, va="center", fontweight="bold")
ax.text(TX, 0.20, "from one sideways robot position\n(the best one for that row)", fontsize=10, color=INK2, va="center")
ax.text(TX, 0.04, "✕ rows next to a shelf/strut: the flange\n   cannot enter at all", fontsize=9.5, color="#a2580b", va="center")

# ---------------- explanation 2: front view, what the depth maps show
ax = fig.add_subplot(gs[0, 1]); ax.set_xlim(-0.10, 2.05); ax.set_ylim(-0.17, 0.66); ax.set_aspect("equal"); ax.axis("off")
ax.set_title("Depth maps below: each bay seen from the robot", loc="left", fontsize=12, fontweight="bold", color=INK, pad=2)
W = 0.9
yy = np.linspace(0, W, 18); zz = np.linspace(0, H, 10)
demo = np.zeros((10, 18))
demo[1:-1, 3:-3] = 12; demo[1:-1, 2] = demo[1:-1, -3] = 1; demo[7:9, 3:-3] = 7; demo[1, 3:-3] = 9
ramp = ["#f1f1f1", "#d6e6fa", "#b4d1f5", "#8bb7ee", "#5f99e4", "#3a7fd9", "#1f63bd", "#134a96"]
cmap = ListedColormap(ramp); bnd = [0, 1, 3, 5, 7, 9, 11, 12, 13]; norm = BoundaryNorm(bnd, cmap.N)
ax.imshow(demo, cmap=cmap, norm=norm, origin="lower", extent=(0, W, 0, H), interpolation="nearest")
ax.add_patch(Rectangle((0, 0), W, H, fill=False, ec="#8d96a3", lw=2.2))
ax.text(W / 2, -0.05, "left ← sideways (seen from the robot) → right", ha="center", va="top", fontsize=8.5, color=INK2)
ax.text(1.0, 0.56, "Colour = how far in the flange gets", fontsize=10.5, color=INK, va="center")
ax.text(1.0, 0.47, "for a box at that height and sideways spot", fontsize=10.5, color=INK, va="center")
ax.text(1.0, 0.34, "darkest = all the way to the back", fontsize=10.5, color=INK, va="center", fontweight="bold")
ax.text(1.0, 0.20, f"grey border = too close to a post or shelf\nfor the flange (≈ {100 - fits[:3].mean():.0f}% of every bay)", fontsize=10, color=INK2, va="center")
ax.text(1.0, 0.05, "chart B = share of the face that is darkest", fontsize=10, color=INK2, va="center")

# ---------------- charts
def panel(ax, Y, ylabel, title, fmt, ceiling=None):
    ax.axvspan(gaps[best] - 2.5, gaps[best] + 2.5, color="#f2f2f2", zorder=0)
    ax.text(gaps[best], 105.5, "best overall", ha="center", va="top", fontsize=9.5, color=INK2)
    if ceiling is not None:
        ax.plot(gaps, ceiling, color="#999999", lw=1, ls=(0, (4, 3)), zorder=1)
        ax.text(gaps[-1] + 1.0, ceiling[-1] + 2.5, "most the flange can enter\n(front reached)", fontsize=8.5, color=INK2, va="bottom")
    ends = []
    for (lab, col, mk), y in zip(BAYS, Y):
        ax.plot(gaps, y, color=col, lw=2, zorder=3)
        ax.plot(gaps, y, mk, color=col, ms=8, mec="white", mew=2, zorder=4)
        ends.append([y[-1], lab, fmt(y[-1])])
    ends.sort(key=lambda e: e[0])
    for i in range(1, len(ends)):      # keep end labels apart
        ends[i][0] = max(ends[i][0], ends[i - 1][0] + 4.5)
    for yv, lab, t in ends:
        ax.text(gaps[-1] + 1.0, yv, f"{lab}  {t}", fontsize=10, color=INK, va="center")
    ax.set_xlim(-1, 42); ax.set_ylim(0, 108)
    ax.set_xticks(gaps); ax.set_xticklabels([f"{g:.0f} cm" + ("\n(as specified)" if i == 0 else "") for i, g in enumerate(gaps)])
    ax.set_xlabel("gap: robot base front edge → rack front face", fontsize=10.5)
    ax.set_ylabel(ylabel, fontsize=10.5)
    ax.set_title(title, loc="left", fontsize=13, fontweight="bold", color=INK, pad=10)
    ax.grid(axis="y", color=GRID, lw=1); ax.set_axisbelow(True)
    for sp in ("top", "right"): ax.spines[sp].set_visible(False)
    ax.legend(handles=[plt.Line2D([], [], color=c, marker=m, lw=2, ms=7, mec="white", label=f"{l} ({h})")
                       for (l, c, m), h in zip(BAYS, hgt)], loc="upper left", fontsize=9, frameon=False,
              bbox_to_anchor=(0.0, 0.93))
panel(fig.add_subplot(gs[1, 0]), share, "share of the bay's volume reached straight in [%]",
      "A · How much of each bay the flange reaches straight in", lambda v: f"{v:.0f}%")
panel(fig.add_subplot(gs[1, 1]), back, "share of the bay face reaching the back (≥ 0.55 m) [%]",
      "B · Where the flange gets to the back of the bay", lambda v: f"{v:.0f}%", ceiling=fits[:3].mean(0))

# ---------------- depth maps: rows = gaps, columns = bays
sub = gs[2, :].subgridspec(len(runs), 4, hspace=0.42, wspace=0.10)
first_row = []
yc = Ps[0]["yc"]
for gi, P in enumerate(Ps):
    for b in range(4):
        ax = fig.add_subplot(sub[gi, b])
        F = face(P, b).T[:, ::-1]           # rows = height, columns = left..right seen from the robot (+y on the left)
        zs = P["zs"][P["zbay"] == b] - FLOOR
        ax.imshow(F, cmap=cmap, norm=norm, origin="lower", interpolation="nearest", aspect="auto",
                  extent=(-0.4525, 0.4525, zs[0] - RES / 2, zs[-1] + RES / 2))
        ax.set_xticks([]); ax.tick_params(labelsize=8)
        ax.set_yticks([round(zs[0] - RES / 2, 2), round(zs[-1] + RES / 2, 2)])
        for sp in ax.spines.values(): sp.set_color("#8d96a3")
        if gi == 0:
            ax.set_title(f"{BAYS[b][0]}", fontsize=11.5, fontweight="bold", color=INK, loc="left")
        if b == 0:
            ax.set_ylabel(f"{gaps[gi]:.0f} cm gap\nheight [m]", fontsize=10, color=INK, fontweight="bold" if gi == best else "normal")
        ax.text(0.99, 0.03, f"back {back[b][gi]:.0f}%", transform=ax.transAxes, ha="right", va="bottom", fontsize=8.5,
                color=INK, bbox=dict(fc="white", ec="none", alpha=0.8, pad=1))
top_ax = fig.axes[4]   # first row of maps: place the heading just above it
bb = top_ax.get_position()
fig.text(0.06, bb.y1 + 0.022, "Straight-in depth maps: every gap (rows) and bay (columns), each bay seen from the robot",
         fontsize=13, fontweight="bold", color=INK)
cax = fig.add_subplot(gs[3, :].subgridspec(1, 3, width_ratios=[1, 1.2, 1])[1])
cb = fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=cmap), cax=cax, orientation="horizontal", ticks=[0.5, 2, 4, 6, 8, 10, 11.5, 12.5])
cb.ax.set_xticklabels(["not in", "5–10", "15–20", "25–30", "35–40", "45–50", "55", "60"], fontsize=8.5)
cb.set_label("how far in the flange gets (cm into the 0.60 m rack)", fontsize=10, color=INK2)
fig.text(0.06, 0.004, "Quick check, 5 cm cells (± a few %). Level-gripper IK (full orientation fixed, ±0.5°) with Pinocchio + Pink; "
         "straight-in paths in 5 cm steps,\n"
         f"each warm-started from the previous (continuous); {NPASS} search passes merged row by row. Torso and right arm free within "
         "URDF limits; left arm at zero\n(a few close-in poses need it moved aside). At 2 cm the search was still finding a little more "
         "(values may rise a few %).", fontsize=9, color=INK2, va="bottom")
fig.savefig(f"{R}/kargo50_rack_gap_check.png", dpi=110, facecolor="white")
json.dump({"note": "right arm, flange square to the rack face, gripper level (joint-7 axis vertical, upright or upside down), straight in, robot may slide sideways; 5 cm cells",
           "gaps_cm": gaps.tolist(), "bays": [b[0] for b in BAYS],
           "share_of_volume_pct": share.round(1).tolist(), "face_reaching_back_pct": back.round(1).tolist(),
           "face_flange_enters_pct": fits.round(1).tolist(), "runs": runs},
          open(f"{R}/kargo50_rack_gap_check.json", "w"), indent=1)
print("ok best", gaps[best])
