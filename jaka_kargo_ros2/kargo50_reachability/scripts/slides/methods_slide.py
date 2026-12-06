#!/usr/bin/env python3
"""One-slide methodology summary (about 30 s to read): reach envelope (sampling + MoveIt) vs. box picking (IK + MoveIt)."""
import json, re, glob, sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle

ROOT = Path(__file__).resolve().parents[2]            # kargo50_reachability/
RUNS = ROOT / "rack_qr_lab_mock" / "picking" / "runs"
free = json.load(open(ROOT / "free_space" / "kargo50_reach.json"))
gapres = [json.load(open(f)) for f in sorted(glob.glob(str(RUNS / "gap_*/oriented.json")),
                                              key=lambda f: float(f.split("gap_")[1].split("/")[0]))]
logs = "".join(open(f).read() for f in glob.glob(str(RUNS / "logs" / "gap_*_L*.log")))
n_paths = [int(v) for v in re.findall(r"(\d+) straight-in paths", logs)]
n_col = [int(v) for v in re.findall(r"collision checks done: (\d+) paths", logs)]
best = max(gapres, key=lambda d: sum(d["bays"][b]["face_back_pct"] for b in range(3)))

INK, INK2, TILE = "#191919", "#5b6578", "#f4f6f9"
A_COL, B_COL = "#257de0", "#f47230"
fig = plt.figure(figsize=(20, 11.25), dpi=100)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 200); ax.set_ylim(0, 112.5); ax.axis("off")
T = lambda x, y, s, **k: ax.text(x, y, s, **{"color": INK, "fontsize": 12, "va": "top", **k})

T(4, 108.5, "Kargo 50 reach: two questions, two methods", fontsize=28, fontweight="bold")
T(4, 101.5, "Both use the robot's URDF, the flange centre as the end point, and MoveIt collision checks against the robot and "
  "the floor; B adds the rack's exact CAD mesh.", fontsize=14, color=INK2)


def column(x0, color, letter, title, question, steps, mid, result_head, tiles, result_note):
    w = 92
    ax.add_patch(FancyBboxPatch((x0, 8), w, 85, boxstyle="round,pad=0,rounding_size=1.6", fc="white", ec=color, lw=2.4))
    ax.add_patch(FancyBboxPatch((x0, 85), w, 8, boxstyle="round,pad=0,rounding_size=1.6", fc=color, ec=color, lw=2.4))
    ax.add_patch(Rectangle((x0, 85), w, 3, fc=color, ec=color))
    T(x0 + 3, 91.6, f"{letter}   {title}", fontsize=19, fontweight="bold", color="white")
    T(x0 + 3, 81, question, fontsize=15.5, style="italic")
    cw, gap = 26, 4
    for i, (num, label) in enumerate(steps):
        cx = x0 + 3 + i * (cw + gap)
        ax.add_patch(FancyBboxPatch((cx, 55), cw, 21, boxstyle="round,pad=0,rounding_size=1.2", fc=TILE, ec="none"))
        T(cx + 2, 74.5, str(i + 1), fontsize=13, fontweight="bold", color=color)
        T(cx + cw / 2, 70.5 - (1.2 if len(num) > 8 else 0), num, fontsize=28 if len(num) <= 8 else 22, fontweight="bold", ha="center")
        T(cx + cw / 2, 62, label, fontsize=13, color=INK2, ha="center", linespacing=1.35)
        if i < 2:
            ax.add_patch(FancyArrowPatch((cx + cw + 0.6, 65.5), (cx + cw + gap - 0.6, 65.5), arrowstyle="-|>",
                                         mutation_scale=16, color=color, lw=2))
    T(x0 + 3, 51.5, mid[0], fontsize=15, fontweight="bold")
    T(x0 + 3, 48.0, mid[1], fontsize=12.5, color=INK, linespacing=1.45)
    T(x0 + 3, 41.5, result_head, fontsize=15, fontweight="bold")
    tw = 20.5
    for i, (name, val, frac) in enumerate(tiles):
        tx = x0 + 3 + i * (tw + 1.5)
        ax.add_patch(FancyBboxPatch((tx, 23), tw, 14.5, boxstyle="round,pad=0,rounding_size=1.2", fc=TILE, ec="none"))
        if frac is not None:
            ax.add_patch(Rectangle((tx, 23), tw * frac, 1.6, fc=color, ec="none"))
        T(tx + tw / 2, 36.3, name, fontsize=13, color=INK2, ha="center")
        T(tx + tw / 2, 32.6, val, fontsize=30, fontweight="bold", ha="center")
    T(x0 + 3, 20.6, result_note, fontsize=12.5, color=INK, linespacing=1.45)


m = lambda n: f"{n / 1e6:.0f} M" if n >= 1e7 else f"{n / 1e6:.1f} M"
k = lambda n: f"{round(n / 1000):,}k"
ex = free["exact_key_direction_reach_m"]
names = ["Floor", "Shelf 1", "Shelf 2", "Shelf 3"]

column(4, A_COL, "A", "Reach envelope (free space)", "Where can the flange get to at all, in any orientation, with nothing around?",
       [(m(free["samples_per_arm"]), "random poses\nper arm"),
        ("2 cm", "voxels: keep where\nthe flange lands"),
        (m(free["collision_checks"]), "MoveIt collision checks\n(outer shell only)")],
       ("Exact maximum reach", "Furthest point in each direction refined with an optimiser plus\na collision-checked hill climb, to ±1 mm."),
       "How far the flange reaches (each arm)",
       [("Volume", f"{free['reach_m']['right']['volume_m3']:.1f} m³", None),
        ("Forward", f"{ex['front']['value']:.2f} m", None),
        ("Sideways", f"{ex['right']['value']:.2f} m", None),
        ("Height", f"{ex['up']['value']:.2f} m", None)],
       f"Volume = space the flange centre can reach collision-free ({free['reach_m']['both']['volume_m3']:.1f} m³ for both\n"
       "arms together). Forward / sideways = furthest past the base's front / side\n"
       "edge; height = above the floor. Says nothing about hand orientation:\n"
       "a point may be reached side-on or from above.")

column(104, B_COL, "B", "Box picking from the rack", "Can the gripper go straight in, level, to a box?",
       [(k(50880), "IK solves at the rack\nfront (Pinocchio + Pink)"),
        (k(sum(n_paths) / len(n_paths)), "straight-in paths,\n5 cm steps"),
        (k(sum(n_col) / len(n_col)), "MoveIt checks, robot\nsliding sideways")],
       ("Gaps tested", "Robot base front edge 2, 10, 20 and 30 cm from the rack face;\nat each gap the robot may slide sideways along the rack."),
       f"Best at 10–20 cm gap. At {best['gap_m'] * 100:.0f} cm: face reaching the back",
       [(n, f"{best['bays'][b]['face_back_pct']:.0f}%", best["bays"][b]["face_back_pct"] / 100) for b, n in enumerate(names)],
       "% = share of the bay's front opening (5 cm cells of height × width)\n"
       "from which the gripper goes straight in, level, to the back (≥ 55 of 60 cm),\n"
       "the robot standing in one sideways spot. About 64% is the maximum:\n"
       "the rest of each opening is too close to posts or shelves to enter.")

T(4, 4.6, "A: one run, about 55 min. B: counts per gap and pass (4 gaps × 2 passes, about 40 min on 32 MoveIt instances). "
  "Method details and all results: kargo50_reachability/README.md", fontsize=11.5, color=INK2)
out = ROOT / "slides" / "kargo50_reach_methods.png"
fig.savefig(out, dpi=100, facecolor="white")
print("wrote", out)
