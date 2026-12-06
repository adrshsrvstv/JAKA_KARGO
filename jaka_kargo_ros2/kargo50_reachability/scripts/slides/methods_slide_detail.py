#!/usr/bin/env python3
"""Middle-detail methodology slide: steps with one-line method + key number per step. A = free space, B = rack picking."""
import json, re, glob, sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle

ROOT = Path(__file__).resolve().parents[2]            # kargo50_reachability/
RUNS = ROOT / "rack_qr_lab_mock" / "picking" / "runs"
free = json.load(open(ROOT / "free_space" / "kargo50_reach.json"))
ex = free["exact_key_direction_reach_m"]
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

T(4, 108.8, "Kargo 50 reach: how the two studies work", fontsize=26, fontweight="bold")
T(4, 102.2, "Both use the robot's URDF (torso lift, waist and 7 arm joints within their limits; AGV base fixed), the centre of "
  "the flange face as the end point,\nand MoveIt collision checks against the robot itself and the floor. The other arm stays "
  "at its zero pose. B adds the rack's exact CAD mesh.", fontsize=12.5, color=INK2, linespacing=1.4)


def column(x0, color, letter, title, question, steps, result_head, tiles, note):
    w = 92
    ax.add_patch(FancyBboxPatch((x0, 7), w, 82, boxstyle="round,pad=0,rounding_size=1.6", fc="white", ec=color, lw=2.4))
    ax.add_patch(FancyBboxPatch((x0, 82), w, 7, boxstyle="round,pad=0,rounding_size=1.6", fc=color, ec=color, lw=2.4))
    ax.add_patch(Rectangle((x0, 82), w, 3, fc=color, ec=color))
    T(x0 + 3, 87.6, f"{letter}   {title}", fontsize=18, fontweight="bold", color="white")
    T(x0 + 3, 79.3, question, fontsize=14, style="italic")
    y = 74.5
    for i, (head, body, num, unit) in enumerate(steps):
        ax.add_patch(Circle((x0 + 4.6, y - 1.5), 1.6, fc=color, ec="none"))
        T(x0 + 4.6, y - 0.55, str(i + 1), fontsize=11, fontweight="bold", color="white", ha="center")
        T(x0 + 8, y, head, fontsize=13, fontweight="bold")
        T(x0 + 8, y - 2.6, body, fontsize=11, color=INK2, linespacing=1.35)
        ax.add_patch(FancyBboxPatch((x0 + w - 21, y - 7.2), 18, 7.6, boxstyle="round,pad=0,rounding_size=1", fc=TILE, ec="none"))
        T(x0 + w - 12, y - 0.4, num, fontsize=19, fontweight="bold", ha="center")
        T(x0 + w - 12, y - 4.6, unit, fontsize=9.8, color=INK2, ha="center")
        y -= 9.4
    T(x0 + 3, 27.2, result_head, fontsize=13.5, fontweight="bold")
    tw = 20.5
    for i, (name, val, frac) in enumerate(tiles):
        tx = x0 + 3 + i * (tw + 1.5)
        ax.add_patch(FancyBboxPatch((tx, 13.2), tw, 11.2, boxstyle="round,pad=0,rounding_size=1.1", fc=TILE, ec="none"))
        if frac is not None:
            ax.add_patch(Rectangle((tx, 13.2), tw * frac, 1.3, fc=color, ec="none"))
        T(tx + tw / 2, 23.4, name, fontsize=11.5, color=INK2, ha="center")
        T(tx + tw / 2, 20.4, val, fontsize=22, fontweight="bold", ha="center")
    T(x0 + 3, 11.6, note, fontsize=10.8, color=INK2, linespacing=1.35)


m = lambda n: f"{n / 1e6:.0f} M" if n >= 1e7 else f"{n / 1e6:.2f} M"
k = lambda n: f"{round(n / 1000):,}k"
names = ["Floor", "Shelf 1", "Shelf 2", "Shelf 3"]

column(4, A_COL, "A", "Reach envelope (free space)", "Where can each flange get to at all, in any orientation, with nothing around?",
       [("Sample random poses", "Random joint angles, uniform within the URDF limits; forward\nkinematics (numpy) gives the flange position of each.",
         m(free["samples_per_arm"]), "poses per arm"),
        ("Bin into 2 cm voxels", "Each flange position falls in a 2 cm cube; up to 6 sampled\nposes per voxel are kept as candidates.",
         "2 cm", "voxel size"),
        ("Collision-check in MoveIt", "Only the outer shell can change the envelope, so it is peeled\nfrom outside in until a valid pose is found per voxel.",
         m(free["collision_checks"]), "MoveIt checks"),
        ("Refine the extremes", "Furthest reach forward, back, sideways and up, refined with\nan optimiser plus a collision-checked hill climb.",
         "±1 mm", "accuracy"),
        ("Output", "Reachable volume per arm, 3D viewer with a valid pose per\nvoxel; one run, about 55 min.",
         "55 min", "run time")],
       "Result, per arm",
       [("Volume", f"{free['reach_m']['right']['volume_m3']:.1f} m³", None),
        ("Forward", f"{ex['front']['value']:.2f} m", None),
        ("Sideways", f"{ex['right']['value']:.2f} m", None),
        ("Height", f"{ex['up']['value']:.2f} m", None)],
       f"Both arms together: {free['reach_m']['both']['volume_m3']:.1f} m³. Forward / sideways = past the base's front / side edge; "
       "height = above the floor.\nAny hand orientation counts, so a point may be reached side-on or from above.")

column(104, B_COL, "B", "Box picking from the rack", "Can the right-arm gripper go straight in, level, to a box on a shelf?",
       [("Place the rack, cut it into cells", "Rack at 2, 10, 20 and 30 cm from the base front edge. Its inside in\n5 cm cells "
         "(12 deep × 18 across × 53 high); a row = one height, one spot.",
         "11k", "cells per gap"),
        ("Solve IK at the rack front", "Pinocchio = robot model (pose, Jacobian, limits); Pink = IK solver.\nFlange square "
         "to the rack, gripper level (upright or upside down), ±0.5°.",
         k(50880), "IK solves"),
        ("March straight in", "5 cm steps, each starting from the last solution so the joint path\nis smooth; "
         "stops if IK fails or a joint jumps more than 0.6 rad.",
         k(sum(n_paths) / len(n_paths)), "straight-in paths"),
        ("Slide sideways, collision-check", "Per row, the 12–16 best sideways robot positions; each path checked\n"
         "front to back in MoveIt. Depth = cells reached with all in front clear.",
         k(sum(n_col) / len(n_col)), "MoveIt checks"),
        ("Repeat, keep the best", "Second pass with new random starts; keep the deepest path per row.\n"
         f"At 20 cm it changed {gapres[2]['rows_improved_by_last_pass']} of 954 rows, so the result has settled.",
         "2", "passes")],
       f"Best at 10–20 cm gap. At {best['gap_m'] * 100:.0f} cm: share of the opening reaching the back",
       [(n, f"{best['bays'][b]['face_back_pct']:.0f}%", best["bays"][b]["face_back_pct"] / 100) for b, n in enumerate(names)],
       "Share of each bay's front opening from which the gripper goes straight in, level, to the back (≥ 55 of 60 cm).\n"
       "About 64% is the maximum: the rest is too close to posts or shelves to enter.")

T(4, 4.3, "B's counts are per gap and pass (4 gaps × 2 passes, about 40 min on 32 MoveIt instances, all gaps in parallel). "
  "Full details and all results: kargo50_reachability/README.md", fontsize=11, color=INK2)
out = ROOT / "slides" / "kargo50_reach_methods_detail.png"
fig.savefig(out, dpi=100, facecolor="white")
print("wrote", out)
