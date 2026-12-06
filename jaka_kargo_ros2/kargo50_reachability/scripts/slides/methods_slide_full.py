#!/usr/bin/env python3
"""Full-detail methodology slide (the original, most verbose version): free-space envelope (sampling + MoveIt) vs. box-picking reach (IK + MoveIt)."""
import json, re, glob, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle, Circle

ROOT = Path(__file__).resolve().parents[2]            # kargo50_reachability/
RUNS = ROOT / "rack_qr_lab_mock" / "picking" / "runs"
SUPP = ROOT / "rack_qr_lab_mock" / "supplementary_any_orientation"
free = json.load(open(ROOT / "free_space" / "kargo50_reach.json"))
rack = json.load(open(SUPP / "kargo50_reach.json"))
bays = json.load(open(SUPP / "kargo50_rack_bays.json"))["bays"]
gapres = [json.load(open(f)) for f in sorted(glob.glob(str(RUNS / "gap_*/oriented.json")), key=lambda f: float(f.split("gap_")[1].split("/")[0]))]
paths = {}
for lf in glob.glob(str(RUNS / "logs" / "gap_*_L*.log")):
    for m in re.finditer(r"IK: (\d+) front cells x (\d+) seeds, (\d+) straight-in paths", open(lf).read()):
        paths.setdefault((int(m.group(2))), []).append(int(m.group(3)))
col_paths = [int(m.group(1)) for lf in glob.glob(str(RUNS / "logs" / "gap_*_L*.log"))
             for m in re.finditer(r"collision checks done: (\d+) paths", open(lf).read())]
best = max(gapres, key=lambda d: sum(d["bays"][b]["face_back_pct"] for b in range(3)))

INK, INK2, LINE = "#191919", "#5b6578", "#c9d1de"
A_COL, B_COL = "#257de0", "#f47230"
fig = plt.figure(figsize=(20, 11.25), dpi=100)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 200); ax.set_ylim(0, 112.5); ax.axis("off")
T = lambda x, y, s, **k: ax.text(x, y, s, **{"color": INK, "fontsize": 11, "va": "top", **k})

T(4, 109.5, "Kargo 50 reach studies: how the numbers were computed", fontsize=24, fontweight="bold")
T(4, 104.2, "Two questions, two methods. Both use the robot's own URDF, the flange/TCP (arm_*_tcp: centre of the link-7 flange "
  "face) as the end point, the AGV base fixed on the floor, and MoveIt collision checking against the robot itself, the floor and "
  "the rack's exact CAD mesh.", fontsize=12.5, color=INK2, wrap=True)

def panel(x0, w, color, letter, title, question):
    ax.add_patch(FancyBboxPatch((x0, 22), w, 76, boxstyle="round,pad=0,rounding_size=1.6", fc="#ffffff", ec=color, lw=2.2))
    ax.add_patch(FancyBboxPatch((x0, 91), w, 7, boxstyle="round,pad=0,rounding_size=1.6", fc=color, ec=color, lw=2.2))
    ax.add_patch(Rectangle((x0, 91), w, 2.5, fc=color, ec=color))
    T(x0 + 2, 97, f"{letter}  {title}", fontsize=16, fontweight="bold", color="white")
    T(x0 + 2, 89.2, question, fontsize=12, color=INK, style="italic")

def steps(x0, w, color, items, top=84.0):
    y = top
    for i, (head, body) in enumerate(items):
        h = 3.2 + 2.15 * body.count("\n") + 2.15
        ax.add_patch(Circle((x0 + 3.2, y - 1.8), 1.7, fc=color, ec="none"))
        T(x0 + 3.2, y - 0.75, str(i + 1), fontsize=11, fontweight="bold", color="white", ha="center")
        T(x0 + 6.5, y, head, fontsize=12, fontweight="bold")
        T(x0 + 6.5, y - 2.6, body, fontsize=10.3, color=INK2, linespacing=1.35)
        y -= h + 1.6
        if i < len(items) - 1:
            ax.add_patch(FancyArrowPatch((x0 + 3.2, y + 1.45), (x0 + 3.2, y + 0.15), arrowstyle="-|>", mutation_scale=9, color=LINE, lw=1.4))
    return y

# ---------------- A
xa, wa = 4, 94
panel(xa, wa, A_COL, "A", "Reach envelope (any flange orientation)",
      "Where can each flange get to at all, with and without the rack in front?")
fn = lambda n: f"{n:,}"
steps(xa, 62, A_COL, [
    ("Sample random joint configurations",
     f"Torso lift + waist + 7 arm joints, uniform within the URDF limits:\n{fn(free['samples_per_arm'])} configurations per arm. "
     "Forward kinematics (numpy) gives\nthe flange position of each."),
    ("Bin into 2 cm voxels",
     "Each flange position falls in a 2 cm cube (voxel); up to 6 sampled\nconfigurations are kept per voxel as candidates."),
    ("Collision-check the candidates in MoveIt",
     "/check_state_validity on many parallel move_group instances.\n"
     f"Free space: peel the outer shell only - {fn(free['collision_checks'])} checks.\n"
     f"With the rack: every voxel - {fn(rack['collision_checks']['box'])} box + {fn(rack['collision_checks']['mesh'])} mesh checks."),
    ("Grow into blocked regions (rack run)",
     "Voxels whose samples all collide (deep in the shelves) are retried\nwith small random changes to valid neighbours' configurations,\n"
     "round after round until almost nothing new is found."),
    ("Exact extremes (free-space run)",
     "Max reach forward/back/sideways/up refined with an optimiser plus\na collision-checked hill climb (±1 mm)."),
])
# A illustration: scatter -> voxels
ix = xa + 66; rng = np.random.default_rng(3)
ax.add_patch(Rectangle((ix, 52), 25, 30, fc="#f6f8fb", ec=LINE))
pts = rng.normal(0, 1, (420, 2)); pts = pts[np.hypot(*pts.T) < 2.1]
ax.scatter(ix + 12.5 + pts[:, 0] * 5, 67 + pts[:, 1] * 6.2, s=2, color=A_COL, alpha=0.7, zorder=2)
px, py = ix + 12.5 + pts[:, 0] * 5, 67 + pts[:, 1] * 6.2
occ = {(int((x - ix) // 2.5), int((y - 52) // 2.5)) for x, y in zip(px, py)}
for cx, cy in occ:
    ax.add_patch(Rectangle((ix + cx * 2.5, 52 + cy * 2.5), 2.5, 2.5, fc="#d6e6fa", ec="#b4d1f5", lw=0.5, zorder=1))
T(ix + 12.5, 51, "random samples → flange\npositions → 2 cm voxels", fontsize=9.5, color=INK2, ha="center")
T(ix, 42, "Output", fontsize=12, fontweight="bold")
T(ix, 39.2, "Reachable volume per arm,\nmax reach arrows, 3D viewer\nwith a valid pose per voxel.", fontsize=10.3, color=INK2, linespacing=1.35)
T(ix, 32.0, "Rack 2 cm gap, both arms,\nshare of each bay reached:", fontsize=10.3, fontweight="bold", linespacing=1.3)
T(ix, 27.4, "  ".join(f"{b['name'].split(' (')[0].replace('shelf ', 'S').replace('floor bay', 'Floor')} {b['both']['reachable_fraction']*100:.0f}%"
                      for b in bays[:4]), fontsize=9.6, color=INK2)
T(xa + 2, 28.3, f"Run time: free-space 2 cm run ≈ 55 min; rack 2 cm run {(3099 + 3686) / 3600:.1f} h\n"
  "on 32 parallel move_group instances. Quick 5 cm rack checks at 4 gaps:\n600,000 samples per arm per gap.", fontsize=9.6, color=INK2, linespacing=1.35)

# ---------------- B
xb, wb = 102, 94
panel(xb, wb, B_COL, "B", "Box picking: straight in, gripper level",
      "Can a parallel gripper on the right arm go straight into a shelf to a box?")
p24 = paths.get(24, [])
steps(xb, 62, B_COL, [
    ("Target cells inside the rack",
     "5 cm cells: 12 deep × 18 across × 53 heights. Rows = one height and\none sideways spot; the flange must enter at the front and go straight in."),
    ("Inverse kinematics at the front (Pinocchio + Pink)",
     "Pinocchio = robot model from the URDF (flange pose, Jacobian, joint limits).\nPink = IK solver on top: QP steps (daqp) until the TCP is on the cell,\n"
     "flange square to the rack, gripper level (upright or upside down), ±0.5°.\n2,120 front cells × 24 start poses = 50,880 IK solves per gap and pass."),
    ("March straight in, 5 cm at a time",
     "Each step warm-starts from the previous solution, so the joint path is\ncontinuous; a path ends when IK fails or a joint jumps > 0.6 rad.\n"
     f"{min(p24):,}–{max(p24):,} straight-in paths per gap and pass (≤ 11 steps each)."),
    ("Slide sideways, collision-check in MoveIt",
     "Per row, the 12–16 best sideways robot positions; the rack is moved in\nthe MoveIt scene and each path is checked front to back. Row depth =\n"
     f"cells reached with every cell in front also clear.\n{min(col_paths):,}–{max(col_paths):,} path × position combinations per gap and pass."),
    ("Repeat with new random seeds, keep the best",
     f"2 passes with different random starts (12 and 16 positions) merged row\nby row. The second pass improved {gapres[0]['rows_improved_by_last_pass']} of 954 rows at 2 cm, "
     f"{gapres[2]['rows_improved_by_last_pass']} at 20 cm\n(+{sum(d['cells_added_by_last_pass'] for d in gapres)} cells over all gaps) - a measure of how settled the search is."),
])
ix = xb + 66
ax.add_patch(Rectangle((ix + 6, 56), 16, 26, fill=False, ec="#8d96a3", lw=2))
for yy in (56, 82): ax.plot([ix + 6, ix + 22], [yy, yy], color="#8d96a3", lw=4, solid_capstyle="butt")
for i, (yy, d) in enumerate([(58.5, 0), (62.5, 16), (66.5, 16), (70.5, 16), (74.5, 9), (78.8, 4)]):
    if d:
        ax.add_patch(FancyArrowPatch((ix + 1, yy), (ix + 6 + d, yy), arrowstyle="-|>", mutation_scale=8, color=B_COL, lw=1.8))
    else:
        T(ix + 5, yy + 1.1, "✕", fontsize=10, color="#a2580b", ha="center")
ax.plot([ix + 15, ix + 15], [73.2, 75.8], color=INK, lw=4, solid_capstyle="butt")
T(ix + 14, 51, "side view of a bay: the gripper\ngoes straight in, level", fontsize=9.5, color=INK2, ha="center")
T(ix, 42, "Output", fontsize=12, fontweight="bold")
T(ix, 39.2, "Per bay and gap: share reached\nstraight in, share reaching the\nback; depth maps; 3D viewer.", fontsize=10.3, color=INK2, linespacing=1.35)
T(ix, 32.0, f"Best: 10–20 cm gap. At {best['gap_m'] * 100:.0f} cm,\nface reaching the back:", fontsize=10.3, fontweight="bold", linespacing=1.3)
T(ix, 27.4, "  ".join(f"{n} {best['bays'][b]['face_back_pct']:.0f}%" for b, n in enumerate(["Floor", "S1", "S2", "S3"])),
  fontsize=9.6, color=INK2)
T(xb + 2, 28.3, "Run time: gaps 2/10/20/30 cm in parallel, each with 8 IK workers and\n4+4 move_group instances (32 in all); per gap and pass: IK ≈ 6 min,\n"
  "collision checks 11–14 min; ≈ 40 min for both passes.", fontsize=9.6, color=INK2, linespacing=1.35)

# ---------------- shared + comparison
T(4, 19.2, "Shared building blocks", fontsize=13, fontweight="bold")
shared = [("Same robot model", "jaka_kargo50.urdf drives MoveIt, the numpy/Pinocchio kinematics and the\n3D viewer (cross-checked: FK agrees to < 0.1 mm; joint limits identical)."),
          ("Exact rack, fast", "Rack from the STEP CAD file (165k triangles). A pose is first checked\nagainst the rack's bounding boxes; only if those touch, against the mesh."),
          ("Collision verdicts", "Self-collision, floor (wheel contact plane) and rack. The other arm stays\nat its zero pose; poses that only touch it are flagged 'move it aside'.")]
T(4, 21.6, "TCP = centre of the flange face (corrected for B; A used a point 1.6 cm off it along the joint-7 axis, within its 2 cm voxels).",
  fontsize=9.3, color=INK2)
for i, (h, b) in enumerate(shared):
    x = 4 + i * 64
    T(x, 15.6, h, fontsize=11.5, fontweight="bold")
    T(x, 12.8, b, fontsize=10, color=INK2, linespacing=1.35)
T(4, 5.2, "A finds every reachable point but says nothing about the hand's orientation (a pose may reach a point side-on or from above). "
  "B asks the stricter picking question: gripper square to the shelf and level, straight path in.", fontsize=11, color=INK, style="italic")
T(4, 2.4, "Voxel/cell size limits precision: 2 cm runs ±1 cm, 5 cm runs ± a few %. Results: kargo50_reachability/ "
  "(free space) and kargo50_reachability/rack_qr_lab_mock/ (rack).", fontsize=9.6, color=INK2)
out = ROOT / "slides" / "kargo50_reach_methods_full.png"
fig.savefig(out, dpi=100, facecolor="white")
print("wrote", out)
