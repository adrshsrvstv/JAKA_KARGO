# Kargo 50 reach studies

![How the reach studies were computed](slides/kargo50_reach_methods.png)

The slide covers two studies: **A**, the robot's reach in free space (no rack), and **B**, picking boxes from the rack. A third run, A's method repeated with the rack in place, is kept as supplementary material at the end; it is not on the slide.

| | **A. Reach envelope (free space)** | **B. Box picking from the rack (straight in, gripper level)** |
|---|---|---|
| Question | Where can each flange get to at all, in any orientation, with nothing around the robot? | Can a parallel gripper on the right arm go straight into a shelf to a box? |
| Search | Random joint sampling + forward kinematics | Inverse kinematics (Pinocchio + Pink) at each target |
| Orientation | Any | Fully fixed: flange face parallel to the rack face, normal pointing into the rack, gripper level (joint-7 axis vertical; upright or upside down) |
| Path | Not considered (point reachability only) | The whole straight line from the rack front to the point must be reached, from one robot position, with a continuous joint path |
| Robot position | Fixed, no obstacle | Fixed distance from the rack per run; free to slide sideways along it |
| Arms | Left and right | Right |
| Collision checks | MoveIt `/check_state_validity` against the robot and floor | Same, plus the rack (exact CAD mesh) |
| Grid | 2 cm voxels | 5 cm cells |

## Common to both

- **Robot model:** `jaka_kargo50_description/urdf/jaka_kargo50.urdf` is the single source. MoveIt, the numpy kinematics (`kargo50_reachability.py`), Pinocchio and the three.js viewers all load it.
  - Forward kinematics from Pinocchio and the numpy chain agree to machine precision (2·10⁻¹⁵ over 2,000 random poses); the viewer's FK agrees with an independent FK to < 0.1 mm.
  - Joint limits are identical in all of them.
- **End point:** `arm_l_tcp` / `arm_r_tcp`, the centre of the link-7 flange face: 0.1403 m out from the link-7 frame along its x axis and ±0.0157 m along the joint-7 axis (the face is off the arm's centreline; measured on the mesh, mirrored left/right). Its z axis is the flange normal. No gripper is modelled.
  - Study A ran before this 1.57 cm offset was added, so its end point sat on the arm centreline, 1.6 cm from the face centre. That is within A's 2 cm voxels; A was not re-run. B uses the corrected TCP.
- **Moving joints:** torso lift `body_j1`, waist `body_j2`, and the arm joints `arm_*j1..7`, within URDF limits. The AGV base and the head are fixed.
- **Floor:** a box whose top is 5 mm below the wheel contact plane (`base_link` z = −0.313).
- **Other arm:** stays at its zero pose. A pose that only touches it is kept but flagged "other arm must move aside"; the viewers show the flag.
- **Rack** (B and the supplementary run only): `Rack_QR_lab_mock.STEP`, converted by `step_to_obstacle.py`. It's placed centred in front of the robot, with its long face parallel to the base front edge (`base_link` x = 0.324).
  - **Collision verdicts use the exact mesh** (165k triangles), in two stages for speed:
    - each pose is first checked against the rack's 32 part bounding boxes;
    - box-clear means mesh-clear;
    - a self or floor contact is a collision either way;
    - every other case is decided against the mesh.
  - Box and mesh scenes run in separate `move_group` instances, one per ROS domain, many in parallel.

## A. Reach envelope (free space)

No obstacle: only the robot itself and the floor. Tool: `kargo50_reachability.py`.

1. **Sample** 12,000,000 random configurations of the 9 joints per arm, uniformly within the limits. Run forward kinematics to get the flange position of each.
2. **Bin** the flange positions into 2 cm voxels, keeping up to 6 configurations per voxel as candidates.
3. **Collision-check** the candidates in MoveIt. With no obstacle, only the outer shell needs checking, so the envelope is peeled from outside in: 782,810 checks.
4. **Exact extremes.** The maximum reach forward, back, left, right and up is refined with L-BFGS-B plus a collision-checked hill climb, to ±1 mm.

One run, about 55 min. Results (`kargo50_reach.*` in this folder):

| | Per arm | Both arms |
|---|---|---|
| Reachable volume | 4.8 m³ | 7.6 m³ |
| Forward, past the base front edge | 0.86 m | |
| Sideways, past the base side edge (outward) | 0.85 m | |
| Backward, past the base rear edge | 0.22 m | |
| Height above the floor | 2.44 m | |

These numbers say nothing about how the hand is oriented. A point may be reached side-on or from above, which a gripper picking boxes can't use. That's why study B exists.

## B. Box picking: straight in, gripper level

The robot's right arm carries a parallel gripper and picks boxes from the shelves. To grip a box, the gripper must approach the box face, and therefore the rack face, straight on: flange face parallel to it, moving straight in. The gripper's fingers are in line with the arm piece that joins the flange to joint 7, and must stay horizontal. So the joint-7 axis must be vertical; upside down (rotated 180° about the approach axis) is allowed. The orientation is therefore fully fixed, with two variants. With no gripper modelled yet, the flange stands in for it.

1. **Target cells:** the rack interior in 5 cm cells, 12 deep × 18 across × 53 heights.
   - A *row* is one height and one sideways spot.
   - The flange enters at the front of a row and moves straight in along it.
2. **IK at the front** uses two libraries:
   - **Pinocchio** is the robot model. It loads the URDF and gives the flange pose for given joint angles (forward kinematics), the Jacobian (how the flange moves when each joint moves a little) and the joint limits. A reduced model locks the left arm, head and wheels, leaving the torso lift, waist and the 7 right-arm joints. Using a tested library for this, rather than hand-written kinematics, avoids sign and frame errors; its FK agrees with the numpy kinematics to 2·10⁻¹⁵.
   - **Pink** is the IK solver built on Pinocchio. Each step it takes the flange pose and Jacobian from Pinocchio and solves a small quadratic program (QP; solver daqp) for the next joint motion, within the joint limits, and repeats until the target is met. Its goals are:
     - Frame task on `arm_r_tcp`: position and full orientation, cost 1. The target orientation has the TCP z axis (flange normal) along +x of `base_link` (into the rack) and the TCP x axis (the joint-7 axis) along +z (upright) or −z (upside down).
     - A small posture task, plus joint limits.
   - Solved when the position error is < 2 mm and the full orientation is within 0.5° of the target. Half the start poses aim for upright, half for upside down.
   - Checked afterwards on every stored pose with the numpy FK: the normal and the level are both within 0.5°; 45–49% of the poses are upside down.
   - IK is independent of where the robot stands sideways, so it is solved once per height and per sideways offset of the target relative to the robot: 2,120 front cells per gap.
   - Each cell gets 24 random start poses: 50,880 IK solves per gap and pass.
3. **March straight in** in 5 cm steps. Each step is warm-started from the previous solution, which makes the joint path continuous. A path ends when IK fails or a joint jumps by more than 0.6 rad. This gave 21,719–23,145 straight-in paths per gap and pass, each at most 11 steps.
4. **Slide sideways and collision-check** in MoveIt:
   - For each row, take the 12–16 sideways robot positions with the deepest IK paths.
   - Move the rack in the planning scene (a `CollisionObject` MOVE).
   - Check each path cell by cell from the front.
   - The row's depth is the deepest cell reached with every cell in front of it also clear.
   - That came to 196,542–259,974 path × position combinations per gap and pass.
5. **Repeat with new random seeds** and keep, row by row, the deepest verified path. There were two passes:

   | Pass | IK start poses | Sideways positions per row |
   |---|---|---|
   | 1 | 24 | 12 |
   | 2 | 24 (new random seeds) | 16 |

   The second pass improved 71 of 954 rows at the 2 cm gap (where the arm is cramped), 26 at 10 cm, 13 at 30 cm and 1 at 20 cm. So the 20 cm result is settled, and the 2 cm values may still rise by a few percent.

Each gap and pass took about 6 min of IK on 8 worker processes, plus 11–14 min of collision checks on 4 + 4 `move_group` instances. All four gaps ran in parallel (32 `move_group` instances), about 40 min for both passes.

Results, right arm. Each cell is the share of the bay's volume reached straight in, then (in brackets) the share of the bay's face where the flange gets to the back (≥ 0.55 of 0.60 m):

| Gap | Floor bay | Shelf 1 | Shelf 2 | Shelf 3 |
|---|---|---|---|---|
| 2 cm (as specified) | 44% (0%) | 62% (57%) | 53% (48%) | 37% (0%) |
| **10 cm** | **61% (62%)** | **64% (64%)** | **52% (50%)** | 35% (0%) |
| **20 cm** | **62% (64%)** | **64% (64%)** | **52% (50%)** | 29% (0%) |
| 30 cm | 55% (35%) | 58% (64%) | 47% (35%) | 20% (0%) |

- **About 36–37% of every bay's face can't be entered at all:** the flange needs clearance from the posts, the shelf surfaces and the struts above. So ~64% of the face reaching the back is the maximum possible.
- **10–20 cm from the rack works best**, with 20 cm marginally ahead. The floor bay needs room for the arm to bend down and in; at 2 cm the flange can't reach the back of it.
- **Keeping the gripper level costs mostly on shelf 2:** about half of its face reaches the back, against ~60–64% when rotation about the approach axis was free. Floor bay and shelf 1 are essentially unchanged.
- **Shelf 3 never reaches the back**; this is the arm's height limit.
- **The top of the rack (2.35 m) is out of reach at every gap.**

## Supplementary: A's method with the rack in place (not on the slide)

Before study B, A's method was also run with the rack in front of the robot (tool `kargo50_obstacle_reach.py`). It answers "which parts of each bay can the flange reach in any orientation". For picking, B's stricter question replaces it; it is kept here for reference.

Differences from the free-space run:

- Every voxel is collision-checked, not only the outer shell, because the rack blocks regions inside the envelope.
- **Grow** step: voxels whose samples all collide, for example deep in the shelves, are retried with small random changes to the valid configurations of neighbouring voxels, round after round until a round adds almost nothing.
- No exact-extremes step.

| Run | Samples per arm | MoveIt collision checks | Result |
|---|---|---|---|
| Rack at 2 cm gap, 2 cm voxels | 12,000,000 | 10,186,253 box + 6,482,267 mesh | `rack_qr_lab_mock/supplementary_any_orientation/`, 558k voxels per arm (1.9 h on 32 `move_group` instances) |
| Rack at 2/10/20/30 cm gaps, 5 cm quick check | 600,000 per gap | not logged | superseded by B |

Rack at the 2 cm gap, both arms, any orientation: share of each bay's clear space reached:

| Floor bay (0–0.54 m) | Shelf 1 (0.61–1.14 m) | Shelf 2 (1.21–1.74 m) | Shelf 3 (1.80–2.28 m) | Top (2.35 m) |
|---|---|---|---|---|
| 76% | 100% | 100% | 72% | 0% |

## Code and architecture

All tools are Python 3 on ROS 2 Jazzy. They share three layers:

```
 kinematics              collision                         output
 ----------              ---------                         ------
 URDF ──> numpy Chain    MoveIt move_group (one per ROS    JSON tables, NPZ poses,
     └──> Pinocchio      domain) ── /check_state_validity  STL surfaces, PNG figures,
          + Pink (B)     /apply_planning_scene             three.js HTML viewers
```

- **Kinematics** never calls ROS. It is vectorised numpy (A) or Pinocchio + Pink (B), so millions of poses are cheap.
- **Collision** is always MoveIt, so the verdicts match what the planner will see. It is the slow part (a few milliseconds per check; the free-space run averaged about 4 ms), so the designs below exist mainly to make as few checks as possible and to run many in parallel.
- **Every pose that is kept** stores its joint values, so the viewers can show the exact arm pose for any reached point.

### Shared building blocks (`scripts/kargo50_reachability.py`)

| Piece | What it does |
|---|---|
| `load_urdf()`, `floor_height()` | Read `jaka_kargo50.urdf` from the installed `jaka_kargo50_description`; floor = lowest wheel contact point. |
| `Chain(urdf, tip)` | Numpy forward kinematics for one chain (`base_link` → `arm_l_tcp` / `arm_r_tcp`): the 9 moving joints in order (`body_j1`, `body_j2`, `arm_*j1..7`) and their limits. `positions(q)` and `transforms(q)` take a batch `(N, 9)` and return all poses at once. |
| `Validity(other_arm, domain_id)` | Client for MoveIt's `/check_state_validity`. With a `domain_id` it opens its own rclpy context and executor, so one process can talk to several `move_group` instances on different ROS domains. `classify()` turns the reply into a three-way verdict: **2** collision-free, **1** touches only the other arm (it would have to move aside), **0** collision. |
| `add_floor()` | Adds the floor box to the planning scene (top 5 mm below the wheel contact plane). |

### A. Reach envelope (free space): `scripts/kargo50_reachability.py`

A single script with subcommands; each reads the previous step's files from `--out`:

```
compute ──> kargo50_reach_voxels.npz, kargo50_reach_poses.npz, *.stl, kargo50_reach.json
   │
extremes ─> kargo50_reach_extremes.json   (exact maximum reach, then re-runs report)
report ───> kargo50_reach.json / .png     (tables and figure, no ROS)
viewer ───> kargo50_reach_viewer.html     (three.js, meshes embedded)
render ───> kargo50_reach_3d.png          (VTK still image)
publish ──> RViz markers of the envelope
```

How `compute` works, per arm:

1. **`sample_voxels()`** draws random joint vectors in chunks of 200k: uniform within the limits (±2π joints sampled in ±π, which covers the same positions).
   - Half of each chunk keeps the elbow and wrist joints (j4, j6, j7) near zero. Uniform sampling rarely produces a stretched-out arm, and those poses form the outer boundary.
   - Each flange position is binned into a voxel key on a fixed grid. At most `--per-voxel` (6) random configurations per voxel are kept, using a sort by key plus a random tie-break; this keeps memory flat however many samples are drawn.
   - **Expand rounds** (6): configurations from the current outer shell are perturbed (σ = 0.03, 0.1 or 0.3 rad) and re-added. This pushes the envelope outward until it stops growing.
   - Points below the floor are dropped before any collision check.
2. **`peel()`** finds the outer shell of the occupied voxels with `scipy.ndimage` (label the empty space connected to the grid border; dilate it by one voxel). Each shell voxel's candidates are checked in MoveIt until one is valid; a candidate valid with the other arm at zero is preferred. Voxels with no valid candidate are removed, which exposes a new shell. This repeats until the whole shell is valid. Only the shell is checked because, with no obstacle, a collision can only shrink the envelope from outside: 782,810 checks instead of one per voxel.
3. **`solid()`** closes one-voxel gaps and fills enclosed holes. **`surface_mesh()`** turns the voxel boundary into a Taubin-smoothed triangle mesh (`*.stl`).
4. **`extremes`**: for each key direction (front, back, left, right, up), `_refine()` starts from the 20 best surface poses. It runs an unconstrained L-BFGS-B maximisation; if the optimum collides, it bisects back to the furthest valid point. Then a collision-checked stochastic hill climb with an adaptive step continues until the step is < 0.2 mrad. Result: reach to ±1 mm instead of ±1 cm.

The free-space run used one `move_group` (the normal MoveIt demo launch), sequentially: about 55 min.

### B. Box picking from the rack

B is a pipeline of small scripts in `scripts/picking/`. They import `kargo50_reachability.py` and `kargo50_obstacle_reach.py` from `scripts/`. `run_all_gaps.sh` runs the whole study as it was run for the results.

```
step_to_obstacle.py  (rack STEP ──> obstacle.json + obstacle.stl, once per gap)
        │
        ▼
pink_ik.py  FlangeIK ◄─── oriented_gap.py  (one run = one gap, one pass)
                              │ stage 1: IK pool (N processes)
                              │ stage 2: collision pool (N processes, each 1 box + 1 mesh move_group)
                              ▼
                      <gap>/<pass>/oriented_poses.npz, oriented.json
                              │
merge_passes.py  ──> <gap>/oriented_poses.npz, oriented.json   (best row of all passes)
        │
        ├── plot_oriented.py    ──> kargo50_rack_gap_check.png / .json
        └── oriented_viewer.py  ──> kargo50_rack_gap_viewer.html  (+ oriented_viewer_template.html)
```

**`scripts/step_to_obstacle.py`**. It reads the STEP with gmsh/OpenCASCADE and turns it so its long face looks at the robot, `--gap` in front of the base front edge, standing on the floor. It writes:
- `obstacle.json`: one bounding box per solid, and the shelf bays found from the panel tops and strut bottoms;
- `obstacle.stl`: the surface mesh.

**`pink_ik.py`, class `FlangeIK`.**
- Builds a Pinocchio model from the URDF and reduces it with `buildReducedModel`, locking every joint except the torso lift, waist and `arm_rj1..7`.
- Pink tasks:
  - a `FrameTask` on `arm_r_tcp` (position plus full orientation);
  - a `PostureTask` (cost 10⁻³) that pulls towards the start pose, so redundant joints don't drift.
- `solve(target, q0, R)` repeats `pink.solve_ik` (QP, daqp solver, joint limits as constraints) and integrates the result for up to 200 steps, until the error is < 2 mm and < 0.5°.
- Two goal rotations, `R_LEVEL[0]` and `R_LEVEL[1]`: gripper level upright and upside down.

**`oriented_gap.py <gap folder> --box-domains A-B --mesh-domains C-D`.** The study for one gap and one pass. Options: `--level` (gripper level), `--seeds`, `--options`, `--seed-offset` (one per pass), `--ik-procs`, `--sub` (output subfolder per pass). The IK workers are started with the `spawn` method, so the options are handed to them through the pool initializer rather than read from module globals.

1. **Grid.** Cell centres `xs` (12 depths), `yc` (18 columns) and `zs` (heights inside the bays), all from `obstacle.json`.
2. **Stage 1, kinematics, in a process pool.**
   - IK does not depend on where the robot stands sideways. So it is solved per height `z` and per sideways offset `y_rel` of the target *relative to the robot*, not per rack column: 53 heights × 40 offsets = 2,120 tasks.
   - Each task (`_ik_task`) solves the front cell from `SEEDS` random start poses, alternating upright and upside down. It discards solutions within 0.15 rad of one already found.
   - It then marches each solution in, 5 cm at a time, warm-starting from the previous step. A path ends when IK fails or any joint moves more than 0.6 rad in one step.
   - The pool uses the `spawn` start method, so each worker loads Pinocchio once (`_ik_init`).
3. **Stage 2, collisions, in a second process pool.**
   - Each worker (`kargo50_obstacle_reach._winit`) gets its own pair of `move_group` instances from a queue: one with the rack as 32 bounding boxes, one with the exact mesh. Each instance runs on its own ROS domain.
   - For every rack row (column `j`, height `k`), the `OPTIONS` offsets with the deepest IK paths are chosen. Each gives a robot sideways shift `s = yc[j] − y_rel`.
   - Tasks are grouped by shift. A worker moves the rack once per group (`_set_shift`: a `CollisionObject` MOVE to y = −s), then checks paths cell by cell from the front, stopping at the first collision.
   - **`_two_stage()`** decides each pose:
     - box scene clear → the mesh is clear too;
     - contact with the robot itself or the floor → collision regardless of the rack;
     - only otherwise is the mesh scene asked.

     Most poses never need the slow mesh check.
   - The deepest result per row is kept. Ties go to more poses valid with the other arm at zero, then to the smaller shift.
4. **Output** (in `<gap>/<SUB>/`):
   - `oriented_poses.npz`: depth per row; for each reached cell, its joint values, TCP, robot shift and strict flag;
   - `oriented.json`: per-bay summary.

**`merge_passes.py <gap folder> <pass> <pass> …`.** For each row it keeps the pass with the deepest path (then the most strict poses). It writes the merged files plus `rows_improved_by_last_pass` and `cells_added_by_last_pass`, which show whether another pass is worth running.

**`plot_oriented.py` and `oriented_viewer.py`.**
- `plot_oriented.py` reads the merged files of all gaps and draws the gap-check figure.
- `oriented_viewer.py`:
  - embeds the robot meshes, the rack mesh and the per-gap poses (base64) into `oriented_viewer_template.html`;
  - for each pose, it adds an upright / upside-down flag, computed by forward kinematics.
- In the browser, three.js rebuilds the robot from the URDF joints. It moves the robot sideways to each pose's shift and draws the straight-in line.

**Parallel run.**
- All four gaps run at the same time, each `oriented_gap.py` with 8 IK processes and 4 + 4 `move_group` instances: 32 instances on ROS domains 120–135 (box) and 140–155 (mesh).
- `scripts/tools/backends.sh start 120-135 140-155` starts the MoveIt demo launch without RViz on each domain. It waits for "You can start planning" and records the process groups so `backends.sh stop` stops them together.
- Stage 1 takes about 6 min per gap and pass, stage 2 11–14 min. Two passes took about 40 min in total.

### Supplementary: A's method with the rack, `scripts/kargo50_obstacle_reach.py`

It reuses A's sampling and file layout (so `report` and `viewer` work on its output), and B's two-stage collision workers (`Pool`, `_winit`, `_two_stage`). Differences from A:

- `Pool.best()` checks **every** voxel's candidates in parallel, in chunks of 400, because the rack can block points inside the envelope.
- `_grow()` retries voxels whose samples all collide (deep in the shelves) from perturbed valid neighbours, in rounds with a check budget, until a round adds almost nothing.
- `bays` computes the per-bay statistics and figure.

## Folder layout

```
kargo50_reachability/
├── README.md, requirements.txt
├── slides/                       kargo50_reach_methods.png (short), _detail.png, _full.png (most detailed)
├── free_space/                   A: results of the 2 cm run; previous_3cm/ = earlier 3 cm run
├── rack_qr_lab_mock/
│   ├── picking/                  B: figure, viewer, screenshots
│   │   └── runs/                 B: raw data per gap (gap_0.02 … gap_0.30: rack placement, merged
│   │                                result, passes L1/ L2/) and logs/ of every run
│   └── supplementary_any_orientation/   A's method with the rack at 2 cm: rack placement + results
└── scripts/
    ├── kargo50_reachability.py, kargo50_reach_viewer_template.html   A + shared kinematics/collision
    ├── kargo50_obstacle_reach.py                                     supplementary + parallel collision workers
    ├── step_to_obstacle.py                                           rack STEP -> obstacle.json/.stl
    ├── picking/                  B: pink_ik.py, oriented_gap.py, merge_passes.py, plot_oriented.py,
    │                                oriented_viewer.py (+ template), run_all_gaps.sh
    ├── slides/                   methods_slide.py, methods_slide_detail.py, methods_slide_full.py
    └── tools/                    backends.sh, screenshot_gap_viewer.mjs, screenshot_rack_viewer.mjs
```

The HTML viewers are committed as a backup. They are large (50–85 MB each) because they embed the robot and rack
meshes; open them in a browser (three.js loads from jsDelivr, so they need internet access). Not committed
(`.gitignore`): the per-gap rack meshes in `picking/runs/*/obstacle.stl`, 8 MB copies of the same rack that
`run_all_gaps.sh` regenerates with `step_to_obstacle.py`.

## Files

| File | What |
|---|---|
| `slides/kargo50_reach_methods.png` | The one-slide overview above (about 30 s to read) |
| `slides/kargo50_reach_methods_detail.png` | A second slide with more method detail: each step, its key number, and the results |
| `slides/kargo50_reach_methods_full.png` | The original, most detailed slide: every step with its counts and run times, plus the supplementary rack run |
| `free_space/kargo50_reach.png`, `kargo50_reach_3d.png`, `kargo50_reach.json`, `kargo50_reach_extremes.json`, `*.stl`, `*.npz` | A, free space (2 cm) |
| `free_space/kargo50_reach_viewer.html`, `kargo50_reach_viewer_*.png` | A: three.js viewer, click to pose, and its screenshots |
| `free_space/previous_3cm/` | Earlier 3 cm free-space run |
| `rack_qr_lab_mock/picking/kargo50_rack_gap_check.png` / `.json` | B: share reached and reaching the back vs. gap, plus depth maps of every bay |
| `rack_qr_lab_mock/picking/kargo50_rack_gap_viewer.html` | B: viewer with a distance selector; the robot slides sideways to each pose; shows the straight-in approach line and whether the gripper is upside down |
| `rack_qr_lab_mock/picking/kargo50_rack_gap_viewer_*.png` | B: viewer screenshots |
| `rack_qr_lab_mock/picking/runs/gap_<m>/` | B, one gap: `obstacle.json` (rack placement), merged `oriented.json` / `oriented_poses.npz`, passes `L1/`, `L2/` |
| `rack_qr_lab_mock/picking/runs/logs/` | B: the log of every gap and pass (the slides take their counts from these) |
| `rack_qr_lab_mock/supplementary_any_orientation/obstacle.json`, `obstacle.stl` | The rack at the 2 cm gap, in `base_link` |
| `rack_qr_lab_mock/supplementary_any_orientation/kargo50_reach.*`, `kargo50_rack_bays.*`, `kargo50_reach_viewer*` | Supplementary: A's method with the rack at the 2 cm gap; not on the slides |

## Reproducing

Run from `jaka_kargo_ros2/` with the workspace built and sourced (`source install/setup.bash`). Commands that check
collisions need `move_group` running: one demo launch for A, or several backends from `scripts/tools/backends.sh`.
Extra Python packages: `requirements.txt` (Pink for B, gmsh for the STEP conversion).

- **A (free space):** `python3 kargo50_reachability/scripts/kargo50_reachability.py compute|extremes|report|render|viewer|publish`. Results go to `kargo50_reachability/free_space/` by default; see the Reachability section of the top-level README.
- **B (picking):** `kargo50_reachability/scripts/picking/run_all_gaps.sh` with `PY` set to the Python that has Pink (and `PY_GMSH` to one with gmsh, if different). It places the rack at each gap, starts 32 backends, runs both passes for all four gaps in parallel, merges them and rebuilds the figure and viewer (about 40 min). The figure and viewer alone: `scripts/picking/plot_oriented.py` and `oriented_viewer.py --default 2` (no ROS backends needed).
- **Slides:** `python3 kargo50_reachability/scripts/slides/methods_slide.py`, `methods_slide_detail.py` and `methods_slide_full.py` (read `free_space/`, `picking/runs/` and, for the full slide, `supplementary_any_orientation/`).
- **Supplementary:** `scripts/step_to_obstacle.py Rack_QR_lab_mock.STEP --out <folder>`, start backends, then `scripts/kargo50_obstacle_reach.py compute --out <folder> --box-domains … --mesh-domains …` and `bays --out <folder>`.
- **Screenshots:** `node scripts/tools/screenshot_gap_viewer.mjs <viewer.html> <output prefix>` (see the file header for the browser it needs).
