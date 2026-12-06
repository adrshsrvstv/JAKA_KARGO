#!/usr/bin/env python3
"""Study B: straight-in reach of the RIGHT arm into the rack, robot free to slide sideways at a fixed gap.

One run = one rack placement (gap) and one search pass. Rack cells of 5 cm (rows = height level k x lateral
column j, depth i = 0..11 from the front face). For each height k and lateral offset of the target relative to
the robot (y_rel), Pink solves the TCP onto the front cell with the flange normal along +x (--level: gripper
level, upright or upside down; otherwise roll free), then marches straight in
5 cm at a time warm-starting from the previous solution (a continuous straight-in joint path). Then, per row,
the robot is placed sideways so the row sits at the best few y_rel, and each path is collision-checked
(exact rack mesh via the box/mesh two-stage check, robot, floor) cell by cell from the front: the row's
straight-in depth is the deepest cell reached with every cell in front of it also reached.

Needs the obstacle folder from step_to_obstacle.py (obstacle.json + obstacle.stl) and running move_group
backends, one per ROS domain (tools/backends.sh); see run_all_gaps.sh for the full study."""
import argparse, json, sys, time, os
import multiprocessing as mpc
from pathlib import Path
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)                     # pink_ik
sys.path.insert(0, os.path.dirname(HERE))    # kargo50_reachability, kargo50_obstacle_reach
import kargo50_reachability as kr
import kargo50_obstacle_reach as kor

RES, NX = 0.05, 12
OTHER = "arm_l"

# ---------------------------------------------------------------- IK workers
# Settings reach the workers through the initializer: with the spawn start method they do not share the
# parent's globals.
_IK = {}
def _ik_init(urdf, level, seeds):
    from pink_ik import FlangeIK
    _IK.update(ik=FlangeIK(urdf, roll_free=not level), level=level, seeds=seeds)

def _ik_task(t):
    """(k, m, xs, y, z, seed) -> branches: list of (n_reached, dof) arrays marching straight in."""
    k, m, xs, y, z, seed = t
    ik = _IK["ik"]; rng = np.random.default_rng(seed)
    lo, hi = np.maximum(ik.lo, -np.pi), np.minimum(ik.hi, np.pi)
    out, seen = [], []
    from pink_ik import R_LEVEL, R_GOAL
    for s in range(_IK["seeds"]):
        R = R_LEVEL[s % 2] if _IK["level"] else R_GOAL
        q, ok = ik.solve(np.array([xs[0], y, z]), rng.uniform(lo, hi), R=R)
        if not ok or any(np.abs(q - p).max() < 0.15 for p in seen):
            continue
        seen.append(q); path = [q]
        for x in xs[1:]:
            q, ok = ik.solve(np.array([x, y, z]), q, iters=60, R=R)
            if not ok or np.abs(q - path[-1]).max() > 0.6:   # lost the solution or jumped: path ends
                break
            path.append(q)
        out.append(np.array(path, np.float32))
    return k, m, out

# ---------------------------------------------------------------- collision workers
def _set_shift(s):
    if kor._W.get("shift") == s:
        return
    from moveit_msgs.msg import CollisionObject
    for v in (kor._W["box"], kor._W["mesh"]):
        co = CollisionObject(); co.id, co.header.frame_id, co.operation = "rack", "base_link", CollisionObject.MOVE
        co.pose.position.y = -float(s); co.pose.orientation.w = 1.0
        kor._apply(v.node, co)
    kor._W["shift"] = s

def _col_task(t):
    """(s, names, items[(item_id, Q)]) -> [(item_id, depth, strict flags)]: contiguous valid cells from the front."""
    s, names, items = t
    _set_shift(s)
    res = []
    for iid, Q in items:
        st = []
        for q in Q:
            c = kor._two_stage(names, q, OTHER)
            if c == 0:
                break
            st.append(c == 2)
        res.append((iid, len(st), np.array(st, bool)))
    return res

def _domains(s):
    """'120-123' or '120,121,122' -> [120, 121, 122, 123]"""
    out = []
    for part in s.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return out

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", help="obstacle folder of one gap (obstacle.json, obstacle.stl)")
    ap.add_argument("--box-domains", required=True, help="ROS domains of the bounding-box move_groups, e.g. 120-123")
    ap.add_argument("--mesh-domains", required=True, help="ROS domains of the exact-mesh move_groups (same count)")
    ap.add_argument("--ik-procs", type=int, default=6, help="IK worker processes")
    ap.add_argument("--seeds", type=int, default=16, help="random IK start poses per front cell")
    ap.add_argument("--options", type=int, default=8, help="sideways robot positions checked per row")
    ap.add_argument("--seed-offset", type=int, default=0, help="changes the random starts (one value per pass)")
    ap.add_argument("--level", action="store_true", help="gripper level (joint-7 axis vertical, upright or upside down)")
    ap.add_argument("--sub", default="", help="output subfolder (one per pass, e.g. L1)")
    a = ap.parse_args()
    folder, boxd, meshd, nik, sub = Path(a.folder), _domains(a.box_domains), _domains(a.mesh_domains), a.ik_procs, a.sub
    SEEDS, OPTIONS, OFFSET = a.seeds, a.options, a.seed_offset
    assert len(boxd) == len(meshd), "need as many mesh domains as box domains"
    from ament_index_python.packages import get_package_share_directory
    urdf_path = str(Path(get_package_share_directory("jaka_kargo50_description")) / "urdf" / "jaka_kargo50.urdf")
    from pink_ik import ACTIVE
    meta = json.loads((folder / "obstacle.json").read_text())
    urdf = kr.load_urdf(); floor_z = kr.floor_height(urdf); floor_top = floor_z - kr.FLOOR_GAP
    lo, hi = np.array(meta["extent"]["min"]), np.array(meta["extent"]["max"])
    front = lo[0]
    xs = front + RES / 2 + RES * np.arange(NX)
    ny = int(round((hi[1] - lo[1]) / RES))                  # 18 columns
    yc = lo[1] + RES / 2 + RES * np.arange(ny)
    zs, zbay = [], []
    for bi, b in enumerate(meta["bays"]):
        zc = b["z_ceiling"] if b["z_ceiling"] is not None else b["z_floor"] + 0.5
        for z in np.arange(floor_z + RES / 2, hi[2] + 0.5, RES):
            if b["z_floor"] <= z <= zc:
                zs.append(z); zbay.append(bi)
    zs, zbay = np.array(zs), np.array(zbay)
    yrel = lo[1] + RES / 2 + RES * np.arange(-18, 22)        # target y relative to the robot (5 cm grid)
    yrel = yrel[(yrel > -1.35) & (yrel < 0.65)]
    log = lambda m: print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)
    t0 = time.time()
    # 1) kinematics (independent of the lateral position)
    ctx = mpc.get_context("spawn")
    tasks = [(k, m, xs, yrel[m], zs[k], 1000 * k + m + 7919 * OFFSET) for k in range(len(zs)) for m in range(len(yrel))]
    paths = {}
    with ctx.Pool(nik, initializer=_ik_init, initargs=(urdf_path, a.level, SEEDS)) as p:
        for k, m, br in p.imap_unordered(_ik_task, tasks, chunksize=8):
            paths[k, m] = br
    kd = np.array([[max((len(b) for b in paths[k, m]), default=0) for m in range(len(yrel))] for k in range(len(zs))])
    log(f"IK: {len(tasks)} front cells x {SEEDS} seeds, {sum(len(v) for v in paths.values())} straight-in paths "
        f"({time.time() - t0:.0f}s); kinematic depth by height: max {kd.max(1).tolist()}")
    # 2) collision checks: per row (j, k) the OPTIONS best y_rel, all of their paths
    q = ctx.Manager().Queue()
    for d in zip(boxd, meshd):
        q.put(d)
    pool = ctx.Pool(len(boxd), initializer=kor._winit, initargs=(q, str(folder), floor_top))
    items, by_s = [], {}
    for k in range(len(zs)):
        order = sorted(range(len(yrel)), key=lambda m: (-kd[k, m], -len(paths[k, m]), abs(yrel[m] + 0.35)))
        for m in [m for m in order if kd[k, m] > 0][:OPTIONS]:
            for bidx, Q in enumerate(paths[k, m]):
                for j in range(ny):
                    s = round(float(yc[j] - yrel[m]), 4)
                    iid = len(items); items.append((j, k, m, bidx, s))
                    by_s.setdefault(s, []).append((iid, Q))
    ctasks = []
    for s, its in by_s.items():
        for i in range(0, len(its), 40):
            ctasks.append((s, list(ACTIVE), its[i:i + 40]))
    depth = np.zeros((ny, len(zs)), int); best = {}
    done = 0
    for res in pool.imap_unordered(_col_task, ctasks):
        for iid, d, st in res:
            j, k, m, bidx, s = items[iid]
            cur = best.get((j, k))
            score = (d, st.sum(), -abs(s))
            if d > 0 and (cur is None or score > cur[0]):
                best[j, k] = (score, m, bidx, s, st)
                depth[j, k] = d
        done += 1
        if done % 200 == 0:
            log(f"  collision tasks {done}/{len(ctasks)}")
    pool.terminate()
    log(f"collision checks done: {len(items)} paths ({time.time() - t0:.0f}s)")
    # 3) poses per reached cell + stats
    from pink_ik import FlangeIK
    ch = kr.Chain(urdf, "arm_r_tcp")
    P = {"names": np.array(ACTIVE), "cell": [], "q": [], "tcp": [], "shift": [], "strict": []}
    for (j, k), (score, m, bidx, s, st) in best.items():
        Q = paths[k, m][bidx][:len(st)]
        for i in range(len(st)):
            P["cell"].append((i, j, k)); P["q"].append(Q[i]); P["shift"].append(s); P["strict"].append(st[i])
    P = {k: np.array(v) for k, v in P.items()}
    P["tcp"] = ch.positions(P["q"].astype(np.float64)).astype(np.float32)
    (folder / sub).mkdir(exist_ok=True)
    np.savez_compressed(folder / sub / "oriented_poses.npz", xs=xs, yc=yc, zs=zs, zbay=zbay, depth=depth, **P)
    out = {"gap_m": meta["placement"]["gap"], "seconds": round(time.time() - t0), "bays": []}
    for bi, b in enumerate(meta["bays"]):
        ks = np.flatnonzero(zbay == bi)
        D = depth[:, ks].ravel()
        share = D.sum() / (len(D) * NX)
        d90 = max([d for d in range(NX + 1) if (D >= d).mean() >= 0.9], default=0)
        out["bays"].append({"name": b["name"], "right": round(float(share), 3),
                            "depth_90pct_covered": round(min(d90 * RES, hi[0] - lo[0]), 2),
                            "max_depth": round(min(D.max() * RES, hi[0] - lo[0]), 2),
                            "rows_reached_pct": round(float((D > 0).mean()), 3)})
    (folder / sub / "oriented.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out))

if __name__ == "__main__":
    main()
