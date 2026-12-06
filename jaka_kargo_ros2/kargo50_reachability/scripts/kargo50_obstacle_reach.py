#!/usr/bin/env python3
"""Kargo 50 TCP reachability next to an obstacle (e.g. a rack), checked against its exact CAD mesh.

Prepare the obstacle with step_to_obstacle.py (writes obstacle.json + obstacle.stl into a folder),
start the MoveIt backends, then:

  compute  Sample torso+arm configurations (as kargo50_reachability.py compute), then collision-
           check EVERY voxel - not just the outer shell, because the obstacle makes regions inside
           the envelope unreachable - and grow into regions whose sampled configurations all collide
           (e.g. deep inside shelves) by perturbing nearby collision-free configurations.
           Collision verdicts are those of the exact obstacle mesh: a configuration is checked
           against the obstacle's bounding boxes first (box-clear implies mesh-clear, and a contact
           with the robot itself or the floor is a collision either way); every other case is
           checked against the mesh. Box and mesh scenes live in separate move_group instances
           (one per ROS domain), used in parallel.
  bays     Per-bay statistics and figure (reachable volume, depth into the rack per height and
           across the width, sections) from the compute result.

Results use the kargo50_reachability.py file layout in the obstacle folder, so its `report`,
`viewer` and `publish` commands work on it too (the viewer then also shows the obstacle and bays).

Backends: one `demo.launch.py use_rviz_sim:=true use_rviz:=false` per ROS domain (tools/backends.sh), e.g.
  for d in $(seq 80 95) $(seq 100 115); do ROS_DOMAIN_ID=$d setsid ros2 launch \\
      jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true use_rviz:=false & done
  python3 kargo50_obstacle_reach.py compute --out kargo50_reachability/rack_qr_lab_mock/supplementary_any_orientation \\
      --box-domains 80-95 --mesh-domains 100-115
"""
import argparse
import json
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kargo50_reachability as kr  # noqa: E402


# ----------------------------------------------------------------------------- planning scene
def _collision_objects(folder):
    """(boxes, mesh) CollisionObjects of the obstacle, both with id 'rack'."""
    from geometry_msgs.msg import Point, Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive
    meta = json.loads((Path(folder) / "obstacle.json").read_text())

    def obj():
        co = CollisionObject()
        co.id, co.header.frame_id, co.operation = "rack", "base_link", CollisionObject.ADD
        return co

    boxes = obj()
    for b in meta["boxes"]:
        lo, hi = np.array(b["min"]), np.array(b["max"])
        p = Pose()
        p.orientation.w = 1.0
        p.position.x, p.position.y, p.position.z = ((lo + hi) / 2).tolist()
        boxes.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=(hi - lo).tolist()))
        boxes.primitive_poses.append(p)
    V = read_stl(Path(folder) / "obstacle.stl").reshape(-1, 3)
    uq, inv = np.unique(np.round(V.astype(np.float64), 6), axis=0, return_inverse=True)
    mesh = obj()
    mesh.meshes = [Mesh(vertices=[Point(x=float(x), y=float(y), z=float(z)) for x, y, z in uq],
                        triangles=[MeshTriangle(vertex_indices=[int(i) for i in t]) for t in inv.reshape(-1, 3)])]
    p = Pose()
    p.orientation.w = 1.0
    mesh.mesh_poses = [p]
    return boxes, mesh


def read_stl(path):
    b = Path(path).read_bytes()
    n = int(np.frombuffer(b[80:84], np.uint32)[0])
    return np.frombuffer(b[84:84 + 50 * n], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"]


def _apply(node, co):
    from moveit_msgs.msg import PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene
    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [co]
    cli = node.create_client(ApplyPlanningScene, "apply_planning_scene")
    cli.wait_for_service(timeout_sec=30.0)
    f = cli.call_async(ApplyPlanningScene.Request(scene=scene))
    kr._spin(node, f, 120.0)
    if not (f.result() and f.result().success):
        raise RuntimeError("could not add the obstacle to the planning scene")


# ----------------------------------------------------------------------------- parallel workers
_W = {}


def _winit(domains, folder, floor_top):
    box_dom, mesh_dom = domains.get()
    _W["box"] = kr.Validity("arm_r", domain_id=box_dom)
    _W["mesh"] = kr.Validity("arm_r", domain_id=mesh_dom)
    boxes, mesh = _collision_objects(folder)
    for v, co in ((_W["box"], boxes), (_W["mesh"], mesh)):
        kr.add_floor(v.node, floor_top)
        _apply(v.node, co)


def _two_stage(names, q, other):
    """Verdict against the exact mesh (see module doc); 2 strict, 1 other arm must move, 0 collision."""
    r = _W["box"].raw(names, q)
    if r.valid:
        return 2
    for c in r.contacts:
        b1, b2 = c.contact_body_1, c.contact_body_2
        if "rack" not in (b1, b2) and not (b1.startswith(other) or b2.startswith(other)):
            return 0  # self- or floor collision: independent of the obstacle's shape
    return kr.Validity.classify(_W["mesh"].raw(names, q), other)


def _w_best(task):
    """For each voxel, the first candidate valid with the other arm at zero (else the first valid)."""
    i0, names, other, cand, counts = task
    idx = np.full(len(cand), -1, np.int16)
    strict = np.zeros(len(cand), bool)
    for i in range(len(cand)):
        for j in range(counts[i]):
            c = _two_stage(names, cand[i, j], other)
            if c == 2:
                idx[i], strict[i] = j, True
                break
            if c == 1 and idx[i] < 0:
                idx[i] = j
    return i0, idx, strict, os.getpid(), _W["box"].calls, _W["mesh"].calls


class Pool:
    def __init__(self, box_domains, mesh_domains, folder, floor_top):
        assert len(box_domains) == len(mesh_domains)
        ctx = mp.get_context("spawn")
        q = ctx.Manager().Queue()
        for d in zip(box_domains, mesh_domains):
            q.put(d)
        self.n = len(box_domains)
        self.pool = ctx.Pool(self.n, initializer=_winit, initargs=(q, str(folder), floor_top))
        self.box_calls, self.mesh_calls = {}, {}

    def best(self, names, other, cand, counts, chunk=400):
        """cand (N, K, dof), counts (N,) -> (idx (N,), strict (N,)); idx -1 = no valid candidate."""
        N = len(cand)
        idx = np.full(N, -1, np.int16)
        strict = np.zeros(N, bool)
        tasks = [(i, list(names), other, cand[i:i + chunk], counts[i:i + chunk]) for i in range(0, N, chunk)]
        for i0, ix, st, pid, bc, mc in self.pool.imap_unordered(_w_best, tasks):
            idx[i0:i0 + len(ix)], strict[i0:i0 + len(ix)] = ix, st
            self.box_calls[pid], self.mesh_calls[pid] = bc, mc  # running totals per worker
        return idx, strict

    def calls(self):
        return sum(self.box_calls.values()), sum(self.mesh_calls.values())


# ----------------------------------------------------------------------------- compute
def _group(keys, qs, per_voxel):
    """Sorted (keys, q) -> unique keys, candidate array (N, per_voxel, dof), counts."""
    uniq, first, counts = np.unique(keys, return_index=True, return_counts=True)
    dof = qs.shape[1]
    cand = np.zeros((len(uniq), per_voxel, dof), np.float32)
    for j in range(per_voxel):
        m = counts > j
        cand[m, j] = qs[first[m] + j]
    return uniq, cand, np.minimum(counts, per_voxel)


def _grow(chain, pool, other, shape, origin, res, floor_top, keys, qv, strict, rng, log,
          budget=300_000, max_rounds=40, per_voxel=4, region=None):
    """Grow the valid voxel set into neighbouring voxels from perturbed valid configurations
    (only into `region`, a boolean grid, if given)."""
    from scipy import ndimage
    lo, hi = np.maximum(chain.lower, -np.pi), np.minimum(chain.upper, np.pi)
    total = int(np.prod(shape))
    pose_q = {int(k): (q, s) for k, q, s in zip(keys, qv, strict)}
    struct = ndimage.generate_binary_structure(3, 3)
    for r in range(max_rounds):
        t0 = time.time()
        occ = np.zeros(total, bool)
        occ[np.fromiter(pose_q.keys(), np.int64)] = True
        occ = occ.reshape(shape)
        frontier = ndimage.binary_dilation(occ, struct) & ~occ
        if region is not None:
            frontier &= region
        seeds_m = occ & ndimage.binary_dilation(frontier, struct)
        sk = np.flatnonzero(seeds_m.ravel())
        if not len(sk):
            break
        seeds = np.array([pose_q[int(k)][0] for k in sk], np.float64)
        reps = int(np.clip(budget * 6 // len(seeds), 2, 60))
        q = np.repeat(seeds, reps, axis=0)
        q += rng.normal(0.0, 1.0, q.shape) * rng.choice([0.02, 0.06, 0.15, 0.35], size=(len(q), 1))
        q = np.clip(q, lo, hi)
        p = chain.positions(q)
        ix = np.floor((p - origin) / res).astype(np.int64)
        ok = np.all((ix >= 0) & (ix < shape), axis=1) & (p[:, 2] >= floor_top)
        k = np.full(len(q), -1, np.int64)
        k[ok] = np.ravel_multi_index(ix[ok].T, shape)
        ok &= np.isin(k, np.flatnonzero(frontier.ravel()))
        k, q = k[ok], q[ok]
        order = np.lexsort((rng.random(len(k)), k))
        k, q = k[order], q[order]
        if not len(k):
            break
        first = np.r_[0, np.flatnonzero(np.diff(k)) + 1]
        rank = np.arange(len(k)) - np.repeat(first, np.diff(np.r_[first, len(k)]))
        keep = rank < per_voxel
        k, q = k[keep], q[keep]
        uk, cand, counts = _group(k, q.astype(np.float32), per_voxel)
        if counts.sum() > budget:  # cap the checks of this round
            sel = rng.choice(len(uk), max(1, int(len(uk) * budget / counts.sum())), replace=False)
            uk, cand, counts = uk[sel], cand[sel], counts[sel]
        idx, st = pool.best(chain.names, other, cand, counts)
        new = 0
        for i in np.flatnonzero(idx >= 0):
            pose_q[int(uk[i])] = (cand[i, idx[i]].astype(np.float64), bool(st[i]))
            new += 1
        log(f"    grow round {r + 1}: {len(sk):,} seed voxels, {len(uk):,} frontier voxels tried "
            f"({int(counts.sum()):,} candidates) -> +{new:,} voxels, now {len(pose_q):,} ({time.time() - t0:.0f}s)")
        if new < max(30, 0.0005 * len(pose_q)):
            break
    k = np.array(sorted(pose_q), np.int64)
    return k, np.array([pose_q[int(i)][0] for i in k], np.float32), np.array([pose_q[int(i)][1] for i in k], bool)


def compute(args):
    out = Path(args.out).expanduser()
    log = lambda m: print(m, flush=True)
    parse = lambda s: [int(x) for x in range(int(s.split("-")[0]), int(s.split("-")[1]) + 1)] if "-" in s \
        else [int(x) for x in s.split(",")]
    urdf = kr.load_urdf()
    res = args.resolution
    origin = np.array([-2.0, -2.2, -0.6])
    shape = np.ceil(np.array([4.0, 4.4, 3.4]) / res).astype(int)
    rng = np.random.default_rng(args.seed)
    floor_z = kr.floor_height(urdf)
    floor_top = floor_z - kr.FLOOR_GAP
    pool = Pool(parse(args.box_domains), parse(args.mesh_domains), out, floor_top)
    log(f"{pool.n} parallel workers (box + mesh backend each)")
    vols, pose_data, stats = {}, {}, {}
    for side, s in kr.ARMS.items():
        part = out / f"_partial_{side}.npz"
        chain = kr.Chain(urdf, f"arm_{s}_tcp")
        other = "arm_r" if s == "l" else "arm_l"
        t0 = time.time()
        if part.exists() and args.resume:
            d = np.load(part)
            k, qv, st = d["keys"], d["q"], d["strict"]
            log(f"[{side}] resumed {len(k):,} voxels from {part}")
        else:
            log(f"[{side}] sampling {args.samples:,} configurations")
            keys, qs = kr.sample_voxels(chain, args.samples, res, origin, shape, args.per_voxel, rng,
                                        z_min=floor_top)
            uk, cand, counts = _group(keys, qs, args.per_voxel)
            log(f"[{side}] {len(uk):,} voxels reached by sampling; checking all of them ({int(counts.sum()):,} "
                f"candidates at most) - {time.time() - t0:.0f}s")
            t1 = time.time()
            idx, st = pool.best(chain.names, other, cand, counts)
            ok = idx >= 0
            log(f"[{side}] {ok.sum():,} voxels collision-free, {(~ok).sum():,} without a valid sampled "
                f"configuration ({time.time() - t1:.0f}s; checks so far: box %d, mesh %d)" % pool.calls())
            k, qv, st = uk[ok], cand[ok, idx[ok]], st[ok]
            k, qv, st = _grow(chain, pool, other, tuple(shape), origin, res, floor_top, k, qv, st, rng, log,
                              budget=args.grow_budget)
            np.savez_compressed(part, keys=k, q=qv, strict=st)
        occ = np.zeros(int(np.prod(shape)), bool)
        occ[k] = True
        vols[side] = occ.reshape(tuple(shape))
        pose_data[f"{side}_names"] = np.array(chain.names)
        pose_data[f"{side}_keys"] = k
        pose_data[f"{side}_q"] = qv.astype(np.float32)
        pose_data[f"{side}_tcp"] = chain.positions(qv.astype(np.float64)).astype(np.float32)
        pose_data[f"{side}_strict"] = st
        stats[side] = {"voxels": int(len(k)), "strict_fraction": round(float(st.mean()), 4),
                       "seconds": round(time.time() - t0)}
        log(f"[{side}] {len(k):,} reachable voxels ({st.mean() * 100:.1f}% valid with the other arm at zero) "
            f"- {time.time() - t0:.0f}s")
    vols["both"] = vols["left"] | vols["right"]
    np.savez_compressed(out / "kargo50_reach_poses.npz", **pose_data)
    np.savez_compressed(out / "kargo50_reach_voxels.npz", origin=origin, resolution=res, **vols)
    for name, vol in vols.items():
        V, F = kr.surface_mesh(display_volume(vol), origin, res)
        kr.write_stl(out / f"kargo50_reach_{name}.stl", V, F)
        log(f"wrote kargo50_reach_{name}.stl ({len(F):,} triangles)")
    kr.write_report(out, vols, origin, res, {
        "samples_per_arm": args.samples, "collision_checks": {"box": pool.calls()[0], "mesh": pool.calls()[1]},
        "obstacle": json.loads((out / "obstacle.json").read_text())["source"],
        "method": "every voxel collision-checked against the robot, the floor and the obstacle's exact mesh; "
                  "grown into voxels whose sampled configurations all collided", "arms": stats})
    for p in out.glob("_partial_*.npz"):
        p.unlink()
    log("done")


def display_volume(vol, max_cavity=27):
    """For display meshes only: fill enclosed cavities of up to max_cavity voxels (sampling gaps)."""
    from scipy import ndimage
    lab, n = ndimage.label(~vol)
    if n < 2:
        return vol
    sizes = np.bincount(lab.ravel())
    border = np.unique(np.concatenate([lab[[0, -1]].ravel(), lab[:, [0, -1]].ravel(), lab[:, :, [0, -1]].ravel()]))
    small = sizes <= max_cavity
    small[0] = False
    small[border] = False
    return vol | small[lab]


# ----------------------------------------------------------------------------- bays
def bay_stats(out):
    """Reachable part of each bay's clear space, per arm."""
    out = Path(out)
    meta = json.loads((out / "obstacle.json").read_text())
    d = np.load(out / "kargo50_reach_voxels.npz")
    origin, res = d["origin"], float(d["resolution"])
    floor_z = kr.floor_height(kr.load_urdf())
    shape = d["both"].shape
    centres = [origin[a] + (np.arange(shape[a]) + 0.5) * res for a in range(3)]
    front = meta["extent"]["min"][0]
    result = []
    for b in meta["bays"]:
        zc = b["z_ceiling"] if b["z_ceiling"] is not None else b["z_floor"] + 0.5
        m = [(c >= lo) & (c <= hi) for c, (lo, hi) in zip(centres, (b["x"], b["y"], (b["z_floor"], zc)))]
        sl = np.ix_(*[np.flatnonzero(x) for x in m])
        bay = {"name": b["name"], "floor_above_floor_m": round(b["z_floor"] - floor_z, 3),
               "ceiling_above_floor_m": None if b["z_ceiling"] is None else round(b["z_ceiling"] - floor_z, 3),
               "region_note": "clear space from the shelf surface up to the struts above, over the rack's "
                              "full width and depth" if b["z_ceiling"] is not None else
                              "the 0.5 m above the rack's top surface, over its full width and depth", "slice": sl}
        n = int(np.prod([len(i) for i in [np.flatnonzero(x) for x in m]]))
        for arm in ("left", "right", "both"):
            v = d[arm][sl]
            cnt = int(v.sum())
            xs = centres[0][sl[0].ravel()]
            depth = (np.max(np.where(v.any(axis=(1, 2)), xs, -np.inf)) - front + res / 2) if cnt else 0.0
            depth = min(depth, meta["extent"]["max"][0] - front)  # a voxel reaching the back face
            bay[arm] = {"reachable_fraction": round(cnt / n, 4), "reachable_volume_m3": round(cnt * res ** 3, 4),
                        "max_depth_into_rack_m": round(float(depth), 3)}
        bay["volume_m3"] = round(n * res ** 3, 4)
        result.append(bay)
    return result, d, centres, meta, floor_z, res


def bays(args):
    """Per-bay table (json) and figure: coverage maps and sections."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    out = Path(args.out).expanduser()
    result, d, centres, meta, floor_z, res = bay_stats(out)
    front, back = meta["extent"]["min"][0], meta["extent"]["max"][0]
    ylo, yhi = meta["extent"]["min"][1], meta["extent"]["max"][1]
    nb = len(result)
    import textwrap
    fig = plt.figure(figsize=(21, 4.1 * nb + 1.0), layout="constrained")
    gs = fig.add_gridspec(nb, 4, width_ratios=[1.25, 1.1, 1.1, 1.0])
    cmap = plt.get_cmap("viridis")
    for i, bay in enumerate(result):
        sl = bay["slice"]
        vb = d["both"][sl]
        vl, vr = d["left"][sl], d["right"][sl]
        xs, ys, zs = (centres[a][sl[a].ravel()] for a in range(3))
        ext_xy = [ys[0] - res / 2, ys[-1] + res / 2, xs[0] - front - res / 2, xs[-1] - front + res / 2]
        # (1) top view: fraction of the bay height reachable at each (x, y)
        ax = fig.add_subplot(gs[i, 0])
        frac = vb.mean(axis=2)
        im = ax.imshow(np.where(frac > 0, frac, np.nan), origin="lower", extent=ext_xy, cmap=cmap, vmin=0, vmax=1,
                       aspect="equal", interpolation="nearest")
        ax.set_xlim(yhi + 0.02, ylo - 0.02)  # looking down from above with the robot at the bottom
        ax.set_xlabel("across the rack: y [m] (robot's left on the left)")
        ax.set_ylabel("depth from the rack front face [m]\n(robot side at 0)")
        ax.set_title(f"{bay['name'].upper()} - top view:\nshare of the region's height reachable", fontsize=11,
                     fontweight="bold")
        plt.colorbar(im, ax=ax, fraction=0.04, pad=0.02, label="fraction of height reachable")
        ax.axhline(0, color="k", lw=1); ax.axhline(back - front, color="k", lw=1, ls="--")
        # (2) side section at the rack's centre line (x-z), each arm coloured
        for j, (title, yc) in enumerate((("side section through the rack centre (y = 0)", 0.0),
                                         ("side section 0.3 m left of centre (y = +0.3)", 0.3))):
            ax = fig.add_subplot(gs[i, 1 + j])
            jy = int(np.argmin(np.abs(ys - yc)))
            img = vl[:, jy, :].astype(int) + 2 * vr[:, jy, :].astype(int)
            col = ListedColormap([(1, 1, 1, 0), (0.23, 0.45, 0.9, 0.75), (0.9, 0.33, 0.25, 0.75), (0.55, 0.35, 0.6, 0.85)])
            ax.imshow(img.T, origin="lower", cmap=col, vmin=0, vmax=3, interpolation="nearest", aspect="equal",
                      extent=[xs[0] - front - res / 2, xs[-1] - front + res / 2,
                              zs[0] - floor_z - res / 2, zs[-1] - floor_z + res / 2])
            ax.set_xlabel("depth into rack from its front face [m]")
            ax.set_ylabel("height above floor [m]")
            ax.set_title(title, fontsize=10.5, fontweight="bold")
            ax.set_xlim(-0.01, back - front + 0.01)
            ax.grid(alpha=0.25)
            if j == 0 and i == 0:
                from matplotlib.patches import Patch
                ax.legend(handles=[Patch(color=(0.23, 0.45, 0.9), label="left arm"),
                                   Patch(color=(0.9, 0.33, 0.25), label="right arm"),
                                   Patch(color=(0.55, 0.35, 0.6), label="both arms")], fontsize=8, loc="upper right")
        # (4) numbers
        ax = fig.add_subplot(gs[i, 3])
        ax.axis("off")
        ceil = "open" if bay["ceiling_above_floor_m"] is None else f"{bay['ceiling_above_floor_m']:.3f} m"
        lines = [(bay["name"].upper(), 13, "bold"),
                 (f"shelf surface {bay['floor_above_floor_m']:.3f} m, struts above {ceil}", 10, "normal"),
                 *[(t, 9, "normal") for t in textwrap.wrap(f"region: {bay['region_note']} ({bay['volume_m3']:.3f} m³)", 62)],
                 ("", 6, "normal")]
        for arm in ("both", "left", "right"):
            a = bay[arm]
            lines.append((f"{arm:5s}  reaches {a['reachable_fraction'] * 100:5.1f}% of the region, "
                          f"up to {a['max_depth_into_rack_m']:.2f} m deep", 10.5, "bold" if arm == "both" else "normal"))
        y = 0.95
        for t, fs, fw in lines:
            ax.text(0.0, y, t, fontsize=fs, fontweight=fw, va="top", transform=ax.transAxes, family="DejaVu Sans")
            y -= 0.075 * fs / 10
    fig.suptitle(f"JAKA Kargo 50 — flange (TCP) reach inside the rack '{meta['source']}' "
                 f"(rack front face {meta['placement']['gap'] * 100:.0f} cm from the robot's front edge, centred)\n"
                 "Every reachable point is collision-free against the robot, the floor and the rack's exact CAD mesh "
                 f"(the other arm may move away). {res * 100:.0f} cm voxels.\nDepth is measured from the rack's "
                 "front face (robot side); the dashed line is its back face.", fontsize=13, fontweight="bold")
    fig.savefig(out / "kargo50_rack_bays.png", dpi=100)
    for b in result:
        b.pop("slice")
    (out / "kargo50_rack_bays.json").write_text(json.dumps({"source": meta["source"], "placement": meta["placement"],
                                                            "resolution_m": res, "bays": result}, indent=2))
    for b in result:
        print(f"{b['name']:22s} both {b['both']['reachable_fraction'] * 100:5.1f}% (left "
              f"{b['left']['reachable_fraction'] * 100:5.1f}%, right {b['right']['reachable_fraction'] * 100:5.1f}%), "
              f"max depth {b['both']['max_depth_into_rack_m']:.2f} m")
    print(f"wrote {out / 'kargo50_rack_bays.png'} and kargo50_rack_bays.json")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("compute")
    c.add_argument("--out", required=True, help="obstacle folder (obstacle.json, obstacle.stl); results go here")
    c.add_argument("--box-domains", required=True, help="ROS domains of the box-scene backends, e.g. 80-95")
    c.add_argument("--mesh-domains", required=True, help="ROS domains of the mesh-scene backends, e.g. 100-115")
    c.add_argument("--samples", type=int, default=12_000_000)
    c.add_argument("--resolution", type=float, default=0.02)
    c.add_argument("--per-voxel", type=int, default=6)
    c.add_argument("--grow-budget", type=int, default=300_000, help="max candidate checks per grow round")
    c.add_argument("--seed", type=int, default=0)
    c.add_argument("--resume", action="store_true", help="reuse finished arms from an interrupted run")
    b = sub.add_parser("bays")
    b.add_argument("--out", required=True)
    a = ap.parse_args()
    {"compute": compute, "bays": bays}[a.cmd](a)


if __name__ == "__main__":
    main()
