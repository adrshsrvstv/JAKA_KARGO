#!/usr/bin/env python3
"""Reachable workspace of the JAKA Kargo 50 TCPs (arm_l_tcp / arm_r_tcp, the flange face).

The AGV base is stationary; the torso (body_j1 lift, body_j2 waist) and the arm joints move
freely within their URDF limits. The head joints (body_j3, body_j4) do not affect the arms.

  compute  Sample torso+arm configurations, voxelise the TCP positions, then peel the outer
           layer with MoveIt collision checks (/check_state_validity, needs move_group running,
           e.g. `ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true`) until
           every outer voxel has a collision-free configuration. Self-collisions and a floor at
           the wheel contact plane are taken into account; the other arm is assumed to be able
           to move out of the way, so arm-vs-arm contacts are ignored. Writes STL envelopes,
           plots and a reach table to --out (default: kargo50_reachability/free_space).
  report   Rebuild the reach table and plots from a previous `compute` output.
  render   3D image (VTK) of the envelope with arrows for the maximum reach in each key direction.
  extremes Exact maximum reach in the key directions (front/back/left/right past the base
           edges, up above the floor): optimises from the surface poses of `compute`, collision-
           checked (needs move_group). Writes kargo50_reach_extremes.json.
  viewer   Interactive three.js page (one self-contained HTML file) with the same content.
  publish  Publish the computed envelopes as a MarkerArray on /kargo_reachability (frame
           base_link) for RViz.
"""
import argparse
import json
import os
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ARMS = {"left": "l", "right": "r"}
TORSO = ["body_j1", "body_j2"]
FLOOR_GAP = 0.005  # floor box top sits this far below the wheel contact plane


# ----------------------------------------------------------------------------- kinematics
def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class Chain:
    """Vectorised forward kinematics base_link -> tip from a URDF."""

    def __init__(self, urdf_root, tip, base="base_link"):
        joints = {j.find("child").get("link"): j for j in urdf_root.findall("joint")}
        seq, link = [], tip
        while link != base:
            j = joints[link]
            seq.append(j)
            link = j.find("parent").get("link")
        self.steps, self.names, self.lower, self.upper = [], [], [], []
        for j in reversed(seq):
            o = j.find("origin")
            T = np.eye(4)
            T[:3, :3] = _rpy(*map(float, o.get("rpy", "0 0 0").split()))
            T[:3, 3] = list(map(float, o.get("xyz", "0 0 0").split()))
            jtype = j.get("type")
            axis = None
            if jtype != "fixed":
                a = np.array(list(map(float, j.find("axis").get("xyz").split())))
                axis = a / np.linalg.norm(a)
                lim = j.find("limit")
                self.names.append(j.get("name"))
                if jtype == "continuous" or lim is None:
                    self.lower.append(-np.pi); self.upper.append(np.pi)
                else:
                    self.lower.append(float(lim.get("lower"))); self.upper.append(float(lim.get("upper")))
            self.steps.append((T, jtype, axis))
        self.lower, self.upper = np.array(self.lower), np.array(self.upper)

    def positions(self, q):
        """q: (N, dof) joint values -> (N, 3) tip positions in the base frame."""
        return self.transforms(q)[:, :3, 3]

    def transforms(self, q):
        """q: (N, dof) joint values -> (N, 4, 4) tip poses in the base frame."""
        n = q.shape[0]
        T = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
        k = 0
        for Tfix, jtype, axis in self.steps:
            T = T @ Tfix
            if jtype in ("revolute", "continuous"):
                th = q[:, k]
                K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
                R = (np.eye(3)[None] + np.sin(th)[:, None, None] * K[None]
                     + (1 - np.cos(th))[:, None, None] * (K @ K)[None])
                M = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
                M[:, :3, :3] = R
                T = T @ M
                k += 1
            elif jtype == "prismatic":
                M = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
                M[:, :3, 3] = q[:, k:k + 1] * axis[None]
                T = T @ M
                k += 1
        return T


def load_urdf():
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory("jaka_kargo50_description")) / "urdf" / "jaka_kargo50.urdf"
    return ET.parse(path).getroot()


def floor_height(urdf_root):
    """Lowest wheel point (wheel contact plane) in base_link: drive wheel centre - radius."""
    joints = {j.get("name"): j for j in urdf_root.findall("joint")}
    z = float(joints["left_steering_wheel"].find("origin").get("xyz").split()[2])
    return z - 0.075  # drive wheel radius from the wheel mesh (0.15 m diameter)


# ----------------------------------------------------------------------------- sampling
def _outer_shell(keys, shape):
    """Voxels of the occupied set that touch the outside (6-connected)."""
    from scipy import ndimage
    occ = np.zeros(int(np.prod(shape)), bool)
    occ[keys] = True
    occ = occ.reshape(shape)
    six = ndimage.generate_binary_structure(3, 1)
    lab, _ = ndimage.label(~occ, structure=six)
    border = np.unique(np.concatenate([lab[[0, -1]].ravel(), lab[:, [0, -1]].ravel(), lab[:, :, [0, -1]].ravel()]))
    outside = np.isin(lab, border[border > 0])
    return occ & ndimage.binary_dilation(outside, structure=six)


def sample_voxels(chain, n_samples, res, origin, shape, per_voxel, rng, expand_rounds=6, chunk=200_000,
                  z_min=-np.inf):
    """Random torso+arm configurations -> up to `per_voxel` configurations per TCP voxel.

    TCP positions below z_min (the floor) are dropped: they always collide with the floor, and
    peeling them one voxel layer at a time would cost hours of collision checks.

    Uniform sampling rarely produces the stretched-out configurations on the outer boundary, so
    after the initial pass the configurations of the outer voxels are repeatedly perturbed and
    re-sampled, which grows the envelope outwards until it stops expanding.
    """
    dof = len(chain.names)
    lo, hi = chain.lower.copy(), chain.upper.copy()
    # +-2pi joints: sampling [-pi, pi] covers the same positions
    lo, hi = np.maximum(lo, -np.pi), np.minimum(hi, np.pi)
    # elbow (j4) and the pitch-yaw wrist (j6, j7): near zero the arm is straight
    straight = [i for i, n in enumerate(chain.names) if n.startswith("arm_") and n.endswith(("j4", "j6", "j7"))]
    state = {"keys": np.empty(0, np.int64), "q": np.empty((0, dof), np.float32)}

    def add(q):
        p = chain.positions(q)
        idx = np.floor((p - origin) / res).astype(np.int64)
        ok = np.all((idx >= 0) & (idx < shape), axis=1) & (p[:, 2] >= z_min)
        keys = np.ravel_multi_index(idx[ok].T, shape)
        ka = np.concatenate([state["keys"], keys])
        qa = np.concatenate([state["q"], q[ok].astype(np.float32)])
        # keep at most per_voxel random configurations per voxel
        order = np.lexsort((rng.random(ka.size), ka))
        ka, qa = ka[order], qa[order]
        first = np.r_[0, np.flatnonzero(np.diff(ka)) + 1]
        rank = np.arange(ka.size) - np.repeat(first, np.diff(np.r_[first, ka.size]))
        state["keys"], state["q"] = ka[rank < per_voxel], qa[rank < per_voxel]

    done = 0
    while done < n_samples:
        m = min(chunk, n_samples - done)
        q = rng.uniform(lo, hi, size=(m, dof))
        h = m // 2  # half of the samples with a nearly straight arm
        for i in straight:
            q[:h, i] = np.clip(rng.normal(0.0, 0.25, h), lo[i], hi[i])
        add(q)
        done += m
    for r in range(expand_rounds):
        before = np.unique(state["keys"]).size
        shell = np.flatnonzero(_outer_shell(state["keys"], shape).ravel())
        seeds = state["q"][np.isin(state["keys"], shell)]
        reps = max(1, n_samples // (4 * expand_rounds * max(len(seeds), 1)))
        q = np.repeat(seeds, reps, axis=0).astype(float)
        q += rng.normal(0.0, 1.0, q.shape) * rng.choice([0.03, 0.1, 0.3], size=(len(q), 1))
        add(np.clip(q, lo, hi))
        after = np.unique(state["keys"]).size
        print(f"    expand round {r + 1}: {len(seeds):,} outer seeds x {reps} -> {after:,} voxels (+{after - before:,})",
              flush=True)
    return state["keys"], state["q"]


# ----------------------------------------------------------------------------- collision
def _spin(node, future, timeout):
    """spin_until_future_complete on the node's own executor (nodes in a non-default context)."""
    ex = getattr(node, "_k50_executor", None)
    if ex is not None:
        ex.spin_until_future_complete(future, timeout_sec=timeout)
    else:
        import rclpy
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)


class Validity:
    """MoveIt /check_state_validity client. With domain_id, it talks to the move_group of that
    ROS domain through its own rclpy context (several can live in one process)."""

    def __init__(self, other_arm_prefix, domain_id=None):
        import rclpy
        from rclpy.node import Node
        from moveit_msgs.srv import GetStateValidity
        self.rclpy = rclpy
        if domain_id is None:
            if not rclpy.ok():
                rclpy.init()
            self.node = Node("kargo50_reachability")
        else:
            from rclpy.context import Context
            ctx = Context()
            rclpy.init(context=ctx, domain_id=int(domain_id))
            self.node = Node(f"kargo50_reachability_{os.getpid()}_d{int(domain_id)}", context=ctx)
            from rclpy.executors import SingleThreadedExecutor
            self.node._k50_executor = SingleThreadedExecutor(context=ctx)
            self.node._k50_executor.add_node(self.node)
        self.cli = self.node.create_client(GetStateValidity, "check_state_validity")
        if not self.cli.wait_for_service(timeout_sec=30.0):
            sys.exit(f"check_state_validity not available (ROS domain {domain_id}): start move_group first "
                     "(ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true)")
        self.Req = GetStateValidity.Request
        self.other = other_arm_prefix
        self.calls = 0

    def raw(self, names, q):
        """The /check_state_validity response for these joint values."""
        from sensor_msgs.msg import JointState
        r = self.Req()
        r.robot_state.joint_state = JointState(name=names, position=[float(v) for v in q])
        f = self.cli.call_async(r)
        _spin(self.node, f, 30.0)
        self.calls += 1
        res = f.result()
        if res is None:
            raise RuntimeError("check_state_validity timed out")
        return res

    @staticmethod
    def classify(res, other):
        """2: collision-free as given (other arm at zero), 1: only contacts with the other arm
        (valid if it moves out of the way), 0: in collision."""
        if res.valid:
            return 2
        only_other = all(c.contact_body_1.startswith(other) or c.contact_body_2.startswith(other)
                         for c in res.contacts) and len(res.contacts) > 0
        return 1 if only_other else 0

    def check(self, names, q):
        return self.classify(self.raw(names, q), self.other)

    def valid(self, names, q):
        return self.check(names, q) > 0


def add_floor(node, z_top):
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose
    import rclpy
    co = CollisionObject()
    co.id = "reachability_floor"
    co.header.frame_id = "base_link"
    box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[10.0, 10.0, 0.1])
    pose = Pose()
    pose.position.z = z_top - 0.05
    pose.orientation.w = 1.0
    co.primitives, co.primitive_poses, co.operation = [box], [pose], CollisionObject.ADD
    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [co]
    cli = node.create_client(ApplyPlanningScene, "apply_planning_scene")
    cli.wait_for_service(timeout_sec=10.0)
    f = cli.call_async(ApplyPlanningScene.Request(scene=scene))
    _spin(node, f, 10.0)
    if not (f.result() and f.result().success):
        sys.exit("could not add the floor to the planning scene")


def peel(keys, qs, shape, checker, names, log):
    """Remove outer voxels without a collision-free configuration until the shell is valid.

    Returns the occupancy and, for every checked voxel that survived, the index into `qs` of its
    collision-free configuration and whether it is valid with the other arm at zero (strict)."""
    from scipy import ndimage
    uniq, first = np.unique(keys, return_index=True)
    bounds = np.r_[first[1:], keys.size]
    slot = {int(k): (int(a), int(b)) for k, a, b in zip(uniq, first, bounds)}
    occ = np.zeros(int(np.prod(shape)), bool)
    occ[uniq] = True
    occ = occ.reshape(shape)
    checked = np.zeros(shape, bool)
    six = ndimage.generate_binary_structure(3, 1)
    rounds = 0
    poses = {}
    while True:
        lab, _ = ndimage.label(~occ, structure=six)
        border = np.unique(np.concatenate([lab[[0, -1]].ravel(), lab[:, [0, -1]].ravel(), lab[:, :, [0, -1]].ravel()]))
        outside = np.isin(lab, border[border > 0])
        shell = occ & ndimage.binary_dilation(outside, structure=six) & ~checked
        todo = np.flatnonzero(shell.ravel())
        if todo.size == 0:
            break
        rounds += 1
        removed = 0
        t0 = time.time()
        for k in todo:
            a, b = slot[int(k)]
            best = None
            for i in range(a, b):  # prefer a configuration that is valid with the other arm at zero
                c = checker.check(names, qs[i])
                if c == 2:
                    best = (i, True)
                    break
                if c == 1 and best is None:
                    best = (i, False)
            if best is None:
                occ.ravel()[k] = False
                removed += 1
            else:
                poses[int(k)] = best
        checked.ravel()[todo] = True
        log(f"    peel round {rounds}: checked {todo.size} outer voxels, removed {removed} "
            f"({time.time() - t0:.0f}s, {checker.calls} collision checks so far)")
    poses = {k: v for k, v in poses.items() if occ.ravel()[k]}
    return occ, poses


# ----------------------------------------------------------------------------- surfaces
def solid(occ):
    from scipy import ndimage
    s = ndimage.binary_closing(occ, structure=ndimage.generate_binary_structure(3, 1), iterations=1)
    s |= occ
    return ndimage.binary_fill_holes(s)


def surface_mesh(vol, origin, res, smooth_iters=12):
    """Boundary faces of a voxel volume as a triangle mesh, Taubin-smoothed."""
    pad = np.pad(vol, 1)
    verts, faces, vid = [], [], {}

    def v(i, j, k):
        key = (i, j, k)
        if key not in vid:
            vid[key] = len(verts)
            verts.append(key)
        return vid[key]

    # for each axis, faces where occupancy changes between neighbours
    for ax in range(3):
        diff = pad[tuple(slice(1, None) if d == ax else slice(None) for d in range(3))].astype(np.int8) - \
               pad[tuple(slice(None, -1) if d == ax else slice(None) for d in range(3))].astype(np.int8)
        for sign in (1, -1):
            for c in np.argwhere(diff == sign):
                c = list(c)
                c[ax] += 1  # face plane index in padded grid
                u, w = [d for d in range(3) if d != ax]
                corners = []
                for du, dw in ((0, 0), (1, 0), (1, 1), (0, 1)):
                    p = list(c)
                    p[u] += du
                    p[w] += dw
                    corners.append(v(*p))
                # orientation: normal points from solid to empty
                # quad (u, w) winding gives normal +ax (ax 0, 2) or -ax (ax 1); the outward
                # normal is -ax where the solid is on the + side (sign == 1)
                if (sign == 1) ^ (ax == 1):
                    corners = corners[::-1]
                faces.append((corners[0], corners[1], corners[2]))
                faces.append((corners[0], corners[2], corners[3]))
    V = (np.array(verts, float) - 1.0) * res + origin
    F = np.array(faces, np.int64)
    # Taubin smoothing (lambda/mu) keeps volume while removing the voxel staircase
    nbrs = [set() for _ in range(len(V))]
    for a, b, c in F:
        nbrs[a].update((b, c)); nbrs[b].update((a, c)); nbrs[c].update((a, b))
    idx = np.repeat(np.arange(len(V)), [len(n) for n in nbrs])
    nb = np.fromiter((x for n in nbrs for x in n), np.int64)
    deg = np.array([len(n) for n in nbrs], float)[:, None]
    for _ in range(smooth_iters):
        for f in (0.5, -0.53):
            avg = np.zeros_like(V)
            np.add.at(avg, idx, V[nb])
            V = V + f * (avg / deg - V)
    return V, F


def write_stl(path, V, F):
    tri = V[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    data = np.zeros(len(F), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    data["n"], data["v"] = n, tri
    with open(path, "wb") as f:
        f.write(b"kargo50 reachability".ljust(80, b" "))
        f.write(np.uint32(len(F)).tobytes())
        f.write(data.tobytes())


# ----------------------------------------------------------------------------- reporting
BASE_X = (-0.5172, 0.3238)  # base_link mesh extent: rear / front edge of the base
BASE_Y = (-0.3205, 0.3205)  # right / left edge of the base


def reach_report(vols, origin, res, shoulders, floor_z):
    """Reach per envelope. Values are voxel centres (+-res/2). Heights are above the floor,
    horizontal reach is measured past the corresponding edge of the base footprint."""
    out = {}
    for name, vol in vols.items():
        p = np.argwhere(vol) * res + origin + res / 2
        r = {
            "volume_m3": float(vol.sum()) * res ** 3,
            "highest_above_floor": p[:, 2].max() - floor_z,
            "lowest_above_floor": p[:, 2].min() - floor_z,
            "front_beyond_base_front_edge": p[:, 0].max() - BASE_X[1],
            "back_beyond_base_rear_edge": BASE_X[0] - p[:, 0].min(),
            "left_beyond_base_left_edge": p[:, 1].max() - BASE_Y[1],
            "right_beyond_base_right_edge": BASE_Y[0] - p[:, 1].min(),
            "base_link_frame": {"x_max": p[:, 0].max(), "x_min": p[:, 0].min(), "y_max": p[:, 1].max(),
                                "y_min": p[:, 1].min(), "z_max": p[:, 2].max(), "z_min": p[:, 2].min()},
        }
        if name in shoulders:
            r["max_distance_from_shoulder_at_zero_pose"] = np.linalg.norm(p - shoulders[name], axis=1).max()
        rnd = lambda v: {k: rnd(x) for k, x in v.items()} if isinstance(v, dict) else round(float(v), 3)
        out[name] = rnd(r)
    return out


def write_report(out, vols, origin, res, extra):
    urdf = load_urdf()
    floor_z = floor_height(urdf)
    shoulders = {}
    for side, s in ARMS.items():
        sh = Chain(urdf, f"arm_{s}j1_link")
        shoulders[side] = sh.positions(np.zeros((1, len(sh.names))))[0]
    meta = {
        "references": {
            "heights": "above the floor (wheel contact plane, base_link z = %.3f)" % floor_z,
            "horizontal": "distance past the base footprint edge in that direction "
                          "(base: x %.3f..%.3f, y %.3f..%.3f in base_link)" % (*BASE_X, *BASE_Y),
            "base_link_frame": "+x forward, +y left, +z up; origin %.3f m above the floor" % -floor_z,
        },
        "end_point": "arm_l_tcp / arm_r_tcp (link-7 flange face)",
        "moving_joints": "body_j1, body_j2 and arm j1..j7 within URDF limits; AGV and head fixed",
        "resolution_m": res,
        "values_are": "voxel centres, +-%.3f m" % (res / 2),
        **extra,
        "reach_m": reach_report(vols, origin, res, shoulders, floor_z),
    }
    ef = out / "kargo50_reach_extremes.json"
    exact = json.loads(ef.read_text()) if ef.exists() else None
    if exact:
        meta["exact_key_direction_reach_m"] = {k: {"value": v["value_m"], "arm": v["arm"]}
                                               for k, v in exact["both"].items()}
    (out / "kargo50_reach.json").write_text(json.dumps(meta, indent=2))
    # The overview figure describes the free-space envelope (reach arrows, max reach). With an obstacle it
    # would not show the obstacle and would mislead; obstacle runs use kargo50_obstacle_reach.py bays instead.
    if not (out / "obstacle.json").exists():
        plots(out / "kargo50_reach.png", vols, origin, res, (BASE_X, BASE_Y, (floor_z, 1.445)), floor_z,
              exact=exact, meta=meta, urdf=urdf)
    return meta


KEY_COLORS = {"front": "#d63a2a", "back": "#8a42b5", "left": "#2a63d6", "right": "#ec8a0c", "up": "#1d8a43"}


def plots(path, vols, origin, res, footprint, floor_z, exact=None, meta=None, urdf=None):
    """Summary figure: three projections with reach arrows, polar and height plots, and a text panel."""
    import textwrap
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch, Rectangle
    from matplotlib.lines import Line2D
    colors = {"left": (0.2, 0.45, 0.9), "right": (0.9, 0.3, 0.25)}
    green = (0.1, 0.6, 0.2)
    off = np.array([0.0, 0.0, floor_z])  # plots show heights above the floor
    ext = lambda a, b: [origin[a] - off[a], origin[a] - off[a] + vols["left"].shape[a] * res,
                        origin[b] - off[b], origin[b] - off[b] + vols["left"].shape[b] * res]
    # key-direction extremes (exact if available, otherwise voxel centres) as (tip in base_link, value)
    if exact:
        X = {k: (np.array(v["tcp_base_link"]), v["value_m"]) for k, v in exact["both"].items()}
    else:
        X = {k: (tip, val) for k, (_, tip, val) in _extremes(vols["both"], origin, res, floor_z).items()}
    dec = 3 if exact else 2
    (fx0, fx1), (fy0, fy1), (fz0, fz1) = footprint
    edge = {"front": fx1, "back": fx0, "left": fy1, "right": fy0}

    def dim(ax, p0, p1, color, text, tpos, ha="center"):
        ax.annotate("", xy=p1, xytext=p0, arrowprops=dict(arrowstyle="-|>", color=color, lw=2.2,
                                                          mutation_scale=16, shrinkA=0, shrinkB=0))
        ax.plot(*p0, "o", color=color, ms=4)
        ax.text(*tpos, text, color=color, fontsize=8.5, fontweight="bold", ha=ha, va="center",
                bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=color, lw=1, alpha=0.92))

    fig = plt.figure(figsize=(20, 13.5))
    views = [("Top view (looking down)", 2, (0, 1), "x: forward [m]", "y: left [m]"),
             ("Side view (looking from the robot's left)", 1, (0, 2), "x: forward [m]", "height above floor [m]"),
             ("Front view (looking at the robot's front)", 0, (1, 2), "y: left [m]", "height above floor [m]")]
    for i, (title, proj_ax, (a, b), xl, yl) in enumerate(views):
        ax = fig.add_subplot(2, 3, i + 1)
        for name in ("left", "right"):
            m = vols[name].any(axis=proj_ax)
            rgba = np.zeros(m.shape + (4,))
            rgba[m] = colors[name] + (0.45,)
            ax.imshow(np.transpose(rgba, (1, 0, 2)), origin="lower", extent=ext(a, b), interpolation="nearest")
        rect = {(0, 1): (fx0, fy0, fx1 - fx0, fy1 - fy0), (0, 2): (fx0, 0, fx1 - fx0, fz1 - fz0),
                (1, 2): (fy0, 0, fy1 - fy0, fz1 - fz0)}[(a, b)]
        ax.add_patch(Rectangle(rect[:2], rect[2], rect[3], fill=False, ec="k", lw=1.5, ls="--"))
        if b == 2:
            ax.axhline(0.0, color="saddlebrown", lw=1.5)
        # reach arrows from the reference (base edge or floor) to the extreme
        h = lambda p: p[2] - floor_z
        if (a, b) == (0, 1):
            for k in ("front", "back"):
                tip, v = X[k]
                dim(ax, (edge[k], tip[1]), (tip[0], tip[1]), KEY_COLORS[k], f"{k}\n{v:.{dec}f} m",
                    (tip[0] + (0.33 if k == "front" else -0.33), tip[1] - 0.35))
            for k in ("left", "right"):
                tip, v = X[k]
                dim(ax, (tip[0], edge[k]), (tip[0], tip[1]), KEY_COLORS[k], f"{k}\n{v:.{dec}f} m",
                    (tip[0] + 0.55, tip[1] + (0.25 if k == "left" else -0.25)))
        elif (a, b) == (0, 2):
            for k in ("front", "back"):
                tip, v = X[k]
                dim(ax, (edge[k], h(tip)), (tip[0], h(tip)), KEY_COLORS[k], f"{k}\n{v:.{dec}f} m",
                    (tip[0] + (0.35 if k == "front" else -0.35), h(tip) + 0.3))
            tip, v = X["up"]
            dim(ax, (tip[0], 0.0), (tip[0], h(tip)), KEY_COLORS["up"], f"up\n{v:.{dec}f} m",
                (tip[0] + 0.45, h(tip) + 0.25))
        else:
            for k in ("left", "right"):
                tip, v = X[k]
                dim(ax, (edge[k], h(tip)), (tip[1], h(tip)), KEY_COLORS[k], f"{k}\n{v:.{dec}f} m",
                    (tip[1] + (0.3 if k == "left" else -0.3), h(tip) + 0.35))
        ax.set_title(title, fontsize=12, fontweight="bold"); ax.set_xlabel(xl); ax.set_ylabel(yl)
        ax.set_aspect("equal"); ax.grid(alpha=0.3)
        if (a, b) == (1, 2):
            ax.invert_xaxis()  # viewed from the front: robot's left on the right
        if i == 0:
            ax.legend(handles=[Patch(color=colors["left"] + (0.45,), label="left arm reachable"),
                               Patch(color=colors["right"] + (0.45,), label="right arm reachable"),
                               Patch(color=(0.62, 0.42, 0.62), label="both arms (overlap)"),
                               Line2D([], [], color="k", ls="--", label="robot base outline"),
                               Line2D([], [], color="saddlebrown", label="floor (side/front views)")],
                      loc="lower left", fontsize=8, framealpha=0.92)
        ax.text(0.01, 0.99, "arrows: from the base edge or floor\nto the furthest reachable TCP point",
                transform=ax.transAxes, fontsize=8, va="top", color="#444",
                bbox=dict(fc="white", ec="#ccc", alpha=0.85))
    # polar plot: max horizontal reach per azimuth around the base z axis
    ax = fig.add_subplot(2, 3, 4, projection="polar")
    bins = np.radians(np.arange(-180, 181, 5))
    for name in ("left", "right", "both"):
        p = np.argwhere(vols[name]) * res + origin + res / 2
        az = np.arctan2(p[:, 1], p[:, 0])
        rr = np.hypot(p[:, 0], p[:, 1])
        bi = np.digitize(az, bins) - 1
        mx = np.zeros(len(bins) - 1)
        np.maximum.at(mx, np.clip(bi, 0, len(mx) - 1), rr)
        mx[mx == 0] = np.nan  # azimuths this arm cannot reach
        ax.plot(np.r_[bins[:-1], bins[0]] + np.radians(2.5), np.r_[mx, mx[0]],
                color=colors.get(name, green), lw=2.2 if name == "both" else 1.3,
                ls="-" if name == "both" else "--", label={"both": "both arms", "left": "left arm alone",
                                                         "right": "right arm alone"}[name])
    corners = np.array([[fx1, fy0], [fx1, fy1], [fx0, fy1], [fx0, fy0], [fx1, fy0]])
    e = np.concatenate([np.linspace(corners[i], corners[i + 1], 50) for i in range(4)])
    ax.plot(np.arctan2(e[:, 1], e[:, 0]), np.hypot(e[:, 0], e[:, 1]), "k--", lw=1.2, label="base outline")
    ax.set_thetagrids([0, 45, 90, 135, 180, 225, 270, 315],
                      ["0° front", "45°", "90° left", "135°", "180° back", "225°", "270° right", "315°"])
    ax.set_title("Furthest horizontal reach in each direction [m]\n(distance from the robot's vertical axis, "
                 "any height)", fontsize=12, fontweight="bold")
    ax.text(0.5, -0.13, "Each single-arm (dashed) curve lies under the green curve on its own side;\n"
                        "where visible, it shows how far that arm reaches across to the other side.",
            transform=ax.transAxes, ha="center", fontsize=8.5, color="#444")
    ax.legend(loc="upper left", bbox_to_anchor=(-0.12, 1.04), fontsize=8, framealpha=0.92)
    # reach vs height
    ax = fig.add_subplot(2, 3, 5)
    zs = origin[2] + (np.arange(vols["both"].shape[2]) + 0.5) * res - floor_z
    for name in ("left", "right", "both"):
        p = np.argwhere(vols[name]) * res + origin + res / 2
        rr = np.hypot(p[:, 0], p[:, 1])
        k = np.clip(((p[:, 2] - origin[2]) / res).astype(int), 0, len(zs) - 1)  # voxel z index
        mx = np.full(len(zs), np.nan)
        for kk in np.unique(k):
            mx[kk] = rr[k == kk].max()
        ax.plot(mx, zs, color=colors.get(name, green), lw=2.2 if name == "both" else 1.2,
                ls="-" if name == "both" else "--", label={"both": "both arms", "left": "left arm alone",
                                                         "right": "right arm alone"}[name])
        if name == "both":
            j = np.nanargmax(mx)
            ax.annotate(f"widest: {mx[j]:.2f} m from the axis\nat {zs[j]:.2f} m above floor",
                        xy=(mx[j], zs[j]), xytext=(mx[j] - 0.55, zs[j] - 0.35), fontsize=8.5,
                        arrowprops=dict(arrowstyle="->", color="#333"),
                        bbox=dict(fc="white", ec="#999", alpha=0.9))
            top = np.nanmax(np.where(np.isfinite(mx), zs, np.nan))
            ax.annotate(f"highest: {top:.2f} m above floor\n(narrow: arm pointing straight up)",
                        xy=(mx[np.nanargmax(np.where(np.isfinite(mx), zs, np.nan))], top),
                        xytext=(0.72, top - 0.35), fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#333"),
                        bbox=dict(fc="white", ec="#999", alpha=0.9))
    ax.axhline(0.0, color="saddlebrown", lw=1.5, label="floor")
    ax.set_xlabel("furthest horizontal distance from the robot's vertical axis [m]")
    ax.set_ylabel("height above floor [m]")
    ax.set_title("How far out the arms reach at each height", fontsize=12, fontweight="bold")
    ax.grid(alpha=0.3); ax.legend(fontsize=8, loc="lower left")
    ax.text(0.03, 0.55, "Left and right arms are mirror images,\nso their dashed curves lie under\nthe green 'both arms' curve.",
            transform=ax.transAxes, ha="left", va="center", fontsize=8.5, color="#444")
    # text summary
    ax = fig.add_subplot(2, 3, 6)
    ax.axis("off")
    refs = {"up": "above the floor", "front": "past the front edge of the base", "back": "past the rear edge",
            "left": "past the left edge", "right": "past the right edge"}
    y = 0.98
    ax.text(0.0, y, "Maximum reach, both arms" + (" (exact, ±1 mm)" if exact else f" (±{res * 50:.1f} cm)"),
            fontsize=13, fontweight="bold", va="top", transform=ax.transAxes)
    y -= 0.075
    for k in ("up", "front", "back", "left", "right"):
        tip, v = X[k]
        ax.text(0.02, y, "●", color=KEY_COLORS[k], fontsize=13, va="top", transform=ax.transAxes)
        ax.text(0.07, y, f"{k.capitalize()}", fontsize=11.5, va="top", fontweight="bold", transform=ax.transAxes)
        ax.text(0.40, y, f"{v:.{dec}f} m", fontsize=11.5, va="top", ha="right", fontweight="bold",
                transform=ax.transAxes)
        ax.text(0.44, y, refs[k], fontsize=10.5, va="top", color="#333", transform=ax.transAxes)
        y -= 0.058
    ax.text(0.02, y, "●", color="#6b5b45", fontsize=13, va="top", transform=ax.transAxes)
    ax.text(0.07, y, "Down", fontsize=11.5, va="top", fontweight="bold", transform=ax.transAxes)
    ax.text(0.44, y, "reaches the floor", fontsize=10.5, va="top", color="#333", transform=ax.transAxes)
    y -= 0.075
    notes = []
    if exact:
        cross = exact["arms"]["left"]["right"]["value_m"]
        notes.append(f"One arm alone reaches {cross:.2f} m past the opposite side edge "
                     "(only if the other arm moves out of the way).")
    if meta:
        notes.append(f"Reachable volume: {meta['reach_m']['both']['volume_m3']:.2f} m³ for both arms together, "
                     f"{meta['reach_m']['left']['volume_m3']:.2f} m³ per arm.")
    lims = ""
    if urdf is not None:
        tor = Chain(urdf, "arm_l_tcp")
        lo, hi = tor.lower, tor.upper
        lims = (f" (lift body_j1 {lo[0]:.2f}–{hi[0]:.2f} m, waist body_j2 "
                f"{np.degrees(lo[1]):.0f}–{np.degrees(hi[1]):.0f}°)")
    notes += [
        "Conditions: the AGV base is stationary; the torso" + lims + " and all 7 joints of each arm move "
        "freely within their URDF limits. The head does not affect reach.",
        "End point: the arm's flange face (arm_l_tcp / arm_r_tcp), without any tool. A tool adds its "
        "length to these values in the direction it points.",
        "Collision-free: every reported point was reached without the arm hitting the robot body or the "
        "floor (MoveIt collision check). Contacts with the other arm are ignored, as it can move away.",
        "References: base footprint x " f"{fx0:.3f}…{fx1:.3f} m, y ±{fy1:.3f} m in base_link (+x forward, "
        f"+y left); floor = wheel contact plane, {-floor_z:.3f} m below base_link.",
        f"Envelope shape from {res * 100:.0f} cm voxels" + ("; arrow values from an optimiser that maximises "
                                                               "reach in each direction." if exact else "."),
    ]
    for n in notes:
        t = textwrap.fill(n, 78)
        ax.text(0.0, y, t, fontsize=9.5, va="top", color="#222", transform=ax.transAxes, linespacing=1.35)
        y -= 0.034 * (t.count("\n") + 1) + 0.022
    fig.suptitle("JAKA Kargo 50 — reachable workspace of the arm flanges (TCP)", fontsize=17, fontweight="bold",
                 y=0.995)
    fig.text(0.5, 0.962, "Coloured regions show every point the flange can reach without collision, with the base "
                         "fixed and the torso and arms free. Heights are above the floor; horizontal distances in "
                         "base_link (x forward, y left).", ha="center", fontsize=11, color="#333")
    fig.tight_layout(rect=(0, 0, 1, 0.955))
    fig.savefig(path, dpi=110)


# ----------------------------------------------------------------------------- commands
def compute(args):
    out = Path(args.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    log = lambda m: print(m, flush=True)
    urdf = load_urdf()
    res = args.resolution
    origin = np.array([-2.0, -2.2, -0.6])
    shape = np.ceil(np.array([4.0, 4.4, 3.4]) / res).astype(int)
    rng = np.random.default_rng(args.seed)
    floor_z = floor_height(urdf)
    vols, pose_data = {}, {}
    checker = None
    for side, s in ARMS.items():
        chain = Chain(urdf, f"arm_{s}_tcp")
        assert chain.names[:2] == TORSO, chain.names
        log(f"[{side}] sampling {args.samples:,} configurations of {chain.names}")
        t0 = time.time()
        keys, qs = sample_voxels(chain, args.samples, res, origin, shape, args.per_voxel, rng,
                                 z_min=floor_z - FLOOR_GAP)
        log(f"[{side}] {np.unique(keys).size:,} reachable voxels before collision checks ({time.time() - t0:.0f}s)")
        other = "arm_r" if s == "l" else "arm_l"
        if checker is None:
            checker = Validity(other)
            add_floor(checker.node, floor_z - FLOOR_GAP)
        checker.other = other
        occ, poses = peel(keys, qs, tuple(shape), checker, chain.names, log)
        vols[side] = solid(occ)
        k = np.array(sorted(poses), np.int64)
        idx = np.array([poses[int(i)][0] for i in k], np.int64)
        q = qs[idx].astype(np.float64)
        pose_data[f"{side}_names"] = np.array(chain.names)
        pose_data[f"{side}_q"] = q.astype(np.float32)
        pose_data[f"{side}_tcp"] = chain.positions(q).astype(np.float32)
        pose_data[f"{side}_strict"] = np.array([poses[int(i)][1] for i in k], bool)
        log(f"[{side}] {len(k):,} surface poses ({pose_data[f'{side}_strict'].mean() * 100:.1f}% valid "
            f"with the other arm at zero) - {time.time() - t0:.0f}s")
    vols["both"] = vols["left"] | vols["right"]
    np.savez_compressed(out / "kargo50_reach_poses.npz", **pose_data)

    # surfaces
    for name, vol in vols.items():
        V, F = surface_mesh(vol, origin, res)
        write_stl(out / f"kargo50_reach_{name}.stl", V, F)
        log(f"wrote {out / f'kargo50_reach_{name}.stl'} ({len(F):,} triangles)")
    np.savez_compressed(out / "kargo50_reach_voxels.npz", origin=origin, resolution=res,
                        **{k: v for k, v in vols.items()})
    meta = write_report(out, vols, origin, res, {"samples_per_arm": args.samples,
                                                 "collision_checks": checker.calls})
    log(json.dumps(meta, indent=2))
    log(f"wrote {out / 'kargo50_reach.png'} and {out / 'kargo50_reach.json'}")


def report(args):
    """Regenerate the table and plots from a previous `compute` run."""
    out = Path(args.out).expanduser()
    d = np.load(out / "kargo50_reach_voxels.npz")
    vols = {k: d[k] for k in ("left", "right", "both")}
    old = json.loads((out / "kargo50_reach.json").read_text()) if (out / "kargo50_reach.json").exists() else {}
    extra = {k: old[k] for k in ("samples_per_arm", "collision_checks") if k in old}
    print(json.dumps(write_report(out, vols, d["origin"], float(d["resolution"]), extra), indent=2))


def publish(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray
    out = Path(args.out).expanduser().resolve()
    rclpy.init()
    node = Node("kargo50_reachability_markers")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(MarkerArray, "kargo_reachability", qos)
    colors = {"left": (0.2, 0.45, 0.9, 0.35), "right": (0.9, 0.3, 0.25, 0.35), "both": (0.2, 0.75, 0.3, 0.25)}
    arr = MarkerArray()
    for i, (name, rgba) in enumerate(colors.items()):
        stl = out / f"kargo50_reach_{name}.stl"
        if not stl.exists():
            sys.exit(f"{stl} not found: run `compute` first")
        m = Marker()
        m.header.frame_id = "base_link"
        m.ns, m.id, m.type, m.action = f"reach_{name}", i, Marker.MESH_RESOURCE, Marker.ADD
        m.mesh_resource = f"file://{stl}"
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        arr.markers.append(m)
    pub.publish(arr)
    print("publishing /kargo_reachability (namespaces reach_left, reach_right, reach_both); Ctrl-C to stop")
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


def _extremes(vol, origin, res, floor_z):
    """Furthest voxel centre in each key direction, from the matching reference plane."""
    p = np.argwhere(vol) * res + origin + res / 2

    def pick(mask):  # the extreme voxel nearest to the centre of all extreme voxels
        c = p[mask]
        return c[np.argmin(np.linalg.norm(c - c.mean(0), axis=1))]

    e = {}
    for key, axis, sign, ref in (("front", 0, 1, BASE_X[1]), ("back", 0, -1, BASE_X[0]),
                                 ("left", 1, 1, BASE_Y[1]), ("right", 1, -1, BASE_Y[0])):
        v = p[:, axis] * sign
        tip = pick(v >= v.max() - 1e-9)
        start = tip.copy()
        start[axis] = ref
        e[key] = (start, tip, abs(tip[axis] - ref))
    tip = pick(p[:, 2] >= p[:, 2].max() - 1e-9)
    e["up"] = (np.array([tip[0], tip[1], floor_z]), tip, tip[2] - floor_z)
    return e


# ----------------------------------------------------------------------------- exact extremes
KEY_DIRS = {"front": (0, 1), "back": (0, -1), "left": (1, 1), "right": (1, -1), "up": (2, 1)}


def _key_value(key, tcp, floor_z):
    """Reach of a TCP position in a key direction, from that direction's reference plane."""
    x, y, z = tcp
    return {"front": x - BASE_X[1], "back": BASE_X[0] - x, "left": y - BASE_Y[1],
            "right": BASE_Y[0] - y, "up": z - floor_z}[key]


def _refine(chain, checker, q0, d, rng, iters=250):
    """Push a collision-free configuration as far as possible along d, staying collision-free."""
    from scipy.optimize import minimize
    lo, hi = np.maximum(chain.lower, -np.pi), np.minimum(chain.upper, np.pi)
    f = lambda q: float(chain.positions(np.atleast_2d(q))[0] @ d)
    best, fb = q0.copy(), f(q0)
    # 1) unconstrained optimum from here; if it collides, the furthest valid point on the way
    r = minimize(lambda q: -f(q), q0, bounds=list(zip(lo, hi)), method="L-BFGS-B")
    if checker.valid(chain.names, r.x):
        best, fb = r.x, f(r.x)
    else:
        a, b = 0.0, 1.0
        for _ in range(10):
            t = (a + b) / 2
            q = q0 + t * (r.x - q0)
            if checker.valid(chain.names, q):
                a = t
                if f(q) > fb:
                    best, fb = q, f(q)
            else:
                b = t
    # 2) collision-checked stochastic hill climbing with an adaptive step
    sigma = 0.05
    for _ in range(iters):
        cand = np.clip(best + rng.normal(0, sigma, (48, len(best))), lo, hi)
        gain = chain.positions(cand) @ d - fb
        accepted = False
        for i in np.argsort(-gain)[:3]:
            if gain[i] <= 1e-6:
                break
            if checker.valid(chain.names, cand[i]):
                best, fb, accepted = cand[i], fb + gain[i], True
                break
        sigma = min(sigma * 1.3, 0.3) if accepted else sigma * 0.75
        if sigma < 2e-4:
            break
    return best, fb


def extremes(args):
    """Exact (optimised, collision-checked) maximum reach in the key directions."""
    out = Path(args.out).expanduser()
    P = np.load(out / "kargo50_reach_poses.npz")
    urdf = load_urdf()
    floor_z = floor_height(urdf)
    rng = np.random.default_rng(args.seed)
    checker = None
    result = {"method": "start from the best collision-free surface poses of `compute`, maximise the TCP "
                        "coordinate with L-BFGS-B and collision-checked local search (same collision rules "
                        "as the envelope)", "arms": {}}
    t0 = time.time()
    for side, s in ARMS.items():
        chain = Chain(urdf, f"arm_{s}_tcp")
        other = "arm_r" if s == "l" else "arm_l"
        if checker is None:
            checker = Validity(other)
            add_floor(checker.node, floor_z - FLOOR_GAP)
        checker.other = other
        qs, tcp = P[f"{side}_q"].astype(float), P[f"{side}_tcp"].astype(float)
        result["arms"][side] = {}
        for key, (axis, sign) in KEY_DIRS.items():
            d = np.zeros(3)
            d[axis] = sign
            order = np.argsort(-(tcp @ d))
            seeds = np.r_[order[:args.seeds // 2],
                          rng.choice(order[:200], args.seeds - args.seeds // 2, replace=False)]
            best = None
            for i in seeds:
                q, v = _refine(chain, checker, qs[i], d, rng)
                if best is None or v > best[1]:
                    best = (q, v)
            q = best[0]
            p = chain.positions(q[None])[0]
            strict = checker.check(chain.names, q) == 2
            seed_best = _key_value(key, tcp[order[0]], floor_z)
            result["arms"][side][key] = {
                "value_m": round(float(_key_value(key, p, floor_z)), 4),
                "surface_sampling_value_m": round(float(seed_best), 4),
                "tcp_base_link": [round(float(v), 4) for v in p],
                "joints": dict(zip(chain.names, [round(float(v), 5) for v in q])),
                "valid_with_other_arm_at_zero": bool(strict),
            }
            print(f"[{side}] {key:5s}: {result['arms'][side][key]['value_m']:.3f} m "
                  f"(surface sampling {seed_best:.3f}) {'' if strict else '[other arm must move]'} "
                  f"- {time.time() - t0:.0f}s, {checker.calls} checks", flush=True)
    both = {}
    for key in KEY_DIRS:
        side = max(ARMS, key=lambda a: result["arms"][a][key]["value_m"])
        both[key] = {"arm": side, **result["arms"][side][key]}
    result["both"] = both
    result["references"] = {"up": "height above the floor (wheel contact plane)",
                            "front/back/left/right": "distance past the base footprint edge in that direction"}
    (out / "kargo50_reach_extremes.json").write_text(json.dumps(result, indent=2))
    if (out / "kargo50_reach_voxels.npz").exists():
        report(args)  # table and figure with the exact values
    print(f"wrote {out / 'kargo50_reach_extremes.json'}")


def _key_extremes(out, vol, origin, res, floor_z):
    """Like _extremes, but with the exact optimised tips from `extremes` when available."""
    e = _extremes(vol, origin, res, floor_z)
    f = Path(out) / "kargo50_reach_extremes.json"
    if not f.exists():
        return e, None
    X = json.loads(f.read_text())["both"]
    refs = {"front": (0, BASE_X[1]), "back": (0, BASE_X[0]), "left": (1, BASE_Y[1]), "right": (1, BASE_Y[0])}
    for key, (axis, ref) in refs.items():
        tip = np.array(X[key]["tcp_base_link"])
        start = tip.copy()
        start[axis] = ref
        e[key] = (start, tip, X[key]["value_m"])
    tip = np.array(X["up"]["tcp_base_link"])
    e["up"] = (np.array([tip[0], tip[1], floor_z]), tip, X["up"]["value_m"])
    return e, X


def render(args):
    """3D image of the both-arm envelope with arrows for the maximum reach in each key direction."""
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk
    from PIL import Image, ImageDraw, ImageFont
    from ament_index_python.packages import get_package_share_directory
    out = Path(args.out).expanduser()
    d = np.load(out / "kargo50_reach_voxels.npz")
    origin, res = d["origin"], float(d["resolution"])
    urdf = load_urdf()
    floor_z = floor_height(urdf)
    ext, exact = _key_extremes(out, d["both"], origin, res, floor_z)
    share = Path(get_package_share_directory("jaka_kargo50_description"))

    def actor_from(poly_src, rgb, opacity=1.0, T=None):
        src = poly_src
        if T is not None:
            t = vtk.vtkTransform()
            m = vtk.vtkMatrix4x4()
            for i in range(4):
                for j in range(4):
                    m.SetElement(i, j, float(T[i, j]))
            t.SetMatrix(m)
            f = vtk.vtkTransformPolyDataFilter()
            f.SetTransform(t)
            f.SetInputConnection(src.GetOutputPort())
            src = f
        mp = vtk.vtkPolyDataMapper()
        mp.SetInputConnection(src.GetOutputPort())
        a = vtk.vtkActor()
        a.SetMapper(mp)
        a.GetProperty().SetColor(*rgb)
        a.GetProperty().SetOpacity(opacity)
        return a

    actors = []
    # robot at its zero pose
    links = {j.find("child").get("link") for j in urdf.findall("joint")} | {"base_link"}
    for link in urdf.findall("link"):
        mesh = link.find("visual/geometry/mesh")
        if mesh is None or link.get("name") not in links:
            continue
        ch = Chain(urdf, link.get("name"))
        T = ch.transforms(np.zeros((1, len(ch.names))))[0]
        vo = link.find("visual/origin")
        if vo is not None:
            V = np.eye(4)
            V[:3, :3] = _rpy(*map(float, vo.get("rpy", "0 0 0").split()))
            V[:3, 3] = list(map(float, vo.get("xyz", "0 0 0").split()))
            T = T @ V
        r = vtk.vtkSTLReader()
        r.SetFileName(str(share / "meshes" / mesh.get("filename").rsplit("/", 1)[-1]))
        a = actor_from(r, (0.82, 0.83, 0.86), 1.0, T)
        a.GetProperty().SetSpecular(0.3)
        actors.append(a)
    # envelope (both arms)
    r = vtk.vtkSTLReader()
    r.SetFileName(str(out / "kargo50_reach_both.stl"))
    env = actor_from(r, (0.25, 0.7, 0.35), 0.22)
    env.GetProperty().BackfaceCullingOn()
    actors.append(env)
    # horizontal contour rings of the envelope every 25 cm (heights above the floor)
    for hz in np.arange(0.25, 2.6, 0.25):
        plane = vtk.vtkPlane(); plane.SetOrigin(0, 0, floor_z + hz); plane.SetNormal(0, 0, 1)
        cut = vtk.vtkCutter(); cut.SetCutFunction(plane); cut.SetInputConnection(r.GetOutputPort())
        ring = actor_from(cut, (0.1, 0.45, 0.2), 0.55)
        ring.GetProperty().SetLineWidth(1.5)
        actors.append(ring)
    # floor with grid and base outline
    fp = vtk.vtkPlaneSource()
    fp.SetOrigin(-2.0, -2.0, floor_z); fp.SetPoint1(2.0, -2.0, floor_z); fp.SetPoint2(-2.0, 2.0, floor_z)
    fp.SetResolution(16, 16)
    actors.append(actor_from(fp, (0.93, 0.92, 0.89), 1.0))
    grid = actor_from(fp, (0.7, 0.7, 0.7), 1.0)
    grid.GetProperty().SetRepresentationToWireframe()
    grid.SetPosition(0, 0, 0.001)
    actors.append(grid)

    def polyline(pts, rgb, width=3.0):
        ps = vtk.vtkPoints()
        for q in pts:
            ps.InsertNextPoint(*map(float, q))
        line = vtk.vtkPolyLineSource()
        line.SetPoints(ps)
        a = actor_from(line, rgb)
        a.GetProperty().SetLineWidth(width)
        return a

    z0 = floor_z + 0.002
    actors.append(polyline([(BASE_X[0], BASE_Y[0], z0), (BASE_X[1], BASE_Y[0], z0), (BASE_X[1], BASE_Y[1], z0),
                            (BASE_X[0], BASE_Y[1], z0), (BASE_X[0], BASE_Y[0], z0)], (0.1, 0.1, 0.1), 2.5))

    def arrow(p0, p1, rgb, radius=0.012, head=0.09):
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        dvec = p1 - p0
        L = np.linalg.norm(dvec)
        u = dvec / L
        ls = vtk.vtkLineSource()
        ls.SetPoint1(*p0); ls.SetPoint2(*(p1 - u * head))
        tube = vtk.vtkTubeFilter()
        tube.SetInputConnection(ls.GetOutputPort()); tube.SetRadius(radius); tube.SetNumberOfSides(20)
        cone = vtk.vtkConeSource()
        cone.SetHeight(head); cone.SetRadius(radius * 3.2); cone.SetResolution(30)
        cone.SetCenter(*(p1 - u * head / 2)); cone.SetDirection(*u)
        res_ = []
        for src in (tube, cone):
            a = actor_from(src, rgb)
            a.GetProperty().SetAmbient(0.3)
            res_.append(a)
        dot = vtk.vtkSphereSource()
        dot.SetCenter(*p0); dot.SetRadius(radius * 2.0)
        res_.append(actor_from(dot, rgb))
        return res_

    def plane_patch(center, normal_axis, rgb, size=0.32):
        c = np.asarray(center, float)
        a1, a2 = [ax for ax in range(3) if ax != normal_axis]
        o, p1, p2 = c.copy(), c.copy(), c.copy()
        o[a1] -= size / 2; o[a2] -= size / 2
        p1[a1] += size / 2; p1[a2] -= size / 2
        p2[a1] -= size / 2; p2[a2] += size / 2
        ps = vtk.vtkPlaneSource()
        ps.SetOrigin(*o); ps.SetPoint1(*p1); ps.SetPoint2(*p2)
        a = actor_from(ps, rgb, 0.22)
        edge = actor_from(ps, rgb)
        edge.GetProperty().SetRepresentationToWireframe(); edge.GetProperty().SetLineWidth(2)
        return [a, edge]

    labels = []

    def label(pos, text, rgb):
        t = vtk.vtkBillboardTextActor3D()
        t.SetInput(text)
        t.SetPosition(*map(float, pos))
        tp = t.GetTextProperty()
        tp.SetFontSize(22); tp.BoldOn(); tp.SetColor(*rgb)
        tp.SetBackgroundColor(1, 1, 1); tp.SetBackgroundOpacity(0.85); tp.SetFrame(1); tp.SetFrameColor(*rgb)
        tp.SetJustificationToCentered()
        labels.append(t)

    colors = {"front": (0.85, 0.2, 0.15), "back": (0.55, 0.25, 0.7), "left": (0.15, 0.4, 0.85),
              "right": (0.95, 0.55, 0.05), "up": (0.1, 0.55, 0.25)}
    names = {"front": "Front", "back": "Back", "left": "Left", "right": "Right"}
    for key in ("front", "back", "left", "right"):
        p0, p1, dist = ext[key]
        axis = 0 if key in ("front", "back") else 1
        actors += plane_patch(p0, axis, colors[key])
        actors += arrow(p0, p1, colors[key])
        edge = {"front": "front", "back": "rear", "left": "left", "right": "right"}[key]
        outward = (p1 - p0) / np.linalg.norm(p1 - p0)
        label(p1 + outward * 0.12 + np.array([0, 0, 0.12]), f"{names[key]}: {dist:.2f} m\npast {edge} edge", colors[key])
    # up: vertical dimension arrow from the floor, set just outside the front edge, with a leader
    p0, p1, dist = ext["up"]
    xa = BASE_X[1] + 0.06
    base_pt = np.array([xa, p1[1], floor_z])
    top_pt = np.array([xa, p1[1], p1[2]])
    actors += plane_patch(base_pt, 2, colors["up"])
    actors += arrow(base_pt, top_pt, colors["up"])
    actors.append(polyline([top_pt, p1], colors["up"], 2.0))
    s_ = vtk.vtkSphereSource(); s_.SetCenter(*p1); s_.SetRadius(0.025)
    actors.append(actor_from(s_, colors["up"]))
    label(top_pt + np.array([0.0, 0.0, 0.16]), f"Up: {dist:.2f} m above floor", colors["up"])
    label(np.array([BASE_X[1] + 0.55, 0.0, floor_z + 0.08]), "Down: reaches the floor", (0.35, 0.3, 0.25))

    views = [("front-left view", (3.4, 3.1, 2.3)), ("rear-right view", (-3.3, -3.2, 2.1))]
    images = []
    for title, cam_pos in views:
        ren = vtk.vtkRenderer()
        ren.SetBackground(1, 1, 1); ren.SetBackground2(0.86, 0.9, 0.96); ren.GradientBackgroundOn()
        ren.SetUseDepthPeeling(1); ren.SetMaximumNumberOfPeels(8); ren.SetOcclusionRatio(0.0)
        for a in actors + labels:
            ren.AddActor(a)
        light = vtk.vtkLightKit(); light.AddLightsToRenderer(ren)
        cam = ren.GetActiveCamera()
        cam.SetFocalPoint(0.0, 0.0, 0.9); cam.SetPosition(*cam_pos); cam.SetViewUp(0, 0, 1)
        cam.SetViewAngle(30)
        b = env.GetBounds()
        ren.ResetCamera(b[0], b[1], b[2], b[3], floor_z, b[5] + 0.3)
        cam.Dolly(1.25)
        ren.ResetCameraClippingRange()
        win = vtk.vtkRenderWindow()
        win.SetOffScreenRendering(1); win.SetAlphaBitPlanes(1); win.SetMultiSamples(0)
        win.SetSize(1300, 1150)
        win.AddRenderer(ren)
        win.Render()
        grab = vtk.vtkWindowToImageFilter(); grab.SetInput(win); grab.ReadFrontBufferOff(); grab.Update()
        img = grab.GetOutput()
        w, h, _ = img.GetDimensions()
        from vtk.util.numpy_support import vtk_to_numpy
        arr = vtk_to_numpy(img.GetPointData().GetScalars()).reshape(h, w, -1)[::-1, :, :3]
        im = Image.fromarray(np.ascontiguousarray(arr))
        ImageDraw.Draw(im).text((20, 15), title, fill=(40, 40, 40), font=_font(30))
        images.append(im)
    W = sum(i.width for i in images)
    sheet = Image.new("RGB", (W, images[0].height + 120), "white")
    x = 0
    for im in images:
        sheet.paste(im, (x, 120)); x += im.width
    dr = ImageDraw.Draw(sheet)
    dr.text((20, 12), "JAKA Kargo 50 - TCP reach envelope, both arms (AGV fixed, torso lift/waist + arms free)",
            fill=(20, 20, 20), font=_font(38))
    dr.text((20, 64), f"Green: collision-free reachable region of arm_l_tcp / arm_r_tcp (flange). Arrows start at the "
                      f"floor or at the base edge planes. " + (f"Reach values exact (optimised, +-1 mm); envelope from "
                      f"{res * 100:.0f} cm voxels." if exact else f"Voxel {res * 100:.0f} cm (values +-{res * 50:.1f} cm)."),
            fill=(60, 60, 60), font=_font(26))
    path = out / "kargo50_reach_3d.png"
    sheet.save(path)
    print(f"wrote {path}")
    for k, (p0, p1, dist) in ext.items():
        print(f"  {k:5s}: {dist:.3f} m  (from {np.round(p0, 3)} to {np.round(p1, 3)} in base_link)")


def _rings(vol, origin, res, floor_z, step=0.25):
    """Horizontal outline loops of the envelope every `step` m above the floor."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from scipy import ndimage
    out = []
    xs = origin[0] + (np.arange(vol.shape[0]) + 0.5) * res
    ys = origin[1] + (np.arange(vol.shape[1]) + 0.5) * res
    top = origin[2] + (np.flatnonzero(vol.any(axis=(0, 1))).max() + 0.5) * res - floor_z
    for h in np.arange(step, top - res, step):  # no ring in the top voxel layer
        k = int(round((floor_z + h - origin[2]) / res - 0.5))
        if not 0 <= k < vol.shape[2] or not vol[:, :, k].any():
            continue
        sl = ndimage.gaussian_filter(vol[:, :, k].astype(float), 1.0)
        cs = plt.contour(xs, ys, sl.T, levels=[0.5])
        for seg in cs.allsegs[0]:
            if len(seg) > 8:
                out.append({"z": float(floor_z + h), "pts": np.round(seg[::2], 4).tolist()})
        plt.close("all")
    return out


def viewer(args):
    """Interactive three.js page (single HTML file, meshes embedded) of the envelopes and reach arrows."""
    import base64
    from ament_index_python.packages import get_package_share_directory
    out = Path(args.out).expanduser()
    d = np.load(out / "kargo50_reach_voxels.npz")
    origin, res = d["origin"], float(d["resolution"])
    urdf = load_urdf()
    floor_z = floor_height(urdf)
    share = Path(get_package_share_directory("jaka_kargo50_description"))
    def mat(o):  # URDF <origin> -> 4x4
        T = np.eye(4)
        if o is not None:
            T[:3, :3] = _rpy(*map(float, o.get("rpy", "0 0 0").split()))
            T[:3, 3] = list(map(float, o.get("xyz", "0 0 0").split()))
        return T

    colmajor = lambda T: [round(float(v), 7) for v in T.T.ravel()]  # three.js Matrix4.fromArray order
    joints = []
    for j in urdf.findall("joint"):
        ax = j.find("axis")
        joints.append({"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
                       "child": j.find("child").get("link"), "origin": colmajor(mat(j.find("origin"))),
                       "axis": list(map(float, ax.get("xyz").split())) if ax is not None else [1, 0, 0]})
    robot = []
    for link in urdf.findall("link"):
        mesh = link.find("visual/geometry/mesh")
        if mesh is None:
            continue
        stl = (share / "meshes" / mesh.get("filename").rsplit("/", 1)[-1]).read_bytes()
        robot.append({"name": link.get("name"), "visual": colmajor(mat(link.find("visual/origin"))),
                      "stl": base64.b64encode(stl).decode()})
    b64 = lambda a: base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
    poses = {}
    pf = out / "kargo50_reach_poses.npz"
    if pf.exists():
        P = np.load(pf)
        from scipy import ndimage
        for side in ARMS:
            sel = slice(None)
            if f"{side}_keys" in P:  # every reachable voxel: keep the ones on a boundary (clickable)
                occ = d[side]
                edge = occ & ~ndimage.binary_erosion(occ, ndimage.generate_binary_structure(3, 1))
                sel = edge.ravel()[P[f"{side}_keys"]]
            poses[side] = {"names": [str(n) for n in P[f"{side}_names"]], "n": int(len(P[f"{side}_q"][sel])),
                           "q": b64(P[f"{side}_q"][sel].astype(np.float32)),
                           "tcp": b64(P[f"{side}_tcp"][sel].astype(np.float32)),
                           "strict": b64(P[f"{side}_strict"][sel].astype(np.uint8))}
    envelopes = {n: base64.b64encode((out / f"kargo50_reach_{n}.stl").read_bytes()).decode()
                 for n in ("both", "left", "right")}
    ext, exact = _key_extremes(out, d["both"], origin, res, floor_z)
    col = {"front": "#d63a2a", "back": "#8a42b5", "left": "#2a63d6", "right": "#ec8a0c", "up": "#1d8a43"}
    arrows = []
    for key, title, edge, axis in (("front", "Front", "past front edge of base", 0),
                                   ("back", "Back", "past rear edge of base", 0),
                                   ("left", "Left", "past left edge of base", 1),
                                   ("right", "Right", "past right edge of base", 1)):
        p0, p1, dist = ext[key]
        u = (p1 - p0) / np.linalg.norm(p1 - p0)
        arrows.append({"title": title, "value": float(dist), "ref": edge, "color": col[key], "plane_axis": axis,
                       "start": p0.tolist(), "end": p1.tolist(),
                       "label_pos": (p1 + u * 0.16 + np.array([0, 0, 0.1])).tolist(), "leader": None,
                       "key": key})
    p0, p1, dist = ext["up"]
    xa = BASE_X[1] + 0.06
    base_pt, top_pt = np.array([xa, p1[1], floor_z]), np.array([xa, p1[1], p1[2]])
    arrows.append({"title": "Up", "value": float(dist), "ref": "above the floor", "color": col["up"], "plane_axis": 2,
                   "start": base_pt.tolist(), "end": top_pt.tolist(), "label_pos": (top_pt + [0, 0, 0.17]).tolist(),
                   "leader": [top_pt.tolist(), p1.tolist()], "key": "up"})
    max_poses = {}
    if exact:
        for key, v in exact.items():
            max_poses[key] = {"arm": v["arm"], "joints": v["joints"], "color": col[key], "tcp": v["tcp_base_link"],
                              "value": v["value_m"], "strict": v["valid_with_other_arm_at_zero"]}
    rings = _rings(d["both"], origin, res, floor_z)
    rack = _rack_view(out, d, origin, res, floor_z, b64) if (out / "obstacle.json").exists() else None
    if rack:
        arrows, max_poses = [], rack.pop("max_poses")
    data = {
        "floor_z": floor_z, "base_x": list(BASE_X), "base_y": list(BASE_Y), "robot": robot, "joints": joints,
        "poses": poses, "max_poses": max_poses, "exact": bool(exact), "resolution": res,
        "envelopes": envelopes, "arrows": arrows, "rings": rings,
        # ring height labels on the back-left side of each ring, away from the reach arrows
        "ring_labels": [{"text": f"{r['z'] - floor_z:.2f} m above floor",
                         "pos": [*max(r["pts"], key=lambda p: -p[0] + p[1]), r["z"]]}
                        for r in rings if abs(((r["z"] - floor_z) / 0.5) - round((r["z"] - floor_z) / 0.5)) < 1e-6
                        and r is max((q for q in rings if q["z"] == r["z"]), key=lambda q: len(q["pts"]))],
        "down_label_pos": [BASE_X[1] + 0.6, 0.0, floor_z + 0.06],
        "subtitle": "Collision-free reachable region of the flange/TCP (arm_l_tcp, arm_r_tcp). AGV base fixed; "
                    "torso lift (body_j1), waist (body_j2) and all arm joints free within URDF limits. "
                    "Drag to orbit, scroll to zoom.",
        "note": f"Arrows start at the reference: the floor, or the base edge plane in that direction "
                f"(base footprint x {BASE_X[0]:.3f}..{BASE_X[1]:.3f} m, y &plusmn;{BASE_Y[1]:.3f} m). "
                + (f"Reach values are exact (optimised, collision-checked, &plusmn;1 mm); the envelope surface "
                   f"is from {res * 100:.0f} cm voxels (&plusmn;{res * 50:.0f} cm)." if exact else
                   f"Voxel {res * 100:.0f} cm, values &plusmn;{res * 50:.1f} cm.") +
                " Click the envelope to see a collision-free pose that reaches that point.",
    }
    if rack:
        data.update(rack)
    tpl = (Path(os.path.realpath(__file__)).parent / "kargo50_reach_viewer_template.html").read_text()
    html = tpl.replace("/*__KARGO_DATA__*/", json.dumps(data, separators=(",", ":")))
    path = out / "kargo50_reach_viewer.html"
    path.write_text(html)
    print(f"wrote {path} ({path.stat().st_size / 1e6:.1f} MB)")


BAY_COLORS = ["#8c6d31", "#1b9e77", "#d95f02", "#7570b3", "#e7298a", "#66a61e", "#e6ab02"]


def _rack_view(out, d, origin, res, floor_z, b64):
    """Viewer data for an obstacle run: obstacle mesh, reachable space per bay, deepest pose per bay."""
    import base64
    import kargo50_obstacle_reach as kor
    meta = json.loads((out / "obstacle.json").read_text())
    bf = out / "kargo50_rack_bays.json"
    stats = {b["name"]: b for b in json.loads(bf.read_text())["bays"]} if bf.exists() else {}
    P = np.load(out / "kargo50_reach_poses.npz")
    front = meta["extent"]["min"][0]
    shape = d["both"].shape
    c = [origin[a] + (np.arange(shape[a]) + 0.5) * res for a in range(3)]
    bays, table, max_poses = [], [], {}
    for i, b in enumerate(meta["bays"]):
        zc = b["z_ceiling"] if b["z_ceiling"] is not None else b["z_floor"] + 0.5
        lims = (b["x"], b["y"], (b["z_floor"], zc))
        m = np.ones(shape, bool)
        for a, (lo, hi) in enumerate(lims):
            sh = [1, 1, 1]
            sh[a] = -1
            m &= ((c[a] >= lo) & (c[a] <= hi)).reshape(sh)
        vol = d["both"] & m
        key, color = f"bay{i}", BAY_COLORS[i % len(BAY_COLORS)]
        if vol.any():
            V, F = surface_mesh(kor.display_volume(vol), origin, res, smooth_iters=6)
            buf = Path(out / f"_bay{i}.stl")
            write_stl(buf, V, F)
            stl = base64.b64encode(buf.read_bytes()).decode()
            buf.unlink()
        else:
            stl = None
        # deepest collision-free pose into this bay (actual TCP inside the region)
        best = None
        for side in ARMS:
            tcp = P[f"{side}_tcp"]
            inb = np.all([(tcp[:, a] >= lo) & (tcp[:, a] <= hi) for a, (lo, hi) in enumerate(lims)], axis=0)
            if not inb.any():
                continue
            j = np.flatnonzero(inb)
            score = tcp[j, 0] - 0.05 * np.abs(tcp[j, 1] - np.mean(b["y"]))  # deepest, preferring the centre
            j = j[np.argmax(score)]
            if best is None or tcp[j, 0] > best[2][0]:
                best = (side, j, tcp[j])
        st = stats.get(b["name"], {}).get("both", {})
        depth = st.get("max_depth_into_rack_m")
        if best:
            side, j, tcp = best
            q = dict(zip([str(n) for n in P[f"{side}_names"]], P[f"{side}_q"][j].astype(float).tolist()))
            max_poses[key] = {"arm": side, "joints": q, "color": color, "tcp": tcp.astype(float).tolist(),
                              "value": float(tcp[0] - front), "strict": bool(P[f"{side}_strict"][j])}
        ceil = "open above" if b["z_ceiling"] is None else f"struts {b['z_ceiling'] - floor_z:.2f} m"
        bays.append({"key": key, "name": b["name"], "color": color, "stl": stl,
                     "label_pos": [b["x"][1] + 0.05, b["y"][1] + 0.05, (b["z_floor"] + min(zc, b["z_floor"] + 0.5)) / 2]})
        table.append({"key": key, "color": color, "title": b["name"],
                      "value": f"{st['reachable_fraction'] * 100:.0f}%" if st else "",
                      "ref": (f"reachable, up to {depth:.2f} m deep" if st else "") +
                             f" (shelf {b['z_floor'] - floor_z:.2f} m, {ceil})"})
    obstacle = base64.b64encode((out / "obstacle.stl").read_bytes()).decode()
    src = meta["source"]
    return {
        "obstacle": obstacle, "obstacle_name": src.rsplit(".", 1)[0], "bays": bays, "table": table,
        "table_title": "Reach inside the rack (both arms)", "ghost_label": "Deepest pose per bay",
        "max_poses": max_poses, "down_label_pos": None,
        "subtitle": f"Collision-free reachable region of the flange/TCP with the rack <b>{src}</b> "
                    f"{meta['placement']['gap'] * 100:.0f} cm in front of the robot (centred). Checked against the "
                    "rack's exact CAD mesh, the robot itself and the floor. AGV fixed; torso and arms free. "
                    "Drag to orbit, scroll to zoom.",
        "note": f"Coloured volumes: reachable space inside each bay (shelf surface up to the struts above). "
                f"Percent = share of the bay's clear space the flange can reach; depth from the rack's front face. "
                f"{res * 100:.0f} cm voxels. Click the envelope or a bay to see a collision-free pose reaching "
                "that point; click a row to see the deepest pose into that bay.",
    }


def _font(size):
    from PIL import ImageFont
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        if os.path.exists(f):
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()


DEFAULT_OUT = str(Path(__file__).resolve().parents[1] / "free_space")   # kargo50_reachability/free_space


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("compute")
    c.add_argument("--out", default=DEFAULT_OUT)
    c.add_argument("--samples", type=int, default=4_000_000, help="random configurations per arm")
    c.add_argument("--resolution", type=float, default=0.03, help="voxel size [m]")
    c.add_argument("--per-voxel", type=int, default=6, help="candidate configurations kept per voxel")
    c.add_argument("--seed", type=int, default=0)
    p = sub.add_parser("publish")
    p.add_argument("--out", default=DEFAULT_OUT)
    r = sub.add_parser("report")
    r.add_argument("--out", default=DEFAULT_OUT)
    v = sub.add_parser("render")
    v.add_argument("--out", default=DEFAULT_OUT)
    e = sub.add_parser("extremes")
    e.add_argument("--out", default=DEFAULT_OUT)
    e.add_argument("--seeds", type=int, default=20, help="start configurations per direction")
    e.add_argument("--seed", type=int, default=0)
    w = sub.add_parser("viewer")
    w.add_argument("--out", default=DEFAULT_OUT)
    a = ap.parse_args(sys.argv[1:] if "--ros-args" not in sys.argv else sys.argv[1:sys.argv.index("--ros-args")])
    {"compute": compute, "publish": publish, "report": report, "render": render, "viewer": viewer,
     "extremes": extremes}[a.cmd](a)


if __name__ == "__main__":
    main()
