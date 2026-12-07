#!/usr/bin/env python3
"""Run study A's peel for the right arm on a coarse grid and record every round, for peel_3d_gif.py.

Same sampling (sample_voxels) and the same shell / check / delete loop as peel() in
kargo50_reachability.py, with real MoveIt collision checks, but on 10 cm voxels so the
animation stays readable. It also records what peel() never stores: which candidate collided
and with what, and (after peeling) a check of every interior voxel, to show what the
shell-only shortcut leaves unverified.

  peel_3d_record.py --domain 160        # needs a move_group on that ROS domain (tools/backends.sh)
"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np
from scipy import ndimage

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
from kargo50_reachability import Chain, load_urdf, floor_height, sample_voxels, Validity, add_floor, FLOOR_GAP

ap = argparse.ArgumentParser()
ap.add_argument("--domain", type=int, required=True)
ap.add_argument("--resolution", type=float, default=0.10)
ap.add_argument("--samples", type=int, default=400_000)
ap.add_argument("--per-voxel", type=int, default=6)
ap.add_argument("--out", default=str(HERE.parents[2] / "slides" / "peel_3d_record.npz"))
a = ap.parse_args()

urdf = load_urdf()
floor_z = floor_height(urdf)
res = a.resolution
origin = np.array([-2.0, -2.2, -0.6])
shape = tuple(np.ceil(np.array([4.0, 4.4, 3.4]) / res).astype(int))
rng = np.random.default_rng(0)
chain = Chain(urdf, "arm_r_tcp")
names = chain.names
keys, qs = sample_voxels(chain, a.samples, res, origin, shape, a.per_voxel, rng, z_min=floor_z - FLOOR_GAP)
uniq, first = np.unique(keys, return_index=True)
slot = dict(zip(uniq.tolist(), zip(first.tolist(), np.r_[first[1:], keys.size].tolist())))
print(f"{uniq.size} voxels before collision checks", flush=True)

checker = Validity("arm_l", domain_id=a.domain)
add_floor(checker.node, floor_z - FLOOR_GAP)


def check_voxel(k):
    """-> (index of a collision-free candidate or -1, index of the first colliding candidate, its contact links)"""
    a_, b_ = slot[k]
    bad, contacts = -1, []
    for i in range(a_, b_):
        r = checker.raw(names, qs[i])
        c = Validity.classify(r, "arm_l")
        if c > 0:
            return i, bad, contacts
        if bad < 0:
            bad = i
            contacts = sorted({n for ct in r.contacts for n in (ct.contact_body_1, ct.contact_body_2)})
    return -1, bad, contacts


occ = np.zeros(int(np.prod(shape)), bool); occ[uniq] = True; occ = occ.reshape(shape)
checked = np.zeros(shape, bool)
six = ndimage.generate_binary_structure(3, 1)
verdict = {}                              # key -> (round, good_idx, bad_idx, contacts)
r = 0
t0 = time.time()
while True:
    lab, _ = ndimage.label(~occ, structure=six)
    border = np.unique(np.concatenate([lab[[0, -1]].ravel(), lab[:, [0, -1]].ravel(), lab[:, :, [0, -1]].ravel()]))
    outside = np.isin(lab, border[border > 0])
    shell = occ & ndimage.binary_dilation(outside, structure=six) & ~checked
    todo = np.flatnonzero(shell.ravel())
    if todo.size == 0:
        break
    r += 1
    removed = 0
    for k in todo.tolist():
        g, b, ct = check_voxel(k)
        verdict[k] = (r, g, b, ct)
        if g < 0:
            occ.ravel()[k] = False
            removed += 1
    checked.ravel()[todo] = True
    print(f"round {r}: {todo.size} shell voxels, {removed} deleted, {checker.calls} checks ({time.time() - t0:.0f}s)", flush=True)
n_peel = checker.calls

interior = np.flatnonzero((occ & ~checked).ravel())
for k in interior.tolist():
    g, b, ct = check_voxel(k)
    verdict[k] = (0, g, b, ct)                # round 0 = interior, never checked by peel()
print(f"interior: {interior.size} voxels, {sum(verdict[k][1] < 0 for k in interior.tolist())} have no "
      f"collision-free pose ({checker.calls - n_peel} extra checks)", flush=True)

ks = np.array(sorted(verdict), np.int64)
np.savez_compressed(
    a.out, origin=origin, resolution=res, shape=np.array(shape), floor_z=floor_z, names=np.array(names),
    keys=ks, round=np.array([verdict[k][0] for k in ks]),
    good_q=np.array([qs[verdict[k][1]] if verdict[k][1] >= 0 else np.full(len(names), np.nan) for k in ks], np.float32),
    bad_q=np.array([qs[verdict[k][2]] if verdict[k][2] >= 0 else np.full(len(names), np.nan) for k in ks], np.float32),
    contacts=np.array([json.dumps(verdict[k][3]) for k in ks]),
    sample_q=qs[rng.choice(len(qs), 400, replace=False)], peel_checks=n_peel, total_checks=checker.calls)
print("wrote", a.out)
