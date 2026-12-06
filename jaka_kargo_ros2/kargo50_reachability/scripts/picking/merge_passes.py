#!/usr/bin/env python3
"""Study B: merge search passes of one gap. Per row (lateral column j, height k) keep the pass with the deepest
verified straight-in path. Writes <gap folder>/oriented_poses.npz and oriented.json.

  merge_passes.py <gap folder> L1 L2 ..."""
import json, sys
from pathlib import Path
import numpy as np
NX, RES = 12, 0.05
if len(sys.argv) < 3 or sys.argv[1] in ("-h", "--help"):
    sys.exit(__doc__)
folder, passes = Path(sys.argv[1]), sys.argv[2:]
P = [np.load(folder / p / "oriented_poses.npz") for p in passes]
D = np.stack([p["depth"] for p in P])                     # (passes, ny, nz)
strict = []
for p in P:
    s = np.zeros(p["depth"].shape)
    np.add.at(s, (p["cell"][:, 1], p["cell"][:, 2]), p["strict"])
    strict.append(s)
score = D * 1000 + np.stack(strict)
win = np.argmax(score, axis=0)                           # first pass wins ties
out = {k: [] for k in ("cell", "q", "tcp", "shift", "strict")}
for pi, p in enumerate(P):
    sel = win[p["cell"][:, 1], p["cell"][:, 2]] == pi
    for k in out:
        out[k].append(p[k][sel])
out = {k: np.concatenate(v) for k, v in out.items()}
depth = np.take_along_axis(D, win[None], 0)[0]
base = P[0]
np.savez_compressed(folder / "oriented_poses.npz", xs=base["xs"], yc=base["yc"], zs=base["zs"], zbay=base["zbay"],
                    depth=depth, names=base["names"], **out)
meta = json.loads((folder / "obstacle.json").read_text())
lo, hi = np.array(meta["extent"]["min"]), np.array(meta["extent"]["max"])
res = {"gap_m": meta["placement"]["gap"], "passes": passes, "bays": [],
       "rows_improved_by_last_pass": int((D[-1] > D[:-1].max(0)).sum()),
       "cells_added_by_last_pass": int(np.clip(D[-1] - D[:-1].max(0), 0, None).sum())}
for bi, b in enumerate(meta["bays"]):
    F = depth[:, base["zbay"] == bi].ravel()
    d90 = max([d for d in range(NX + 1) if (F >= d).mean() >= 0.9], default=0)
    res["bays"].append({"name": b["name"], "right": round(float(F.sum() / (len(F) * NX)), 3),
                        "depth_90pct_covered": round(min(d90 * RES, hi[0] - lo[0]), 2),
                        "max_depth": round(min(F.max() * RES, hi[0] - lo[0]), 2),
                        "face_back_pct": round(float((F >= 11).mean() * 100), 1),
                        "face_enter_pct": round(float((F >= 1).mean() * 100), 1)})
(folder / "oriented.json").write_text(json.dumps(res, indent=1))
print(f"gap {res['gap_m']*100:.0f} cm: last pass improved {res['rows_improved_by_last_pass']} rows (+{res['cells_added_by_last_pass']} cells); "
      + " | ".join(f"{b['name'].split(' (')[0]} vol {b['right']*100:.0f}% back {b['face_back_pct']:.0f}%" for b in res["bays"][:4]))
