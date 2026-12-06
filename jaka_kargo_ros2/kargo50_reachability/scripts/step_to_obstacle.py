#!/usr/bin/env python3
"""Place a STEP assembly (e.g. a rack) in the Kargo 50 base_link frame for the reachability study.

Writes to --out:
  obstacle.json  one axis-aligned box per solid (its bounding box, in base_link, metres) for the
                 MoveIt planning scene, plus the shelf bays found from the panels and struts
  obstacle.stl   a surface mesh of the real geometry (base_link, metres) for display

The STEP is assumed to be Y-up (SolidWorks default), with the face to put towards the robot being
its +Z or -Z face (--face). That face is placed --gap metres in front of the robot's front plane
(--front-x, the base front edge), centred on the robot (plus --lateral), standing on the floor.

Needs gmsh with OpenCASCADE (`pip install gmsh`); does not need ROS.

  python3 step_to_obstacle.py Rack_QR_lab_mock.STEP --out kargo50_reachability/rack_qr_lab_mock/picking/runs/gap_0.20 --gap 0.20
"""
import argparse
import json
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("step")
    ap.add_argument("--out", required=True)
    ap.add_argument("--front-x", type=float, default=0.3238, help="robot front plane in base_link [m]")
    ap.add_argument("--gap", type=float, default=0.02, help="robot front plane to obstacle face [m]")
    ap.add_argument("--floor-z", type=float, default=-0.313, help="floor height in base_link [m]")
    ap.add_argument("--lateral", type=float, default=0.0, help="obstacle centre y in base_link [m]")
    ap.add_argument("--face", choices=["+z", "-z"], default="+z", help="STEP face that looks at the robot")
    ap.add_argument("--mesh-size", type=float, default=40.0, help="max display mesh edge [mm]")
    a = ap.parse_args()

    import gmsh
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.importShapes(a.step)
    gmsh.model.occ.synchronize()
    solids = gmsh.model.getEntities(3)
    bb = np.array([gmsh.model.getBoundingBox(3, t) for _, t in solids]) / 1000.0  # m, STEP frame
    names = [gmsh.model.getEntityName(3, t).rsplit("/", 1)[-1] for _, t in solids]
    lo, hi = bb[:, :3].min(0), bb[:, 3:].max(0)

    # STEP (X, Y up, Z) -> base_link: the chosen face towards the robot (+x), Y up -> +z.
    s = 1.0 if a.face == "+z" else -1.0
    R = np.array([[0, 0, -s], [-s, 0, 0], [0, 1, 0]], float)   # proper rotation (det +1)
    face_z = hi[2] if s > 0 else lo[2]
    xc = (lo[0] + hi[0]) / 2
    t = np.array([a.front_x + a.gap + s * face_z, a.lateral + s * xc, a.floor_z - lo[1]])
    to_base = lambda P: P @ R.T + t

    boxes = []
    for (x0, y0, z0, x1, y1, z1), n in zip(bb, names):
        c = to_base(np.array([[x0, y0, z0], [x1, y1, z1]]))
        bmin, bmax = c.min(0), c.max(0)
        size = bmax - bmin
        if not n:  # unnamed solids: name by shape
            n = "post" if size[2] > 1.0 else "foot"
        boxes.append({"name": n, "min": bmin.round(5).tolist(), "max": bmax.round(5).tolist()})
    B = np.array([[*b["min"], *b["max"]] for b in boxes])
    omin, omax = B[:, :3].min(0), B[:, 3:].max(0)

    # shelf bays: clear space between a shelf top (or the floor) and the struts of the level above
    panel_tops = sorted({round(b["max"][2], 4) for b in boxes if "panel" in b["name"].lower()})
    strut_bottoms = sorted({round(b["min"][2], 4) for b in boxes if "long strut" in b["name"].lower()})
    floors = [omin[2]] + panel_tops
    bays = []
    for i, zf in enumerate(floors):
        above = [z for z in strut_bottoms if z > zf + 1e-3]
        zc = min(above) if above else None
        name = "floor bay" if i == 0 else (f"shelf {i}" if zc is not None else f"shelf {i} (top of rack)")
        bays.append({"name": name, "x": [round(omin[0], 4), round(omax[0], 4)],
                     "y": [round(omin[1], 4), round(omax[1], 4)], "z_floor": round(zf, 4),
                     "z_ceiling": None if zc is None else round(zc, 4)})

    # display mesh
    gmsh.option.setNumber("Mesh.MeshSizeMax", a.mesh_size)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 12)
    gmsh.model.mesh.generate(2)
    tags, coords, _ = gmsh.model.mesh.getNodes()
    pos = np.zeros((int(tags.max()) + 1, 3))
    pos[tags.astype(int)] = coords.reshape(-1, 3) / 1000.0
    tris = []
    for et, _, nodes in zip(*gmsh.model.mesh.getElements(2)):
        if et == 2:
            tris.append(nodes.reshape(-1, 3).astype(int))
    F = np.concatenate(tris)
    V = to_base(pos[F].reshape(-1, 3)).reshape(-1, 3, 3)
    gmsh.finalize()

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    n = np.cross(V[:, 1] - V[:, 0], V[:, 2] - V[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(V), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"], rec["v"] = n, V
    with open(out / "obstacle.stl", "wb") as f:
        f.write(b"obstacle mesh, base_link frame, metres".ljust(80, b" "))
        f.write(np.uint32(len(rec)).tobytes())
        f.write(rec.tobytes())
    meta = {
        "source": Path(a.step).name,
        "placement": {"front_plane_x": a.front_x, "gap": a.gap, "floor_z": a.floor_z, "lateral": a.lateral,
                      "face": a.face, "frame": "base_link, metres"},
        "extent": {"min": omin.round(4).tolist(), "max": omax.round(4).tolist(),
                   "size": (omax - omin).round(4).tolist()},
        "bays": bays,
        "boxes": boxes,
    }
    (out / "obstacle.json").write_text(json.dumps(meta, indent=1))
    print(f"{len(boxes)} boxes, extent x {omin[0]:.4f}..{omax[0]:.4f}  y {omin[1]:.4f}..{omax[1]:.4f}  "
          f"z {omin[2]:.4f}..{omax[2]:.4f} m; {len(rec):,} display triangles")
    for b in bays:
        zc = "open" if b["z_ceiling"] is None else f"{b['z_ceiling'] - a.floor_z:.3f}"
        print(f"  {b['name']:22s} floor {b['z_floor'] - a.floor_z:.3f} m, ceiling {zc} (above floor)")


if __name__ == "__main__":
    main()
