#!/usr/bin/env python3
"""Study B viewer: kargo50_rack_gap_viewer.html (three.js, robot and rack meshes embedded) from the merged runs of
every gap: distance selector, reach volumes per bay, and the pose (with the robot slid sideways) for any point."""
import argparse, base64, json, sys, tempfile
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
PICK = HERE.parents[1] / "rack_qr_lab_mock" / "picking"
ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("--runs", type=Path, default=PICK / "runs", help="folder with one gap_<m> subfolder per gap (merged results)")
ap.add_argument("--out", type=Path, default=PICK, help="output folder")
ap.add_argument("--default", type=int, default=0, help="index of the gap shown first")
ap.add_argument("--sub", default="", help="read one pass subfolder (e.g. L1) instead of the merged result")
a = ap.parse_args()
sys.path.insert(0, str(HERE.parent))
import kargo50_reachability as kr
from ament_index_python.packages import get_package_share_directory

OUT, SUB = a.out, a.sub
b64 = lambda a: base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
urdf = kr.load_urdf(); floor_z = kr.floor_height(urdf)
share = Path(get_package_share_directory("jaka_kargo50_description"))
def mat(o):
    T = np.eye(4)
    if o is not None:
        T[:3, :3] = kr._rpy(*map(float, o.get("rpy", "0 0 0").split()))
        T[:3, 3] = list(map(float, o.get("xyz", "0 0 0").split()))
    return T
colmajor = lambda T: [round(float(v), 7) for v in T.T.ravel()]
joints = [{"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
           "child": j.find("child").get("link"), "origin": colmajor(mat(j.find("origin"))),
           "axis": list(map(float, j.find("axis").get("xyz").split())) if j.find("axis") is not None else [1, 0, 0]}
          for j in urdf.findall("joint")]
robot = []
for link in urdf.findall("link"):
    mesh = link.find("visual/geometry/mesh")
    if mesh is not None:
        robot.append({"name": link.get("name"), "visual": colmajor(mat(link.find("visual/origin"))),
                      "stl": base64.b64encode((share / "meshes" / mesh.get("filename").rsplit("/", 1)[-1]).read_bytes()).decode()})

folders = sorted((f for f in a.runs.glob("gap_*") if f.is_dir()), key=lambda p: float(p.name[4:]))
assert folders, f"no gap_* folders in {a.runs}"
ref = json.loads((folders[0] / "obstacle.json").read_text())
ref_gap, RES = ref["placement"]["gap"], 0.05
gaps = []
ch = kr.Chain(urdf, "arm_r_tcp")
for f in folders:
    meta = json.loads((f / "obstacle.json").read_text())
    stats = json.loads((f / SUB / "oriented.json").read_text())["bays"]
    P = np.load(f / SUB / "oriented_poses.npz")
    g = meta["placement"]["gap"]; shx = round(g - ref_gap, 4)
    xs, yc, zs, zbay = P["xs"], P["yc"], P["zs"], P["zbay"]
    cell = P["cell"]
    world = np.c_[xs[cell[:, 0]] - shx, yc[cell[:, 1]], zs[cell[:, 2]]].astype(np.float32)
    nz = int(round((zs.max() - floor_z) / RES)) + 1
    zi = np.round((zs - floor_z - RES / 2) / RES).astype(int)
    origin = np.array([xs[0] - shx - RES / 2, yc[0] - RES / 2, floor_z])
    bays, table, max_poses = [], [], {}
    for bi, b in enumerate(meta["bays"]):
        key, color = f"bay{bi}", kr.BAY_COLORS[bi % len(kr.BAY_COLORS)]
        inb = zbay[cell[:, 2]] == bi
        stl = None
        if inb.any():
            vol = np.zeros((len(xs), len(yc), nz), bool)
            c = cell[inb]; vol[c[:, 0], c[:, 1], zi[c[:, 2]]] = True
            V, F = kr.surface_mesh(vol, origin, RES, smooth_iters=2)
            with tempfile.NamedTemporaryFile(suffix=".stl") as t:
                kr.write_stl(Path(t.name), V, F); stl = base64.b64encode(Path(t.name).read_bytes()).decode()
            ix = np.flatnonzero(inb)
            zmid = np.mean(zs[zbay == bi])
            score = cell[ix, 0] * 10 - np.abs(yc[cell[ix, 1]]) - np.abs(zs[cell[ix, 2]] - zmid)
            j = ix[np.argmax(score)]
            max_poses[key] = {"i": int(j), "color": color, "value": float((cell[j, 0] + 1) * RES)}
        zc = b["z_ceiling"] if b["z_ceiling"] is not None else b["z_floor"] + 0.5
        ceil = "open above" if b["z_ceiling"] is None else f"struts {b['z_ceiling'] - floor_z:.2f} m"
        st = stats[bi]
        bays.append({"key": key, "name": b["name"], "color": color, "stl": stl,
                     "label_pos": [b["x"][1] - shx + 0.05, b["y"][1] + 0.05, (b["z_floor"] + min(zc, b["z_floor"] + 0.5)) / 2]})
        table.append({"key": key, "color": color, "title": b["name"].replace(" (top of rack)", " (top)"),
                      "pct": st["right"], "back": float((P["depth"][:, zbay == bi] >= 11).mean()), "dmax": st["max_depth"],
                      "shelf": f"{b['z_floor'] - floor_z:.2f} m, {ceil}"})
    gaps.append({"gap": g, "shift": shx, "bays": bays, "table": table, "max_poses": max_poses,
                 "rack_front": float(meta["extent"]["min"][0]),
                 "poses": {"names": [str(n) for n in P["names"]], "n": int(len(cell)), "q": b64(P["q"].astype(np.float32)),
                           "tcp": b64(P["tcp"].astype(np.float32)), "cell": b64(world),
                           "s": b64(P["shift"].astype(np.float32)), "strict": b64(P["strict"].astype(np.uint8)),
                           "up": b64((ch.transforms(P["q"].astype(np.float64))[:, 2, 0] > 0).astype(np.uint8))}})
data = {"floor_z": floor_z, "base_x": list(kr.BASE_X), "base_y": list(kr.BASE_Y), "robot": robot, "joints": joints,
        "obstacle": base64.b64encode((folders[0] / "obstacle.stl").read_bytes()).decode(),
        "obstacle_name": ref["source"].rsplit(".", 1)[0], "rack_front": ref["extent"]["min"][0],
        "gaps": gaps, "default": a.default, "resolution": RES}
tpl = (HERE / "oriented_viewer_template.html").read_text()
path = OUT / "kargo50_rack_gap_viewer.html"
path.write_text(tpl.replace("/*__KARGO_DATA__*/", json.dumps(data, separators=(",", ":"))))
print(f"wrote {path} ({path.stat().st_size / 1e6:.1f} MB)")
