#!/usr/bin/env python3
"""3-D animated GIF of study A's shell peeling: the Kargo 50 meshes posed with recorded configurations
and the voxel grid around them, from the real MoveIt run in peel_3d_record.npz (peel_3d_record.py).

Only the voxels in front of the torso are drawn, translucent, so the robot stays visible behind them."""
import argparse, json, sys
from pathlib import Path
import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
from kargo50_reachability import Chain, load_urdf, _rpy, _font

ap = argparse.ArgumentParser()
ap.add_argument("--rec", default=str(HERE.parents[2] / "slides" / "peel_3d_record.npz"))
ap.add_argument("--out", default=str(HERE.parents[2] / "slides" / "kargo50_peel_3d.gif"))
ap.add_argument("--cut", type=float, default=-0.03, help="show voxels with x >= this (in front of the torso) [m]")
ap.add_argument("--size", default="1060x780")
ap.add_argument("--frames-only", action="store_true", help="write a few PNG frames instead of the GIF")
a = ap.parse_args()
W, H = map(int, a.size.split("x"))

d = np.load(a.rec)
origin, res, shape, floor_z = d["origin"], float(d["resolution"]), tuple(d["shape"]), float(d["floor_z"])
names = list(d["names"])
keys, rnd = d["keys"], d["round"]
good_q, bad_q = d["good_q"], d["bad_q"]
contacts = [json.loads(s) for s in d["contacts"]]
deleted = np.isnan(good_q[:, 0]) & (rnd > 0)
hidden_bad = np.isnan(good_q[:, 0]) & (rnd == 0)
centres = origin + (np.array(np.unravel_index(keys, shape)).T + 0.5) * res
vis = centres[:, 0] >= a.cut
R = int(rnd.max())
print(f"{len(keys)} voxels, {R} rounds, deleted {deleted.sum()}, interior {np.sum(rnd == 0)} "
      f"(no valid pose: {hidden_bad.sum()}), visible {vis.sum()}")

# ----------------------------------------------------------------------------- scene
urdf = load_urdf()
from ament_index_python.packages import get_package_share_directory
share = Path(get_package_share_directory("jaka_kargo50_description"))
ren = vtk.vtkRenderer()
ren.SetBackground(0.97, 0.975, 0.985)
ren.SetUseDepthPeeling(1); ren.SetMaximumNumberOfPeels(10); ren.SetOcclusionRatio(0.05)
vtk.vtkLightKit().AddLightsToRenderer(ren)

GREY, RED = (0.80, 0.81, 0.84), (0.86, 0.15, 0.15)
links = []                                    # (name, chain, visual origin, actor)
child_links = {j.find("child").get("link") for j in urdf.findall("joint")}
for link in urdf.findall("link"):
    mesh = link.find("visual/geometry/mesh")
    n = link.get("name")
    if mesh is None or (n != "base_link" and n not in child_links):
        continue
    V = np.eye(4)
    vo = link.find("visual/origin")
    if vo is not None:
        V[:3, :3] = _rpy(*map(float, vo.get("rpy", "0 0 0").split()))
        V[:3, 3] = list(map(float, vo.get("xyz", "0 0 0").split()))
    rd = vtk.vtkSTLReader(); rd.SetFileName(str(share / "meshes" / mesh.get("filename").rsplit("/", 1)[-1]))
    mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(rd.GetOutputPort())
    ac = vtk.vtkActor(); ac.SetMapper(mp); ac.GetProperty().SetColor(*GREY); ac.GetProperty().SetSpecular(0.3)
    ren.AddActor(ac)
    links.append((n, None if n == "base_link" else Chain(urdf, n), V, ac))
tcp_chain = Chain(urdf, "arm_r_tcp")


def pose(q, hit=()):
    """Place every link for the right-arm configuration q (other joints at zero); links in `hit` turn red."""
    val = dict(zip(names, q))
    for n, ch, V, ac in links:
        T = np.eye(4) if ch is None else ch.transforms(np.array([[val.get(j, 0.0) for j in ch.names]]))[0]
        T = T @ V
        m = vtk.vtkMatrix4x4()
        for i in range(4):
            for j in range(4):
                m.SetElement(i, j, float(T[i, j]))
        ac.SetUserMatrix(m)
        ac.GetProperty().SetColor(*(RED if n in hit else GREY))
    return tcp_chain.positions(np.array([[val.get(j, 0.0) for j in tcp_chain.names]]))[0]


fl = vtk.vtkPlaneSource()
fl.SetOrigin(-2.0, -2.2, floor_z); fl.SetPoint1(1.8, -2.2, floor_z); fl.SetPoint2(-2.0, 1.4, floor_z); fl.SetResolution(19, 18)
for rep, col in ((0, (0.93, 0.92, 0.89)), (1, (0.75, 0.75, 0.75))):
    mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(fl.GetOutputPort())
    ac = vtk.vtkActor(); ac.SetMapper(mp); ac.GetProperty().SetColor(*col)
    if rep:
        ac.GetProperty().SetRepresentationToWireframe(); ac.SetPosition(0, 0, 0.001)
    ren.AddActor(ac)

C = {"pale": (0.70, 0.82, 0.96), "blue": (0.145, 0.49, 0.88), "green": (0.0, 0.72, 0.58),
     "orange": (0.96, 0.45, 0.19), "yellow": (0.95, 0.65, 0.0)}
layers = {}
for name, op, size in (("pale", 0.25, .45), ("blue", 0.35, .9), ("green", 0.28, .9), ("orange", 0.6, .9), ("yellow", 0.85, .9)):
    cube = vtk.vtkCubeSource(); cube.SetXLength(res * size); cube.SetYLength(res * size); cube.SetZLength(res * size)
    pd = vtk.vtkPolyData()
    gm = vtk.vtkGlyph3DMapper(); gm.SetInputData(pd); gm.SetSourceConnection(cube.GetOutputPort()); gm.ScalingOff()
    ac = vtk.vtkActor(); ac.SetMapper(gm); ac.GetProperty().SetColor(*C[name]); ac.GetProperty().SetOpacity(op)
    if name in ("orange", "yellow"):
        ac.GetProperty().SetAmbient(0.45)
    ren.AddActor(ac)
    layers[name] = pd

dot = vtk.vtkSphereSource(); dot.SetRadius(0.035); dot.SetThetaResolution(20); dot.SetPhiResolution(20)
mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(dot.GetOutputPort())
dot_actor = vtk.vtkActor(); dot_actor.SetMapper(mp); dot_actor.GetProperty().SetColor(0.1, 0.1, 0.1)
ren.AddActor(dot_actor)

win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.SetMultiSamples(0); win.SetAlphaBitPlanes(1)
win.SetSize(W, H - 190); win.AddRenderer(ren)
cam = ren.GetActiveCamera()
cam.SetFocalPoint(0, 0, 0); cam.SetPosition(2.6, -3.0, 1.6); cam.SetViewUp(0, 0, 1); cam.SetViewAngle(34)
lo, hi = centres[vis].min(0) - res, centres[vis].max(0) + res          # fit the visible voxels and the floor
ren.ResetCamera(lo[0], hi[0], lo[1], hi[1], floor_z, hi[2]); cam.Dolly(1.32)
ren.ResetCameraClippingRange()


def show(groups, tcp=None):
    for name, pd in layers.items():
        idx = groups.get(name, np.zeros(len(keys), bool)) & vis
        pts = vtk.vtkPoints(); pts.SetData(numpy_to_vtk(np.ascontiguousarray(centres[idx]), deep=True))
        pd.SetPoints(pts); pd.Modified()
    dot_actor.SetVisibility(tcp is not None)
    if tcp is not None:
        dot_actor.SetPosition(*tcp)


TITLE, BODY, SMALL = _font(30), _font(19), _font(15)
INK, INK2 = (25, 25, 25), (91, 101, 120)
LEG = [("pale", "not checked"), ("blue", "being checked"), ("green", "collision-free pose"),
       ("orange", "all poses collide: deleted"), ("yellow", "collides, never checked")]


def grab(title, caption):
    ren.ResetCameraClippingRange(); win.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(win); g.ReadFrontBufferOff(); g.Update()
    img = g.GetOutput(); w, h, _ = img.GetDimensions()
    arr = vtk_to_numpy(img.GetPointData().GetScalars()).reshape(h, w, -1)[::-1, :, :3]
    im = Image.new("RGB", (W, H), "white")
    im.paste(Image.fromarray(np.ascontiguousarray(arr)), (0, 120))
    dr = ImageDraw.Draw(im)
    dr.text((24, 16), title, fill=INK, font=TITLE)
    dr.text((24, 60), caption, fill=INK2, font=BODY, spacing=6)
    x = 24
    for c, s in LEG:
        dr.rectangle([x, H - 50, x + 18, H - 32], fill=tuple(int(v * 255) for v in C[c]))
        dr.text((x + 26, H - 52), s, fill=INK, font=SMALL)
        x += 26 + dr.textlength(s, font=SMALL) + 18
    dr.text((24, H - 24), "Kargo 50 right arm, real MoveIt run on 10 cm voxels; only voxels in front of the torso shown, translucent",
            fill=INK2, font=_font(13))
    return im


frames, dur = [], []
add = lambda im, ms: (frames.append(im), dur.append(ms))
none = np.zeros(len(keys), bool)

# 1. FK sampling: the arm moves through random configurations, its flange point fills the grid
order = np.random.default_rng(1).permutation(len(keys))
S = 22
for i in range(S):
    seen = none.copy(); seen[order[:int(len(keys) * (i + 1) / S)]] = True
    tcp = pose(d["sample_q"][i])
    show({"pale": seen}, tcp)
    add(grab("1. Sample random poses, forward kinematics only",
             "Random torso + arm configurations; each flange point (black dot) marks its voxel.\n"
             "No collision checks yet."), 160)
show({"pale": ~none})
pose(np.zeros(len(names)))
add(grab("1. Sample random poses, forward kinematics only",
         f"{len(keys):,} voxels reached, before any collision check.\n"
         "Some of these poses put the arm through the torso or the other arm."), 1800)

# 2. peel rounds
gone = none.copy(); ok = none.copy()
for r in range(1, R + 1):
    sh = rnd == r
    base = ~gone & ~ok & ~sh
    show({"pale": base, "blue": sh, "green": ok})
    pose(np.zeros(len(names)))
    add(grab(f"2. Round {r}: find the outer shell",
             f"{sh.sum():,} voxels touch the outside. Only these are sent to MoveIt."), 1000 if r <= 4 else 500)
    dl = sh & deleted
    kept = sh & ~deleted
    show({"pale": base, "green": ok | kept, "orange": dl})
    ex = np.flatnonzero(dl & vis)
    if ex.size:
        score = [len(contacts[i]) if contacts[i] and "base_link" not in contacts[i] else 99 for i in ex]
        e = ex[int(np.argmin(score))]
        hit = [c for c in contacts[e] if c != "floor"]
        tcp = pose(bad_q[e], hit)
        show({"pale": base, "green": ok | kept, "orange": dl}, tcp)
        who = ", ".join(h.replace("_link", "").replace("reachability_", "") for h in sorted(set(hit))) or "the floor"
        cap = (f"{kept.sum():,} kept, {dl.sum():,} deleted (orange). Example deleted voxel (black dot): this pose collides,\n"
               f"{who} (red), and so does every other pose sampled for that voxel.")
    else:
        cap = f"All {kept.sum():,} shell voxels have a collision-free pose: nothing deleted, done."
    add(grab(f"2. Round {r}: check every shell voxel's poses", cap), (2600 if r <= 3 else 900) if ex.size else 2000)
    gone |= dl; ok |= kept

# 3. result
pose(np.zeros(len(names)))
interior = rnd == 0
show({"pale": interior, "green": ok})
add(grab("3. Result", "Outer surface verified: the extremes and shape of the envelope are right.\n"
         f"The {interior.sum():,} interior voxels were never checked."), 1800)
show({"pale": interior & ~hidden_bad, "green": ok, "yellow": hidden_bad})
add(grab("3. Result: what the shortcut misses",
         f"Checked afterwards: {hidden_bad.sum():,} of {interior.sum():,} interior voxels have no collision-free pose,\n"
         "yet count as reachable. So the volume is an upper bound; the outer surface is exact."), 4000)

if a.frames_only:
    for i in (5, 23, 24, 26, len(frames) - 1):
        frames[i].save(Path(a.out).with_name(f"frame_{i}.png"))
    print("frames", len(frames))
    sys.exit()
q = [f.quantize(colors=256, method=Image.Quantize.FASTOCTREE) for f in frames]   # own palette per frame
q[0].save(a.out, save_all=True, append_images=q[1:], duration=dur, loop=0, optimize=True)
print(a.out, len(frames), "frames", sum(dur) / 1000, "s", Path(a.out).stat().st_size // 1024, "KB")
