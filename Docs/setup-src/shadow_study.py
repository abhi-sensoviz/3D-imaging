"""How much of a crowded circuit board each light layout can measure: the shadow study of setup.html.

Run it with the program's Python (it needs open3d), in this folder:  ~/scan3d-env/bin/python shadow_study.py
It writes shadows.json and takes a few minutes.

The made-up board is 80 × 60 mm: tall capacitors 2 mm apart, pairs of header strips 8.5 mm high with 3 mm gaps
(along x, along y and at 45°), a relay 15 mm high 3 mm from a small part, and chip parts with solder fillets. A point
counts as measured if the camera and at least one light see it, both less than 80° from its surface, and nothing is
in the way. Here the bar runs along y: the lights are at (0, ±X). Turning the part by 90° is the same as turning
the lights."""
import json
import os
import sys

sys.dont_write_bytecode = True
import numpy as np  # noqa: E402
import open3d as o3d  # noqa: E402

from make_figs import B, H, HIGH  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
GRAZE = np.cos(np.radians(80))


def box(x, y, z, w, d, h, deg=0):
    m = o3d.geometry.TriangleMesh.create_box(w, d, h)
    m.translate((-w / 2, -d / 2, 0))
    if deg:
        m.rotate(o3d.geometry.get_rotation_matrix_from_xyz((0, 0, np.radians(deg))), center=(0, 0, 0))
    m.translate((x, y, z))
    return m


def can(x, y, z, r, h):
    m = o3d.geometry.TriangleMesh.create_cylinder(r, h, 48, 4)
    m.translate((x, y, z + h / 2))
    return m


def wedge(length, h, w):
    v = np.array([[0, -w / 2, h], [0, w / 2, h], [length, -w / 2, 0], [length, w / 2, 0], [0, -w / 2, 0], [0, w / 2, 0]], float)
    f = np.array([[0, 2, 3], [0, 3, 1], [0, 4, 2], [1, 3, 5]])
    return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v), o3d.utility.Vector3iVector(f))


def chip(x, y, length=1.6, width=0.8, height=0.5, deg=0):
    m = box(0, 0, 0, length, width, height)
    for side in (0, 180):
        f = wedge(0.6, 0.35, width)
        f.translate((length / 2, 0, 0))
        f.rotate(o3d.geometry.get_rotation_matrix_from_xyz((0, 0, np.radians(side))), center=(0, 0, 0))
        m += f
    m.rotate(o3d.geometry.get_rotation_matrix_from_xyz((0, 0, np.radians(deg))), center=(0, 0, 0))
    m.translate((x, y, 1.6))
    return m


C45 = np.cos(np.radians(45))
parts = [box(0, 0, 0, 80, 60, 1.6)]
parts += [box(-30, 4, 1.6, 2.5, 26, 8.5), box(-24.5, 4, 1.6, 2.5, 26, 8.5)]          # gap along y at x = -27.25
parts += [box(5, 24.5, 1.6, 26, 2.5, 8.5), box(5, 19, 1.6, 26, 2.5, 8.5)]            # gap along x at y = 21.75
parts += [box(-12 + k * 2.75 * C45, -16 - k * 2.75 * C45, 1.6, 2.5, 20, 8.5, 45) for k in (-1, 1)]   # gap at 45°
parts += [can(x, 6, 1.6, 3, 10) for x in (-4, 4, 12)]                                  # capacitors 2 mm apart
parts += [box(20, -14, 1.6, 10, 12, 15), box(29.25, -14, 1.6, 2.5, 8, 1.2)]           # relay, part 3 mm away
for x, y in ((-14, 0), (-10, -3), (24, 8), (30, 14), (-34, -22), (0, -6), (8, -24)):
    parts += [chip(x, y), chip(x + 3, y + 1, deg=90)]
mesh = parts[0]
for q in parts[1:]:
    mesh += q
mesh.compute_triangle_normals()
sample = mesh.sample_points_uniformly(800000, use_triangle_normal=True)
P, N = np.asarray(sample.points), np.asarray(sample.normals)
scene = o3d.t.geometry.RaycastingScene()
scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
cache = {}


def facing(v):
    """For every point: the cosine between its normal and the way to v, and whether nothing is in between."""
    key = tuple(np.round(v, 3))
    if key not in cache:
        d = v - P
        dist = np.linalg.norm(d, axis=1)
        d /= dist[:, None]
        rays = np.hstack([np.repeat(v[None], len(P), 0), -d]).astype(np.float32)
        t = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        cache[key] = (np.sum(N * d, 1), t >= dist - 0.05)
    return cache[key]


def at(tilt, turn, r):
    t, f = np.radians(tilt), np.radians(turn)
    return np.array([r * np.sin(t) * np.cos(f), r * np.sin(t) * np.sin(f), r * np.cos(t)])


there = np.zeros(len(P), bool)                         # what can be seen at all, from anywhere above
for tilt in (0, 30, 60, 85):
    for turn in range(0, 360, 30):
        cc, free = facing(at(tilt, turn, 2000))
        there |= free & (np.abs(cc) > 0.05)
X, Y, nz = P[:, 0], P[:, 1], N[:, 2]
floor = (nz > 0.9) & (P[:, 2] > 1.0) & (P[:, 2] < 1.7)
u = ((X + 12) - (Y + 16)) * C45
v = ((X + 12) + (Y + 16)) * C45
GROUPS = {"Tops of parts": there & (np.abs(nz) > 0.95) & (P[:, 2] > 1.0),
          "Solder fillets": there & (np.abs(nz) > 0.3) & (np.abs(nz) < 0.95),
          "3 mm gap along the bar": floor & (np.abs(X + 27.25) < 1.2) & (np.abs(Y - 4) < 11),
          "3 mm gap across the bar": floor & (np.abs(Y - 21.75) < 1.2) & (np.abs(X - 5) < 11),
          "3 mm gap at 45°": floor & (np.abs(u) < 1.2) & (np.abs(v) < 8),
          "2 mm between capacitors": floor & (np.abs(Y - 6) < 1.5) & ((np.abs(X) < 0.8) | (np.abs(X - 8) < 0.8)),
          "3 mm beside a 15 mm relay": floor & (X > 25.3) & (X < 27.7) & (np.abs(Y + 14) < 4)}


def light(direction):
    a = np.radians(direction)
    return np.array([B["x"] * np.cos(a), B["x"] * np.sin(a), H])


def run(camera_height, scans):
    """scans: one list of light directions per scan."""
    got = np.zeros(len(P), bool)
    cc, cf = facing(np.array([0.0, 0.0, camera_height]))
    for lights in scans:
        for direction in lights:
            lc, lf = facing(light(direction))
            got |= cf & lf & (np.abs(cc) > GRAZE) & (np.abs(lc) > GRAZE) & (np.sign(cc) == np.sign(lc))
    return [round(100 * float(got[m].mean())) for m in GROUPS.values()]


LAYOUTS = (("Bar, 2 lights, 1 scan", H, [[90, 270]]),
           ("Bar, 2 lights, 2 scans: part turned 90°", H, [[90, 270], [0, 180]]),
           ("Cross, 4 lights, 1 scan", H, [[0, 90, 180, 270]]),
           (f"Cross, 4 lights, camera at {HIGH:.0f} mm", HIGH, [[0, 90, 180, 270]]),
           (f"Bar, 2 lights, camera at {HIGH:.0f} mm", HIGH, [[90, 270]]))
results = []
for label, height, scans in LAYOUTS:
    values = run(height, scans)
    results.append((label, values))
    print(f"{label:44s}", " ".join(f"{v:3d}%" for v in values), flush=True)
head = "<tr><th></th>" + "".join(f"<th>{name}</th>" for name in GROUPS) + "</tr>"
rows = [f"<tr><td class='k'>{label}</td>" + "".join(f"<td>{v}%</td>" for v in values) + "</tr>"
        for label, values in results]
with open(os.path.join(HERE, "shadows.json"), "w", encoding="utf-8") as f:
    json.dump({"table_coverage": head + "\n" + "\n".join(rows),
               "coverage_points": f"{int(sum(m.sum() for m in GROUPS.values())):,}"}, f, indent=1, ensure_ascii=False)
print("written shadows.json")
