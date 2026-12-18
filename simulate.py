#!/usr/bin/env python3
"""A virtual scanner: ray-traces what the cameras would photograph, to test scan3d.py without hardware.

    python simulate.py demo_folder

Writes demo_folder/calibration/pose*/ and demo_folder/scan/, each with a left and a right folder,
runs the real calibration and scan code on those images, and compares the result with the true
shape. Needs open3d and takes a few minutes.

The rig: a projector with throw ratio 1.65 (from the vendor's image sizes) looking straight ahead,
and two 1920 x 1200 cameras with 3.45 um pixels and 12 mm lenses, 160 mm to its left and right,
all aimed at a point 450 mm away. demo.py also builds the other layout, one camera looking straight down with
two or four lights around it (Rig.placed, trace_lights, shine).
"""
import os
import sys

import cv2
import numpy as np
import open3d as o3d

import scan3d
from patterns import HEIGHT, WIDTH, calibration_cards, scan_cards


class Rig:
    """The projector and one camera. A negative baseline puts the camera on the left."""

    def __init__(self, baseline=160.0, distance=450.0, lens=12.0, size=(1920, 1200), pixel=0.00345, throw=1.65,
                 centre=(8, -5)):
        f, fp = lens / pixel, throw * WIDTH
        self.size, self.distance = size, distance
        self.Kc = np.array([[f, 0, size[0] / 2 + centre[0]], [0, f, size[1] / 2 + centre[1]], [0, 0, 1]])
        self.dc = np.array([-0.08, 0.10, 0.0003, -0.0002, 0])
        self.Kp = np.array([[fp, 0, WIDTH / 2 + 3], [0, fp, HEIGHT / 2 + 4], [0, 0, 1]])
        self.dp = np.array([-0.03, 0.02, 0, 0, 0])
        a = np.arctan2(baseline, distance)           # camera turned towards the aiming point
        camera_to_projector = np.array([[np.cos(a), 0, -np.sin(a)], [0, 1, 0], [np.sin(a), 0, np.cos(a)]])
        self.R, self.T = camera_to_projector, np.array([baseline, 0.0, 0.0])
        self._rays = {}

    @classmethod
    def placed(cls, Kc, dc, size, Kp, dp, R, T, distance, rays=None):
        """A light and a camera anywhere. R, T: from camera to light coordinates. distance: from the light to the
        middle of what it lights, where its brightness is 1. rays: the ray store of another Rig with the same camera,
        so that the rays are made only once."""
        rig = cls.__new__(cls)
        rig.Kc, rig.dc, rig.size, rig.Kp, rig.dp = (np.asarray(a, np.float64) for a in (Kc, dc, size, Kp, dp))
        rig.size = tuple(int(v) for v in size)
        rig.R, rig.T, rig.distance = np.asarray(R, np.float64), np.asarray(T, np.float64).ravel(), float(distance)
        rig._rays = {} if rays is None else rays
        return rig

    def rays(self, samples):
        """Directions of samples x samples jittered rays per camera pixel, lens distortion included."""
        if samples not in self._rays:
            w, h = self.size
            rng = np.random.default_rng(1)
            u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
            self._rays[samples] = []
            for j in range(samples):
                for i in range(samples):
                    dx, dy = ((k + rng.random((h, w))) / samples - 0.5 for k in (i, j))
                    px = np.stack([u + dx, v + dy], -1).reshape(-1, 1, 2)
                    xy = cv2.undistortPoints(px, self.Kc, self.dc)[:, 0]
                    self._rays[samples].append(np.hstack([xy, np.ones((w * h, 1))]).astype(np.float32))
        return self._rays[samples]

    def project(self, q):
        """Projector pixel that lights each point (projector coordinates)."""
        z = np.where(q[:, 2] > 1, q[:, 2], 1e9)
        x, y = q[:, 0] / z, q[:, 1] / z
        r2 = x * x + y * y
        k = 1 + r2 * (self.dp[0] + r2 * self.dp[1])
        return self.Kp[0, 0] * x * k + self.Kp[0, 2], self.Kp[1, 1] * y * k + self.Kp[1, 2]

    def to_camera(self, points):                     # projector coordinates to camera coordinates
        return (points - self.T) @ self.R


def test_part(step=0.15):
    """Height map (mm) and reflectance of a 150 x 92 mm part with steps, a dome, a ramp, a pocket and text."""
    w, h = 190.0, 130.0
    x, y = np.meshgrid(np.arange(0, w, step) - w / 2, np.arange(0, h, step) - h / 2)
    z, albedo = np.zeros_like(x), np.full_like(x, 0.30)
    plate = (np.abs(x) < 75) & (np.abs(y) < 46)
    z[plate], albedo[plate] = 8, 0.65
    for k in range(4):                               # staircase, 4 mm per step
        z[(np.abs(x + 57 - 13 * k) < 6.5) & (np.abs(y + 22) < 15)] = 12 + 4 * k
    r = np.hypot(x - 28, y + 20)                     # dome
    z = np.where(r < 19, np.maximum(z, 8 + np.sqrt(np.maximum(0, 22.0 ** 2 - r ** 2)) - 11.1), z)
    r = np.hypot(x - 59, y + 22)                     # ring with a hole
    z[(r < 11) & (r > 5)], z[r <= 5] = 14, 2
    ramp = (np.abs(x + 43) < 24) & (np.abs(y - 14) < 9)
    z[ramp] = (8 + (x + 67) * 0.25)[ramp]
    z[(np.abs(x - 12) < 13) & (np.abs(y - 14) < 9)] = 3       # pocket
    albedo[(np.abs(x - 52) < 15) & (np.abs(y - 14) < 9)] = 0.12   # dark label
    text = np.zeros(x.shape, np.uint8)
    cv2.putText(text, "XX3D-013", (int(36 / step), int(103 / step)), cv2.FONT_HERSHEY_DUPLEX, 4.1, 255, 13, cv2.LINE_AA)
    z[text > 127] += 1.5                             # raised letters
    return x, y, cv2.GaussianBlur(z, (3, 3), 0), albedo


def part_scene(rig, part, tilt=12.0, turn=0.0, table=False, place=None):
    """Place the part on the aiming point, turned by turn degrees on its table, and return a ray-tracing scene in
    camera coordinates. table: add the table as a plane of its own at height 0 (for a part from raised_part, which
    has no table around it). place: a function from table coordinates (mm, Z up) to camera coordinates, to put the
    table somewhere else than tilted at the aiming point of rig."""
    x, y, z, _ = part
    h, w = x.shape
    b = np.radians(turn)
    x, y = x * np.cos(b) - y * np.sin(b), x * np.sin(b) + y * np.cos(b)
    i = np.arange(h * w, dtype=np.uint32).reshape(h, w)
    q = np.stack([i[:-1, :-1], i[:-1, 1:], i[1:, 1:], i[1:, :-1]], -1).reshape(-1, 4)
    tri = np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]])
    x, y, z = x.ravel(), y.ravel(), z.ravel()
    if table:                                        # after the triangles of the part: see part_hits
        x, y, z = (np.concatenate([a, b]) for a, b in ((x, [-300, 300, 300, -300]), (y, [-300, -300, 300, 300]),
                                                       (z, [0.0] * 4)))
        tri = np.concatenate([tri, h * w + np.array([[0, 1, 2], [0, 2, 3]], np.uint32)])
    if place is None:
        a = np.radians(tilt)
        local = np.stack([x, y * np.cos(a) - z * np.sin(a), rig.distance - z * np.cos(a) - y * np.sin(a)], -1)
        seen = rig.to_camera(local)
    else:
        seen = place(np.stack([x, y, z], -1))
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.core.Tensor(seen.astype(np.float32)), o3d.core.Tensor(tri))
    return scene


def raised_part(part, turn=0.0, lift=0.0, toward=0.0, rim=3.0):
    """The test part turned by turn degrees on the table and raised by lift degrees on the side that faces toward
    (degrees, 0: +x, 90: +y), resting on its lower edge, as on a wedge. Only the plate with its walls and a rim of
    the table around it is kept, as the table is a plane of its own then (part_scene with table=True)."""
    x, y, z, albedo = part
    rows = np.flatnonzero(np.abs(y[:, 0]) < 46 + rim)
    cols = np.flatnonzero(np.abs(x[0]) < 75 + rim)
    x, y, z, albedo = (a[rows[0]:rows[-1] + 1, cols[0]:cols[-1] + 1] for a in (x, y, z, albedo))
    b = np.radians(turn)
    x, y = x * np.cos(b) - y * np.sin(b), x * np.sin(b) + y * np.cos(b)
    u, a = np.array([np.cos(np.radians(toward)), np.sin(np.radians(toward))]), np.radians(lift)
    along = x * u[0] + y * u[1]
    moved = along * np.cos(a) - z * np.sin(a)
    z = along * np.sin(a) + z * np.cos(a)
    return x + (moved - along) * u[0], y + (moved - along) * u[1], z - z.min(), albedo


def lit(rig, points, normals, albedo, visible):
    """What the light of rig does for the rays of one sample of every camera pixel: the projector position that
    lights the point each ray hits, its brightness there, and the point's reflectance."""
    w, h = rig.size
    q = points @ rig.R.T.astype(np.float32) + rig.T.astype(np.float32)     # projector coordinates
    away = np.sqrt(np.sum(q * q, 1))
    facing = np.abs(np.sum((normals @ rig.R.T) * q, 1)) / np.maximum(away, 1)
    px, py = rig.project(q)
    visible = (visible & (px > -0.5) & (px < WIDTH - 0.5) & (py > -0.5) & (py < HEIGHT - 0.5))
    light = visible * albedo * facing * (rig.distance / np.maximum(away, 1)) ** 2
    return [a.astype(np.float32).reshape(h, w) for a in (px, py, light, albedo)]


def trace(rig, hit, samples):
    """For several rays inside every camera pixel: projector position lit by it, and its brightness."""
    return [lit(rig, *hit(d)) for d in rig.rays(samples)]


def trace_lights(rigs, hit, samples, scene=None):
    """trace for one camera and several lights, one Rig each (see Rig.placed): one result per light. Every ray is
    cast only once. hit: from part_hits(..., shadows=False) or board_hits. scene: to find where each light casts
    shadows, None for none."""
    out = [[] for _ in rigs]
    for d in rigs[0].rays(samples):
        points, normals, albedo, ok = hit(d)
        for rig, traced in zip(rigs, out):
            centre = rig.to_camera(np.zeros((1, 3)))[0].astype(np.float32)
            visible = ok & ~shadowed(scene, points, centre) if scene is not None else ok
            traced.append(lit(rig, points, normals, albedo, visible))
    return out


def shadowed(scene, points, light):
    """True for the points that the light, at this place in camera coordinates, does not reach."""
    to_light = light - points
    return scene.test_occlusions(o3d.core.Tensor(np.hstack([points + 1e-4 * to_light, to_light]).astype(np.float32)),
                                 tnear=0, tfar=0.999).numpy()


def part_hits(rig, scene, part, shadows=True):
    """shadows: also find where the light of rig casts shadows (else see trace_lights)."""
    x, y, _, albedo = part
    w = x.shape[1]
    light = rig.to_camera(np.zeros((1, 3)))[0].astype(np.float32)     # projector lens, camera coordinates
    n_quads = (x.shape[0] - 1) * (w - 1)

    def hit(d):
        rays = np.hstack([np.zeros_like(d), d]).astype(np.float32)
        r = scene.cast_rays(o3d.core.Tensor(rays))
        t = r["t_hit"].numpy()
        ok = np.isfinite(t)
        points = d * np.where(ok, t, 0)[:, None]
        ids = r["primitive_ids"].numpy().astype(np.int64)
        quad = ids % n_quads
        a = albedo.ravel()[np.where(ok, quad // (w - 1) * w + quad % (w - 1), 0)]
        a = np.where(ids >= 2 * n_quads, 0.30, a)    # the table of part_scene(..., table=True)
        visible = ok & ~shadowed(scene, points, light) if shadows else ok
        return points, r["primitive_normals"].numpy(), a * ok, visible
    return hit


def board_hits(origin, rot, cols, rows, square, light=0.85, dark=0.25, margin=8.0):
    origin, rot = origin.astype(np.float32), rot.astype(np.float32)
    normal = rot[:, 2]

    def hit(d):
        points = d * (origin @ normal / (d @ normal))[:, None]
        s = (points - origin) @ rot
        i, j = np.floor(s[:, 0] / square).astype(int) + 1, np.floor(s[:, 1] / square).astype(int) + 1
        squares = (i >= 0) & (i <= cols) & (j >= 0) & (j <= rows)
        on = ((s[:, 0] > -square - margin) & (s[:, 0] < cols * square + margin)
              & (s[:, 1] > -square - margin) & (s[:, 1] < rows * square + margin))
        a = np.where(squares & ((i + j) % 2 == 0), dark, light) * on
        return points, np.broadcast_to(normal, d.shape), a, on
    return hit


def photograph(traced, cards, rng, exposure=1.15, ambient=0.02, full_well=10000, read_noise=3.0, blur=0.6, gamma=1.0):
    """One 8-bit camera image per card, with lens blur, shot noise, read noise and room light.
    A card is (axis, values), or ("picture", a whole 1280 x 720 picture)."""
    room = room_light(traced, ambient)
    return [expose(shine(traced, card, blur, gamma) + room, rng, exposure, full_well, read_noise) for card in cards]


def shine(traced, card, blur=0.6, gamma=1.0):
    """The light that reaches every camera pixel from a light that shows this card (1 is full brightness)."""
    axis, values = card
    if axis == "picture":
        fine = cv2.GaussianBlur((values / 255.0).astype(np.float32) ** gamma, (0, 0), blur)
    else:
        fine = np.repeat((np.frombuffer(values, np.uint8) / 255.0) ** gamma, 8)
        fine = cv2.GaussianBlur(fine[None], (0, 0), blur * 8, borderType=cv2.BORDER_REPLICATE).astype(np.float32)
    zero = np.zeros_like(traced[0][0])
    total = zero.copy()
    for px, py, light, _ in traced:
        where = (px, py) if axis == "picture" else ((px if axis == "vertical" else py) * 8 + 3.5, zero)
        total += light * cv2.remap(fine, *where, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return total / len(traced)


def room_light(traced, ambient=0.02):
    """The light of the room on every camera pixel."""
    return ambient * sum(albedo for *_, albedo in traced) / len(traced)


def expose(light, rng, exposure=1.15, full_well=10000, read_noise=3.0):
    """An 8-bit picture of this light, with shot noise and read noise."""
    electrons = np.clip(light * exposure, 0, 1) * full_well
    electrons += rng.standard_normal(light.shape, np.float32) * np.sqrt(electrons + read_noise ** 2)
    return np.clip(np.round(electrons / full_well * 255), 0, 255).astype(np.uint8)


def save(folder, images):
    os.makedirs(folder, exist_ok=True)
    for k, image in enumerate(images):
        cv2.imwrite(os.path.join(folder, f"{k:02d}.png"), image)


def board_poses(distance, count, cols, rows, square, rng):
    """Board positions (first corner, axes) in projector coordinates: tilted up to 24 degrees, all around."""
    for k in range(count):
        tilt = np.radians([24 * np.sin(2.4 * k), 24 * np.cos(2.4 * k), rng.uniform(-8, 8)]) * (k > 0)
        rot = np.eye(3)
        for axis in range(3):
            rot = rot @ cv2.Rodrigues(tilt * (np.arange(3) == axis))[0]
        centre = np.array([rng.uniform(-22, 22), rng.uniform(-9, 9), distance + rng.uniform(-35, 30)])
        centre[2] += (count - 1 - 2 * k) / count * 10
        yield centre - rot @ np.array([(cols - 1) / 2 * square, (rows - 1) / 2 * square, 0]), rot


def two_cameras():
    return {"left": Rig(-160.0, lens=12.04, centre=(-6, 7)), "right": Rig(160.0)}


def main(folder, poses=14, cols=11, rows=8, square=12.0):
    rigs, rng, part = two_cameras(), np.random.default_rng(7), test_part()
    print("photographing the calibration board ...")
    for k, (origin, rot) in enumerate(board_poses(450.0, poses, cols, rows, square, rng)):
        for side, rig in rigs.items():
            hit = board_hits(rig.to_camera(origin[None])[0], rig.R.T @ rot, cols, rows, square)
            save(f"{folder}/calibration/pose{k + 1:02d}/{side}", photograph(trace(rig, hit, 3), calibration_cards(), rng))
    print("photographing the part ...")
    for side, rig in rigs.items():
        hit = part_hits(rig, part_scene(rig, part), part)
        save(f"{folder}/scan/{side}", photograph(trace(rig, hit, 3), scan_cards(), rng))

    print("calibrating from the images ...")
    cal = scan3d.calibrate(f"{folder}/calibration", cols, rows, square)
    print("  " + "\n  ".join(scan3d.describe(cal)))
    np.savez(f"{folder}/calibration.npz", **cal)
    points, grey, _ = scan3d.scan(f"{folder}/scan", cal)
    scan3d.save_ply(f"{folder}/part.ply", points, grey)
    offset, error = compare(points, part_scene(Rig(0.0), part))
    print(f"{len(points)} points. The whole cloud sits {offset:.2f} mm from its true place, which does not affect measuring.")
    print(f"Shape error: median {np.median(error) * 1000:.0f} um, 68% within {np.percentile(error, 68) * 1000:.0f} um, "
          f"95% within {np.percentile(error, 95) * 1000:.0f} um")


def compare(points, scene):
    """Distance of every point from the true surface after the best rigid alignment (projector coordinates)."""
    sample = points[::max(1, len(points) // 200000)]
    d = (sample / sample[:, 2:]).astype(np.float32)
    t = scene.cast_rays(o3d.core.Tensor(np.hstack([np.zeros_like(d), d])))["t_hit"].numpy()
    ok = np.isfinite(t) & (np.abs(t - sample[:, 2]) < 2)
    a, b = sample[ok].astype(np.float64), (d * t[:, None])[ok].astype(np.float64)   # float32 sums lose 0.4 mm
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    rot = (u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt).T
    moved = (points - ca) @ rot.T + cb
    return np.linalg.norm(ca - cb), scene.compute_distance(o3d.core.Tensor(moved.astype(np.float32))).numpy()


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "demo")
