"""Join several scans of one object, taken in different positions, into one surface.

The first scan stays where it is. Every other scan is turned and moved until its surface lies on the surfaces of
the scans fitted before it: first roughly, by comparing the shape around many points (FPFH features with RANSAC),
then exactly, by pulling the surfaces together (ICP). All points then become one closed surface (Poisson), which
is cut back to where points were measured, so that nothing is made up where no scan looked.
"""
import numpy as np
import cv2
import open3d as o3d

import scan3d

reg = o3d.pipelines.registration
NEAR = 0.5             # mm: points of two scans closer than this lie on the same surface
MIN_OVERLAP = 0.1      # a scan fits if at least this share of its points lies on the scans fitted before ...
MAX_GAP = 0.15         # ... and those points lie at most this far from them (mm, root mean square)


class Piece:
    """The object in one scan: its points, their directions (outwards) and their brightness, in mm."""

    def __init__(self, name, points, normals, shade):
        self.name, self.points, self.normals, self.shade = name, points, normals, shade
        self.pose, self.overlap, self.gap = None, 0.0, 0.0      # pose: 4 x 4, from this scan to the first one

    def cloud(self, pose=None, shade=False):
        pose = self.pose if pose is None else pose
        return cloud(self.points @ pose[:3, :3].T + pose[:3, 3], self.normals @ pose[:3, :3].T,
                     self.shade if shade else None)


def table_surface(corners, cell=5.0):
    """The table under every point, and how much its points scatter (mm). The measured table is not quite flat:
    on the real rig its corners are up to about 1.5 mm off. So a gently curved surface (2nd order) is laid through
    the lowest points of every 5 mm square, leaving out the squares where the object stands."""
    x, y, z = corners[:, 0], corners[:, 1], corners[:, 2]
    i, j = np.floor(x / cell).astype(np.int64), np.floor(y / cell).astype(np.int64)
    key = (i - i.min()) * (j.max() - j.min() + 1) + (j - j.min())
    order = np.lexsort((z, key))
    cells, start, count = np.unique(key[order], return_index=True, return_counts=True)
    low = order[start + (0.2 * count).astype(int)]     # the lowest 20 % of each square: table, if it is one
    use = count >= 20
    cx, cy, cz = x[low][use], y[low][use], z[low][use]
    terms = lambda a, b: np.stack([np.ones_like(a), a, b, a * a, a * b, b * b], axis=1)
    near = np.abs(cz) < 3.0                            # the scan already puts the table at height 0
    if near.sum() < 30:
        return np.zeros(len(corners)), 0.3
    for _ in range(4):                                 # fit, leave out what is far off (the object), fit again
        coef = np.linalg.lstsq(terms(cx[near], cy[near]), cz[near], rcond=None)[0]
        off = cz - terms(cx, cy) @ coef
        spread = 1.4826 * np.median(np.abs(off[near]))
        near = np.abs(off) < max(0.3, 3 * spread)
    height = terms(x, y) @ coef
    flat = np.isin(key, cells[use][near])              # points in the squares that are table
    scatter = 1.4826 * np.median(np.abs((z - height)[flat])) if flat.sum() > 100 else 0.3
    return height, float(scatter)


def piece(name, corners, shade, faces, table, combined=False, floor=1.0):
    """The object in one scan, without the table and without stray points. floor: the least height above the
    table in mm, raised where the table points scatter more."""
    normals = scan3d.corner_normals(corners, faces)
    keep = np.zeros(len(corners), bool)
    keep[faces] = True                                 # corners of no triangle are mostly stray
    if table and not combined:
        height, scatter = table_surface(corners)
        keep &= corners[:, 2] - height > min(3.0, max(floor, 4 * scatter))
    index = np.flatnonzero(keep)
    if not combined and len(index) >= 100:             # only the large things: no specks and stray points
        place, solid = scan3d.solid_cells(corners[index])
        closed = cv2.morphologyEx(solid, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        _, labels, stats, _ = cv2.connectedComponentsWithStats(closed)
        area = stats[:, cv2.CC_STAT_AREA].copy()
        area[0] = 0
        large = area >= 0.1 * area.max()
        index = index[large[labels[place[:, 0], place[:, 1]]] & (solid[place[:, 0], place[:, 1]] > 0)]
    if len(index) < 500:
        raise SystemExit(f"the scan {name} has no object on the table")
    return Piece(name, corners[index].astype(np.float64), normals[index].astype(np.float64), shade[index])


def cloud(points, normals, shade=None):
    c = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    c.normals = o3d.utility.Vector3dVector(normals)
    if shade is not None:
        c.colors = o3d.utility.Vector3dVector(np.repeat(shade[:, None] / 255.0, 3, axis=1))
    return c


def thin(c, size):
    """One point (the average) per cube of this size."""
    t = c.voxel_down_sample(size)
    t.normalize_normals()
    return t


def pull(source, target, pose, size, rounds=40):
    """ICP: move the source onto the target, starting at pose. Points farther apart than 2 * size do not pull."""
    return reg.registration_icp(source, target, 2 * size, pose,
                                reg.TransformationEstimationPointToPlane(reg.TukeyLoss(k=size)),
                                reg.ICPConvergenceCriteria(max_iteration=rounds))


def rough_fits(source, target, voxel, tries=8, keep=5):
    """First guesses of the pose, from the shape around many points: the best few that differ from each other."""
    s, t = thin(source, voxel), thin(target, voxel)
    around = o3d.geometry.KDTreeSearchParamHybrid(radius=5 * voxel, max_nn=100)
    fs, ft = reg.compute_fpfh_feature(s, around), reg.compute_fpfh_feature(t, around)
    checks = [reg.CorrespondenceCheckerBasedOnEdgeLength(0.9), reg.CorrespondenceCheckerBasedOnDistance(1.5 * voxel)]
    guesses = []
    for k in range(tries):
        o3d.utility.random.seed(k + 1)                 # the same result every time
        guesses.append(reg.registration_ransac_based_on_feature_matching(
            s, t, fs, ft, True, 1.5 * voxel, reg.TransformationEstimationPointToPoint(False), 3, checks,
            reg.RANSACConvergenceCriteria(200000, 0.999)).transformation)
    guesses.append(reg.registration_fgr_based_on_feature_matching(
        s, t, fs, ft, reg.FastGlobalRegistrationOption(maximum_correspondence_distance=1.5 * voxel)).transformation)
    tried = sorted((pull(s, t, guess, voxel) for guess in guesses), key=lambda r: -r.fitness)
    centre, chosen = np.asarray(s.points).mean(0), []
    for r in tried:                                    # a symmetric object can fit in several ways: keep them apart
        if all(apart(r.transformation, c, centre, voxel) for c in chosen):
            chosen.append(r.transformation)
    chosen = chosen[:keep]
    _, axes = np.linalg.eigh(np.cov((np.asarray(s.points) - centre).T))
    for best in chosen[:2]:                            # and the best two turned over, about each main direction
        for axis in axes.T:
            flip = np.eye(4)
            flip[:3, :3] = 2 * np.outer(axis, axis) - np.eye(3)
            flip[:3, 3] = centre - flip[:3, :3] @ centre
            chosen.append(pull(s, t, best @ flip, voxel).transformation)
    return chosen


def apart(a, b, centre, voxel):
    """Whether two poses differ by more than 2 degrees or by more than voxel at the centre."""
    d = a @ np.linalg.inv(b)
    angle = np.degrees(np.arccos(np.clip((np.trace(d[:3, :3]) - 1) / 2, -1, 1)))
    return angle > 2 or np.linalg.norm(d[:3, :3] @ centre + d[:3, 3] - centre) > voxel


def best_fit(source, target, voxel, finest):
    """Every first guess pulled tight. The best has the most points on the target for its gap (overlap / gap²):
    a symmetric object may also fit turned over, with more overlap but a much larger gap."""
    fits = [fine_fit(source, target, guess, voxel, finest) for guess in rough_fits(source, target, voxel)]
    good = [f for f in fits if f[1] >= MIN_OVERLAP and f[2] > 0]
    return max(good, key=lambda f: f[1] / f[2] ** 2) if good else max(fits, key=lambda f: f[1])


def fine_fit(source, target, pose, start, finest):
    """Pull the surfaces together, in ever finer steps from start down to finest (mm)."""
    size = start
    while True:
        s, t = thin(source, size), thin(target, size)
        pose = pull(s, t, pose, size).transformation
        if size <= finest * 1.01:
            return pose, *agreement(s, t, pose)
        size = max(size / 2, finest)


def agreement(source, target, pose):
    """The share of the source points that lie on the target, and how far they are from its surface (RMS, mm)."""
    p = np.asarray(source.points) @ pose[:3, :3].T + pose[:3, 3]
    search = o3d.core.nns.NearestNeighborSearch(o3d.core.Tensor(np.asarray(target.points)))
    search.knn_index()
    index, distance2 = (a.numpy() for a in search.knn_search(o3d.core.Tensor(p), 1))
    index, near = index[:, 0], distance2[:, 0] < NEAR ** 2
    across = np.sum((p - np.asarray(target.points)[index]) * np.asarray(target.normals)[index], 1)[near]
    return float(np.mean(near)), float(np.sqrt(np.mean(across ** 2))) if len(across) else np.inf


def combine(pieces, step=lambda text, part: None):
    """Fit every piece onto the first one. Returns the corners, brightness and triangles of the joined surface, and
    all measured points with their brightness. The pieces get their pose (None if one does not fit), overlap and gap."""
    size = max(float(np.linalg.norm(np.ptp(p.points, 0))) for p in pieces)
    voxel, finest = float(np.clip(size / 70, 0.5, 3.0)), float(np.clip(size / 400, 0.15, 0.5))
    first = pieces[0]
    first.pose, first.overlap = np.eye(4), 1.0
    model = thin(first.cloud(), finest / 2)
    waiting, done, count = list(pieces[1:]), 0, len(pieces) - 1
    for _ in range(2):                                 # a scan that fits nothing yet may fit once others are in
        left = []
        for p in waiting:
            step(f"Fitting scan {done + len(left) + 1} of {count} onto the others", 0.05 + 0.6 * done / count)
            pose, p.overlap, p.gap = best_fit(cloud(p.points, p.normals), model, voxel, finest)
            if p.overlap >= MIN_OVERLAP and p.gap <= MAX_GAP:
                p.pose, done = pose, done + 1
                model = thin(model + p.cloud(), finest / 2)
            else:
                left.append(p)
        if not left or len(left) == len(waiting):
            break
        waiting = left
    fitted = [p for p in pieces if p.pose is not None]
    if len(fitted) < 2:
        raise SystemExit("the scans do not fit together. They need to overlap: turn or tilt the object less "
                         "between two scans, so that each scan shows a good part of what the one before showed")
    if len(fitted) > 2:                                # now each one once more, onto all the others
        step("Fitting all scans onto each other", 0.7)
        for p in fitted[1:]:
            others = thin(sum((q.cloud() for q in fitted if q is not p), o3d.geometry.PointCloud()), finest / 2)
            p.pose, p.overlap, p.gap = fine_fit(cloud(p.points, p.normals), others, p.pose, 2 * finest, finest)
    step("Building one surface from all scans", 0.8)
    return surface(fitted, float(np.clip(size / 600, 0.15, 0.4)))


def surface(fitted, spacing):
    """One closed surface through the points of all fitted pieces (Poisson), cut back to where points are."""
    everything = sum((p.cloud(shade=True) for p in fitted), o3d.geometry.PointCloud())
    points = thin(everything, spacing)
    size = float(np.linalg.norm(np.ptp(np.asarray(points.points), 0)))
    depth = int(np.clip(np.ceil(np.log2(1.1 * size / (2 * spacing))), 7, 10))
    mesh, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(points, depth=depth)
    far = np.asarray(o3d.geometry.PointCloud(mesh.vertices).compute_point_cloud_distance(points))
    mesh.remove_vertices_by_mask(far > max(2 * spacing, 0.4))
    group, count, _ = (np.asarray(a) for a in mesh.cluster_connected_triangles())
    if len(count):                                     # leaves out small loose bits
        mesh.remove_triangles_by_mask(count[group] < max(100, 0.02 * count.max()))
    mesh.remove_unreferenced_vertices()
    corners, faces = np.asarray(mesh.vertices, np.float32), np.asarray(mesh.triangles, np.uint32)
    if len(faces) == 0:
        raise SystemExit("no surface could be built from the scans")
    shade = np.clip(np.round(np.asarray(mesh.vertex_colors)[:, 0] * 255), 0, 255).astype(np.uint8)
    grey = np.clip(np.round(np.asarray(everything.colors)[:, 0] * 255), 0, 255).astype(np.uint8)
    return corners, shade, faces, np.asarray(everything.points, np.float32), grey     # all measured points
