"""Join several scans of one object, taken in different positions, into one surface.

The first scan stays where it is. Every other scan is turned and moved until its surface lies on the surfaces of
the scans fitted before it: first roughly, by comparing the shape around many points (FPFH features with RANSAC),
then exactly, by pulling the surfaces together (ICP). All points then become one closed surface (Poisson), which
is cut back to where points were measured, so that nothing is made up where no scan looked.

A part that looks almost the same turned around can also fit the wrong way. Every scan shows where space is empty:
the light reached each measured point, so nothing lies between the light and that point. A wrong fit puts surface
of one scan into space that another scan saw empty, and is left out for that.
"""
from types import SimpleNamespace

import numpy as np
import cv2
import open3d as o3d

import scan3d

reg = o3d.pipelines.registration
NEAR = 0.5             # mm: points of two scans closer than this lie on the same surface
MIN_OVERLAP = 0.1      # a scan fits if at least this share of its points lies on the scans fitted before ...
MAX_GAP = 0.15         # ... and those points lie at most this far from them (mm, root mean square)
IN_FRONT = 1.0         # mm: a point this far in front of what a scan measured lies in space that scan saw empty
BESIDE = 0.5           # mm: and this far beside its edges. A side face seen steeply in one scan may come out a
                       # little outside the outline another scan saw from above; that is not empty space.
MAX_EMPTY = 0.2        # a fit is wrong if more than this share of a scan's points lies in space another saw empty


class Piece:
    """The object in one scan: its points, their directions (outwards) and their brightness, in mm."""

    def __init__(self, name, points, normals, shade, seen=None):
        self.name, self.points, self.normals, self.shade, self.seen = name, points, normals, shade, seen
        self.pose, self.overlap, self.gap, self.empty = None, 0.0, 0.0, 0.0   # pose: 4 x 4, from this scan to the first
        self.sample, self.sample_size = points, None   # fewer points, for the empty-space test
        self.plan = None                               # how the object was to be placed: see plan()
        self.new = None                                # the share of its surface that no scan fitted before showed

    def cloud(self, pose=None, shade=False):
        pose = self.pose if pose is None else pose
        return cloud(self.points @ pose[:3, :3].T + pose[:3, 3], self.normals @ pose[:3, :3].T,
                     self.shade if shade else None)


def table_surface(corners, cell=5.0):
    """The table under every point, and how much its points scatter (mm). The measured table is not quite flat:
    on the real rig its corners are up to about 1.5 mm off. So a gently curved surface (2nd order) is laid through
    the lowest points of every 5 mm square that is table.
    The table squares start with those at height 0, where the scan put the table, and grow square by square to the
    neighbours that lie on the curved surface. So a table corner that rises slowly is reached, but the top of a
    flat object is not, even when it is as low as a circuit board (1.6 mm): its edge is a step."""
    x, y, z = corners[:, 0], corners[:, 1], corners[:, 2]
    i, j = np.floor(x / cell).astype(np.int64), np.floor(y / cell).astype(np.int64)
    i, j = i - i.min(), j - j.min()
    rows, columns = int(i.max()) + 1, int(j.max()) + 1
    key = i * columns + j
    order = np.lexsort((z, key))
    cells, start, count = np.unique(key[order], return_index=True, return_counts=True)
    low = order[start + (0.2 * count).astype(int)]     # the lowest 20 % of each square: table, if it is one
    use = count >= 20
    cells, low = cells[use], low[use]
    ci, cj = cells // columns, cells % columns
    cx, cy, cz = x[low], y[low], z[low]
    terms = lambda a, b: np.stack([np.ones_like(a), a, b, a * a, a * b, b * b], axis=1)
    table = np.abs(cz) < 0.5                           # the scan already puts the table at height 0
    if table.sum() < 30:
        return np.zeros(len(corners)), 0.3
    for _ in range(60):                                # fit, then take the neighbours that lie on it, fit again
        coef = np.linalg.lstsq(terms(cx[table], cy[table]), cz[table], rcond=None)[0]
        off = cz - terms(cx, cy) @ coef
        spread = 1.4826 * np.median(np.abs(off[table]))
        mask = np.zeros((rows, columns), np.uint8)
        mask[ci[table], cj[table]] = 1
        beside = cv2.dilate(mask, np.ones((3, 3), np.uint8))[ci, cj] > 0
        grown = beside & (np.abs(off) < max(0.3, 3 * spread))
        if grown.sum() < 30 or np.array_equal(grown, table):
            break
        table = grown
    height = terms(x, y) @ coef
    flat = np.isin(key, cells[table])                  # points in the squares that are table
    scatter = 1.4826 * np.median(np.abs((z - height)[flat])) if flat.sum() > 100 else 0.3
    return height, float(scatter)


class Seen:
    """The space one scan saw empty: between the light and every measured point. The light sits straight above the
    origin of the table, at the given height. The space is kept as a picture seen from the light: for every pixel
    the distance down to the nearest measured point, 0 where nothing was measured."""

    def __init__(self, corners, height, step=0.25):
        self.height, self.scale = height, height / step    # one pixel is step mm wide at the table
        u, v, down = self.project(corners.astype(np.float64))
        self.start = np.floor([u.min(), v.min()]) - 2
        u, v = (u - self.start[0]).astype(int), (v - self.start[1]).astype(int)
        width, rows = u.max() + 3, v.max() + 3
        near = np.full(width * rows, np.inf)
        np.minimum.at(near, v * width + u, down)
        near[np.isinf(near)] = 0
        # the nearest within BESIDE, so that the edges of the object claim no empty space
        edge = 2 * int(round(BESIDE / step)) + 1
        self.near = cv2.erode(near.reshape(rows, width).astype(np.float32), np.ones((edge, edge), np.uint8))

    def project(self, points):
        down = self.height - points[:, 2]
        return points[:, 0] / down * self.scale, points[:, 1] / down * self.scale, down

    def empty(self, points):
        """True for the points that lie in this empty space."""
        u, v, down = self.project(points)
        u, v = np.floor(u - self.start[0]).astype(int), np.floor(v - self.start[1]).astype(int)
        rows, width = self.near.shape
        inside = (u >= 0) & (u < width) & (v >= 0) & (v < rows) & (down > 0)
        result = np.zeros(len(points), bool)
        result[inside] = down[inside] < self.near[v[inside], u[inside]] - IN_FRONT
        return result


def light_height(corners, depth):
    """The height of the light above the table (mm), or None if it cannot be found. depth: the scan's depth
    picture, the distance along the light's axis for every light pixel. It holds the same pixels as the corners, in
    the same order, and depth = axis · (corner - light), with the light at (0, 0, height)."""
    z = depth[np.isfinite(depth)].astype(np.float64)
    if len(z) != len(corners) or len(z) < 1000:
        return None
    pick = np.random.default_rng(0).integers(0, len(z), 20000)
    terms = np.c_[corners[pick].astype(np.float64), -np.ones(len(pick))]
    solution = np.linalg.lstsq(terms, z[pick], rcond=None)[0]
    axis, height = solution[:3], solution[3] / solution[2]
    if abs(np.linalg.norm(axis) - 1) > 0.01 or np.abs(terms @ solution - z[pick]).max() > 0.05 or not 20 < height < 5000:
        return None
    return float(height)


def piece(name, corners, shade, faces, table, combined=False, floor=1.0, depth=None):
    """The object in one scan, without the table and without stray points. floor: the least height above the
    table in mm, raised where the table points scatter more. depth: the scan's depth picture, to know which space
    the scan saw empty (none for a combined scan)."""
    height = light_height(corners, depth) if depth is not None and not combined else None
    seen = Seen(corners, height) if height else None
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
    return Piece(name, corners[index].astype(np.float64), normals[index].astype(np.float64), shade[index], seen)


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


def turning(axis, degrees):
    """The rotation (3 x 3) by this many degrees about this axis, counter-clockwise when the axis points at you."""
    axis, a = np.asarray(axis, float) / np.linalg.norm(axis), np.radians(degrees)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


def plan(kind, degrees, base=0.0, tilt=30.0):
    """How the object was to be placed for a guided scan, compared with the first scan, as seen in the table frame
    (Z up). kind: "flat" (turned by degrees to the left, seen from above), "tilt" (one side raised by tilt degrees,
    from the position of a first scan that was not turned) or "flip" (upside down). base: the turn of the first scan
    (degrees), if its step was skipped. Returns the first guesses to try (turnings of the object) and the turn about
    the vertical to prefer (degrees to the left, None for upside down). People turn by eye and do not know the
    directions of the table frame, so the guesses cover every quarter turn, and for a tilt every eighth of the
    directions in which a side can be raised. A tilted scan is not turned against step 1 ("turn it back as in step
    1"): that tells which way round a part goes that looks the same after a half turn."""
    up = np.array([0.0, 0.0, 1.0])
    if kind == "flat":
        moves, turn = [turning(up, 90 * k) for k in range(4)], degrees - base
    elif kind == "tilt":                               # the side facing (cos a, sin a, 0) goes up
        moves = [turning(np.cross([np.cos(a), np.sin(a), 0.0], up), tilt) @ turning(up, -base)
                 for a in np.radians(np.arange(0, 360, 45))]
        turn = -base
    else:
        moves, turn = [turning(up, 90 * k) @ turning([1.0, 0.0, 0.0], 180) for k in range(4)], None
    return SimpleNamespace(moves=moves, turn=turn)


def planned_guesses(source, target, moves):
    """A pose for every planned turning: the scan turned back by it, its box centred on the box of the target."""
    def middle(c):
        points = np.asarray(c.points)
        return (np.percentile(points, 1, axis=0) + np.percentile(points, 99, axis=0)) / 2
    guesses = []
    for move in moves:
        pose = np.eye(4)
        pose[:3, :3] = move.T                          # the pose turns this scan back onto the first one
        moved = np.asarray(source.points) @ move
        pose[:3, 3] = middle(target) - (np.percentile(moved, 1, axis=0) + np.percentile(moved, 99, axis=0)) / 2
        guesses.append(pose)
    return guesses


def motion(pose):
    """How the object was moved between the first scan and the scan with this pose: turned (degrees to the left,
    seen from above) and tilted (degrees)."""
    move = pose[:3, :3].T
    tilt = float(np.degrees(np.arccos(np.clip(move[2, 2], -1, 1))))
    return float(np.degrees(np.arctan2(move[1, 0], move[0, 0]))) % 360, tilt


def best_fit(p, target, fitted, voxel, finest):
    """Every first guess pulled tight: pose, overlap, gap and empty (see in_empty_space). Of the good ones, those
    with the least surface in empty space; of these the one with the most points on the target for its gap
    (overlap / gap²): a symmetric object may also fit turned over, with more overlap but a much larger gap.
    A guided scan (p.plan) also starts from the planned positions, from farther away, and of the fits that pass every
    test (with about as little in empty space and at most about twice the gap), the one nearest to the planned turn
    about the vertical wins."""
    source = cloud(p.points, p.normals)
    guesses = [(guess, voxel) for guess in rough_fits(source, target, voxel)]
    if p.plan is not None:
        guesses += [(guess, 4 * voxel) for guess in planned_guesses(source, target, p.plan.moves)]
    fits = []
    for guess, start in guesses:
        pose, overlap, gap = fine_fit(source, target, guess, start, finest)
        fits.append((pose, overlap, gap, in_empty_space(p, pose, fitted)))
    good = [f for f in fits if f[1] >= MIN_OVERLAP and 0 < f[2] <= MAX_GAP and f[3] <= MAX_EMPTY]
    if not good:
        return max(fits, key=lambda f: f[1])
    least = min(f[3] for f in good)
    score = lambda f: f[1] / f[2] ** 2
    best = max((f for f in good if f[3] <= least + 0.01), key=score)
    if p.plan is not None and p.plan.turn is not None:
        # The score favours fits that lie on what was seen before. But a part that looks the same after a half turn
        # also fits half turned, onto the walls seen before, with more overlap and nothing new. A guided scan says
        # how the part was turned, so of the fits that pass every test, the one nearest to that turn wins.
        off = lambda f: abs((motion(f[0])[0] - p.plan.turn + 180) % 360 - 180)
        near = [f for f in good if f[3] <= least + 0.03 and f[2] <= 2 * best[2] + 0.02]
        closest = min(off(f) for f in near)
        best = max((f for f in near if off(f) <= closest + 10), key=score)
    return best


def why_not(p):
    """Why a piece did not fit, in words, from the numbers of its best try."""
    if p.overlap < MIN_OVERLAP:
        return f"only {p.overlap:.0%} of it lies on the scans before, at least {MIN_OVERLAP:.0%} is needed"
    if p.empty > MAX_EMPTY:
        return (f"where it fits best, {p.empty:.0%} of it lies in space that the scans before saw empty. It may be "
                "another part, or turned very differently")
    return f"it lies {p.gap:.2f} mm away from the scans before, at most {MAX_GAP} mm is right"


def in_empty_space(p, pose, fitted):
    """With p at pose: the share of its points in space that a fitted scan saw empty, or the share of the fitted
    scans' points in space that p saw empty, whichever is more. Near 0 if p is in the right place."""
    mine, theirs, count = np.zeros(len(p.sample), bool), 0, 0
    for q in fitted:
        if q.seen is not None:
            move = np.linalg.inv(q.pose) @ pose        # from p to where q was scanned
            mine |= q.seen.empty(p.sample @ move[:3, :3].T + move[:3, 3])
        if p.seen is not None:
            move = np.linalg.inv(pose) @ q.pose
            theirs += int(np.sum(p.seen.empty(q.sample @ move[:3, :3].T + move[:3, 3])))
            count += len(q.sample)
    return max(float(np.mean(mine)) if len(mine) else 0.0, theirs / count if count else 0.0)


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


def facing_up(points, normals, pose):
    """The points, moved by pose, of the surfaces that then face up: what a top view shows."""
    turn = pose[:3, :3]
    return (points @ turn.T + pose[:3, 3])[(normals @ turn.T)[:, 2] > 0.7]


def top_edges(points, lo, shape, px, floor):
    """The edges of a top view of these points (mm): the outline, the rims of holes, and steps of more than 1 mm.
    lo, shape, px: where the top view starts (mm), its size (squares) and the size of a square (mm). floor: a height
    below all points."""
    i, j = ((points[:, 1] - lo[1]) / px).astype(int), ((points[:, 0] - lo[0]) / px).astype(int)
    order = np.argsort(points[:, 2])                   # the highest point of every square is written last
    high = np.zeros(shape, np.float32)
    high[i[order], j[order]] = points[order, 2] - floor
    square = np.ones((3, 3), np.uint8)
    high = cv2.morphologyEx(high, cv2.MORPH_CLOSE, square)
    have = (high > 0).astype(np.uint8)
    rim = have > cv2.erode(have, square)
    step = (have > 0) & (cv2.dilate(high, square) - cv2.erode(np.where(have > 0, high, np.float32(1e6)), square) > 1.0)
    i, j = np.nonzero(rim | step)
    return np.c_[lo[0] + (j + 0.5) * px, lo[1] + (i + 0.5) * px]


def lay_on_edges(source, target, px):
    """The turn about the vertical and the shift (4 x 4) that lay the edges of the top view of the source points
    onto those of the target points: ICP in the plane, from far to near. None if too few edges meet."""
    both = np.vstack([source, target])
    lo = both[:, :2].min(0) - 2
    shape = (int(np.ptp(both[:, 1]) / px) + 20, int(np.ptp(both[:, 0]) / px) + 20)
    floor = float(both[:, 2].min()) - 1
    mine, theirs = top_edges(source, lo, shape, px, floor), top_edges(target, lo, shape, px, floor)
    if len(mine) < 50 or len(theirs) < 50:
        return None
    search = o3d.core.nns.NearestNeighborSearch(o3d.core.Tensor(np.c_[theirs, np.zeros(len(theirs))]))
    search.knn_index()
    turn, shift = np.eye(2), np.zeros(2)
    for reach in (15, 10, 5, 3, 2):                    # squares
        for _ in range(15):
            moved = mine @ turn.T + shift
            index, distance2 = (a.numpy() for a in search.knn_search(o3d.core.Tensor(np.c_[moved, np.zeros(len(moved))]), 1))
            d = np.sqrt(distance2[:, 0])
            near = d < reach * px
            if near.sum() < 50:
                return None
            near &= d <= np.percentile(d[near], 80)    # the worst fifth: mostly edges that only one scan shows
            a, b = moved[near], theirs[index[near, 0]]
            ca, cb = a.mean(0), b.mean(0)
            u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
            r = vt.T @ np.diag([1.0, np.linalg.det(vt.T @ u.T)]) @ u.T
            turn, shift = r @ turn, r @ (shift - ca) + cb
    move = np.eye(4)
    move[:2, :2], move[:2, 3] = turn, shift
    return move


def lay_flat(p, pose, target, fitted, finest, now):
    """Pulling surfaces together cannot see a flat face slide along itself. A part that was only turned on the table
    shows mostly flat faces from above, so its scan can end up turned by a few degrees and shifted by a millimetre
    or two, with a small gap all the same. So for a scan tilted less than 10° against the first, the edges of the
    top views (outline, holes, steps) are laid onto each other as well: a turn about the vertical and a shift. Kept
    if the scan then agrees with the others at least as well. now: overlap, gap and empty at pose. Returns pose,
    overlap, gap and empty."""
    if motion(pose)[1] > 10:
        return (pose, *now)
    mine = facing_up(p.points, p.normals, pose)
    theirs = facing_up(np.asarray(target.points), np.asarray(target.normals), np.eye(4))
    move = lay_on_edges(mine, theirs, max(0.2, finest)) if len(mine) > 500 and len(theirs) > 500 else None
    if move is None:
        return (pose, *now)
    middle = mine.mean(0)
    turned = abs(np.degrees(np.arctan2(move[1, 0], move[0, 0])))
    if turned > 10 or np.linalg.norm(move[:3, :3] @ middle + move[:3, 3] - middle) > 5:
        return (pose, *now)
    pose2 = move @ pose
    overlap, gap = agreement(thin(cloud(p.points, p.normals), finest), thin(target, finest), pose2)
    empty = in_empty_space(p, pose2, fitted)
    if empty <= now[2] + 0.01 and gap <= now[1] * 1.1 + 0.005 and overlap >= now[0] - 0.03:
        return pose2, overlap, gap, empty
    return (pose, *now)


def combine(pieces, step=lambda text, part: None):
    """Fit every piece onto the first one. Returns the corners, brightness and triangles of the joined surface, and
    all measured points with their brightness. The pieces get their pose (None if one does not fit), overlap, gap
    and empty."""
    size = fit(pieces, step)
    step("Building one surface from all scans", 0.8)
    return surface([p for p in pieces if p.pose is not None], spacing(size))


def fit(pieces, step=lambda text, part: None):
    """Fit every piece onto the first one; a piece that has a pose already keeps it (guided scans fit one more scan
    at a time). Returns the size of the object (mm). Raises SystemExit if fewer than two pieces fit."""
    size = max(float(np.linalg.norm(np.ptp(p.points, 0))) for p in pieces)
    voxel, finest = float(np.clip(size / 70, 0.5, 3.0)), float(np.clip(size / 400, 0.15, 0.5))
    for p in pieces:
        if p.sample_size != finest:
            p.sample, p.sample_size = np.asarray(thin(cloud(p.points, p.normals), finest).points), finest
    first = pieces[0]
    if first.pose is None:                             # it may have one: guided scans, after step 1 was taken again
        first.pose, first.overlap = np.eye(4), 1.0
    first.new = 1.0 if first.new is None else first.new
    model = thin(sum((p.cloud() for p in pieces if p.pose is not None), o3d.geometry.PointCloud()), finest / 2)
    waiting = [p for p in pieces if p.pose is None]
    done, count = 0, max(len(waiting), 1)
    for _ in range(2):                                 # a scan that fits nothing yet may fit once others are in
        left = []
        for p in waiting:
            step(f"Fitting scan {done + len(left) + 1} of {count} onto the others", 0.05 + 0.6 * done / count)
            fitted = [q for q in pieces if q.pose is not None]
            pose, p.overlap, p.gap, p.empty = best_fit(p, model, fitted, voxel, finest)
            if p.overlap >= MIN_OVERLAP and p.gap <= MAX_GAP and p.empty <= MAX_EMPTY:
                pose, p.overlap, p.gap, p.empty = lay_flat(p, pose, model, fitted, finest, (p.overlap, p.gap, p.empty))
                p.pose, p.new, done = pose, 1.0 - p.overlap, done + 1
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
            rest = [q for q in fitted if q is not p]
            p.pose, p.overlap, p.gap, p.empty = lay_flat(p, p.pose, others, rest, finest,
                                                         (p.overlap, p.gap, in_empty_space(p, p.pose, rest)))
    return size


def spacing(size):
    """The distance between the corners of the joined surface (mm), for an object of this size."""
    return float(np.clip(size / 600, 0.15, 0.4))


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
