#!/usr/bin/env python3
"""Turn photographs of the projected fringes into 3D points, with one or two cameras.

    python scan3d.py calibrate calib_folder --board 11x8 --square 15
    python scan3d.py scan scan_folder --out part.ply --depth part.tiff --stl part.stl

calib_folder holds one sub-folder per board position, with the 21 images of the "calibration"
pattern set. scan_folder holds the 18 images of the "scan" set. With two cameras, the images are
in a "left" and a "right" folder inside these. Images are read in name order (00.png, 01.png, ...)
and must be in the order the cards were shown.

Distances are in the unit used for --square (millimetres here). In the result, 0, 0, 0 is the
projector lens, X points right, Y down and Z away from the projector.
"""
import argparse
import glob
import os

import cv2
import numpy as np

from patterns import CALIBRATION_COLUMNS, CALIBRATION_ROWS, HEIGHT, SCAN_COLUMNS, WIDTH

TWO_PI = 2 * np.pi
CAMERAS = ("left", "right")
ENOUGH_PIXELS = 8e6                                  # larger pictures are made smaller: the light has only 0.9 million


class WrongCards(SystemExit):
    """The pictures do not show the expected pattern set."""


class NoBoard(Exception):
    """This position cannot be used for the calibration. The text says why."""


# ---------- reading the stripes ----------
def views(folder):
    """Camera number and image folder: 0 is folder/left, 1 is folder/right. With one camera, the folder itself."""
    paths = [(k, os.path.join(folder, side)) for k, side in enumerate(CAMERAS)]
    return [(k, path) for k, path in paths if os.path.isdir(path)] or [(0, folder)]


def load_images(folder, count):
    names = sorted(n for ext in ("png", "bmp", "tif", "tiff")
                   for n in glob.glob(os.path.join(glob.escape(folder), "*." + ext)))
    if len(names) != count:
        raise SystemExit(f"{folder}: found {len(names)} images, need exactly {count}")
    images = []
    for name in names:
        image = cv2.imread(name, cv2.IMREAD_GRAYSCALE | cv2.IMREAD_ANYDEPTH)
        if image is None:
            raise SystemExit(f"{name}: this picture is damaged")
        while image.size > ENOUGH_PIXELS:            # each 2 x 2 pixels become one
            image = cv2.resize(image[:image.shape[0] // 2 * 2, :image.shape[1] // 2 * 2], None, fx=0.5, fy=0.5,
                               interpolation=cv2.INTER_AREA)
        images.append(image)
    brightest = max(int(i.max()) for i in images)
    full = 255 if images[0].dtype == np.uint8 else next(f for f in (1023, 4095, 65535) if f >= brightest)
    return [i.astype(np.float32) * (255.0 / full) for i in images]


def wrapped_phase(images):
    """Phase (0 to 2 pi) and fringe contrast of N images shifted by 1/N of a fringe each."""
    steps = len(images)
    shift = TWO_PI * np.arange(steps, dtype=np.float32) / steps
    stack = np.stack(images)
    s = np.tensordot(np.sin(shift), stack, 1)
    c = np.tensordot(np.cos(shift), stack, 1)
    return np.mod(np.arctan2(-s, c), TWO_PI), 2 * np.hypot(s, c) / steps


def projector_coordinate(images, fringe_sets, length):
    """Which projector column (or row) lit each camera pixel, and the contrast of the finest fringes.

    The single coarse fringe gives a rough position. Each finer set is then counted out
    using the coarser one (temporal phase unwrapping)."""
    position, start = None, 0                        # position is in fringes of the current set
    for fringes, steps in fringe_sets:
        phase, contrast = wrapped_phase(images[start:start + steps])
        fraction = phase / TWO_PI
        if position is None:
            position = fraction
        else:
            position = fraction + np.round(position * fringes / previous - fraction)
        start, previous = start + steps, fringes
    return np.mod(position * length / previous + 0.5, length) - 0.5, contrast


def readable(contrast, fringe_images, min_contrast):
    """Pixels where the fringes are strong enough and no image is saturated."""
    return (contrast >= min_contrast) & (np.max(fringe_images, axis=0) < 250)


# ---------- calibration ----------
# Tried in this order. NORMALIZE_IMAGE evens out the brightness of the whole picture first. With a lit board on a dark
# table that also raises the noise around the board, and a clear board can be missed. So it is only the second try.
BOARD_FLAGS = (cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY,
               cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE,
               cv2.CALIB_CB_EXHAUSTIVE)


def board_corners(white, cols, rows):
    grey = np.clip(white, 0, 255).astype(np.uint8)
    for flags in BOARD_FLAGS:
        ok, corners = cv2.findChessboardCornersSB(grey, (cols, rows), flags=flags)
        if ok:
            break
    else:
        return None
    half = int(np.clip(0.2 * corner_spacing(corners.reshape(-1, 2), cols), 3, 21))
    stop = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 60, 0.001)
    return cv2.cornerSubPix(grey, corners, (half, half), (-1, -1), stop).reshape(-1, 2)


def corner_spacing(corners, cols):
    """Median distance in pixels between neighbouring corners in a row."""
    grid = corners.reshape(-1, cols, 2)
    return np.median(np.linalg.norm(grid[:, 1:] - grid[:, :-1], axis=2))


def corners_in_projector(corners, column, row, mask, cols):
    """Where each board corner sits in the projector image (Moreno and Taubin, 2012).

    Around every corner a small local homography is fitted from camera pixels to projector
    pixels, which averages noise and survives the dark squares. Unusable corners become NaN."""
    half = int(max(6, 0.45 * corner_spacing(corners, cols)))
    out = np.full_like(corners, np.nan)
    h, w = mask.shape
    for i, (x, y) in enumerate(corners):
        x0, x1 = max(0, int(x) - half), min(w, int(x) + half + 1)
        y0, y1 = max(0, int(y) - half), min(h, int(y) + half + 1)
        v, u = np.nonzero(mask[y0:y1, x0:x1])
        if len(u) < 50:
            continue
        camera = np.stack([u + x0, v + y0], 1).astype(np.float64)
        projector = np.stack([column[y0:y1, x0:x1][v, u], row[y0:y1, x0:x1][v, u]], 1).astype(np.float64)
        H, _ = cv2.findHomography(camera - corners[i], projector, cv2.RANSAC, 1.0)
        if H is not None:
            out[i] = H[:2, 2] / H[2, 2]
    return out


def find_board(folder, cols, rows, min_contrast=4.0):
    """The board corners in the camera image, the same corners in the projector image, and the image size.
    Raises NoBoard if the pictures cannot be used."""
    n_col = sum(s for _, s in CALIBRATION_COLUMNS)
    images = load_images(folder, 1 + n_col + sum(s for _, s in CALIBRATION_ROWS))
    corners = board_corners(images[0], cols, rows)
    if corners is None:
        raise NoBoard("board not found")
    column, cc = projector_coordinate(images[1:1 + n_col], CALIBRATION_COLUMNS, WIDTH)
    row, rc = projector_coordinate(images[1 + n_col:], CALIBRATION_ROWS, HEIGHT)
    mask = readable(np.minimum(cc, rc), images[1:], min_contrast)
    projected = corners_in_projector(corners, column, row, mask, cols)
    good = np.isfinite(projected).all(1)
    if good.mean() < 0.6:
        raise NoBoard("the projector lights too few corners")
    # The board is flat, so camera and projector must see it alike. If they do not, the stripes were other ones.
    alike = cv2.perspectiveTransform(corners[None], cv2.findHomography(corners[good], projected[good])[0])[0]
    if np.median(np.linalg.norm(alike - projected, axis=1)[good]) > 20 or np.ptp(projected[good], axis=0).min() < 20:
        raise NoBoard("wrong stripes. Is the calibration set in the projector?")
    return corners, projected, images[0].shape[::-1]


def calibrate(folder, cols, rows, square, say=print, boards=None, leave_out=()):
    """Everything about the lenses and where the devices are, from 5 or more board positions.

    say: gets a line of text now and then. boards: a dictionary that keeps the boards found in each
    folder, so that they need not be searched again. leave_out: names of positions that must not be used."""
    boards = {} if boards is None else boards
    board = np.zeros((cols * rows, 3), np.float32)
    board[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    positions = sorted(d for d in glob.glob(os.path.join(glob.escape(folder), "*"))
                       if os.path.isdir(d) and os.path.basename(d) not in leave_out)
    found = {}                                       # (camera, position): corners in camera, in projector, image size
    for p, position in enumerate(positions):
        say(f"  position {p + 1} of {len(positions)}")
        for k, view in views(position):
            try:
                found[k, p] = boards[view, cols, rows] = boards.get((view, cols, rows)) or find_board(view, cols, rows)
            except (NoBoard, SystemExit) as problem:   # SystemExit: not all of its pictures are there
                say(f"  {view}: {problem}, skipped")
    say("  calculating")
    cameras = sorted({k for k, _ in found})
    sizes = {size for *_, size in found.values()}

    def enough(keys):
        return bool(cameras) and all(sum(k == c for k, _ in keys) >= 5 for c in cameras)

    if not enough(found):
        raise SystemExit("need at least 5 usable board positions for every camera (10 to 20 is better)")
    if len(sizes) > 1:
        raise SystemExit("all images must have the same size")
    image_size, = sizes

    # A picture that is mirrored left to right turns the corner grid inside out. Then count columns from the other side.
    turns = []
    for corners, projected, _ in found.values():
        good = np.isfinite(projected).all(1)
        turns.append(np.linalg.det(cv2.findHomography(corners[good], projected[good])[0][:2, :2]))
    mirrored = np.median(turns) < 0
    for (k, p), (corners, projected, size) in found.items():
        if mirrored:                                 # in a copy, because `boards` keeps the original
            projected = projected * (-1, 1) + (WIDTH - 1, 0)
            found[k, p] = corners, projected, size
        if k == 1 and (0, p) in found:               # both cameras must number the corners from the same end
            same, turned = (np.nanmedian(np.abs(projected[::s] - found[0, p][1])) for s in (1, -1))
            if turned < same:
                found[k, p] = corners[::-1].copy(), projected[::-1].copy(), size

    def lens(points, size):
        """One device: total error, focal length and centre, distortion, error of every position."""
        pairs = [(board[g], q[g].astype(np.float32)) for q in points for g in [np.isfinite(q).all(1)]]
        result = cv2.calibrateCameraExtended(*zip(*pairs), size, None, None, flags=cv2.CALIB_FIX_K3)
        return result[0], result[1], result[2], result[-1].ravel()

    def place(a, b, pairs):
        """Rotation and shift from device a to device b, and the error. pairs: corners in a, the same corners in b."""
        sets = [(board[g], x[g].astype(np.float32), y[g].astype(np.float32))
                for x, y in pairs for g in [np.isfinite(x).all(1) & np.isfinite(y).all(1)]]
        result = cv2.stereoCalibrate(*zip(*sets), a[1], a[2], b[1], b[2], image_size, flags=cv2.CALIB_FIX_INTRINSIC)
        return result[5], result[6], result[0]

    errors, left_out = {}, set()
    for attempt in range(2):                         # the second time without the worst positions
        keys = sorted(found)
        devices = [lens([found[key][0] for key in keys if key[0] == c], image_size) for c in cameras]
        projector = lens([found[key][1] for key in keys], (WIDTH, HEIGHT))
        worst = np.maximum(np.concatenate([d[3] for d in devices]), projector[3])
        errors.update(zip(keys, worst))
        bad = [key for key, e in zip(keys, worst) if e > 2.5 * np.median(worst)]
        if attempt or not bad or not enough(set(keys) - set(bad)):
            break
        for k, p in bad:
            say(f"  {dict(views(positions[p]))[k]}: large error, left out")
            del found[k, p]
            left_out.add(p)

    cal = dict(Kp=projector[1], dp=projector[2], size=np.array(image_size), mirrored=mirrored, error=projector[0])
    cal["places"] = np.array([os.path.basename(position) for position in positions])
    cal["place_errors"] = np.array([max((e for (_, q), e in errors.items() if q == p), default=np.nan)
                                    for p in range(len(positions))])
    cal["place_left_out"] = np.array([p in left_out for p in range(len(positions))])
    fits = []
    for c, device in zip(cameras, devices):
        seen = [found[key][:2] for key in keys if key[0] == c]
        R, T, fit = place(device, projector, seen)
        fits.append(fit)
        cal.update({f"K{c}": device[1], f"d{c}": device[2], f"R{c}": R, f"T{c}": T,
                    f"error{c}": device[0], f"positions{c}": len(seen)})
    if len(cameras) == 2:
        if not any(k == 0 and (1, p) in found for k, p in keys):
            raise SystemExit("no board position is usable in both cameras: put the board where both see all of it")
        cal["R01"], cal["T01"], fit = place(*devices, [(found[0, p][0], found[1, p][0]) for k, p in keys
                                                       if k == 0 and (1, p) in found])
        fits.append(fit)
    cal["error_together"] = max(fits)                # how well all positions agree about where the devices are
    if cal["error_together"] > 2:
        raise SystemExit(f"the positions do not fit together (error {cal['error_together']:.1f} pixels). Is the board bent? "
                         "Glue it flat on glass or a tile and prop it on blocks. Or did a camera or the light move? Remove "
                         "all positions and take new ones")
    return cal


def describe(cal):
    """The calibration in words, one line per device."""
    cameras = [c for c in (0, 1) if f"K{c}" in cal]
    lines = [f"projector: lens error {cal['error']:.3f} px" + (", picture is mirrored" if cal["mirrored"] else "")]
    for c in cameras:
        turned = np.degrees(np.arccos(np.clip(cal[f"R{c}"][2, 2], -1, 1)))
        lines.append(f"{CAMERAS[c] + ' ' if len(cameras) > 1 else ''}camera: lens error {cal[f'error{c}']:.3f} px, "
                     f"{cal[f'positions{c}']} board positions, {np.linalg.norm(cal[f'T{c}']):.1f} from the projector, "
                     f"turned {turned:.1f} degrees")
    if len(cameras) == 2:
        lines.append(f"from left to right camera: {np.linalg.norm(cal['T01']):.1f}")
    if cal.get("error_together", 0) > 0.5:
        lines.append(f"all positions together: error {cal['error_together']:.2f} px. Below 0.5 is good")
    return lines


# ---------- 3D, in projector coordinates ----------
NO_FIT = ("the left and right pictures do not fit together. Are the cameras swapped, or has one moved since the "
          "calibration?")


def camera_and_projector(column, mask, cal, k):
    """Cut each pixel's line of sight with the sheet of light from its projector column."""
    K, d, Kp, dp, R, T = (np.asarray(cal[n], np.float64) for n in (f"K{k}", f"d{k}", "Kp", "dp", f"R{k}", f"T{k}"))
    v, u = np.nonzero(mask)
    pixels = np.stack([u, v], 1).astype(np.float64)[:, None]
    rays = np.hstack([cv2.undistortPoints(pixels, K, d)[:, 0], np.ones((len(u), 1))])
    P = Kp @ np.hstack([R, T.reshape(3, 1)])
    measured = column[mask].astype(np.float64)
    ideal = measured.copy()
    for _ in range(4):                               # repeat to allow for projector lens distortion
        plane = P[0] - ideal[:, None] * P[2]
        points = rays * (-plane[:, 3] / np.sum(plane[:, :3] * rays, 1))[:, None]
        row = cv2.projectPoints(points, cv2.Rodrigues(R)[0], T, Kp, dp)[0][:, 0, 1]
        ideal = cv2.undistortPoints(np.stack([measured, row], 1)[:, None], Kp, dp, P=Kp)[:, 0, 0]
    good = supported(points[:, 2], (v, u), mask.shape, K[0, 0])
    return points[good] @ R.T + T.ravel(), (v[good], u[good])


def camera_and_camera(columns, masks, white, cal):
    """Points that both cameras see, and their brightness.

    Both images are first turned so that a point lies on the same image line in left and right
    (rectification). On that line, the same projector column in both images is the same point."""
    size = tuple(int(x) for x in cal["size"])
    turn0, turn1, P0, P1, Q, *_ = cv2.stereoRectify(
        cal["K0"], cal["d0"], cal["K1"], cal["d1"], size, cal["R01"], cal["T01"], flags=0)
    if P1[1, 3]:
        raise SystemExit("mount both cameras the same way up, with the long side of the image horizontal")
    maps0 = cv2.initUndistortRectifyMap(cal["K0"], cal["d0"], turn0, P0, size, cv2.CV_32FC1)
    maps1 = cv2.initUndistortRectifyMap(cal["K1"], cal["d1"], turn1, P1, size, cv2.CV_32FC1)
    left, right = (cv2.remap(np.where(m, c, np.nan).astype(np.float32), *maps, cv2.INTER_LINEAR, borderValue=np.nan)
                   for c, m, maps in zip(columns, masks, (maps0, maps1)))
    way = np.sign(np.nanmedian(np.diff(left)))       # -1 if the cameras hang upside down: columns run the other way
    left, right = way * left, way * right
    # Two neighbouring right pixels span a small range of columns. Find the pair that spans each left pixel's column.
    start, step = right[:, :-1], np.diff(right)
    y, x = np.nonzero((step > 0) & (step < 4))
    key = y * 4096.0 + start[y, x]                   # image line and column in one sortable number
    order = np.argsort(key)
    key, x, step = key[order], x[order], step[y, x][order]
    v, u = np.nonzero(np.isfinite(left))
    wanted = v * 4096.0 + left[v, u]
    i = np.maximum(np.searchsorted(key, wanted, "right") - 1, 0)
    part = (wanted - key[i]) / step[i]
    ok = (part >= 0) & (part <= 1)
    if not ok.any():
        raise SystemExit(NO_FIT)
    u, v, matched = u[ok], v[ok], x[i[ok]] + part[ok]
    turned = cv2.perspectiveTransform(np.stack([u, v, u - matched], 1)[None].astype(np.float64), Q)[0]
    points = turned @ turn0 @ cal["R0"].T + cal["T0"].ravel()
    # The projector checks every match: it must light this point with the column that was matched.
    lit = cv2.projectPoints(points, np.zeros(3), np.zeros(3), cal["Kp"], cal["dp"])[0][:, 0, 0]
    off = lit - way * left[v, u]
    good = np.abs(off - np.median(off)) < 1
    points, depth, u, v = points[good], turned[good, 2], u[good], v[good]
    good = supported(depth, (v, u), left.shape, P0[0, 0])
    return points[good], cv2.remap(white, *maps0, cv2.INTER_LINEAR)[v[good], u[good]]


def supported(depth, where, shape, focal, limit=4.0):
    """True for points whose depth agrees with at least 4 of the 8 neighbouring pixels. Wrong points at edges do not.

    Neighbours agree if they differ by less than 4 pixel widths, so smooth surfaces survive
    up to a slant of 76 degrees."""
    z = np.full(shape, np.nan, np.float32)
    z[where] = depth
    pad = np.pad(z, 1, constant_values=np.nan)
    near = np.stack([np.abs(z - pad[1 + dy:shape[0] + 1 + dy, 1 + dx:shape[1] + 1 + dx])
                     for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dy or dx])
    return (np.sum(near < limit * z / focal, axis=0) >= 4)[where]


def projector_pixel(points, cal):
    """Number of the projector pixel that lights each point."""
    uv = cv2.projectPoints(points, np.zeros(3), np.zeros(3), cal["Kp"], cal["dp"])[0][:, 0]
    u, v = np.clip(np.round(uv).astype(int), 0, [WIDTH - 1, HEIGHT - 1]).T
    return v * WIDTH + u


def depth_image(points, cal):
    """Distance Z for every projector pixel: a 1280 x 720 picture, NaN where nothing was measured."""
    pixel = projector_pixel(points, cal)
    count = np.bincount(pixel, minlength=WIDTH * HEIGHT)
    total = np.bincount(pixel, points[:, 2], WIDTH * HEIGHT)
    return np.where(count > 0, total / np.maximum(count, 1), np.nan).reshape(HEIGHT, WIDTH).astype(np.float32)


def scan(folder, cal, min_contrast=6.0):
    """Points in projector coordinates, their brightness, and facts: how many points come from which camera,
    and with two cameras the check value, by which the two ways to measure differ."""
    columns, masks, whites, clouds, facts = [], [], [], [], {}
    if "K1" in cal and views(folder) == [(0, folder)]:
        print("  no left or right folder here: using the calibration of the left camera")
    for k, view in views(folder):
        if f"K{k}" not in cal:
            raise SystemExit(f"{view}: this camera is not in the calibration")
        name = f"{CAMERAS[k]} camera: " if view != folder else ""
        images = load_images(view, 2 + sum(s for _, s in SCAN_COLUMNS))
        white, black = images[0], images[1]
        if tuple(int(x) for x in cal["size"]) != white.shape[::-1]:
            raise SystemExit("scan images ({} × {}) and calibration images ({} × {}) have different sizes"
                             .format(*white.shape[::-1], *(int(x) for x in cal["size"])))
        column, contrast = projector_coordinate(images[2:], SCAN_COLUMNS, WIDTH)
        if cal["mirrored"]:
            column = WIDTH - 1 - column
        mask = readable(contrast, images[2:], min_contrast) & (white - black >= 2 * min_contrast)
        if not mask.any():
            raise SystemExit(f"{name}no readable stripes. The pictures are too dark, too bright or not sharp")
        if np.mean((black - np.min(images[2:], axis=0))[mask] > min_contrast) > 0.1:
            raise WrongCards(f"{name}the second picture is not black. Is the scan set in the projector?")
        points, where = camera_and_projector(column, mask, cal, k)
        clouds.append((points, white[where]))
        columns, masks, whites = columns + [column], masks + [mask], whites + [white]
    if len(clouds) == 2:
        clouds.insert(0, camera_and_camera(columns, masks, whites[0], cal))
        gap = np.abs(depth_image(clouds[0][0], cal) - depth_image(clouds[1][0], cal))
        if np.isnan(gap).all():
            raise SystemExit(NO_FIT)
        facts["check"] = float(np.nanmedian(gap))
        facts["too_high"] = facts["check"] > np.median(clouds[0][0][:, 2]) / 1500        # 0.3 mm at 450 mm

    # Keep all points that both cameras see. One camera and the projector fill the parts of the picture that are left.
    covered, parts = np.zeros(WIDTH * HEIGHT, np.uint8), []
    for points, grey in clouds:
        pixel = projector_pixel(points, cal)
        new = covered[pixel] == 0
        parts.append((points[new], grey[new]))
        covered[pixel] = 1
        covered = cv2.morphologyEx(covered.reshape(HEIGHT, WIDTH), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)).ravel()
    facts["points"] = [len(p) for p, _ in parts]
    points, grey = (np.concatenate(x) for x in zip(*parts))
    return points, np.clip(grey, 0, 255).astype(np.uint8), facts


# ---------- surface and size ----------
def surface(points, grey, cal, limit=4.0):
    """Join the points to a surface: corners, their brightness, and triangles (three corner numbers each).

    Every projector pixel gives one corner. Neighbours are joined if their depths differ by less than
    `limit` pixel widths, so there is no wall where the projector saw none."""
    pixel, n = projector_pixel(points, cal), WIDTH * HEIGHT
    count = np.bincount(pixel, minlength=n)
    used = count > 0
    corners = np.stack([np.bincount(pixel, points[:, k], n)[used] / count[used] for k in range(3)], 1)
    shade = np.bincount(pixel, grey, n)[used] / count[used]
    number = np.where(used, np.cumsum(used) - 1, -1).reshape(HEIGHT, WIDTH)
    a, b, c, d = (x.ravel() for x in (number[:-1, :-1], number[:-1, 1:], number[1:, 1:], number[1:, :-1]))
    faces = np.concatenate([np.stack([a, d, b], 1), np.stack([b, d, c], 1)])     # seen from the projector side
    faces = faces[(faces >= 0).all(1)]
    z = corners[:, 2][faces]
    faces = faces[np.ptp(z, axis=1) < limit * z.min(1) / cal["Kp"][0, 0]]
    return corners.astype(np.float32), shade.astype(np.uint8), faces.astype(np.uint32)


def corner_normals(corners, faces, rounds=2):
    """Direction of the surface at every corner, averaged over its neighbours so that noise does not look rough."""
    a, b, c = (corners[faces[:, k]] for k in range(3))
    flat = np.cross(b - a, c - a)
    for _ in range(rounds + 1):
        flat /= np.maximum(np.linalg.norm(flat, axis=1, keepdims=True), 1e-12)
        normals = np.stack([sum(np.bincount(faces[:, k], flat[:, axis], len(corners)) for k in range(3))
                            for axis in range(3)], 1)
        flat = normals[faces].sum(1)
    return (normals / np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)).astype(np.float32)


def find_table(corners, tolerance=None, tries=400):
    """The flat surface under the object, as (up, offset): corners @ up + offset is the height above it.

    Tries planes through three random points. The best one has many points on it and hardly any below it.
    Without a tolerance it tries 0.2 mm, then 0.3 and 0.4 mm: a circuit board that covers most of the lit area
    leaves only a thin, slightly bent edge of table, and its own top is often flat to only 0.3 mm."""
    if tolerance is None:
        for tolerance in (0.2, 0.3, 0.4):
            table = find_table(corners, tolerance, tries)
            if table is not None:
                return table
        return None
    rng = np.random.default_rng(0)
    some = corners[rng.integers(0, len(corners), 5000)].astype(np.float64)
    best, table = 0, None
    for a, b, c in some[rng.integers(0, len(some), (tries, 3))]:
        up = np.cross(b - a, c - a)
        if np.linalg.norm(up) < 1e-9:
            continue
        up *= (-1 if up[2] > 0 else 1) / np.linalg.norm(up)           # towards the projector
        height = (some - a) @ up
        score = np.sum(np.abs(height) < tolerance) - 2 * np.sum(height < -5 * tolerance)
        if score > best:
            best, table = score, (up, -a @ up)
    if best < 0.1 * len(some):
        return None
    for _ in range(3):                               # fit the plane to all points near it
        near = some[np.abs(some @ table[0] + table[1]) < tolerance]
        centre = near.mean(0)
        up = np.linalg.svd(near - centre, full_matrices=False)[2][2]
        up = -up if up[2] > 0 else up
        table = up, -centre @ up
    return table


def upright(corners, table):
    """Turn the corners so that the table is the plane Z = 0 and Z points up."""
    up, offset = table
    side = np.cross([0.0, 1.0, 0.0], up)             # level, close to the projector's right
    side /= -np.linalg.norm(side) if side[0] < 0 else np.linalg.norm(side)
    return np.stack([corners @ side, corners @ np.cross(up, side), corners @ up + offset], 1).astype(np.float32)


def solid_cells(points, cell=0.5):
    """The cell of every point, and a map of the cells that hold a real surface: at least 0.4 of the usual number of
    points, and no thin bits. Few, scattered points (spikes and stray points along edges) are left out this way."""
    place = ((points[:, :2] - points[:, :2].min(0)) / cell).astype(int)
    count = np.zeros(place.max(0) + 1, int)
    np.add.at(count, (place[:, 0], place[:, 1]), 1)
    seen = (count > 0.4 * np.median(count[count > 0])).astype(np.uint8)
    solid = cv2.morphologyEx(seen, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return place, solid if solid.any() else seen


def largest_object(corners, floor=1.0, cell=0.5):
    """The corners of the largest thing on the table, from upright corners. None if the table is empty."""
    high = corners[corners[:, 2] > floor]
    if len(high) < 100:
        return None
    place, seen = solid_cells(high, cell)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(cv2.morphologyEx(seen, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)))
    largest = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    return high[(labels[place[:, 0], place[:, 1]] == largest) & (seen[place[:, 0], place[:, 1]] > 0)]


def highest_spot(points, cell=0.5, solid_only=False):
    """The height of the highest spot that is at least 1.5 mm wide, so that single wrong points do not count.
    solid_only: count only the cells that hold a real surface (see solid_cells), so that groups of wrong points
    do not count either."""
    place, solid = solid_cells(points, cell)
    shape = solid.shape
    key = place[:, 0] * shape[1] + place[:, 1]
    order = np.lexsort((points[:, 2], key))
    key, z = key[order], points[order, 2]
    start = np.flatnonzero(np.r_[True, key[1:] != key[:-1]])
    level = np.full(shape, z.min(), np.float32)        # the middle height in every cell
    level.flat[key[start]] = z[start + np.diff(np.r_[start, len(key)]) // 2]
    if solid_only:
        level[solid == 0] = z.min()
    return float(cv2.medianBlur(level, 3).max())


def object_size(part, cell=0.5, top=None):
    """Length, width and height of a thing on the table, from its corners (see largest_object). top: the corners
    to take the height from, if not all of them: those that face up, if the part also has a bottom."""
    sides = cv2.minAreaRect(part[:, :2].copy())[1]
    return max(sides), min(sides), highest_spot(part if top is None else top, cell)


def scan_box(corners, faces, table, height=None):
    """The lowest and the highest corner of a box around the whole surface, for the scales of the 3D view. It stands
    on the table, if one was found, and reaches up to the highest solid spot of all things on it, and at least to
    the given height (of the largest thing). None if there are no corners."""
    used = np.zeros(len(corners), bool)
    used[faces] = True
    mesh = corners[used] if used.sum() > 100 else corners
    if len(mesh) < 3:
        return None
    lo, hi = np.percentile(mesh, [0.1, 99.9], axis=0)                # without the farthest stray points
    inside = mesh[(mesh[:, :2] >= lo[:2]).all(1) & (mesh[:, :2] <= hi[:2]).all(1)]
    bottom = 0.0 if table else float(lo[2])
    high = inside[inside[:, 2] > bottom + 1.0]
    top = highest_spot(high, solid_only=True) if len(high) >= 100 else highest_spot(inside)   # else a flat scan
    top = max(top, bottom + 0.5, height if height is not None else bottom)
    return np.array([[lo[0], lo[1], bottom], [hi[0], hi[1], top]])


def save_stl(path, corners, faces):
    data = np.zeros(len(faces), dtype=[("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("spare", "<u2")])
    data["corners"] = corners[faces]
    normal = np.cross(data["corners"][:, 1] - data["corners"][:, 0], data["corners"][:, 2] - data["corners"][:, 0])
    data["normal"] = normal / np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
    with open(path, "wb") as f:
        f.write(bytes(80) + np.uint32(len(faces)).tobytes() + data.tobytes())


def save_ply(path, points, grey):
    data = np.empty(len(points), dtype=[("xyz", "<f4", 3), ("rgb", "u1", 3)])
    data["xyz"], data["rgb"] = points, grey[:, None]
    with open(path, "wb") as f:
        f.write(("ply\nformat binary_little_endian 1.0\n"
                 f"element vertex {len(points)}\n"
                 "property float x\nproperty float y\nproperty float z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").encode())
        f.write(data.tobytes())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="action", required=True)
    c = sub.add_parser("calibrate")
    c.add_argument("folder")
    c.add_argument("--board", default="11x8", help="inner corners, columns x rows")
    c.add_argument("--square", type=float, required=True, help="size of one square, measured on the real board")
    s = sub.add_parser("scan")
    s.add_argument("folder")
    s.add_argument("--out", default="scan.ply", help="point cloud to write")
    s.add_argument("--depth", help="also write a depth picture (32-bit TIFF, seen from the projector)")
    s.add_argument("--stl", help="also write the surface for CAD or 3D printing, with the table at Z = 0")
    for p in (c, s):
        p.add_argument("--calibration", default="calibration.npz")
    a = ap.parse_args()
    if not a.calibration.endswith(".npz"):           # numpy adds it when saving
        a.calibration += ".npz"
    if a.action == "calibrate":
        cols, rows = (int(x) for x in a.board.lower().split("x"))
        cal = calibrate(a.folder, cols, rows, a.square)
        print("  " + "\n  ".join(describe(cal)))
        np.savez(a.calibration, **cal)
        print("saved", a.calibration)
    else:
        cal = dict(np.load(a.calibration))
        points, grey, facts = scan(a.folder, cal)
        if "check" in facts:
            print(f"  check: the two ways to measure differ by {facts['check']:.3f}. "
                  "If this grows, something has moved: calibrate again")
            print("  points: {} from both cameras, {} from the left only, {} from the right only".format(
                *facts["points"]))
        save_ply(a.out, points, grey)
        print(f"saved {a.out} with {len(points)} points")
        if a.depth:
            cv2.imwrite(a.depth, depth_image(points, cal))
            print("saved", a.depth)
        if a.stl:
            corners, _, faces = surface(points, grey, cal)
            table = find_table(corners)
            save_stl(a.stl, upright(corners, table) if table else corners, faces)
            print("saved", a.stl)


if __name__ == "__main__":
    main()
