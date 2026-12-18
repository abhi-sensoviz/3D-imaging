#!/usr/bin/env python3
"""Turn photographs of the projected fringes into 3D points: one light with one or two cameras, or one camera with
several lights.

    python scan3d.py calibrate calib_folder --board 11x8 --square 15
    python scan3d.py scan scan_folder --out part.ply --depth part.tiff --stl part.stl

calib_folder holds one sub-folder per board position, with the 21 images of the "calibration"
pattern set. scan_folder holds the 18 images of the "scan" set. With two cameras, the images are
in a "left" and a "right" folder inside these. With one camera and several lights, they are in the folders
"light1", "light2" ..., one per light, and each light shows the scan set with the stripes that suit it ("scan" or
"scan-rows", see stripes_for). Images are read in name order (00.png, 01.png, ...) and must be in the order the
cards were shown.

Distances are in the unit used for --square (millimetres here). With one light, 0, 0, 0 is the projector lens in the
result, X points right, Y down and Z away from the projector. With several lights, the same holds for the camera.
"""
import argparse
import glob
import os

import cv2
import numpy as np

from patterns import CALIBRATION_COLUMNS, CALIBRATION_ROWS, HEIGHT, SCAN_COLUMNS, SCAN_ROWS, WIDTH

TWO_PI = 2 * np.pi
CAMERAS = ("left", "right")
LIGHTS = ("light1", "light2", "light3", "light4")   # the folders of the pictures taken with each light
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


def light_views(folder):
    """Light number (from 0) and image folder, for the pictures one camera took with each of several lights."""
    paths = [(k, os.path.join(folder, name)) for k, name in enumerate(LIGHTS)]
    return [(k, path) for k, path in paths if os.path.isdir(path)]


def with_lights(cal):
    """True if the calibration is for one camera and several lights."""
    return "KL0" in cal


def stripes_for(cal, light):
    """"columns" (vertical stripes, the "scan" set) or "rows" (horizontal stripes, the "scan-rows" set): the stripes
    that a light must show for a scan. With one light, always columns."""
    return str(cal[f"axisL{light}"]) if with_lights(cal) else "columns"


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


def board_points(cols, rows, square):
    """The inner corners of the board on the board itself, in its plane Z = 0."""
    board = np.zeros((cols * rows, 3), np.float32)
    board[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return board


def fit_lens(board, points, size):
    """One device from the board corners it saw in every position: total error, focal length and centre (K),
    distortion, and the error of every position."""
    pairs = [(board[g], q[g].astype(np.float32)) for q in points for g in [np.isfinite(q).all(1)]]
    result = cv2.calibrateCameraExtended(*zip(*pairs), size, None, None, flags=cv2.CALIB_FIX_K3)
    return result[0], result[1], result[2], result[-1].ravel()


def fit_place(board, a, b, pairs, size):
    """Rotation and shift from device a to device b (from fit_lens), and the error. pairs: corners in a, the same
    corners in b. size: the picture size of a.

    OpenCV's fit can run away from where it starts and end far off (an error of 100 pixels and more), although every
    board position on its own gives the right place. Then it is done once more the other way round, from b to a,
    which starts from other numbers, and the better of the two is kept."""
    sets = [(board[g], x[g].astype(np.float32), y[g].astype(np.float32))
            for x, y in pairs for g in [np.isfinite(x).all(1) & np.isfinite(y).all(1)]]
    points, seen_a, seen_b = zip(*sets)
    result = cv2.stereoCalibrate(points, seen_a, seen_b, a[1], a[2], b[1], b[2], size, flags=cv2.CALIB_FIX_INTRINSIC)
    R, T, error = result[5], result[6], result[0]
    if error > 2 * max(a[0], b[0]) + 0.5:
        # the size only starts lenses that are not fixed, so it does not matter that it is the size of a
        back = cv2.stereoCalibrate(points, seen_b, seen_a, b[1], b[2], a[1], a[2], size, flags=cv2.CALIB_FIX_INTRINSIC)
        if back[0] < error:
            R, T, error = back[5].T, -back[5].T @ back[6], back[0]
    return R, T, error


def board_folders(folder, leave_out=()):
    return sorted(d for d in glob.glob(os.path.join(glob.escape(folder), "*"))
                  if os.path.isdir(d) and os.path.basename(d) not in leave_out)


def calibrate(folder, cols, rows, square, say=print, boards=None, leave_out=()):
    """Everything about the lenses and where the devices are, from 5 or more board positions.

    say: gets a line of text now and then. boards: a dictionary that keeps the boards found in each
    folder, so that they need not be searched again. leave_out: names of positions that must not be used.
    Positions with folders light1, light2 ... are from one camera and several lights: see calibrate_lights."""
    if any(light_views(position) for position in board_folders(folder, leave_out)):
        return calibrate_lights(folder, cols, rows, square, say, boards, leave_out)
    boards = {} if boards is None else boards
    board = board_points(cols, rows, square)
    positions = board_folders(folder, leave_out)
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
        return fit_lens(board, points, size)

    def place(a, b, pairs):
        return fit_place(board, a, b, pairs, image_size)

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


def calibrate_lights(folder, cols, rows, square, say=print, boards=None, leave_out=()):
    """One camera and several lights: the lenses of all of them, and where each light is, seen from the camera.

    In every board position the camera photographs the calibration set once with each light (the folders light1,
    light2 ... of the position). The camera's lens comes from the board corners in its pictures, each light's lens
    from the same corners as that light lit them, and each light's place from both. Arguments as for calibrate."""
    boards = {} if boards is None else boards
    board = board_points(cols, rows, square)
    positions = board_folders(folder, leave_out)
    found = {}                                       # (light, position): corners in the camera, in the light, size
    for p, position in enumerate(positions):
        say(f"  position {p + 1} of {len(positions)}")
        for j, view in light_views(position):
            try:
                found[j, p] = boards[view, cols, rows] = boards.get((view, cols, rows)) or find_board(view, cols, rows)
            except (NoBoard, SystemExit) as problem:
                say(f"  {view}: {problem}, skipped")
    say("  calculating")
    count = max((len(light_views(position)) for position in positions), default=0)

    def usable(keys, light):
        return sum(j == light for j, _ in keys)

    def enough(keys):
        return count > 0 and all(usable(keys, k) >= 5 for k in range(count))

    if not enough(found):
        short = next((k for k in range(count) if usable(found, k) < 5), 0)
        raise SystemExit(f"need at least 5 usable board positions for every light, but light {short + 1} has "
                         f"{usable(found, short)}. Each light must light all of the board that the camera sees "
                         "(10 to 20 positions are better)")
    sizes = {size for *_, size in found.values()}
    if len(sizes) > 1:
        raise SystemExit("all images must have the same size")
    image_size, = sizes

    mirrored = {}                                    # see calibrate: a mirrored picture turns the corner grid inside out
    for k in range(count):
        turns = []
        for (j, _), (corners, projected, _) in found.items():
            if j == k:
                good = np.isfinite(projected).all(1)
                turns.append(np.linalg.det(cv2.findHomography(corners[good], projected[good])[0][:2, :2]))
        mirrored[k] = bool(np.median(turns) < 0)
    for (j, p), (corners, projected, size) in list(found.items()):
        if mirrored[j]:                              # in a copy, because `boards` keeps the original
            found[j, p] = corners, projected * (-1, 1) + (WIDTH - 1, 0), size

    errors, left_out = {}, set()
    for attempt in range(2):                         # the second time without the worst positions
        keys = sorted(found)
        first = {}                                   # the camera's own corners of each position: those of its first light
        for j, p in keys:
            first.setdefault(p, (j, p))
        shown = sorted(first.values(), key=lambda key: key[1])
        camera = fit_lens(board, [found[key][0] for key in shown], image_size)
        camera_error = dict(zip((p for _, p in shown), camera[3]))
        devices, worst = {}, {}
        for k in range(count):
            mine = [key for key in keys if key[0] == k]
            devices[k] = fit_lens(board, [found[key][1] for key in mine], (WIDTH, HEIGHT))
            for key, error in zip(mine, devices[k][3]):
                worst[key] = max(error, camera_error[key[1]])
        errors.update(worst)
        bad = [key for key, error in worst.items() if error > 2.5 * np.median(list(worst.values()))]
        if attempt or not bad or not enough(set(keys) - set(bad)):
            break
        for j, p in bad:
            say(f"  {dict(light_views(positions[p]))[j]}: large error, left out")
            del found[j, p]
            left_out.add(p)

    cal = dict(layout="lights", lights=count, K0=camera[1], d0=camera[2], error0=camera[0], positions0=len(first),
               size=np.array(image_size), mirrored=False)
    cal["places"] = np.array([os.path.basename(position) for position in positions])
    cal["place_errors"] = np.array([max((e for (_, q), e in errors.items() if q == p), default=np.nan)
                                    for p in range(len(positions))])
    cal["place_left_out"] = np.array([p in left_out for p in range(len(positions))])
    fits = []
    for k in range(count):
        mine = [key for key in keys if key[0] == k]
        R, T, fit = fit_place(board, camera, devices[k], [found[key][:2] for key in mine], image_size)
        fits.append(fit)
        cal.update({f"KL{k}": devices[k][1], f"dL{k}": devices[k][2], f"RL{k}": R, f"TL{k}": T,
                    f"errorL{k}": devices[k][0], f"positionsL{k}": len(mine), f"mirroredL{k}": mirrored[k],
                    f"axisL{k}": stripe_axis(devices[k][1], T)})
    cal["error"] = max(float(cal[f"errorL{k}"]) for k in range(count))       # the worst light, as with one light
    cal["error_together"] = max(fits)
    if cal["error_together"] > 2:
        raise SystemExit(f"the positions do not fit together (error {cal['error_together']:.1f} pixels). Is the board bent? "
                         "Glue it flat on glass or a tile and prop it on blocks. Or did the camera or a light move? Remove "
                         "all positions and take new ones")
    return cal


def stripe_axis(Kp, T):
    """The stripes a light must show so that the camera sees them move with depth: "columns" (vertical stripes) or
    "rows" (horizontal stripes). T: the camera's place as seen from the light.

    A point in the light's picture is seen by the camera somewhere on one line of the light's picture: the line
    through the camera's own image in that picture (the epipole, Kp T) and the point. Depth moves the point along
    this line, so the stripes must change along it: columns if the line runs more across the picture than up and
    down (this is taken in the middle of the picture), rows if not."""
    epipole = np.asarray(Kp, np.float64) @ np.asarray(T, np.float64).ravel()
    a, b, _ = np.cross(epipole, [WIDTH / 2, HEIGHT / 2, 1.0])     # the line a x + b y + c = 0 through both
    return "columns" if abs(b) > abs(a) else "rows"


def describe(cal):
    """The calibration in words, one line per device."""
    if with_lights(cal):
        lines = [f"camera: lens error {float(cal['error0']):.3f} px, {int(cal['positions0'])} board positions"]
        for k in range(int(cal["lights"])):
            turned = np.degrees(np.arccos(np.clip(cal[f"RL{k}"][2, 2], -1, 1)))
            lines.append(f"light {k + 1}: lens error {float(cal[f'errorL{k}']):.3f} px, {int(cal[f'positionsL{k}'])} board "
                         f"positions, {np.linalg.norm(cal[f'TL{k}']):.1f} from the camera, turned {turned:.1f} degrees, "
                         f"{'vertical' if stripes_for(cal, k) == 'columns' else 'horizontal'} stripes"
                         + (", picture is mirrored" if bool(cal[f"mirroredL{k}"]) else ""))
        if cal.get("error_together", 0) > 0.5:
            lines.append(f"all positions together: error {cal['error_together']:.2f} px. Below 0.5 is good")
        return lines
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


def camera_and_light(coordinate, axis, mask, K, d, Kp, dp, R, T):
    """Cut each camera pixel's line of sight with the sheet of light from the light's column (axis "columns") or row
    ("rows") that lit it. R, T: from camera to light coordinates. Returns the points in camera coordinates and their
    pixels (v, u)."""
    K, d, Kp, dp, R, T = (np.asarray(a, np.float64) for a in (K, d, Kp, dp, R, T))
    v, u = np.nonzero(mask)
    pixels = np.stack([u, v], 1).astype(np.float64)[:, None]
    rays = np.hstack([cv2.undistortPoints(pixels, K, d)[:, 0], np.ones((len(u), 1))])
    P = Kp @ np.hstack([R, T.reshape(3, 1)])
    along = 0 if axis == "columns" else 1            # x or y in the light's picture
    measured = coordinate[mask].astype(np.float64)
    ideal = measured.copy()
    for _ in range(4):                               # repeat to allow for projector lens distortion
        plane = P[along] - ideal[:, None] * P[2]
        points = rays * (-plane[:, 3] / np.sum(plane[:, :3] * rays, 1))[:, None]
        other = cv2.projectPoints(points, cv2.Rodrigues(R)[0], T, Kp, dp)[0][:, 0, 1 - along]
        both = np.stack([measured, other] if along == 0 else [other, measured], 1)
        ideal = cv2.undistortPoints(both[:, None], Kp, dp, P=Kp)[:, 0, along]
    good = supported(points[:, 2], (v, u), mask.shape, K[0, 0])
    return points[good], (v[good], u[good])


def camera_and_projector(column, mask, cal, k):
    """Cut each pixel's line of sight with the sheet of light from its projector column. In projector coordinates."""
    K, d, Kp, dp, R, T = (np.asarray(cal[n], np.float64) for n in (f"K{k}", f"d{k}", "Kp", "dp", f"R{k}", f"T{k}"))
    points, where = camera_and_light(column, "columns", mask, K, d, Kp, dp, R, T)
    return points @ R.T + T.ravel(), where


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


def grid(cal):
    """The device whose pixels the surface follows, and from which the depth picture is seen: the light if there is
    one light, the camera if there are several lights. Its lens (K, distortion) and picture size (width, height)."""
    if with_lights(cal):
        width, height = (int(v) for v in cal["size"])
        return np.asarray(cal["K0"], np.float64), np.asarray(cal["d0"], np.float64), width, height
    return cal["Kp"], cal["dp"], WIDTH, HEIGHT


def projector_pixel(points, cal):
    """Number of the pixel of the device of grid() (usually the projector) that each point lies in."""
    K, d, width, height = grid(cal)
    uv = cv2.projectPoints(points, np.zeros(3), np.zeros(3), K, d)[0][:, 0]
    u, v = np.clip(np.round(uv).astype(int), 0, [width - 1, height - 1]).T
    return v * width + u


def depth_image(points, cal):
    """Distance Z for every pixel of the device of grid(): with one light a 1280 x 720 picture seen from it, NaN
    where nothing was measured."""
    _, _, width, height = grid(cal)
    pixel = projector_pixel(points, cal)
    count = np.bincount(pixel, minlength=width * height)
    total = np.bincount(pixel, points[:, 2], width * height)
    return np.where(count > 0, total / np.maximum(count, 1), np.nan).reshape(height, width).astype(np.float32)


def scan(folder, cal, min_contrast=6.0):
    """Points in projector coordinates, their brightness, and facts: how many points come from which camera,
    and with two cameras the check value, by which the two ways to measure differ. With several lights, see
    scan_lights."""
    if with_lights(cal):
        return scan_lights(folder, cal, min_contrast)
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


AGREE = 2.0              # two lights measure the same surface if they differ by less than this many pixel widths


def scan_lights(folder, cal, min_contrast=6.0):
    """One camera and several lights: points in camera coordinates, one per camera pixel, their brightness, and facts.

    Each light gives a depth for the camera pixels it lights (its pictures are in folder/light1 ...). Where several
    lights measured a pixel, the one with the strongest stripes is trusted most: the others count if they agree with
    it within AGREE pixel widths, and the depths that count are averaged, weighted by their stripe strength. A light
    that disagrees saw something else there, for example the edge of a shadow or a mirror image. facts: "points",
    how many pixels several lights agree on and how many only light 1, light 2 ... measured; "check", by how much the
    lights differ where two or more measured (median, mm), and "too_high" if that is too much."""
    lights = int(cal["lights"])
    width, height = (int(v) for v in cal["size"])
    K, d = (np.asarray(cal[n], np.float64) for n in ("K0", "d0"))
    depth = np.full((lights, height, width), np.nan, np.float32)
    strength = np.zeros((lights, height, width), np.float32)
    whites = []
    for k in range(lights):
        view, name = os.path.join(folder, LIGHTS[k]), f"light {k + 1}: "
        if not os.path.isdir(view):
            raise SystemExit(f"{view}: missing. Every light must have its pictures")
        axis = stripes_for(cal, k)
        sets, length = (SCAN_COLUMNS, WIDTH) if axis == "columns" else (SCAN_ROWS, HEIGHT)
        images = load_images(view, 2 + sum(s for _, s in sets))
        white, black = images[0], images[1]
        if (width, height) != white.shape[::-1]:
            raise SystemExit("scan images ({} × {}) and calibration images ({} × {}) have different sizes"
                             .format(*white.shape[::-1], width, height))
        coordinate, contrast = projector_coordinate(images[2:], sets, length)
        if axis == "columns" and bool(cal[f"mirroredL{k}"]):
            coordinate = WIDTH - 1 - coordinate
        mask = readable(contrast, images[2:], min_contrast) & (white - black >= 2 * min_contrast)
        whites.append(white)
        if not mask.any():                           # this light may light nothing of what the camera sees
            continue
        if np.mean((black - np.min(images[2:], axis=0))[mask] > min_contrast) > 0.1:
            raise WrongCards(f"{name}the second picture is not black. Is the scan set in this light?")
        points, (v, u) = camera_and_light(coordinate, axis, mask, K, d, *(cal[f"{n}L{k}"] for n in ("K", "d", "R", "T")))
        depth[k, v, u] = points[:, 2]
        strength[k, v, u] = contrast[v, u]
    measured = np.isfinite(depth)
    if not measured.any():
        raise SystemExit("no readable stripes. The pictures are too dark, too bright or not sharp")
    best = np.argmax(np.where(measured, strength, -1.0), axis=0)        # the strongest stripes of each pixel
    trusted = np.take_along_axis(depth, best[None], 0)[0]
    agree = measured & (np.abs(depth - trusted) <= AGREE * trusted / K[0, 0])
    weight = np.where(agree, strength, 0.0)
    total = weight.sum(0)
    has = total > 0
    z = (np.where(agree, depth, 0.0) * weight).sum(0)[has] / total[has]
    v, u = np.nonzero(has)
    rays = cv2.undistortPoints(np.stack([u, v], 1).astype(np.float64)[:, None], K, d)[:, 0]
    points = np.hstack([rays * z[:, None], z[:, None]])
    grey = np.mean(whites, axis=0)[v, u]
    agreeing = agree.sum(0)
    facts = {"points": [int(np.sum(agreeing >= 2))] + [int(np.sum((agreeing == 1) & agree[k])) for k in range(lights)]}
    several = measured.sum(0) >= 2
    if several.any():
        spread = np.nanmax(depth[:, several], axis=0) - np.nanmin(depth[:, several], axis=0)
        facts["check"] = float(np.median(spread))
        facts["too_high"] = facts["check"] > np.median(z) / 1500        # 0.17 mm at 250 mm
    return points.astype(np.float32), np.clip(grey, 0, 255).astype(np.uint8), facts


# ---------- surface and size ----------
def surface(points, grey, cal, limit=4.0):
    """Join the points to a surface: corners, their brightness, and triangles (three corner numbers each).

    Every pixel of the device of grid() (the projector, or with several lights the camera) gives one corner.
    Neighbours are joined if their depths differ by less than `limit` pixel widths, so there is no wall where that
    device saw none."""
    K, _, width, height = grid(cal)
    pixel, n = projector_pixel(points, cal), width * height
    count = np.bincount(pixel, minlength=n)
    used = count > 0
    corners = np.stack([np.bincount(pixel, points[:, k], n)[used] / count[used] for k in range(3)], 1)
    shade = np.bincount(pixel, grey, n)[used] / count[used]
    number = np.where(used, np.cumsum(used) - 1, -1).reshape(height, width)
    a, b, c, d = (x.ravel() for x in (number[:-1, :-1], number[:-1, 1:], number[1:, 1:], number[1:, :-1]))
    faces = np.concatenate([np.stack([a, d, b], 1), np.stack([b, d, c], 1)])     # seen from the projector side
    faces = faces[(faces >= 0).all(1)]
    z = corners[:, 2][faces]
    faces = faces[np.ptp(z, axis=1) < limit * z.min(1) / K[0, 0]]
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
    s.add_argument("--depth", help="also write a depth picture (32-bit TIFF, seen from the projector, or from the "
                                   "camera with several lights)")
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
        if with_lights(cal):
            print("  points: {} that several lights agree on, ".format(facts["points"][0])
                  + ", ".join(f"{n} from light {k + 1} only" for k, n in enumerate(facts["points"][1:])))
        elif "check" in facts:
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
