"""Numbers and drawings for the document about one camera with 2 or 4 lights (setup.html).

Run it with the program's Python, in this folder:  ~/scan3d-env/bin/python make_figs.py
It takes the lens of the real light from ../../calibration-data/calibration.npz and the stripe sets from patterns.py,
works out every measurement of the document, writes them to numbers.json (setup.html uses them as {{name}}) and
draws fig/*.svg. Lens distortion is left out of these numbers: it moves the edges of the light's picture by less
than 1 %. shadow_study.py writes shadows.json, the other numbers file."""
import json
import math
import os
import sys

sys.dont_write_bytecode = True
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CODE = os.path.abspath(os.path.join(HERE, "..", ".."))       # the scan3d folder
sys.path.insert(0, CODE)
import patterns as P  # noqa: E402

LIGHT = np.load(os.path.join(CODE, "calibration-data", "calibration.npz"))
FX, FY, CX, CY = (float(LIGHT["Kp"][i, j]) for i, j in ((0, 0), (1, 1), (0, 2), (1, 2)))
WIDTH, HEIGHT = P.WIDTH, P.HEIGHT
PIXEL, SENSOR = 3.45e-3, (1440, 1080)            # Basler acA1440-73gm: mm, pixels
H, TILT, LENS, F_NUMBER = 250.0, 21.0, 8.0, 5.6   # lens centres above the table, tilt of the lights, camera lens
HIGH, HIGH_LENS = 390.0, 12.0                    # the option with the camera higher than the lights
WAVES, STEPS = P.SCAN_ROWS[-1]                   # the finest stripes: 64 waves over the 720 rows, 8 pictures
ROWS_PER_WAVE = HEIGHT / WAVES
CLASSIC_H = 200.0                                # 2 cameras, 1 light: the light 200 mm above the table, pointing down
CLASSIC_COLUMNS_PER_WAVE = WIDTH / P.SCAN_COLUMNS[-1][0]
AGREE = 2.0                                      # scan3d.AGREE: lights agree within this many pixel widths
OUT = HERE + "/"


# ---------- the geometry ----------
def tan(degrees):
    return math.tan(math.radians(degrees))


def off_axis(row):
    """Degrees between the light's lens axis and one of its rows, toward the top of the picture (row 0)."""
    return math.degrees(math.atan((CY - row) / FY))


NEAR_OFF, FAR_OFF = off_axis(HEIGHT), off_axis(0)          # about 0.09 and 18.02 degrees
HALF_ACROSS = math.degrees(math.atan(WIDTH / 2 / FX))     # about 16.05 degrees to each side, from the middle


def bar(h=H, tilt=TILT):
    """A light on the bar, tilted toward the camera, its picture's top toward the camera, placed so that its stripes
    are centred under the camera. All lengths in mm."""
    near, far = tilt + NEAR_OFF, tilt + FAR_OFF          # degrees from straight down: the two ends of the picture
    x = h * (tan(near) + tan(far)) / 2                    # from the camera's axis to the light's lens
    z_near = h * math.cos(math.radians(NEAR_OFF)) / math.cos(math.radians(near))   # along the light's axis
    z_far = h * math.cos(math.radians(FAR_OFF)) / math.cos(math.radians(far))
    return dict(x=x, strip=h * (tan(far) - tan(near)), near=near, far=far, z_near=z_near, z_far=z_far,
                focus=(z_near + z_far) / 2, w_near=z_near * WIDTH / FX, w_far=z_far * WIDTH / FX,
                middle=math.degrees(math.atan(x / h)), slant=math.hypot(x, h))


B = bar()


def period(s, h=H, tilt=TILT):
    """mm on the table from one fine wave to the next, s mm from the middle toward the light."""
    x = bar(h, tilt)["x"]
    theta = math.atan((x - s) / h)
    off = theta - math.radians(tilt)
    return ROWS_PER_WAVE * h * math.cos(off) ** 2 / (FY * math.cos(theta) ** 2)


def per_radian(s, h=H, tilt=TILT, camera_at=None):
    """mm of height for one radian of phase of the finest stripes, s mm from the middle toward the light. A height h
    moves the stripes that a camera pixel sees by h ((x - s) / h_light + s / h_camera)."""
    x = bar(h, tilt)["x"]
    camera_at = h if camera_at is None else camera_at
    return period(s, h, tilt) / (2 * math.pi * ((x - s) / h + s / camera_at))


def row_at(where, x=B["x"], h=H, tilt=TILT):
    """The light row that lands at this place on the table (mm from the middle toward the light)."""
    return CY - FY * math.tan(math.atan((x - where) / h) - math.radians(tilt))


def per_radian_traced(s, rise=0.01):
    """The same as per_radian, from the rays themselves: raise the table under one camera pixel a little."""
    seen = s * (1 - rise / H)                             # where the camera pixel's ray is at that height
    lands = B["x"] + (seen - B["x"]) * H / (H - rise)     # the light ray through it, down to the table
    rows = row_at(lands) - row_at(s)
    return rise / abs(2 * math.pi * rows / ROWS_PER_WAVE)


def camera(h=H, lens=LENS):
    long, short = (n * PIXEL * h / lens for n in SENSOR)
    return dict(long=long, short=short, pixel=PIXEL * h / lens, f_px=lens / PIXEL,
                depth=2 * F_NUMBER * 2 * PIXEL * h ** 2 / lens ** 2)   # depth of field, 2 pixels of blur allowed


def both_reach(rise, b=B, h=H):
    """How long a piece along the bar both lights reach at this height above the table (mm)."""
    return max(0.0, (b["strip"] * (h - rise) - 2 * b["x"] * rise) / h)


def light_pose(azimuth, h=H, tilt=TILT):
    """Where a light's lens is (table coordinates: the camera's axis is x = y = 0, the table z = 0) and its axes as
    columns: picture columns, picture rows, lens axis. azimuth: degrees, from the camera toward the light."""
    a, b = math.radians(azimuth), math.radians(tilt)
    out = np.array([math.cos(a), math.sin(a), 0.0])
    down = np.array([0.0, 0.0, -1.0])
    axis = math.cos(b) * down - math.sin(b) * out          # tilted toward the camera
    top = -math.cos(b) * out - math.sin(b) * down           # the top of the picture points toward the camera
    rows = -top
    return bar(h, tilt)["x"] * out + (0, 0, h), np.stack([np.cross(rows, axis), rows, axis], 1)


def land(pose, u, v):
    """Where the light's picture point (column u, row v) lands on the table."""
    at, axes = pose
    d = axes @ np.array([(u - CX) / FX, (v - CY) / FY, 1.0])
    return at + d * (-at[2] / d[2])


def lit(azimuth):
    """The four corners of a light's picture on the table."""
    pose = light_pose(azimuth)
    return [land(pose, u, v)[:2] for u, v in ((0, 0), (WIDTH, 0), (WIDTH, HEIGHT), (0, HEIGHT))]


# ---------- the numbers ----------
def fmt(value, digits=0):
    return f"{value:.{digits}f}"


def numbers():
    cam, high = camera(), camera(HIGH, HIGH_LENS)
    n = {}
    n.update(H=fmt(H), tilt=fmt(TILT), lens=fmt(LENS), fnum=fmt(F_NUMBER, 1),
             fx=fmt(FX), fy=fmt(FY), cx=fmt(CX, 1), cy=fmt(CY, 1),
             near_off=fmt(NEAR_OFF, 2), far_off=fmt(FAR_OFF, 2), half_across=fmt(HALF_ACROSS, 2),
             left_across=fmt(math.degrees(math.atan(CX / FX)), 1),
             right_across=fmt(math.degrees(math.atan((WIDTH - CX) / FX)), 1),
             X=fmt(B["x"]), X1=fmt(B["x"], 1), strip=fmt(B["strip"]), strip1=fmt(B["strip"], 1),
             near=fmt(B["near"], 2), far=fmt(B["far"], 2), near1=fmt(B["near"], 1), far1=fmt(B["far"], 1),
             z_near=fmt(B["z_near"]), z_far=fmt(B["z_far"]), focus=fmt(B["focus"]),
             focus_pm=fmt((B["z_far"] - B["z_near"]) / 2), focus_pct=fmt(50 * (B["z_far"] - B["z_near"]) / B["focus"], 1),
             w_near=fmt(B["w_near"]), w_far=fmt(B["w_far"]), middle=fmt(B["middle"], 1), slant=fmt(B["slant"]),
             XH=fmt(B["x"] / H, 3), stripH=fmt(B["strip"] / H, 3), wnH=fmt(B["w_near"] / H, 3),
             wfH=fmt(B["w_far"] / H, 3), znH=fmt(B["z_near"] / H, 3), zfH=fmt(B["z_far"] / H, 3),
             focusH=fmt(B["focus"] / H, 3), tan_near=fmt(tan(B["near"]), 4), tan_far=fmt(tan(B["far"]), 4),
             strip_edge=fmt(B["strip"] / 2, 1), near_land=fmt(B["x"] - H * tan(B["near"]), 1),
             far_land=fmt(B["x"] - H * tan(B["far"]), 1),
             axis_land=fmt(B["x"] - H * tan(TILT), 1),
             centre_row_land=fmt(B["x"] - H * tan(TILT + off_axis(HEIGHT / 2)), 1),
             cam_long=fmt(cam["long"]), cam_short=fmt(cam["short"]), cam_pixel=fmt(cam["pixel"], 3),
             cam_fpx=fmt(cam["f_px"]), longH=fmt(cam["long"] / H, 3), shortH=fmt(cam["short"] / H, 3),
             cam_dof=fmt(cam["depth"]), cam_dof_half=fmt(cam["depth"] / 2), sensor_w=fmt(SENSOR[0] * PIXEL, 2),
             sensor_h=fmt(SENSOR[1] * PIXEL, 2), margin=fmt((cam["short"] - B["strip"]) / 2),
             high=fmt(HIGH), high_lens=fmt(HIGH_LENS), high_long=fmt(high["long"]), high_short=fmt(high["short"]),
             high_pixel=fmt(high["pixel"], 3))
    # stripes on the table and how much height one radian is
    edge = B["strip"] / 2
    for name, s in (("near", edge), ("mid", 0.0), ("far", -edge)):
        n[f"p_{name}"] = fmt(period(s), 2)
        n[f"rad_{name}"] = fmt(per_radian(s), 3)
        n[f"radhigh_{name}"] = fmt(per_radian(s, camera_at=HIGH), 3)
        assert abs(per_radian_traced(s) / per_radian(s) - 1) < 0.002, "the formula and the rays disagree"
    n["rows_per_wave"] = fmt(ROWS_PER_WAVE, 2)
    n["row_mm"] = fmt(period(0) / ROWS_PER_WAVE, 3)                    # mm on the table per light row, middle
    n["row_height"] = fmt(period(0) / ROWS_PER_WAVE * H / B["x"], 3)   # mm of height per light row, middle
    n["rad_per_row"] = fmt(2 * math.pi / ROWS_PER_WAVE, 3)
    n["shift_factor"] = fmt(B["x"] / H, 3)
    classic_p = CLASSIC_COLUMNS_PER_WAVE * CLASSIC_H / FX
    bases = [float(np.linalg.norm(LIGHT[k])) for k in ("T0", "T1")]
    n.update(classic_H=fmt(CLASSIC_H), classic_p=fmt(classic_p, 2), classic_cols=fmt(CLASSIC_COLUMNS_PER_WAVE),
             classic_b0=fmt(bases[0]), classic_b1=fmt(bases[1]),
             classic_rad0=fmt(classic_p * CLASSIC_H / (2 * math.pi * bases[0]), 3),
             classic_rad1=fmt(classic_p * CLASSIC_H / (2 * math.pi * bases[1]), 3),
             classic_row_height=fmt(CLASSIC_H / FX * CLASSIC_H / np.mean(bases), 3))
    # noise: one example
    sigma, modulation = 1.0, 50.0
    phase_noise = math.sqrt(2 / STEPS) * sigma / modulation
    n.update(noise_sigma=fmt(sigma), noise_b=fmt(modulation), noise_phase=fmt(phase_noise, 4),
             noise_one=fmt(1000 * phase_noise * per_radian(0), 1),
             noise_two=fmt(1000 * phase_noise * per_radian(0) / math.sqrt(2), 1),
             noise_four=fmt(1000 * phase_noise * per_radian(0) / 2, 1), steps=fmt(STEPS))
    # merging, mounting
    n.update(agree_mm=fmt(AGREE * H / cam["f_px"], 2), too_high_mm=fmt(H / 1500, 2),
             tilt_shift=fmt(H / math.cos(math.radians(B["middle"])) ** 2 * math.radians(1), 1),
             tilt_shift_near=fmt(H / math.cos(math.radians(B["near"])) ** 2 * math.radians(1), 1),
             tilt_shift_far=fmt(H / math.cos(math.radians(B["far"])) ** 2 * math.radians(1), 1),
             board=fmt(6.0 * H / 250), max_both=fmt(H * B["strip"] / (B["strip"] + 2 * B["x"])))
    rows = []
    for rise in (0, 5, 10, 20, 30, 50):
        one = B["strip"] * (H - rise) / H
        rows.append(f"<tr><td>{rise} mm</td><td>{one:.0f} mm</td><td>{B['x'] * rise / H:.1f} mm</td>"
                    f"<td>{both_reach(rise):.0f} mm</td><td>{camera()['short'] * (H - rise) / H:.0f} × "
                    f"{camera()['long'] * (H - rise) / H:.0f} mm</td></tr>")
    n["table_reach"] = "\n".join(rows)
    rows = []
    for t in (15, 18, 21, 24, 27):
        b = bar(H, t)
        rows.append(f"<tr{' class=\"mark\"' if t == TILT else ''}><td>{t}°</td><td>{b['x']:.0f} mm</td>"
                    f"<td>{b['middle']:.1f}°</td><td>{b['near']:.1f}° – {b['far']:.1f}°</td><td>{b['strip']:.0f} mm</td>"
                    f"<td>{per_radian(0, H, t):.3f}</td><td>{tan(b['near']):.2f} – {tan(b['far']):.2f}</td></tr>")
    n["table_tilts"] = "\n".join(rows)
    rows = []
    for lens in (6.0, 8.0, 12.0, 16.0):
        c = camera(H, lens)
        fits = "yes" if c["short"] >= B["strip"] and c["long"] >= B["w_near"] - 1 else (
            "the middle only" if c["short"] < B["strip"] else "yes")
        rows.append(f"<tr{' class=\"mark\"' if lens == LENS else ''}><td>{lens:.0f} mm</td><td>{c['long']:.0f} × "
                    f"{c['short']:.0f} mm</td><td>{c['pixel']:.3f} mm</td><td>{c['depth']:.0f} mm</td><td>{fits}</td></tr>")
    n["table_lenses"] = "\n".join(rows)
    rows = []
    for h in (200.0, 250.0, 300.0, 350.0):
        b, c = bar(h), camera(h)
        rows.append(f"<tr{' class=\"mark\"' if h == H else ''}><td>{h:.0f} mm</td><td>{b['x']:.0f} mm</td>"
                    f"<td>{b['strip']:.0f} mm</td><td>{b['w_near']:.0f} / {b['w_far']:.0f} mm</td>"
                    f"<td>{b['focus']:.0f} mm</td><td>{c['long']:.0f} × {c['short']:.0f} mm</td>"
                    f"<td>{c['pixel']:.3f} mm</td><td>{per_radian(0, h):.3f}</td><td>{6.0 * h / 250:.0f} mm</td></tr>")
    n["table_heights"] = "\n".join(rows)
    rows = []
    for rise in (1, 2, 5, 10):
        rows.append(f"<tr><td>{rise} mm</td>" + "".join(f"<td>{rise * tan(a):.1f} mm</td>" for a in
                                                        (B["near"], B["middle"], B["far"])) + "</tr>")
    n["table_shadow"] = "\n".join(rows)
    n["gap_near"] = fmt(8.5 * tan(B["near"]), 1)
    n["gap_far"] = fmt(8.5 * tan(B["far"]), 1)
    # smaller numbers of the text
    edge = B["strip"] / 2
    for name, s in (("near", edge), ("mid", 0.0), ("far", -edge)):     # the factor of (19), camera higher up
        n[f"fhigh_{name}"] = fmt((B["x"] - s) / H + s / HIGH, 3)
    n["high_at_lights"] = f"{high['long'] * (HIGH - H) / HIGH:.0f} × {high['short'] * (HIGH - H) / HIGH:.0f}"
    n["yaw_shift"] = fmt(B["x"] * math.radians(1), 1)                 # mm sideways per degree of turn about the vertical
    n["h5_near"], n["h5_far"] = fmt(5 * tan(B["near"])), fmt(5 * tan(B["far"]))    # strip ends, per 5 mm of height
    n["px5"] = fmt(5 / cam["pixel"])                                   # camera pixels in 5 mm on the table
    n["cam_edge"] = fmt(math.degrees(math.atan(cam["long"] / 2 / H)))
    n["cam_corner"] = fmt(math.degrees(math.atan(math.hypot(cam["long"], cam["short"]) / 2 / H)))
    n["board_w"], n["board_h"] = fmt(12 * 6.0 * H / 250), fmt(9 * 6.0 * H / 250)
    n["bar_len"] = fmt(50 * math.ceil((2 * B["x"] + 150) / 50))     # room for a bracket beyond each lens
    classic = (classic_p * CLASSIC_H / (2 * math.pi * bases[0]) + classic_p * CLASSIC_H / (2 * math.pi * bases[1])) / 2
    n["finer_pct"] = fmt(100 * (1 - per_radian(0) / classic))
    return n


# ---------- drawing ----------
INK, GREY, BLUE, AMBER, FILL, PART, BAR_GREY = "#1d1d1b", "#6b6a66", "#2563eb", "#b45309", "#fde68a", "#9aa3ad", "#b8bec7"
FONT = "font-family='Ubuntu Sans, Noto Sans, sans-serif'"
HALO = "paint-order='stroke' stroke='#ffffff' stroke-width='4' stroke-linejoin='round'"


def text(x, y, s, size=13, anchor="middle", color=INK, weight=400, rotate=None, halo=False):
    r = f" transform='rotate({rotate} {x:.1f} {y:.1f})'" if rotate is not None else ""
    return (f"<text x='{x:.1f}' y='{y:.1f}' font-size='{size}' text-anchor='{anchor}' fill='{color}' "
            f"font-weight='{weight}' {FONT}{' ' + HALO if halo else ''}{r}>{s}</text>")


def line(x1, y1, x2, y2, color=GREY, width=1.2, dash=None, extra=""):
    d = f" stroke-dasharray='{dash}'" if dash else ""
    return (f"<line x1='{x1:.1f}' y1='{y1:.1f}' x2='{x2:.1f}' y2='{y2:.1f}' stroke='{color}' stroke-width='{width}'"
            f"{d} {extra}/>")


def poly(points, fill="none", stroke="none", width=1.0, opacity=1.0, dash=None):
    d = f" stroke-dasharray='{dash}'" if dash else ""
    pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    return (f"<polygon points='{pts}' fill='{fill}' fill-opacity='{opacity}' stroke='{stroke}' "
            f"stroke-width='{width}'{d}/>")


def dim(x1, y1, x2, y2, color=GREY):
    return line(x1, y1, x2, y2, color, 1.3, extra="marker-start='url(#a)' marker-end='url(#a)'")


def arc(cx, cy, r, start, end, color=INK, width=1.5):
    """An arc around (cx, cy), from angle start to end (degrees, 0 = right, 90 = down on the page)."""
    a, b = math.radians(start), math.radians(end)
    large = 1 if abs(end - start) > 180 else 0
    sweep = 1 if end > start else 0
    return (f"<path d='M{cx + r * math.cos(a):.1f},{cy + r * math.sin(a):.1f} A{r},{r} 0 {large} {sweep} "
            f"{cx + r * math.cos(b):.1f},{cy + r * math.sin(b):.1f}' fill='none' stroke='{color}' stroke-width='{width}'/>")


def save(name, width, height, body, top=0, left=0):
    head = (f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='{left:.0f} {top:.0f} {width:.0f} {height:.0f}' width='{width:.0f}' "
            f"height='{height:.0f}'><defs><marker id='a' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' "
            f"markerHeight='7' orient='auto-start-reverse'><path d='M0,1 L9,5 L0,9 z' fill='{GREY}'/></marker>"
            "<pattern id='hatch' width='7' height='7' patternUnits='userSpaceOnUse' patternTransform='rotate(45)'>"
            f"<line x1='0' y1='0' x2='0' y2='7' stroke='{AMBER}' stroke-width='1.6' opacity='0.55'/></pattern></defs>")
    with open(OUT + f"fig/{name}.svg", "w", encoding="utf-8") as f:
        f.write(head + "\n".join(body) + "</svg>")


def light_body(x, y, angle, scale, name=None, label_dx=0):
    """A light seen from the side: its lens at (x, y) on the page, its axis turned by angle (degrees, clockwise from
    straight down)."""
    s = scale
    g = (f"<g transform='translate({x:.1f},{y:.1f}) rotate({angle:.2f})'>"
         f"<rect x='{-17 * s:.1f}' y='{-66 * s:.1f}' width='{34 * s:.1f}' height='{56 * s:.1f}' rx='{4 * s:.1f}' fill='#2b303a'/>"
         f"<rect x='{-9 * s:.1f}' y='{-12 * s:.1f}' width='{18 * s:.1f}' height='{12 * s:.1f}' rx='{2 * s:.1f}' fill='#111827'/>"
         "</g>")
    return g


def camera_body(x, y, scale):
    s = scale
    return (f"<rect x='{x - 14.5 * s:.1f}' y='{y - 64 * s:.1f}' width='{29 * s:.1f}' height='{42 * s:.1f}' rx='{3 * s:.1f}' "
            f"fill='#5b6470'/><rect x='{x - 10 * s:.1f}' y='{y - 22 * s:.1f}' width='{20 * s:.1f}' height='{22 * s:.1f}' "
            f"rx='{2 * s:.1f}' fill='#3f4652'/>")


def side_view():
    """The bar from the front: camera in the middle, a light on each side."""
    s, left, top = 1.5, -(B["x"] + 92), H + 150
    X = lambda x: (x - left) * s
    Y = lambda z: (top - z) * s
    width, height = 2 * (B["x"] + 92) * s, (top + 40) * s
    body = [f"<rect x='0' y='{Y(0):.1f}' width='{width:.1f}' height='{12 * s:.1f}' fill='#e7e5df'/>",
            line(0, Y(0), width, Y(0), INK, 2)]
    camera_half = camera()["short"] / 2
    near_land, far_land = B["x"] - H * tan(B["near"]), B["x"] - H * tan(B["far"])
    for side in (1, -1):
        lx = side * B["x"]
        body.append(poly([(X(lx), Y(H)), (X(side * near_land), Y(0)), (X(side * far_land), Y(0))], FILL, opacity=0.55))
    for side in (1, -1):
        lx = side * B["x"]
        body.append(poly([(X(lx), Y(H)), (X(side * near_land), Y(0)), (X(side * far_land), Y(0))], "none", AMBER, 1, 0.9))
    both = (min(-far_land, near_land), max(far_land, -near_land))
    body.append(f"<rect x='{X(-both[0]):.1f}' y='{Y(0) - 5:.1f}' width='{(2 * both[0]) * s:.1f}' height='5' fill='{AMBER}'/>")
    for edge in (-camera_half, camera_half):                       # the camera's view, along the bar
        body.append(line(X(0), Y(H), X(edge), Y(0), BLUE, 1.2, "5 4"))
    for side in (1, -1):
        lx = side * B["x"]
        # the lens axis, the ray to the middle and the angles
        end = (lx - side * H * tan(TILT), 0)
        body.append(line(X(lx), Y(H), X(end[0]), Y(0), INK, 1, "8 3 2 3"))
        body.append(line(X(lx), Y(H), X(0), Y(0), "#92400e", 1, "2 3"))
        body.append(line(X(lx), Y(H + 8), X(lx), Y(H - 92), GREY, 1, "3 3"))
        r = 70 * s
        a0, a1 = (90, 90 + TILT) if side > 0 else (90 - TILT, 90)
        body.append(arc(X(lx), Y(H), r, a0, a1))
        mid = math.radians(90 + side * TILT / 2)
        body.append(text(X(lx) + (r + 16) * math.cos(mid), Y(H) + (r + 16) * math.sin(mid) + 4, f"{TILT:.0f}°", 13,
                         "middle", INK, 700, halo=True))
        body.append(light_body(X(lx), Y(H), side * TILT, s))
        body.append(text(X(lx), Y(H + 104), f"Light {1 if side > 0 else 2}", 14, "middle", INK, 700))
    # the middle ray's angle at the table
    body.append(arc(X(0), Y(0), 46 * s, -90, -90 + B["middle"], "#92400e", 1.4))
    body.append(text(X(0) + 30 * s, Y(0) - 58 * s, f"{B['middle']:.1f}°", 12, "start", "#92400e", 700, halo=True))
    body.append(line(X(0), Y(0), X(0), Y(70), GREY, 1, "3 3"))
    # the bar and the camera
    body.append(f"<rect x='{X(-B['x'] - 40):.1f}' y='{Y(H + 86):.1f}' width='{(2 * B['x'] + 80) * s:.1f}' "
                f"height='{14 * s:.1f}' rx='3' fill='{BAR_GREY}'/>")
    for x in (-B["x"], 0, B["x"]):
        body.append(line(X(x), Y(H + 72), X(x), Y(H + 64 if x else H + 64), "#7b828c", 3))
    body.append(camera_body(X(0), Y(H), s))
    body.append(text(X(0) + 26 * s, Y(H + 48), "Camera", 14, "start", INK, 700))
    body.append(text(X(0) + 26 * s, Y(H + 48) + 16, f"{LENS:.0f} mm lens", 12, "start", GREY))
    body.append(text(X(B["x"] + 40) - 6, Y(H + 86) - 8, "bar", 12, "end", GREY))
    # dimensions
    body.append(line(X(-B["x"] - 80), Y(H), X(-B["x"] - 18), Y(H), GREY, 1, "3 3"))
    body.append(dim(X(-B["x"] - 74), Y(H), X(-B["x"] - 74), Y(0)))
    body.append(text(X(-B["x"] - 74) - 9, Y(H / 2), f"{H:.0f} mm", 14, "middle", INK, 700, -90))
    body.append(text(X(-B["x"] - 74) + 16, Y(H / 2), "lens height above the table", 11.5, "middle", GREY, 400, -90))
    yd = Y(H + 132)
    for x in (-B["x"], 0, B["x"]):
        body.append(line(X(x), Y(H + 138), X(x), Y(H + 116 if x else H + 102), GREY, 1, "3 3"))
    for a, b in ((0, B["x"]), (-B["x"], 0)):
        body.append(dim(X(a), yd, X(b), yd))
        body.append(text(X((a + b) / 2), yd - 7, f"{B['x']:.1f} mm", 14, "middle", INK, 700))
    body.append(dim(X(-both[0]), Y(0) + 26, X(both[0]), Y(0) + 26))
    body.append(text(X(0), Y(0) + 46, f"both lights: {B['strip']:.0f} mm along the bar · camera sees {2 * camera_half:.0f} mm",
                     13, "middle", INK, 700))
    ax = B["x"] - (H * 0.45) * tan(TILT)
    body.append(text(X(ax) + 8, Y(H * 0.55), "lens axis", 11, "start", INK, 400, None, True))
    save("bar_side", width, height, body)


def top_view(name, azimuths, extent, scale):
    """The lit areas on the table, seen from above."""
    s = scale
    X = lambda x: (x + extent[0]) * s
    Y = lambda y: (extent[1] - y) * s
    width, height = 2 * extent[0] * s, 2 * extent[1] * s
    body = [f"<rect x='0' y='0' width='{width:.1f}' height='{height:.1f}' fill='#f4f3ef'/>"]
    shapes = [lit(a) for a in azimuths]
    for corners in shapes:
        body.append(poly([(X(x), Y(y)) for x, y in corners], FILL, opacity=0.5))
    for corners in shapes:
        body.append(poly([(X(x), Y(y)) for x, y in corners], "none", AMBER, 1.2))
    half = B["strip"] / 2
    if len(azimuths) == 4:
        body.append(poly([(X(-half), Y(-half)), (X(half), Y(-half)), (X(half), Y(half)), (X(-half), Y(half))],
                         "url(#hatch)", AMBER, 1.6))
    else:
        reach = min(B["w_near"], B["w_far"]) / 2
        body.append(poly([(X(-half), Y(-reach)), (X(half), Y(-reach)), (X(half), Y(reach)), (X(-half), Y(reach))],
                         "url(#hatch)", AMBER, 1.6))
    cam = camera()
    body.append(poly([(X(-cam["short"] / 2), Y(-cam["long"] / 2)), (X(cam["short"] / 2), Y(-cam["long"] / 2)),
                      (X(cam["short"] / 2), Y(cam["long"] / 2)), (X(-cam["short"] / 2), Y(cam["long"] / 2))],
                     "none", BLUE, 1.6, 1, "6 4"))
    for k, a in enumerate(azimuths):
        at = light_pose(a)[0]
        out = np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
        bars = [(a % 180) == 0]
        body.append(line(X(0), Y(0), X(at[0]), Y(at[1]), BAR_GREY, 14 * s, extra="stroke-linecap='round' opacity='0.55'"))
        c = (X(at[0]), Y(at[1]))
        body.append(f"<g transform='translate({c[0]:.1f},{c[1]:.1f}) rotate({-a:.1f})'>"
                    f"<rect x='{-6 * s:.1f}' y='{-17 * s:.1f}' width='{56 * s:.1f}' height='{34 * s:.1f}' rx='4' fill='#2b303a'/>"
                    f"<circle cx='0' cy='0' r='{6 * s:.1f}' fill='#111827' stroke='#e5e7eb' stroke-width='1'/></g>")
        tx, ty = at[:2] + out * (84 if a % 180 == 0 else 72)
        body.append(text(X(tx), Y(ty) + 5, f"Light {k + 1}", 13, "middle", INK, 700, None, True))
        del bars
    body.append(f"<rect x='{X(-14.5):.1f}' y='{Y(14.5):.1f}' width='{29 * s:.1f}' height='{29 * s:.1f}' rx='3' fill='#5b6470'/>")
    body.append(f"<circle cx='{X(0):.1f}' cy='{Y(0):.1f}' r='{8 * s:.1f}' fill='#3f4652' stroke='#e5e7eb' stroke-width='1'/>")
    return body, X, Y, width, height


def bar_top():
    extent = (B["x"] + 112, max(B["w_far"], camera()["long"]) / 2 + 34)
    body, X, Y, width, height = top_view("bar_top", (0, 180), extent, 1.45)
    cam, half = camera(), B["strip"] / 2
    reach = min(B["w_near"], B["w_far"]) / 2
    yb = Y(-extent[1]) - 14
    body.append(dim(X(-half), yb, X(half), yb))
    body.append(text(X(0), yb - 6, f"{B['strip']:.0f} mm: both lights", 13, "middle", INK, 700, None, True))
    body.append(dim(X(-cam["short"] / 2), Y(cam["long"] / 2) - 12, X(cam["short"] / 2), Y(cam["long"] / 2) - 12, BLUE))
    body.append(text(X(0), Y(cam["long"] / 2) - 18, f"camera {cam['short']:.0f} mm", 12, "middle", BLUE, 700, None, True))
    xr = X(cam["short"] / 2) + 16
    body.append(dim(xr, Y(cam["long"] / 2), xr, Y(-cam["long"] / 2), BLUE))
    body.append(text(xr + 13, Y(0) - 30, f"camera {cam['long']:.0f} mm", 12, "middle", BLUE, 700, -90, True))
    xl = X(-half) - 16
    body.append(dim(xl, Y(reach), xl, Y(-reach)))
    body.append(text(xl - 8, Y(0) + 40, f"{2 * reach:.0f} mm", 13, "middle", INK, 700, -90, True))
    body.append(text(X(-extent[0]) + 6, Y(extent[1]) + 16, "seen from above", 12, "start", GREY))
    save("bar_top", width, height + 30, body, -30)


def cross_top():
    extent = (B["x"] + 112, B["x"] + 98)
    body, X, Y, width, height = top_view("cross_top", (0, 180, 90, 270), extent, 1.2)
    half = B["strip"] / 2
    body.append(dim(X(-half), Y(-half) + 16, X(half), Y(-half) + 16))
    body.append(text(X(half) + 40, Y(-half) + 50, f"{B['strip']:.0f} × {B['strip']:.0f} mm:", 13, "start", INK, 700,
                     None, True))
    body.append(text(X(half) + 40, Y(-half) + 66, "all 4 lights", 13, "start", INK, 700, None, True))
    body.append(text(X(-extent[0]) + 6, Y(extent[1]) + 16, "seen from above", 12, "start", GREY))
    save("cross_top", width, height, body)


def light_picture():
    """Why the light is turned so: its picture leaves the lens on one side of the axis."""
    s = 1.0
    body = []
    # left: the light standing as usual, lens to the right
    ox, oy = 70, 150
    body.append(f"<g transform='translate({ox},{oy}) rotate(-90)'>" + light_body(0, 0, 0, s * 1.3)[len("<g transform='translate(0.0,0.0) rotate(0.00)'>"):])
    reach = 330
    up = [(ox + reach, oy - reach * tan(NEAR_OFF)), (ox + reach, oy - reach * tan(FAR_OFF))]
    body.append(poly([(ox, oy), *up], FILL, AMBER, 1, 0.8))
    body.append(line(ox, oy, ox + reach + 30, oy, INK, 1, "8 3 2 3"))
    body.append(line(ox + reach, oy - reach * tan(FAR_OFF) - 6, ox + reach, oy + 40, INK, 1.6))
    body.append(text(ox + reach + 6, oy + 34, "wall", 11, "start", GREY))
    body.append(text(ox + reach - 6, oy - reach * tan(FAR_OFF) / 2 + 4, "picture", 12, "end", AMBER, 700))
    body.append(text(ox + 150, oy + 18, "lens axis", 11, "middle", INK))
    body.append(arc(ox, oy, 120, -FAR_OFF, 0, INK, 1.3))
    body.append(text(ox + 128, oy - 22, f"{FAR_OFF:.1f}°", 12, "start", INK, 700))
    body.append(text(ox + 128, oy - 4, f"{NEAR_OFF:.2f}°", 11, "start", GREY))
    body.append(text(20, 26, "On a table: the picture is above the lens axis", 13, "start", INK, 700))
    body.append(text(20, 44, f"rows from {NEAR_OFF:.2f}° to {FAR_OFF:.1f}° above it, ±{HALF_ACROSS:.1f}° to the sides",
                     12, "start", GREY))
    # right: on the bar, turned down and tilted toward the camera
    bx, by, k = 760, 76, 0.62
    body.append(text(470, 26, "On the bar: lens down, tilted toward the camera,", 13, "start", INK, 700))
    body.append(text(470, 44, "the top of the picture toward the camera", 13, "start", INK, 700))
    fall = H * k
    near_x, far_x = bx - fall * tan(B["near"]), bx - fall * tan(B["far"])
    body.append(poly([(bx, by + 30), (near_x, by + 30 + fall), (far_x, by + 30 + fall)], FILL, AMBER, 1, 0.8))
    body.append(line(bx, by + 30, bx - fall * tan(TILT), by + 30 + fall, INK, 1, "8 3 2 3"))
    body.append(line(bx, by + 22, bx, by + 30 + fall, GREY, 1, "3 3"))
    body.append(light_body(bx, by + 30, TILT, 0.8))
    body.append(line(500, by + 30 + fall, 830, by + 30 + fall, INK, 2))
    cx = bx - B["x"] * k
    body.append(camera_body(cx, by + 30, 0.8))
    body.append(line(cx, by + 30, cx, by + 30 + fall, BLUE, 1, "5 4"))
    body.append(text(cx - 18, by + 30 - 30, "camera", 11, "end", BLUE, 700))
    body.append(text(bx + 30, by + 30 - 8, "light", 11, "start", INK, 700))
    body.append(arc(bx, by + 30, 60, 90, 90 + TILT))
    body.append(text(bx - 6, by + 30 + 78, f"{TILT:.0f}°", 12, "end", INK, 700, None, True))
    body.append(text((near_x + far_x) / 2, by + 30 + fall + 18, f"{B['near']:.1f}° to {B['far']:.1f}° from straight down",
                     11, "middle", AMBER, 700))
    save("light_picture", 850, 290, body)


def triangulation():
    """A height h moves the stripes that a camera pixel sees by X h / (H - h)."""
    s, rise, look = 1.55, 62.0, 42.0
    left, top = -70, H + 78
    X = lambda x: (x - left) * s
    Y = lambda z: (top - z) * s
    seen = (look * (1 - rise / H), rise)
    lands = B["x"] + (seen[0] - B["x"]) * H / (H - rise)
    body = [f"<rect x='0' y='{Y(0):.1f}' width='{(B['x'] + 60 - left) * s:.1f}' height='10' fill='#e7e5df'/>",
            line(0, Y(0), (B["x"] + 60 - left) * s, Y(0), INK, 2)]
    body.append(f"<rect x='{X(seen[0] - 38):.1f}' y='{Y(rise):.1f}' width='{60 * s:.1f}' height='{rise * s:.1f}' fill='#d6dae0' "
                f"stroke='{INK}' stroke-width='1.2'/>")
    body.append(line(X(0), Y(H), X(seen[0]), Y(rise), BLUE, 1.8))
    body.append(line(X(seen[0]), Y(rise), X(look), Y(0), BLUE, 1.4, "5 4"))
    body.append(line(X(B["x"]), Y(H), X(seen[0]), Y(rise), AMBER, 1.8))
    body.append(line(X(seen[0]), Y(rise), X(lands), Y(0), AMBER, 1.4, "5 4"))
    body.append(f"<circle cx='{X(seen[0]):.1f}' cy='{Y(rise):.1f}' r='4' fill='{INK}'/>")
    body.append(text(X(seen[0]) + 8, Y(rise) - 8, "P", 14, "start", INK, 700, None, True))
    body.append(camera_body(X(0), Y(H), s * 0.9))
    body.append(light_body(X(B["x"]), Y(H), TILT, s * 0.9))
    body.append(text(X(0) - 30, Y(H) - 30, "camera C", 13, "end", BLUE, 700))
    body.append(text(X(B["x"]) + 52, Y(H) - 10, "light L", 13, "start", AMBER, 700))
    body.append(dim(X(0), Y(H), X(B["x"]), Y(H)))
    body.append(text(X(B["x"] / 2), Y(H) - 8, "X", 15, "middle", INK, 700))
    body.append(dim(X(-48), Y(H), X(-48), Y(0)))
    body.append(text(X(-48) - 9, Y(H / 2), "H", 15, "middle", INK, 700))
    body.append(dim(X(seen[0] + 34), Y(rise), X(seen[0] + 34), Y(0)))
    body.append(text(X(seen[0] + 34) + 9, Y(rise / 2) + 5, "h", 15, "start", INK, 700, None, True))
    body.append(dim(X(lands), Y(0) + 24, X(look), Y(0) + 24))
    body.append(text(X((lands + look) / 2), Y(0) + 44, "Δx", 15, "middle", INK, 700))
    body.append(text(X(look) + 6, Y(0) - 8, "x", 13, "start", BLUE, 700, None, True))
    body.append(text(X(B["x"] + 50), Y(rise + 40), "Δx = X · h / (H − h)", 15, "end", INK, 700))
    body.append(text(X(B["x"] + 50), Y(rise + 40) + 20, "h = H · Δx / (X + Δx)", 15, "end", INK, 700))
    save("triangulation", (B["x"] + 75 - left) * s, (top + 34) * s, body)


def phase_figure():
    """The three stripe sets along the rows of the light: what each picture shows, and the phase it gives."""
    width, left, right = 690, 120, 652
    span = right - left
    body = []
    y = 14
    for count, steps in P.SCAN_ROWS:
        values = [127 + 102 * math.cos(2 * math.pi * count * i / HEIGHT) for i in range(HEIGHT)]
        step = span / HEIGHT
        for i in range(0, HEIGHT, 2):
            g = int(round((values[i] + values[min(i + 1, HEIGHT - 1)]) / 2))
            body.append(f"<rect x='{left + i * step:.2f}' y='{y:.1f}' width='{2 * step + 0.4:.2f}' height='14' "
                        f"fill='rgb({g},{g},{g})'/>")
        body.append(f"<rect x='{left}' y='{y}' width='{span}' height='14' fill='none' stroke='#94a3b8' stroke-width='0.8'/>")
        top, bottom = y + 22, y + 64
        points = []
        for i in range(HEIGHT + 1):
            phase = (count * i / HEIGHT) % 1.0
            if i and phase < (count * (i - 1) / HEIGHT) % 1.0:
                points.append(None)
            points.append((left + i * step, bottom - phase * (bottom - top)))
        path, pen = [], "M"
        for p in points:
            if p is None:
                pen = "M"
                continue
            path.append(f"{pen}{p[0]:.1f},{p[1]:.1f}")
            pen = "L"
        body.append(line(left, bottom, right, bottom, "#cbd5e1", 1))
        body.append(line(left, top, right, top, "#e2e8f0", 1, "2 3"))
        body.append(f"<path d='{' '.join(path)}' fill='none' stroke='{BLUE}' stroke-width='1.3'/>")
        body.append(text(left - 10, y + 11, f"{count} wave{'s' * (count > 1)}", 12, "end", INK, 700))
        body.append(text(left - 10, y + 30, f"{steps} pictures", 11, "end", GREY))
        body.append(text(left - 10, bottom - 2, "phase", 11, "end", BLUE))
        body.append(text(right + 5, top + 4, "2π", 10, "start", GREY))
        body.append(text(right + 5, bottom + 3, "0", 10, "start", GREY))
        y = bottom + 18
    body.append(text(left, y + 4, "row 0 (top of the picture)", 11, "start", GREY))
    body.append(text(right, y + 4, f"row {HEIGHT}", 11, "end", GREY))
    save("phase", width, y + 14, body)


def shadow_figure():
    """Shadows of a part, and when the floor of a gap is lit."""
    body, s = [], 4.2
    # a: one part and its shadow
    ox, oy, h = 40, 150, 22.0
    theta = B["middle"]
    body.append(line(ox - 20, oy, ox + 150, oy, INK, 2))
    body.append(f"<rect x='{ox + 70:.1f}' y='{oy - h * s / 2:.1f}' width='40' height='{h * s / 2:.1f}' fill='#d6dae0' stroke='{INK}'/>")
    top_x, top_y = ox + 70, oy - h * s / 2
    length = h * s / 2 * tan(theta)
    body.append(line(top_x + 70 * tan(theta), top_y - 70, top_x - length, oy, AMBER, 1.6))
    body.append(f"<rect x='{top_x - length:.1f}' y='{oy - 4}' width='{length:.1f}' height='4' fill='#334155'/>")
    body.append(dim(top_x - length, oy + 14, top_x, oy + 14))
    body.append(text(top_x - length / 2, oy + 32, "s = h · tan θ", 13, "middle", INK, 700))
    body.append(dim(top_x + 52, oy, top_x + 52, top_y))
    body.append(text(top_x + 60, (oy + top_y) / 2 + 5, "h", 14, "start", INK, 700))
    body.append(line(top_x + 70 * tan(theta), top_y - 70, top_x + 70 * tan(theta), top_y - 20, GREY, 1, "3 3"))
    body.append(arc(top_x + 70 * tan(theta), top_y - 70, 30, 90, 90 + theta, INK, 1.2))
    body.append(text(top_x + 70 * tan(theta) - 4, top_y - 22, "θ", 13, "end", INK, 700))
    body.append(text(ox - 20, 22, "a  A part and its shadow", 13, "start", INK, 700))
    # b: a gap between two parts
    gx, w = 300, 18.0
    body.append(line(gx - 10, oy, gx + 200, oy, INK, 2))
    body.append(f"<rect x='{gx + 20}' y='{oy - h * s / 2:.1f}' width='60' height='{h * s / 2:.1f}' fill='#d6dae0' stroke='{INK}'/>")
    body.append(f"<rect x='{gx + 80 + w * s / 2:.1f}' y='{oy - h * s / 2:.1f}' width='60' height='{h * s / 2:.1f}' "
                f"fill='#d6dae0' stroke='{INK}'/>")
    edge = gx + 80 + w * s / 2
    shade = min(w * s / 2, h * s / 2 * tan(theta))
    body.append(line(edge + 70 * tan(theta), oy - h * s / 2 - 70, edge - shade, oy, AMBER, 1.6))
    body.append(f"<rect x='{gx + 80:.1f}' y='{oy - 4}' width='{w * s / 2 - shade:.1f}' height='4' fill='{AMBER}'/>")
    body.append(f"<rect x='{edge - shade:.1f}' y='{oy - 4}' width='{shade:.1f}' height='4' fill='#334155'/>")
    body.append(dim(gx + 80, oy + 14, edge, oy + 14))
    body.append(text((gx + 80 + edge) / 2, oy + 32, "w", 14, "middle", INK, 700))
    body.append(text(gx - 10, 22, "b  A gap: its floor is lit if w > h · tan θ", 13, "start", INK, 700))
    # c: seen from above
    cx, cy = 600, 96
    body.append(text(cx - 60, 22, "c  Seen from above", 13, "start", INK, 700))
    for dx in (-26, 26):
        body.append(f"<rect x='{cx + dx - 8:.1f}' y='{cy - 46:.1f}' width='16' height='92' fill='#d6dae0' stroke='{INK}'/>")
    body.append(f"<rect x='{cx - 18:.1f}' y='{cy - 46:.1f}' width='36' height='92' fill='{FILL}' fill-opacity='0.8'/>")
    body.append(line(cx, cy - 74, cx, cy - 50, AMBER, 2.2, extra="marker-end='url(#a)'"))
    body.append(line(cx, cy + 74, cx, cy + 50, AMBER, 2.2, extra="marker-end='url(#a)'"))
    body.append(text(cx + 46, cy - 8, "light along", 11, "start", INK, 700))
    body.append(text(cx + 46, cy + 7, "the gap: lit", 11, "start", INK, 700))
    body.append(line(cx - 84, cy, cx - 42, cy, AMBER, 2.2, extra="marker-end='url(#a)'"))
    body.append(text(cx - 64, cy - 12, "across:", 11, "middle", GREY))
    body.append(text(cx - 64, cy + 20, "see b", 11, "middle", GREY))
    save("shadow", 740, 190, body)


def wiring():
    body = []
    body.append(text(20, 22, "Fast scans only. The normal scan needs no wire.", 13, "start", INK, 700))
    ys = (70, 150, 230, 310)
    node_x, cam_x = 380, 520
    for k, y in enumerate(ys):
        dash = "" if k < 2 else " stroke-dasharray='5 4'"
        body.append(f"<rect x='30' y='{y - 26}' width='150' height='52' rx='7' fill='{'#2b303a' if k < 2 else '#eef0f3'}'"
                    f"{' stroke=\"#9aa3ad\"' if k >= 2 else ''}{dash}/>")
        body.append(text(105, y - 4, f"Light {k + 1}", 14, "middle", "#ffffff" if k < 2 else GREY, 700))
        body.append(text(105, y + 13, "trigger out (J5)", 11, "middle", "#cbd5e1" if k < 2 else GREY))
        colour = INK if k < 2 else "#9aa3ad"
        body.append(line(180, y - 8, 262, y - 8, colour, 1.6))
        # the diode: a triangle pointing right and a bar
        body.append(poly([(262, y - 18), (262, y + 2), (282, y - 8)], colour, colour, 1))
        body.append(line(283, y - 19, 283, y + 3, colour, 2.2))
        body.append(line(283, y - 8, node_x, y - 8, colour, 1.6))
        body.append(line(180, y + 12, node_x + 40, y + 12, colour, 1.2, "6 3"))
        body.append(f"<circle cx='{node_x}' cy='{y - 8}' r='3' fill='{INK}'/>")
        body.append(f"<circle cx='{node_x + 40}' cy='{y + 12}' r='3' fill='{INK}'/>")
    body.append(line(node_x, ys[0] - 8, node_x, ys[-1] - 8, INK, 1.6))
    body.append(line(node_x + 40, ys[0] + 12, node_x + 40, ys[-1] + 12, INK, 1.2, "6 3"))
    body.append(line(node_x, ys[0] - 8, cam_x, ys[0] - 8, INK, 1.6))
    body.append(line(node_x + 40, ys[0] + 12, cam_x, ys[0] + 12, INK, 1.2, "6 3"))
    body.append(f"<rect x='{cam_x}' y='{ys[0] - 40}' width='160' height='92' rx='7' fill='#5b6470'/>")
    body.append(text(cam_x + 80, ys[0] - 18, "Camera", 14, "middle", "#ffffff", 700))
    body.append(text(cam_x + 12, ys[0] - 4, "Line 1 in (+)", 11, "start", "#e5e7eb"))
    body.append(text(cam_x + 12, ys[0] + 16, "I/O ground (−)", 11, "start", "#e5e7eb"))
    body.append(text(cam_x + 80, ys[0] + 40, "6-pin I/O plug", 11, "middle", "#cbd5e1"))
    body.append(text(222, ys[0] - 28, "Schottky diode", 11, "middle", GREY))
    body.append(text(300, ys[1] + 34, "ground", 11, "middle", GREY))
    body.append(text(cam_x, ys[2] - 10, "Only one light plays at a time:", 12, "start", INK, 700))
    body.append(text(cam_x, ys[2] + 8, "the diodes let each one reach", 12, "start", INK))
    body.append(text(cam_x, ys[2] + 26, "the camera, and keep them from", 12, "start", INK))
    body.append(text(cam_x, ys[2] + 44, "pushing into each other.", 12, "start", INK))
    body.append(text(cam_x, ys[3] + 6, "Lights 3 and 4: the same, later.", 12, "start", GREY))
    save("wiring", 700, 345, body)


def cover():
    """The bar with its camera and two lights, at a slant from above."""
    az, el = math.radians(-32), math.radians(24)

    seen = []

    def p(x, y, z):
        xr, yr = math.cos(az) * x - math.sin(az) * y, math.sin(az) * x + math.cos(az) * y
        q = 1.45 * xr, -1.45 * (yr * math.sin(el) + z * math.cos(el))
        seen.append(q)
        return q
    body = []
    table = [p(-230, -150, 0), p(230, -150, 0), p(230, 150, 0), p(-230, 150, 0)]
    body.append(poly(table, "#eeede8", "#c9c6bd", 1))
    for a in (0, 180):
        corners = lit(a)
        body.append(poly([p(x, y, 0) for x, y in corners], FILL, opacity=0.55))
    for a in (0, 180):
        corners = lit(a)
        body.append(poly([p(x, y, 0) for x, y in corners], "none", AMBER, 1.1))
    cam = camera()
    body.append(poly([p(-cam["short"] / 2, -cam["long"] / 2, 0), p(cam["short"] / 2, -cam["long"] / 2, 0),
                      p(cam["short"] / 2, cam["long"] / 2, 0), p(-cam["short"] / 2, cam["long"] / 2, 0)],
                     "none", BLUE, 1.4, 1, "6 4"))
    # a small board on the table
    body.append(poly([p(-40, -30, 0), p(40, -30, 0), p(40, 30, 0), p(-40, 30, 0)], "#3f7d4e", "#2f5d3a", 1))
    for x, y, w, d, hgt in ((-20, -8, 14, 10, 6), (12, 6, 10, 16, 9), (-6, 16, 8, 6, 4), (22, -16, 8, 8, 3)):
        top = [p(x, y, hgt), p(x + w, y, hgt), p(x + w, y + d, hgt), p(x, y + d, hgt)]
        body.append(poly([p(x, y, 0), p(x + w, y, 0), p(x + w, y, hgt), p(x, y, hgt)], "#3a3f47"))
        body.append(poly([p(x + w, y, 0), p(x + w, y + d, 0), p(x + w, y + d, hgt), p(x + w, y, hgt)], "#2b2f35"))
        body.append(poly(top, "#545b66"))
    # light fans: from the lens to the corners
    for a in (0, 180):
        at = light_pose(a)[0]
        corners = lit(a)
        lens = p(*at)
        for i in range(4):
            q1, q2 = corners[i], corners[(i + 1) % 4]
            body.append(poly([lens, p(q1[0], q1[1], 0), p(q2[0], q2[1], 0)], FILL, opacity=0.12))
        for q in corners:
            body.append(line(*lens, *p(q[0], q[1], 0), AMBER, 0.8, "4 3"))
    # the bar, the camera, the lights
    bar_ends = (p(-B["x"] - 40, 0, H + 70), p(B["x"] + 40, 0, H + 70))
    body.append(line(*bar_ends[0], *bar_ends[1], "#8d949e", 13, extra="stroke-linecap='round'"))
    body.append(line(*bar_ends[0], *bar_ends[1], "#b8bec7", 7, extra="stroke-linecap='round'"))
    for x in (-B["x"], 0, B["x"]):
        body.append(line(*p(x, 0, H + 64), *p(x, 0, H + 30), "#7b828c", 3))
    c0, c1 = p(0, 0, H + 40), p(0, 0, H)
    body.append(f"<rect x='{c0[0] - 15:.1f}' y='{c0[1] - 6:.1f}' width='30' height='38' rx='3' fill='#5b6470'/>")
    body.append(f"<rect x='{c1[0] - 9:.1f}' y='{c1[1] - 18:.1f}' width='18' height='18' rx='2' fill='#3f4652'/>")
    for a, name in ((0, "Light 1"), (180, "Light 2")):
        at = light_pose(a)[0]
        q = p(*at)
        side = 1 if a == 0 else -1
        body.append(f"<g transform='translate({q[0]:.1f},{q[1]:.1f}) rotate({side * 21:.1f})'>"
                    "<rect x='-17' y='-58' width='34' height='52' rx='4' fill='#2b303a'/>"
                    "<rect x='-9' y='-8' width='18' height='10' rx='2' fill='#111827'/></g>")
        body.append(text(q[0] + side * 62, q[1] - 30, name, 14, "middle", INK, 700, None, True))
    body.append(text(c0[0] + 26, c0[1] + 4, "Camera", 14, "start", INK, 700, None, True))
    xs, ys = [q[0] for q in seen], [q[1] for q in seen]
    x0, y0 = min(xs) - 60, min(ys) - 70
    save("cover", max(xs) + 60 - x0, max(ys) + 20 - y0, body, y0, x0)


def volume():
    """Where both lights reach: in the plane of the bar, close to the table."""
    s, left, top = 3.0, -80, 80
    X = lambda x: (x - left) * s
    Y = lambda z: (top - z) * s
    width, height = 160 * s, (top + 14) * s
    near_land, far_land = B["x"] - H * tan(B["near"]), B["x"] - H * tan(B["far"])
    body = []

    def wedge(side):
        lx = side * B["x"]
        pts = []
        for z in (0, top):
            for land_x in (near_land, far_land):
                pts.append((lx + (side * land_x - lx) * (H - z) / H, z))
        a, b, c, d = pts
        return [(X(a[0]), Y(a[1])), (X(b[0]), Y(b[1])), (X(d[0]), Y(d[1])), (X(c[0]), Y(c[1]))]
    for side in (1, -1):
        body.append(poly(wedge(side), FILL, AMBER, 1, 0.45))
    top_both = H * B["strip"] / (B["strip"] + 2 * B["x"])
    half = B["strip"] / 2
    body.append(poly([(X(-half), Y(0)), (X(half), Y(0)), (X(0), Y(top_both))], "url(#hatch)", AMBER, 1.8))
    body.append(line(0, Y(0), width, Y(0), INK, 2))
    for z in (10, 20, 30):
        body.append(line(X(-78), Y(z), X(78), Y(z), "#cbd5e1", 0.8, "2 3"))
        body.append(text(X(-79), Y(z) + 4, f"{z} mm", 10, "start", GREY))
    body.append(text(X(0), Y(top_both / 3) + 4, "both lights", 12, "middle", INK, 700, None, True))
    body.append(text(X(0), Y(top_both) - 8, f"up to {top_both:.0f} mm", 11, "middle", INK, 700, None, True))
    body.append(text(X(70), Y(top - 8), "light 1 →", 11, "end", AMBER, 700))
    body.append(text(X(-70), Y(top - 8), "← light 2", 11, "start", AMBER, 700))
    save("volume", width, height, body)


if __name__ == "__main__":
    os.makedirs(OUT + "fig", exist_ok=True)
    values = numbers()
    with open(OUT + "numbers.json", "w", encoding="utf-8") as f:
        json.dump(values, f, indent=1, ensure_ascii=False)
    side_view()
    bar_top()
    cross_top()
    light_picture()
    triangulation()
    phase_figure()
    shadow_figure()
    wiring()
    cover()
    volume()
    print(json.dumps({k: v for k, v in values.items() if not k.startswith("table_")}, ensure_ascii=False))
