"""Figures for the printed guide: SVG drawings of the rig (fig/) and PNG thumbnails of the pattern sets (cards/).
Run with the program's Python (~/scan3d-env/bin/python make_figs.py): it reads patterns.py and rig.py."""
import ast, math, os, sys
sys.dont_write_bytecode = True
import cv2, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
CODE = os.path.abspath(os.path.join(HERE, "..", ".."))   # the scan3d folder
sys.path.insert(0, CODE)
import patterns as P
OUT = HERE + "/"
INK, GREY, BLUE, LIGHT = "#1d1d1b", "#6b6a66", "#2563eb", "#fde68a"
FONT = "font-family='Ubuntu Sans, Noto Sans, sans-serif'"

def text(x, y, s, size=13, anchor="middle", color=INK, weight=400, rotate=None):
    r = f" transform='rotate({rotate} {x:.1f} {y:.1f})'" if rotate is not None else ""
    return f"<text x='{x:.1f}' y='{y:.1f}' font-size='{size}' text-anchor='{anchor}' fill='{color}' font-weight='{weight}' {FONT}{r}>{s}</text>"

def arrow_defs():
    return ("<defs><marker id='a' viewBox='0 0 10 10' refX='9' refY='5' markerWidth='7' markerHeight='7' orient='auto-start-reverse'>"
            f"<path d='M0,1 L9,5 L0,9 z' fill='{GREY}'/></marker></defs>")

def dim(x1, y1, x2, y2):
    return f"<line x1='{x1:.1f}' y1='{y1:.1f}' x2='{x2:.1f}' y2='{y2:.1f}' stroke='{GREY}' stroke-width='1.3' marker-start='url(#a)' marker-end='url(#a)'/>"

# ---------- 1. the rig seen from the front ----------
def front():
    s, ox, oy = 2.0, 380, 232                       # px per mm, position of the light's lens
    X = lambda x: ox + s * x
    Y = lambda y: oy + s * y
    D, B = 200, 80
    halo = "paint-order='stroke' stroke='#ffffff' stroke-width='5' stroke-linejoin='round'"
    out = [f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 760 700' width='760' height='700'>", arrow_defs()]
    out.append(f"<rect x='{X(-185)}' y='{Y(D)}' width='{370 * s}' height='14' fill='#e7e5df'/>")
    out.append(f"<line x1='{X(-185)}' y1='{Y(D)}' x2='{X(185)}' y2='{Y(D)}' stroke='{INK}' stroke-width='2'/>")
    out.append(text(X(183), Y(D) + 32, "table", 13, "end", GREY))
    out.append(f"<polygon points='{X(-7)},{Y(0)} {X(7)},{Y(0)} {X(60)},{Y(D)} {X(-60)},{Y(D)}' fill='{LIGHT}' fill-opacity='0.75'/>")
    half = math.degrees(math.atan(1440 * 0.00345 / 2 / 6))
    for side in (-1, 1):
        cx = side * B
        axis = math.degrees(math.atan2(-side * B, D))
        for edge in (axis - half, axis + half):
            x = cx + D * math.tan(math.radians(edge))
            out.append(f"<line x1='{X(cx)}' y1='{Y(0)}' x2='{X(x):.1f}' y2='{Y(D)}' stroke='{BLUE}' stroke-width='1.2' stroke-dasharray='5 4' opacity='0.8'/>")
        out.append(f"<line x1='{X(cx)}' y1='{Y(0)}' x2='{X(0)}' y2='{Y(D)}' stroke='{BLUE}' stroke-width='1' opacity='0.45'/>")
        r = 86
        p0 = (X(cx), Y(0) + r)
        p1 = (X(cx) + r * math.sin(math.radians(axis)), Y(0) + r * math.cos(math.radians(axis)))
        out.append(f"<line x1='{X(cx)}' y1='{Y(0)}' x2='{X(cx)}' y2='{Y(0) + r + 14}' stroke='{GREY}' stroke-width='1' stroke-dasharray='3 3'/>")
        out.append(f"<path d='M{p0[0]:.1f},{p0[1]:.1f} A{r},{r} 0 0 {0 if side < 0 else 1} {p1[0]:.1f},{p1[1]:.1f}' fill='none' stroke='{INK}' stroke-width='1.6'/>")
        lx = X(cx) + r * 1.18 * math.sin(math.radians(axis / 2)) - side * 2
        ly = Y(0) + r * 1.18 * math.cos(math.radians(axis / 2)) + 14
        out.append(f"<text x='{lx:.1f}' y='{ly:.1f}' font-size='13' text-anchor='middle' fill='{INK}' font-weight='700' {FONT} {halo}>20–25°</text>")
        g = f"<g transform='translate({X(cx)},{Y(0)}) rotate({-axis:.2f})'>"
        g += "<rect x='-13' y='-22' width='26' height='22' rx='3' fill='#3f4652'/>"
        g += "<rect x='-29' y='-80' width='58' height='58' rx='5' fill='#5b6470'/>"
        g += "<rect x='-11' y='-2' width='22' height='3' fill='#1f2937'/></g>"
        out.append(g)
        out.append(text(X(cx) + side * 108, Y(-42), ("Left" if side < 0 else "Right") + " camera", 14, "middle", INK, 700))
        out.append(text(X(cx) + side * 108, Y(-42) + 17, "6 mm lens", 12, "middle", GREY))
        out.append(text(X(cx) + side * 108, Y(-42) + 32, "aperture 5.6", 12, "middle", GREY))
    out.append(f"<rect x='{X(-118)}' y='{Y(-72)}' width='{236 * s}' height='12' rx='3' fill='#9ca3af'/>")
    out.append(f"<rect x='{X(-38)}' y='{Y(-58)}' width='{76 * s}' height='{48 * s}' rx='8' fill='#2b303a'/>")
    out.append(f"<rect x='{X(-14)}' y='{Y(-10)}' width='{28 * s}' height='{10 * s}' rx='3' fill='#111827'/>")
    out.append(text(X(0), Y(-30), "Light", 15, "middle", "#ffffff", 700))
    out.append(text(X(0), Y(-30) + 18, "XX3D-013", 11, "middle", "#cbd5e1"))
    out.append(f"<line x1='{X(-150)}' y1='{Y(0)}' x2='{X(-34)}' y2='{Y(0)}' stroke='{GREY}' stroke-width='1' stroke-dasharray='3 3'/>")
    out.append(dim(X(-160), Y(0), X(-160), Y(D)))
    out.append(text(X(-160) - 10, Y(D / 2), "200 mm", 14, "middle", INK, 700, -90))
    out.append(text(X(-160) + 17, Y(D / 2) + 4, "light to table", 12, "middle", GREY, 400, -90))
    for side in (-1, 1):
        out.append(f"<line x1='{X(side * B)}' y1='{Y(-100)}' x2='{X(side * B)}' y2='{Y(-80)}' stroke='{GREY}' stroke-width='1' stroke-dasharray='3 3'/>")
        out.append(dim(X(0), Y(-96), X(side * B), Y(-96)))
        out.append(text(X(side * B / 2), Y(-96) - 8, "75–85 mm", 13, "middle", INK, 700))
    out.append(f"<line x1='{X(0)}' y1='{Y(-100)}' x2='{X(0)}' y2='{Y(-74)}' stroke='{GREY}' stroke-width='1' stroke-dasharray='3 3'/>")
    out.append(dim(X(-60), Y(D) + 30, X(60), Y(D) + 30))
    out.append(text(X(0), Y(D) + 52, "lit area 120 mm wide (and 70 mm deep)", 13, "middle", INK, 700))
    out.append(f"<rect x='{X(-14)}' y='{Y(D) - 9}' width='{28 * s}' height='9' rx='4' fill='#9aa3ad' stroke='{INK}' stroke-width='1'/>")
    out.append(text(X(30), Y(D) - 14, "object", 12, "start", GREY))
    out.append(text(X(150), Y(D) - 70, "camera view", 12, "middle", BLUE))
    out.append(text(X(150), Y(D) - 55, "(about 176 mm wide)", 11, "middle", BLUE))
    out.append("</svg>")
    open(OUT + "fig/front.svg", "w").write("\n".join(out))

# ---------- 2. what the left camera sees: lit area and board ----------
def camera_view(square, name, title, ok):
    f = 6 / 0.00345                                  # focal length in pixels
    C = np.array([-80.0, 0, 0]); a = np.array([80.0, 0, 200]); a /= np.linalg.norm(a)
    r = np.array([200.0, 0, -80]); r /= np.linalg.norm(r); dn = np.array([0, 1.0, 0])
    def px(p):
        d = np.asarray(p, float) - C
        return np.stack([f * (d @ r) / (d @ a) + 720, f * (d @ dn) / (d @ a) + 540], -1)
    k = 380 / 1440
    def poly(points, **style):
        pts = " ".join(f"{u * k:.1f},{v * k:.1f}" for u, v in px(points))
        attrs = " ".join(f"{key.replace('_', '-')}='{val}'" for key, val in style.items())
        return f"<polygon points='{pts}' {attrs}/>"
    W, H = 1440 * k, 1080 * k
    out = [f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 -34 {W:.0f} {H + 34:.0f}' width='{W:.0f}' height='{H + 34:.0f}'>",
           f"<defs><clipPath id='lit{name}'>{poly([(-60, -35, 200), (60, -35, 200), (60, 35, 200), (-60, 35, 200)])}</clipPath></defs>",
           f"<rect x='0' y='0' width='{W}' height='{H}' fill='#2a2d33'/>",
           poly([(-60, -35, 200), (60, -35, 200), (60, 35, 200), (-60, 35, 200)], fill="#8b8f96")]
    cols, rows = 12, 9
    x0, y0 = -cols * square / 2, -rows * square / 2
    plate = poly([(x0 - square, y0 - square, 200), (-x0 + square, y0 - square, 200), (-x0 + square, -y0 + square, 200), (x0 - square, -y0 + square, 200)], fill="#ffffff")
    squares = []
    for j in range(rows):
        for i in range(cols):
            if (i + j) % 2 == 0:
                x, y = x0 + i * square, y0 + j * square
                squares.append(poly([(x, y, 200), (x + square, y, 200), (x + square, y + square, 200), (x, y + square, 200)], fill="#111"))
    board = plate + "".join(squares)
    out.append(f"<g opacity='0.22'>{board}</g>")                       # outside the lit area: hardly visible
    out.append(f"<g clip-path='url(#lit{name})'>{board}</g>")
    out.append(poly([(-60, -35, 200), (60, -35, 200), (60, 35, 200), (-60, 35, 200)], fill="none", stroke=LIGHT, stroke_width="2.5"))
    out.append(f"<rect x='0' y='0' width='{W}' height='{H}' fill='none' stroke='{INK}' stroke-width='1.5'/>")
    out.append(text(4, -12, title, 14, "start", "#15803d" if ok else "#b91c1c", 700))
    out.append("</svg>")
    open(OUT + f"fig/view_{name}.svg", "w").write("\n".join(out))

# ---------- 3. the 13 board positions, drawn like the program's small picture ----------
def positions():
    src = open(os.path.join(CODE, "rig.py")).read()
    places = next(ast.literal_eval(node.value) for node in ast.parse(src).body
                  if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "BOARD_POSITIONS")
    def turn(angles):
        t = np.eye(3)
        for axis, angle in zip(np.eye(3), angles):
            t = t @ cv2.Rodrigues(np.radians(angle) * axis)[0]
        return t
    for n, (words, moved, angles) in enumerate(places):
        w, h = 256, 160
        i, j = np.meshgrid(np.linspace(-0.5, 0.5, 9), np.linspace(-0.375, 0.375, 7))
        p = np.stack([i, j, 0 * i], -1) @ turn(angles).T + moved
        p = p[..., :2] * (120 * 1.6 / (1.6 + p[..., 2:])) + (w / 2, h / 2)
        out = [f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 {w} {h}' width='{w}' height='{h}'>",
               f"<rect x='1' y='1' width='{w - 2}' height='{h - 2}' rx='10' fill='#f3f4f6' stroke='#d1d5db'/>",
               f"<rect x='{w/2 - 60}' y='{h/2 - 45}' width='120' height='90' fill='none' stroke='#cbd5e1' stroke-dasharray='4 4'/>"]
        for y in range(6):
            for x in range(8):
                q = [p[b, a] for b, a in ((y, x), (y, x + 1), (y + 1, x + 1), (y + 1, x))]
                fill = "#1f2937" if (x + y) % 2 else "#ffffff"
                out.append("<polygon points='" + " ".join(f"{u:.1f},{v:.1f}" for u, v in q) + f"' fill='{fill}' stroke='{fill}' stroke-width='0.6'/>")
        edge = [p[0, 0], p[0, -1], p[-1, -1], p[-1, 0]]
        out.append("<polygon points='" + " ".join(f"{u:.1f},{v:.1f}" for u, v in edge) + "' fill='none' stroke='#111827' stroke-width='1.6'/>")
        out.append("</svg>")
        open(OUT + f"fig/pos{n + 1:02d}.svg", "w").write("\n".join(out))
    return [words for words, *_ in places]

# ---------- 4. thumbnails of the pattern sets ----------
def cards():
    for name, cs in (("scan", P.scan_cards()), ("cal", P.calibration_cards())):
        for k, (axis, values) in enumerate(cs):
            v = np.frombuffer(values, np.uint8)
            img = np.repeat(v[None], 720, 0) if axis == "vertical" else np.repeat(v[:, None], 1280, 1)
            small = cv2.resize(img, (256, 144), interpolation=cv2.INTER_AREA)
            cv2.imwrite(OUT + f"cards/{name}{k:02d}.png", small)
    return len(P.scan_cards()), len(P.calibration_cards())

front()
camera_view(5.0, "5mm", "5 mm squares: the whole board is lit", True)
camera_view(12.0, "12mm", "12 mm squares: too big, partly dark", False)
print(positions())
print(cards())
