"""fig/combine.svg for the guide: how to place the object for scans that are combined later.
Side views: flat, tilted to one side, tilted to the other side, upside down. Blue = surfaces this scan sees."""
import math, os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fig", "combine.svg")
INK, GREY, BLUE, LIGHT, CLAY = "#1d1d1b", "#6b6a66", "#2563eb", "#fde68a", "#c8a27a"
FONT = "font-family='Ubuntu Sans, Noto Sans, sans-serif'"
S, TABLE, PANEL = 1.15, 172, 190            # px per mm, table line, panel width

# outline of the object in mm, counter-clockwise, y up: a block with a raised part on top
SHAPE = [(-55, 0), (55, 0), (55, 34), (12, 34), (12, 47), (-28, 47), (-28, 34), (-55, 34)]


def text(x, y, s, size=12.5, anchor="middle", color=INK, weight=400):
    return (f"<text x='{x:.1f}' y='{y:.1f}' font-size='{size}' text-anchor='{anchor}' fill='{color}' "
            f"font-weight='{weight}' {FONT}>{s}</text>")


def panel(i, angle, holds, title, sub):
    """angle: turn in degrees (positive = counter-clockwise); holds: points of SHAPE that rest on clay."""
    cx = PANEL * i + PANEL / 2
    a = math.radians(angle)
    turn = lambda ps: [(x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)) for x, y in ps]
    pts, holds = turn(SHAPE), turn(holds)
    low = min(y for _, y in pts)
    mid = (max(x for x, _ in pts) + min(x for x, _ in pts)) / 2
    pts = [(x - mid, y - low) for x, y in pts]
    holds = [(x - mid, y - low) for x, y in holds]
    X = lambda x: cx + S * x
    Y = lambda y: TABLE - S * y
    out = []
    # light and its beam (lit area 120 mm wide at the table)
    out.append(f"<polygon points='{cx - 6},{30} {cx + 6},{30} {X(60)},{TABLE} {X(-60)},{TABLE}' "
               f"fill='{LIGHT}' fill-opacity='0.7'/>")
    out.append(f"<rect x='{cx - 22}' y='12' width='44' height='18' rx='4' fill='#2b303a'/>")
    # supports: clay under every low corner that is above the table
    for x, y in holds:
            out.append(f"<rect x='{X(x) - 9:.1f}' y='{Y(y):.1f}' width='18' height='{S * y:.1f}' rx='6' fill='{CLAY}'/>")
    out.append(f"<polygon points='{' '.join(f'{X(x):.1f},{Y(y):.1f}' for x, y in pts)}' fill='#d6d9de' "
               f"stroke='{INK}' stroke-width='1.4' stroke-linejoin='round'/>")
    # the surfaces this scan sees: their outside faces up, to the light
    for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]):
        length = math.hypot(x1 - x0, y1 - y0)
        if (x1 - x0) / length > 0.3 or ((x1 - x0) / length > 0.05 and length < 20):
            continue
        if -(x1 - x0) / length < 0.25 and (y1 - y0) == 0:
            continue
        up = -(x1 - x0) / length             # y part of the outside normal (dy, -dx)
        if up > 0.25:
            out.append(f"<line x1='{X(x0):.1f}' y1='{Y(y0):.1f}' x2='{X(x1):.1f}' y2='{Y(y1):.1f}' stroke='{BLUE}' "
                       f"stroke-width='4.5' stroke-linecap='round'/>")
    out.append(text(cx, TABLE + 24, title, 13.5, weight=700))
    out.append(text(cx, TABLE + 41, sub, 12, color=GREY))
    return out


svg = [f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 {4 * PANEL} 250' width='{4 * PANEL}' height='250'>"]
svg.append(f"<rect x='0' y='{TABLE}' width='{4 * PANEL}' height='6' fill='#e7e5df'/>")
svg.append(f"<line x1='0' y1='{TABLE}' x2='{4 * PANEL}' y2='{TABLE}' stroke='{INK}' stroke-width='1.6'/>")
for i, (angle, holds, title, sub) in enumerate([
        (0, [], "1  Flat", "the top"),
        (-35, [(-40, 0)], "2  Tilted 30–45°", "the left side"),
        (35, [(40, 0)], "3, 4, 5  Turned 90° each", "one more side each time"),
        (180, [(-45, 34), (45, 34)], "6  Upside down", "the bottom")]):
    svg += panel(i, angle, holds, title, sub)
    if i:
        svg.append(f"<line x1='{PANEL * i}' y1='40' x2='{PANEL * i}' y2='{TABLE - 6}' stroke='#d1d5db' stroke-dasharray='3 4'/>")
svg.append(f"<line x1='{4 * PANEL / 2 - 150}' y1='236' x2='{4 * PANEL / 2 - 126}' y2='236' stroke='{BLUE}' stroke-width='4.5' "
           f"stroke-linecap='round'/>")
svg.append(text(4 * PANEL / 2 - 118, 240, "surfaces that this scan sees", 12, "start", GREY))
svg.append(f"<rect x='{4 * PANEL / 2 + 52}' y='230' width='14' height='12' rx='4' fill='{CLAY}'/>")
svg.append(text(4 * PANEL / 2 + 72, 240, "clay or a small block", 12, "start", GREY))
svg.append("</svg>")
open(OUT, "w", encoding="utf-8").write("\n".join(svg))
print("written", OUT)
