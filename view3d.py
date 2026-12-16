"""The 3D view. Left mouse button turns, right button moves, wheel zooms, double click starts again.

It draws without perspective, so the scales give true millimetres: from the top, the front and the side, every point
can be read off them."""
import math

import cv2
import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import (QColor, QFont, QFontMetricsF, QImage, QMatrix4x4, QPainter, QPen, QSurfaceFormat, QVector3D,
                           QVector4D)
from PySide6.QtOpenGL import QOpenGLBuffer, QOpenGLShader, QOpenGLShaderProgram
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from shiboken6 import VoidPtr

VERTEX = """#version 120
attribute vec3 corner;
attribute vec3 normal;
attribute vec4 colour;
uniform mat4 view;
uniform mat4 lens;
uniform float dot_size;     // the size of points, in pixels
varying vec3 n;
varying vec4 c;
void main() {
    gl_Position = lens * view * vec4(corner, 1.0);
    gl_PointSize = dot_size;
    n = (view * vec4(normal, 0.0)).xyz;
    c = colour;
}"""
FRAGMENT = """#version 120
uniform vec4 single;        // one colour for everything, without light, if its last value is 1
varying vec3 n;
varying vec4 c;
void main() {
    vec3 m = length(n) > 0.0 ? normalize(n) : vec3(0.0, 0.0, 1.0);
    float light = 0.22 + 0.62 * max(dot(m, normalize(vec3(-0.35, 0.45, 0.82))), 0.0) + 0.25 * max(m.z, 0.0);
    gl_FragColor = vec4(mix(c.rgb * light, single.rgb, single.a), 1.0);
}"""
COLOUR_BIT, DEPTH_BIT, DEPTH_TEST, BLEND, FLOAT, UBYTE, UINT, POINTS, LINES, TRIANGLES, POINT_SIZE = (
    0x4000, 0x0100, 0x0B71, 0x0BE2, 0x1406, 0x1401, 0x1405, 0, 1, 4, 0x8642)
BACKGROUND = QColor("#101318")
LINE = QVector4D(0.24, 0.28, 0.34, 1)                  # the lines on the table and on the walls behind the object
STEPS = (0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500)       # mm from one number of a scale to the next
EDGE_ON = 10                                           # degrees: lower views see the surfaces from their edge


def number(value):
    return f"{round(value, 6):g}"


class View3D(QOpenGLWidget):
    measured = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        form = QSurfaceFormat()
        form.setDepthBufferSize(24)
        form.setSamples(4)
        self.setFormat(form)
        self.setMinimumSize(360, 280)
        self.corners = self.program = self.box = self.scales = None
        self.colour, self.table_shown, self.scales_shown, self.measuring, self.marks, self.changed = (
            "height", True, True, False, [], set())
        self.centre, self.size_, self.span, self.reach = np.zeros(3), 100.0, (0.0, 1.0), 100.0
        self.look("tilted")

    # ---------- what to show ----------
    def show_surface(self, corners, shade, faces, normals, box=None, table=True):
        """corners: upright, in mm, with the table at Z = 0. shade: brightness in the photo. See scan3d.surface.

        box: the lowest and the highest corner of a box around the scan, for the scales (see scan3d.scan_box).
        Without it, the box is around most of the points. table: False if there is no table in the surface (a
        combined scan): then nothing low down is taken for the table."""
        low = corners[:, 2] < 0.7 if table else np.zeros(len(corners), bool)
        on_table = low[faces].all(1)
        self.faces = np.concatenate([faces[~on_table], faces[on_table]]).astype(np.uint32)
        self.part_count, self.corners, self.shade, self.normals = int(np.sum(~on_table)), corners, shade, normals
        self.low = low
        used = np.zeros(len(corners), bool)
        used[faces] = True                             # corners of no triangle are left out: they are mostly stray
        self.dots = np.concatenate([np.flatnonzero(used & ~low), np.flatnonzero(used & low)]).astype(np.uint32)
        self.dot_count = int(np.sum(used & ~low))
        part = corners[~low] if self.part_count > 1000 else corners
        edge = np.percentile(part, [0.5, 99.5], axis=0)
        self.centre, self.size_ = edge.mean(0), float(np.linalg.norm(edge[1] - edge[0]))
        self.span = (0.0 if self.part_count > 1000 else float(edge[0, 2]), float(np.percentile(part[:, 2], 99.95)))
        if box is not None:                            # the colours from the bottom of the box to its top
            self.span = float(box[0][2]), max(float(box[1][2]), float(box[0][2]) + 1.0)
        self.reach = float(np.sqrt(np.max(np.sum((corners - self.centre) ** 2, 1))))
        self.box = np.array(np.percentile(corners, [0.5, 99.5], axis=0) if box is None else box, np.float64)
        self.marks, self.changed = [], {"shape", "colour"}
        self.look("tilted")

    def clear(self):
        self.corners, self.marks = None, []
        self.update()

    def set_colour(self, colour):                      # "height", "photo" or "plain"
        self.colour = colour
        self.changed.add("colour")
        self.update()

    def show_table(self, shown):
        self.table_shown = shown
        self.update()

    def show_scales(self, shown):
        self.scales_shown = shown
        self.update()

    def set_measuring(self, on):
        self.measuring, self.marks = on, []
        self.setCursor(Qt.CrossCursor if on else Qt.ArrowCursor)
        self.update()

    def look(self, direction):
        self.turn, self.tilt = {"tilted": (-28.0, 42.0), "top": (0.0, 90.0), "front": (0.0, 0.0),
                                "side": (-90.0, 0.0)}[direction]
        self.distance, self.target = 2.15 * self.size_, self.centre.copy()
        if self.box is not None and self.height() > 50:
            self.target = self.box.mean(0)
            self.distance = self.fit()
        self.update()

    def fit(self):
        """How far away to look from, so that the box around the scan fills most of the view, with room for the
        scales."""
        view, _ = self.matrices()
        turn = np.array(view.copyDataTo(), np.float64).reshape(4, 4)[:2, :3]
        lo, hi = self.box
        corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        wide, high = np.ptp(corners @ turn.T, axis=0)                   # its size in the view, in mm
        half = max(wide / (0.62 * self.width() / self.height()), high / 0.62, 1.0) / 2
        return half / math.tan(math.radians(15))

    def colours(self):
        if self.colour == "photo":
            grey = np.clip(self.shade * (235.0 / max(np.percentile(self.shade, 98), 1)) + 10, 0, 255).astype(np.uint8)
            rgb = np.stack([grey] * 3, 1)
        elif self.colour == "height":
            part = (self.corners[:, 2] - self.span[0]) / max(self.span[1] - self.span[0], 1e-6)
            level = (np.clip(part, 0, 1) * 255).astype(np.uint8)
            rgb = cv2.applyColorMap(level[None], cv2.COLORMAP_TURBO)[0][:, ::-1]
        else:
            rgb = np.full((len(self.corners), 3), (186, 194, 206), np.uint8)
        return np.concatenate([rgb, np.full((len(rgb), 1), 255, np.uint8)], 1)

    # ---------- drawing ----------
    def matrices(self):
        """Without perspective: things look as large far away as near the eye, so the scales hold everywhere."""
        view, lens = QMatrix4x4(), QMatrix4x4()
        room = self.reach + float(np.linalg.norm(self.target - self.centre)) + 1   # everything is this near the target
        view.translate(0, 0, -3 * room)
        view.rotate(self.tilt - 90, 1, 0, 0)
        view.rotate(self.turn, 0, 0, 1)
        view.translate(*(-float(v) for v in self.target))
        high = self.distance * math.tan(math.radians(15))               # half the height of the view, in mm
        wide = high * self.width() / max(self.height(), 1)
        lens.ortho(-wide, wide, -high, high, room, 5 * room)
        return view, lens

    def screen(self, points):
        """Where points (mm) are in the window, in pixels, and how far they are from the eye, in mm."""
        view, lens = self.matrices()
        both = np.array((lens * view).copyDataTo(), np.float64).reshape(4, 4)
        eye = np.array(view.copyDataTo(), np.float64).reshape(4, 4)
        points = np.asarray(points, np.float64).reshape(-1, 3)
        p = points @ both[:, :3].T + both[:, 3]
        place = np.stack([(p[:, 0] / p[:, 3] + 1) / 2 * self.width(), (1 - p[:, 1] / p[:, 3]) / 2 * self.height()], 1)
        return place, -(points @ eye[2, :3] + eye[2, 3])

    def initializeGL(self):
        self.program = QOpenGLShaderProgram(self)
        self.program.addShaderFromSourceCode(QOpenGLShader.Vertex, VERTEX)
        self.program.addShaderFromSourceCode(QOpenGLShader.Fragment, FRAGMENT)
        if not self.program.link():
            print("3D view:", self.program.log())
        self.buffers = {name: QOpenGLBuffer(kind) for name, kind in (
            ("shape", QOpenGLBuffer.VertexBuffer), ("colour", QOpenGLBuffer.VertexBuffer),
            ("faces", QOpenGLBuffer.IndexBuffer), ("dots", QOpenGLBuffer.IndexBuffer),
            ("grid", QOpenGLBuffer.VertexBuffer), ("walls", QOpenGLBuffer.VertexBuffer))}
        for buffer in self.buffers.values():
            buffer.create()
        if self.corners is not None:                   # the view was taken apart and built again
            self.changed = {"shape", "colour"}

    def fill(self, name, array):
        data = np.ascontiguousarray(array).tobytes()
        self.buffers[name].bind()
        self.buffers[name].allocate(data, len(data))
        self.buffers[name].release()

    def attribute(self, buffer, name, kind, offset, size, stride):
        self.buffers[buffer].bind()
        self.program.enableAttributeArray(name)
        self.program.setAttributeBuffer(name, kind, offset, size, stride)
        self.buffers[buffer].release()

    def paintGL(self):
        gl = self.context().functions()
        gl.glDepthMask(1)                              # the notes of the last picture may have changed these two
        gl.glDisable(BLEND)
        gl.glClearColor(BACKGROUND.redF(), BACKGROUND.greenF(), BACKGROUND.blueF(), 1)
        gl.glClear(COLOUR_BIT | DEPTH_BIT)
        if self.corners is not None:
            if "shape" in self.changed:
                self.fill("shape", np.hstack([self.corners, self.normals]).astype(np.float32))
                self.fill("faces", self.faces)
                self.fill("dots", self.dots)
                self.fill("grid", self.grid())
            if "colour" in self.changed:
                self.fill("colour", self.colours())
            self.changed = set()
            self.scales = self.plan_scales() if self.scales_shown else None
            gl.glEnable(DEPTH_TEST)
            view, lens = self.matrices()
            self.program.bind()
            self.program.setUniformValue("view", view)
            self.program.setUniformValue("lens", lens)
            self.program.setUniformValue("single", QVector4D(0, 0, 0, 0))
            self.attribute("shape", "corner", FLOAT, 0, 3, 24)
            self.attribute("shape", "normal", FLOAT, 12, 3, 24)
            self.attribute("colour", "colour", UBYTE, 0, 4, 4)
            self.buffers["faces"].bind()
            count = 3 * (len(self.faces) if self.table_shown else self.part_count)
            gl.glDrawElements(TRIANGLES, count, UINT, VoidPtr(0))
            self.buffers["faces"].release()
            if abs(self.tilt) < EDGE_ON:               # flat surfaces are thin lines now: show their corners as dots
                self.program.disableAttributeArray("normal")              # without a direction they are lit fully
                self.program.setUniformValue1f("dot_size", 2.0 * self.devicePixelRatioF())
                gl.glEnable(POINT_SIZE)
                self.buffers["dots"].bind()
                gl.glDrawElements(POINTS, len(self.dots) if self.table_shown else self.dot_count, UINT, VoidPtr(0))
                self.buffers["dots"].release()
                gl.glDisable(POINT_SIZE)
            self.program.setUniformValue("single", LINE)
            for name in ("normal", "colour"):
                self.program.disableAttributeArray(name)
            if not self.table_shown:
                self.attribute("grid", "corner", FLOAT, 0, 3, 12)
                gl.glDrawArrays(LINES, 0, self.grid_count)
            if self.scales and len(self.scales["walls"]):
                self.fill("walls", self.scales["walls"])
                self.attribute("walls", "corner", FLOAT, 0, 3, 12)
                gl.glDrawArrays(LINES, 0, 2 * len(self.scales["walls"]))
            self.program.disableAttributeArray("corner")
            self.program.release()
            gl.glDisable(DEPTH_TEST)
        self.paint_notes()

    def grid(self):
        """Lines every 10 mm on the table, around the part. They go through the zero of the scales."""
        reach = 10 * math.ceil(0.75 * self.size_ / 10)
        x0, y0 = (self.box[0, k] + 10 * round((self.centre[k] - self.box[0, k]) / 10) for k in range(2))
        steps = np.arange(-reach, reach + 1, 10.0)
        lines = [((x0 + s, y0 - reach, 0), (x0 + s, y0 + reach, 0)) for s in steps]
        lines += [((x0 - reach, y0 + s, 0), (x0 + reach, y0 + s, 0)) for s in steps]
        self.grid_count = 2 * len(lines)
        return np.array(lines, np.float32)

    # ---------- the scales ----------
    def note_font(self):
        font = QFont(self.font())
        font.setPointSizeF(9)
        return font

    def plan_scales(self):
        """Scales on three edges of the box around the scan, and lines on the two walls of the box at the back.

        The scales for X and Y lie on the table, at the edges lowest in the view; the one for the height stands at
        the left. A scale that points at the eye is left out."""
        if self.box is None or self.height() < 50:
            return None
        lo, hi = self.box
        across = self.height() / (2 * self.distance * math.tan(math.radians(15)))      # pixels per mm
        metrics = QFontMetricsF(self.note_font())
        middle = self.screen((lo + hi) / 2)[0][0]
        rulers, sides = [], [0, 0]
        for axis in range(3):
            others, edges = [k for k in range(3) if k != axis], []
            for side in ((0, 0), (1, 0), (0, 1), (1, 1)) if axis == 2 else ((0, 0), (1, 0)):
                start = lo.copy()
                for other, s in zip(others, side):
                    start[other] = (lo, hi)[s][other]
                end = start.copy()
                end[axis] = hi[axis]
                edges.append((side, start, end))
            place, depth = self.screen([p for _, start, end in edges for p in (start, end)])
            place, depth = place.reshape(-1, 2, 2), depth.reshape(-1, 2).mean(1)
            if axis < 2:                               # lowest in the view, then nearest
                k = min(range(len(edges)), key=lambda i: (-round(place[i, :, 1].mean() * 2), round(depth[i], 2)))
                sides[axis] = edges[k][0][0]
            else:                                      # leftmost, then nearest
                k = min(range(len(edges)), key=lambda i: (round(place[i, 0, 0] * 2), round(depth[i], 2)))
            a, b = place[k]
            length, seen = hi[axis] - lo[axis], float(np.hypot(*(b - a)))
            show = length > 1e-6 and seen >= 0.3 * length * across
            along = (b - a) / seen if seen > 1e-6 else np.array([0.0, -1.0] if axis == 2 else [1.0, 0.0])
            out = np.array([-along[1], along[0]])
            if np.dot(out, (a + b) / 2 - middle) < 0:   # the marks and numbers point away from the box
                out = -out
            step = self.scale_step(length, seen / length if show else across, along, metrics)
            if show:
                last = step * math.floor(length / step + 1e-6)
                wide = max(metrics.horizontalAdvance(number(v)) for v in (last, max(last - step, 0)))
                a, b = self.keep_in_view(a, b, out, 12 + abs(out[0]) * wide + abs(out[1]) * metrics.height())
            rulers.append(dict(show=show, start=a, along=along, out=out, length=length, step=step,
                               per_mm=seen / length if show else across))
        far = (hi, lo)[sides[1]][0], (hi, lo)[sides[0]][1]          # x of the wall across X, y of the one across Y
        lines = []
        for along, across_, at in ((0, 1, far[1]), (1, 0, far[0])):
            for value in self.wall_marks(along, rulers[along]["step"]):        # upright lines
                a = lo.copy()
                a[along], a[across_] = value, at
                b = a.copy()
                b[2] = hi[2]
                lines.append((a, b))
            for value in self.wall_marks(2, rulers[2]["step"]):                # level lines
                a = lo.copy()
                a[across_], a[2] = at, value
                b = a.copy()
                b[along] = hi[along]
                lines.append((a, b))
        return dict(rulers=rulers, walls=np.array(lines, np.float32).reshape(-1, 2, 3))

    def keep_in_view(self, a, b, out, room):
        """Slide a scale across itself until it and its numbers are in the view. Across itself, its numbers stay true:
        this view has no perspective."""
        w, h = self.width(), self.height()
        reach = np.array([(12, 12), (w - 12, 12), (12, h - 34), (w - 12, h - 34)], float) @ out
        now = float(a @ out)
        shift = min(max(now, reach.min()), reach.max() - room) - now
        return a + out * shift, b + out * shift

    def wall_marks(self, axis, step):
        """Where lines go on a wall: at every number of the scale, and at the end of the box."""
        lo, hi = self.box[0, axis], self.box[1, axis]
        return np.append(lo + step * np.arange(math.floor((hi - lo) / step + 1e-6) + 1), hi)

    @staticmethod
    def scale_step(length, per_mm, along, metrics):
        """The smallest round step at which the numbers of a scale do not touch each other."""
        for step in STEPS:
            last = step * math.floor(length / step + 1e-6)
            wide = max(metrics.horizontalAdvance(number(v)) for v in (step, last, max(last - step, 0)))
            room = abs(along[0]) * wide + abs(along[1]) * metrics.height()          # of a number, along the scale
            if step * per_mm >= max(room + 14, 30 + 14 * abs(along[0])):
                return step
        return STEPS[-1]

    def paint_scales(self, painter, taken):
        """A line with marks and numbers for each scale. taken: places in the view that are used already."""
        metrics = QFontMetricsF(painter.font())
        for r in self.scales["rulers"]:
            if not r["show"]:
                continue
            step, per_mm, along, out, start = r["step"], r["per_mm"], r["along"], r["out"], r["start"]
            spot = lambda value: start + along * (value * per_mm)
            painter.setPen(QPen(QColor("#5d6878"), 1.2))
            painter.drawLine(QPointF(*spot(0)), QPointF(*spot(r["length"])))
            minor = step / (4 if number(step / 10 ** math.floor(math.log10(step)))[0] == "2" else 5)
            if minor * per_mm >= 5:
                for value in minor * np.arange(1, math.floor(r["length"] / minor + 1e-6) + 1):
                    if abs(value / step - round(value / step)) > 1e-6:   # not where a number is
                        p = spot(value)
                        painter.drawLine(QPointF(*p), QPointF(*(p + out * 4)))
            for value in step * np.arange(math.floor(r["length"] / step + 1e-6) + 1):
                p = spot(value)
                painter.setPen(QPen(QColor("#8b95a5"), 1.2))
                painter.drawLine(QPointF(*p), QPointF(*(p + out * 7)))
                text = number(value)
                w, h = metrics.horizontalAdvance(text), metrics.height()
                centre = p + out * (10 + abs(out[0]) * w / 2 + abs(out[1]) * h / 2)
                place = QRectF(centre[0] - w / 2, centre[1] - h / 2, w, h)
                if any(place.adjusted(-3, -2, 3, 2).intersects(t) for t in taken):
                    continue                           # it would cover other numbers
                taken.append(place)
                painter.setPen(QColor("#b4bdca"))
                painter.drawText(place, Qt.AlignCenter, text)

    # ---------- notes on top ----------
    def paint_notes(self):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setFont(self.note_font())
        painter.setPen(QColor("#8b95a5"))
        if self.corners is None:
            painter.drawText(self.rect(), Qt.AlignCenter, "Your scan appears here")
        else:
            taken = []
            if self.colour == "height":
                taken.append(self.paint_scale(painter))
            notes = "     ".join(["Scales in mm"] * bool(self.scales) + ["1 square = 10 mm"] * (not self.table_shown))
            if notes:
                place = QRectF(14, self.height() - 28, QFontMetricsF(painter.font()).horizontalAdvance(notes) + 4, 18)
                painter.drawText(place, Qt.AlignLeft, notes)
                taken.append(place)
            if self.scales:
                self.paint_scales(painter, taken)
            self.paint_marks(painter)
        painter.end()

    def paint_scale(self, painter):
        """The colours of the heights. Returns the place it takes."""
        height, top, left = min(220, self.height() - 110), 40, self.width() - 74
        ramp = cv2.applyColorMap(np.arange(255, -1, -1, dtype=np.uint8)[:, None], cv2.COLORMAP_TURBO)
        ramp = np.ascontiguousarray(ramp[:, :, ::-1])
        painter.drawImage(QRectF(left, top, 12, height), QImage(ramp.data, 1, 256, 3, QImage.Format_RGB888))
        painter.drawText(QRectF(left - 60, top - 24, 126, 18), Qt.AlignRight, "Height in mm")
        for k in range(5):
            value = self.span[1] + (self.span[0] - self.span[1]) * k / 4
            painter.drawText(QRectF(left + 18, top + height * k / 4 - 9, 60, 18), Qt.AlignVCenter, f"{value:.1f}")
        return QRectF(left - 62, top - 26, 140, height + 36)

    def paint_marks(self, painter):
        spots = [self.on_screen(m) for m in self.marks]
        painter.setPen(QPen(QColor("#ffffff"), 2))
        if len(spots) == 2:
            painter.drawLine(*spots)
        for spot in spots:
            painter.setBrush(QColor("#ff5a4f"))
            painter.drawEllipse(spot, 5, 5)
        if len(spots) == 2:
            text = f"{np.linalg.norm(self.marks[1] - self.marks[0]):.2f} mm"
            bold = painter.font()
            bold.setPointSizeF(12)
            bold.setBold(True)
            painter.setFont(bold)
            middle = (spots[0] + spots[1]) / 2
            box = painter.fontMetrics().boundingRect(text).adjusted(-8, -4, 8, 4)
            box.moveCenter(middle.toPoint() - QPointF(0, 20).toPoint())
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor(16, 19, 24, 220))
            painter.drawRoundedRect(box, 6, 6)
            painter.setPen(QColor("#ffffff"))
            painter.drawText(box, Qt.AlignCenter, text)

    # ---------- mouse ----------
    def on_screen(self, point):
        view, lens = self.matrices()
        p = (lens * view).map(QVector3D(*(float(v) for v in point)))
        return QPointF((p.x() + 1) / 2 * self.width(), (1 - p.y()) / 2 * self.height())

    def pick(self, spot, radius=7):
        """The corner nearest to the eye within a few pixels of the mouse."""
        shown = self.corners if self.table_shown else self.corners[~self.low]
        place, depth = self.screen(shown)
        away = (place[:, 0] - spot.x()) ** 2 + (place[:, 1] - spot.y()) ** 2
        for reach in (1.5, 3, radius):                 # farther away from the mouse only if there is nothing near it
            near = np.nonzero(away < reach ** 2)[0]
            if len(near):
                break
        else:
            return None
        front = near[depth[near] < depth[near].min() + 1.0]                # not through the surface
        return shown[front[np.argmin(away[front])]].astype(float)

    def mousePressEvent(self, event):
        self.last = self.pressed = event.position()

    def mouseMoveEvent(self, event):
        step, self.last = event.position() - self.last, event.position()
        if event.buttons() & Qt.LeftButton:
            self.turn += step.x() * 0.4
            self.tilt = min(max(self.tilt + step.y() * 0.4, -5), 90)
        elif event.buttons() & (Qt.RightButton | Qt.MiddleButton):
            view, _ = self.matrices()
            r = np.array(view.copyDataTo()).reshape(4, 4)[:3, :3]
            pixel = 2 * self.distance * math.tan(math.radians(15)) / self.height()
            self.target = self.target - r[0] * step.x() * pixel + r[1] * step.y() * pixel
        self.update()

    def mouseReleaseEvent(self, event):
        moved = (event.position() - self.pressed).manhattanLength()
        if self.measuring and self.corners is not None and event.button() == Qt.LeftButton and moved < 5:
            spot = self.pick(event.position())
            if spot is None:
                self.measured.emit("Nothing was measured there. Click on the object.")
                return
            self.marks = [spot] if len(self.marks) != 1 else self.marks + [spot]
            if len(self.marks) == 1:
                self.measured.emit("Now click the second point.")
            else:
                d = self.marks[1] - self.marks[0]
                self.measured.emit(f"Distance {np.linalg.norm(d):.2f} mm. Height difference {abs(d[2]):.2f} mm")
            self.update()

    def mouseDoubleClickEvent(self, event):
        if not self.measuring:
            self.look("tilted")

    def wheelEvent(self, event):
        self.distance = min(max(self.distance * 0.999 ** event.angleDelta().y(), 0.05 * self.size_), 12 * self.size_)
        self.update()
