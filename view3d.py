"""The 3D view. Left mouse button turns, right button moves, wheel zooms, double click starts again."""
import math

import cv2
import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QImage, QMatrix4x4, QPainter, QPen, QSurfaceFormat, QVector3D, QVector4D
from PySide6.QtOpenGL import QOpenGLBuffer, QOpenGLShader, QOpenGLShaderProgram
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from shiboken6 import VoidPtr

VERTEX = """#version 120
attribute vec3 corner;
attribute vec3 normal;
attribute vec4 colour;
uniform mat4 view;
uniform mat4 lens;
varying vec3 n;
varying vec4 c;
void main() {
    gl_Position = lens * view * vec4(corner, 1.0);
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
COLOUR_BIT, DEPTH_BIT, DEPTH_TEST, BLEND, FLOAT, UBYTE, UINT, LINES, TRIANGLES = (
    0x4000, 0x0100, 0x0B71, 0x0BE2, 0x1406, 0x1401, 0x1405, 1, 4)
BACKGROUND = QColor("#101318")


class View3D(QOpenGLWidget):
    measured = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        form = QSurfaceFormat()
        form.setDepthBufferSize(24)
        form.setSamples(4)
        self.setFormat(form)
        self.setMinimumSize(360, 280)
        self.corners = self.program = None
        self.colour, self.table_shown, self.measuring, self.marks, self.changed = "height", True, False, [], set()
        self.centre, self.size_, self.span = np.zeros(3), 100.0, (0.0, 1.0)
        self.look("tilted")

    # ---------- what to show ----------
    def show_surface(self, corners, shade, faces, normals):
        """corners: upright, in mm, with the table at Z = 0. shade: brightness in the photo. See scan3d.surface."""
        low = corners[:, 2] < 0.7
        on_table = low[faces].all(1)
        self.faces = np.concatenate([faces[~on_table], faces[on_table]]).astype(np.uint32)
        self.part_count, self.corners, self.shade, self.normals = int(np.sum(~on_table)), corners, shade, normals
        part = corners[~low] if self.part_count > 1000 else corners
        edge = np.percentile(part, [0.5, 99.5], axis=0)
        self.centre, self.size_ = edge.mean(0), float(np.linalg.norm(edge[1] - edge[0]))
        self.span = (0.0 if self.part_count > 1000 else float(edge[0, 2]), float(np.percentile(part[:, 2], 99.95)))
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

    def set_measuring(self, on):
        self.measuring, self.marks = on, []
        self.setCursor(Qt.CrossCursor if on else Qt.ArrowCursor)
        self.update()

    def look(self, direction):
        self.turn, self.tilt = {"tilted": (-28.0, 42.0), "top": (0.0, 90.0), "front": (0.0, 4.0),
                                "side": (-90.0, 4.0)}[direction]
        self.distance, self.target = 2.15 * self.size_, self.centre.copy()
        self.update()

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
        view, lens = QMatrix4x4(), QMatrix4x4()
        view.translate(0, 0, -self.distance)
        view.rotate(self.tilt - 90, 1, 0, 0)
        view.rotate(self.turn, 0, 0, 1)
        view.translate(*(-float(v) for v in self.target))
        lens.perspective(30, self.width() / max(self.height(), 1), self.distance / 50, self.distance * 20)
        return view, lens

    def initializeGL(self):
        self.program = QOpenGLShaderProgram(self)
        self.program.addShaderFromSourceCode(QOpenGLShader.Vertex, VERTEX)
        self.program.addShaderFromSourceCode(QOpenGLShader.Fragment, FRAGMENT)
        if not self.program.link():
            print("3D view:", self.program.log())
        self.buffers = {name: QOpenGLBuffer(kind) for name, kind in (
            ("shape", QOpenGLBuffer.VertexBuffer), ("colour", QOpenGLBuffer.VertexBuffer),
            ("faces", QOpenGLBuffer.IndexBuffer), ("grid", QOpenGLBuffer.VertexBuffer))}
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
                self.fill("grid", self.grid())
            if "colour" in self.changed:
                self.fill("colour", self.colours())
            self.changed = set()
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
            if not self.table_shown:
                self.program.setUniformValue("single", QVector4D(0.24, 0.28, 0.34, 1))
                self.program.disableAttributeArray("normal")
                self.program.disableAttributeArray("colour")
                self.attribute("grid", "corner", FLOAT, 0, 3, 12)
                gl.glDrawArrays(LINES, 0, self.grid_count)
            for name in ("corner", "normal", "colour"):
                self.program.disableAttributeArray(name)
            self.program.release()
            gl.glDisable(DEPTH_TEST)
        self.paint_notes()

    def grid(self):
        """Lines every 10 mm on the table, around the part."""
        reach = 10 * math.ceil(0.75 * self.size_ / 10)
        x0, y0 = (10 * round(v / 10) for v in self.centre[:2])
        steps = np.arange(-reach, reach + 1, 10.0)
        lines = [((x0 + s, y0 - reach, 0), (x0 + s, y0 + reach, 0)) for s in steps]
        lines += [((x0 - reach, y0 + s, 0), (x0 + reach, y0 + s, 0)) for s in steps]
        self.grid_count = 2 * len(lines)
        return np.array(lines, np.float32)

    def paint_notes(self):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        small = painter.font()
        small.setPointSizeF(9)
        painter.setFont(small)
        painter.setPen(QColor("#8b95a5"))
        if self.corners is None:
            painter.drawText(self.rect(), Qt.AlignCenter, "Your scan appears here")
        else:
            if self.colour == "height":
                self.paint_scale(painter)
            if not self.table_shown:
                painter.drawText(QRectF(14, self.height() - 28, 300, 18), Qt.AlignLeft, "1 square = 10 mm")
            self.paint_marks(painter)
        painter.end()

    def paint_scale(self, painter):
        height, top, left = min(220, self.height() - 110), 40, self.width() - 74
        ramp = cv2.applyColorMap(np.arange(255, -1, -1, dtype=np.uint8)[:, None], cv2.COLORMAP_TURBO)
        ramp = np.ascontiguousarray(ramp[:, :, ::-1])
        painter.drawImage(QRectF(left, top, 12, height), QImage(ramp.data, 1, 256, 3, QImage.Format_RGB888))
        painter.drawText(QRectF(left - 60, top - 24, 126, 18), Qt.AlignRight, "Height in mm")
        for k in range(5):
            value = self.span[1] + (self.span[0] - self.span[1]) * k / 4
            painter.drawText(QRectF(left + 18, top + height * k / 4 - 9, 60, 18), Qt.AlignVCenter, f"{value:.1f}")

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
        view, lens = self.matrices()
        m = np.array((lens * view).copyDataTo(), np.float32).reshape(4, 4)
        shown = self.corners if self.table_shown else self.corners[self.corners[:, 2] > 0.5]
        p = shown @ m[:, :3].T + m[:, 3]
        x, y = (p[:, 0] / p[:, 3] + 1) / 2 * self.width(), (1 - p[:, 1] / p[:, 3]) / 2 * self.height()
        away = (x - spot.x()) ** 2 + (y - spot.y()) ** 2
        for reach in (1.5, 3, radius):                 # farther away from the mouse only if there is nothing near it
            near = np.nonzero(away < reach ** 2)[0]
            if len(near):
                break
        else:
            return None
        front = near[p[near, 3] < p[near, 3].min() + 1.0]                  # not through the surface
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
