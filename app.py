#!/usr/bin/env python3
"""3D Scanner: control the lights and cameras, calibrate, scan, and look at the result in 3D.

    python app.py                  use the connected light and cameras
    python app.py --demo           try everything without hardware
    python app.py --folder NAME    where scans, calibration and settings are kept (default: 3D-Scans in your home)
"""
import argparse
import math
import os
import sys
import time
from functools import partial
from types import SimpleNamespace

import cv2
import numpy as np

for name in ("QT_QPA_PLATFORM_PLUGIN_PATH", "QT_QPA_FONTDIR"):       # OpenCV points Qt to its own, older files
    os.environ.pop(name, None)

from PySide6.QtCore import (QEvent, QMarginsF, QObject, QPointF, QProcess, QRectF, QSize, Qt, QTimer, QUrl,
                            Signal)
from PySide6.QtGui import (QAction, QColor, QDesktopServices, QFont, QIcon, QImage, QKeySequence, QPageLayout,
                           QPageSize, QPainter, QPalette, QPdfWriter, QPen, QPixmap, QShortcut)
from PySide6.QtWidgets import (QAbstractItemView, QApplication, QButtonGroup, QCheckBox, QComboBox, QDoubleSpinBox,
                               QFileDialog, QFrame, QGridLayout, QHBoxLayout, QLabel, QLayout, QLineEdit, QListWidget,
                               QListWidgetItem, QMainWindow, QMessageBox, QPlainTextEdit, QProgressBar, QPushButton,
                               QScrollArea, QSizePolicy, QSlider, QSpinBox, QStackedWidget, QTabWidget, QToolButton,
                               QVBoxLayout, QWidget)

import patterns
from projector import COLOURS, FIXED_CARDS, FRAMES, MODES, command, eleven
from capture import FRAME_US
from rig import (BOARD_POSITIONS, GUIDES, MOST_LIGHTS, SETUPS, SLOTS, WHITE, Rig, board_turn, card_names,
                 exposure_text, retaking, whole_frames)
from scan3d import CAMERAS
from view3d import View3D

BACK, PANEL, EDGE, TEXT, FAINT, BLUE = "#14171c", "#1c2027", "#2b313b", "#e4e8ef", "#97a1b1", "#3b82f6"
KINDS = {"good": ("#1c3a2c", "#4ade80", "✓"), "info": ("#1e2b42", "#7cb0ff", "i"),
         "warning": ("#40331a", "#fbbf24", "!"), "error": ("#47222a", "#ff8080", "!")}
STYLE = f"""
QMainWindow, QWidget#page, QScrollArea, QWidget#plain {{ background: {BACK}; }}
QWidget {{ color: {TEXT}; }}
QFrame#card {{ background: {PANEL}; border: 1px solid {EDGE}; border-radius: 10px; }}
QFrame#side {{ background: #101317; border-right: 1px solid {EDGE}; }}
QLabel {{ background: transparent; }}
QLabel[role="title"] {{ font-size: 20pt; font-weight: 600; }}
QLabel[role="head"] {{ font-size: 11.5pt; font-weight: 600; }}
QLabel[role="faint"] {{ color: {FAINT}; }}
QLabel[role="warn"] {{ color: #f0b458; }}
QLabel[role="big"] {{ font-size: 15pt; font-weight: 600; }}
QLabel[role="mono"] {{ font-family: "Ubuntu Mono", "Consolas", monospace; font-size: 11pt; color: #b9c6da; }}
QPushButton {{ background: #2a303a; border: 1px solid #3a424f; border-radius: 7px; padding: 7px 12px; }}
QPushButton:hover {{ background: #343b47; }}
QPushButton:pressed {{ background: #404957; }}
QPushButton:checked {{ background: {BLUE}; border-color: {BLUE}; color: white; }}
QPushButton:disabled {{ color: #5d6675; background: #20242b; border-color: {EDGE}; }}
QComboBox:disabled, QAbstractSpinBox:disabled, QLineEdit:disabled {{ color: #5d6675; }}
QCheckBox:disabled {{ color: #7d8797; }}
QPushButton[kind="main"] {{ background: {BLUE}; border-color: {BLUE}; color: white; font-weight: 600; }}
QPushButton[kind="main"]:hover {{ background: #5a97f8; }}
QPushButton[kind="main"]:disabled {{ background: #24344f; border-color: #24344f; color: #7387a8; }}
QPushButton[kind="big"] {{ background: {BLUE}; border-color: {BLUE}; color: white; font-weight: 600; font-size: 13pt;
                          padding: 13px; }}
QPushButton[kind="big"]:hover {{ background: #5a97f8; }}
QPushButton[kind="big"]:disabled {{ background: #24344f; border-color: #24344f; color: #7387a8; }}
QPushButton[kind="stop"] {{ background: #7c2d34; border-color: #7c2d34; color: white; }}
QPushButton[kind="stop"]:hover {{ background: #98383f; }}
QPushButton[kind="stop"]:disabled {{ background: #20242b; border-color: {EDGE}; color: #5d6675; }}
QPushButton[kind="link"] {{ background: transparent; border: none; color: #7cb0ff; padding: 4px; text-align: left; }}
QPushButton[kind="link"]:hover {{ color: #a9cbff; }}
QPushButton[kind="link"]:disabled {{ color: #5d6675; }}
QPushButton[kind="nav"] {{ background: transparent; border: none; border-radius: 9px; }}
QPushButton[kind="nav"]:hover {{ background: #1b2028; }}
QPushButton[kind="nav"]:checked {{ background: #22304a; }}
QToolButton {{ background: transparent; border: 2px solid transparent; border-radius: 7px; padding: 4px; color: {FAINT};
               font-size: 9pt; }}
QToolButton:hover {{ background: #262c36; }}
QToolButton:checked {{ border-color: {BLUE}; background: #22304a; color: white; }}
QTabWidget::pane {{ background: {PANEL}; border: 1px solid {EDGE}; border-radius: 10px; top: -1px; }}
QTabBar::tab {{ background: transparent; color: {FAINT}; padding: 9px 18px; border-bottom: 2px solid transparent; }}
QTabBar::tab:selected {{ color: white; border-bottom: 2px solid {BLUE}; }}
QTabBar::tab:hover {{ color: white; }}
QSlider::groove:horizontal {{ height: 5px; background: #363e4a; border-radius: 2px; }}
QSlider::sub-page:horizontal {{ background: {BLUE}; border-radius: 2px; }}
QSlider::handle:horizontal {{ background: white; width: 16px; height: 16px; margin: -6px 0; border-radius: 8px; }}
QSlider::sub-page:horizontal:disabled {{ background: #3d4552; }}
QSlider::handle:horizontal:disabled {{ background: #6a7382; }}
QProgressBar {{ background: #363e4a; border: none; border-radius: 4px; max-height: 8px; }}
QProgressBar::chunk {{ background: {BLUE}; border-radius: 4px; }}
QPlainTextEdit, QListWidget {{ background: #12151a; border: 1px solid {EDGE}; border-radius: 7px; }}
QListWidget::item {{ padding: 6px; }}
QListWidget::item:selected {{ background: #22304a; color: white; }}
QScrollArea {{ border: none; }}
QToolTip {{ background: #2a303a; color: {TEXT}; border: 1px solid #454e5c; padding: 5px; }}
"""


# ---------- small building blocks ----------
def label(text="", role="", wrap=False):
    w = QLabel(text)
    w.setProperty("role", role)
    w.setWordWrap(wrap)
    return w


def button(text, action=None, kind="", tip=""):
    w = QPushButton(text)
    w.setProperty("kind", kind)
    w.setToolTip(tip)
    w.setCursor(Qt.PointingHandCursor)
    if action:
        w.clicked.connect(lambda: action())
    return w


class NoWheel(QObject):
    """The mouse wheel scrolls the page. It changes a number or a list only after a click on it."""

    def eventFilter(self, widget, event):
        if event.type() == QEvent.Wheel and not widget.hasFocus():
            event.ignore()
            return True
        return False


NO_WHEEL = NoWheel()


def calm(widget):
    widget.setMinimumHeight(32)
    widget.setFocusPolicy(Qt.StrongFocus)
    widget.installEventFilter(NO_WHEEL)
    return widget


def missing_steps(rig, *more):
    """What must be done before: lines of text that open a page when they are clicked. more: (page, text)"""
    steps = [(0, f"Connect {rig.called(link)}") for link in rig.active() if not link.light]
    steps += [(1, "Connect the camera" + "s" * (rig.setup.cameras > 1))] * (not any(rig.cameras))
    return "".join(f"<br>→ <a style='color:#7cb0ff; text-decoration:none' href='{page}'>{text}</a>"
                   for page, text in (*steps, *more))


def tick(text, on=False, changed=None, tip=""):
    w = QCheckBox(text)
    colours = w.palette()
    colours.setColor(QPalette.Base, QColor("#4a5464"))            # otherwise the empty box can hardly be seen
    w.setPalette(colours)
    w.setChecked(on)
    w.setToolTip(tip)
    if changed:
        w.toggled.connect(changed)
    return w


def drop(options=(), chosen=None):
    """A drop-down list. options: (text, value). chosen(value) is called when the user picks one."""
    w = calm(QComboBox())
    for text, value in options:
        w.addItem(text, value)
    if chosen:
        w.activated.connect(lambda _: chosen(w.currentData()))
    return w


def lay(kind, *items, gap=8, margin=0):
    """A row or column. None is free space, a number a gap, (item, n) an item that takes n parts of the free space."""
    box = kind()
    box.setSpacing(gap)
    box.setContentsMargins(margin, margin, margin, margin)
    for item in items:
        item, stretch = item if isinstance(item, tuple) else (item, 0)
        if item is None:
            box.addStretch(1)
        elif isinstance(item, int):
            box.addSpacing(item)
        elif isinstance(item, QLayout):
            box.addLayout(item, stretch)
        else:
            box.addWidget(item, stretch)
    return box


row, column = partial(lay, QHBoxLayout), partial(lay, QVBoxLayout)


def holder(layout, name="plain"):
    w = QWidget()
    w.setObjectName(name)
    w.setLayout(layout)
    return w


def scroll(widget, back=PANEL):
    """Put a widget into an area that scrolls if the window is too small for it."""
    area = QScrollArea()
    area.setWidgetResizable(True)
    area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    area.setWidget(widget)
    widget.setObjectName("plain")
    for w, kind in ((area, "QScrollArea"), (widget, "QWidget#plain")):
        w.setStyleSheet(f"{kind} {{ background: {back}; }}")
    return area


class Card(QFrame):
    def __init__(self, title, *items, gap=10):
        super().__init__()
        self.setObjectName("card")
        self.setLayout(column(*([label(title, "head")] if title else []), *items, gap=gap, margin=15))


class Choice(QWidget):
    """Buttons of which one is pressed. options: (text, value)"""

    def __init__(self, options, chosen=None, chosen_now=None):
        super().__init__()
        self.buttons, self.chosen, self.value = {}, chosen, chosen_now
        for text, value in options:
            b = self.buttons[value] = button(text, partial(self.pick, value))
            b.setCheckable(True)
        self.setLayout(row(*((b, 1) for b in self.buttons.values()), gap=4))
        self.set(chosen_now)

    def pick(self, value):
        self.set(value)
        if self.chosen:
            self.chosen(value)

    def set(self, value):
        self.value = value
        for v, b in self.buttons.items():
            b.setChecked(v == value)


class NumberSlider(QWidget):
    """A slider and its value: a text, or without `text` a field to type in. `chosen` gets the value while it moves,
    but not more often than needed."""

    def __init__(self, low, high, value, chosen, text=None):
        super().__init__()
        self.slider, self.text = calm(QSlider(Qt.Horizontal)), text
        self.slider.setMinimumHeight(0)
        self.slider.setRange(low, high)
        self.slider.setValue(value)
        if text:
            self.number = label(text(value), "head")
            self.number.setMinimumWidth(52)
            self.number.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        else:
            self.number = spin(low, high, value)
            self.number.valueChanged.connect(self.slider.setValue)
        self.timer = QTimer(self, singleShot=True, interval=120, timeout=lambda: chosen(self.slider.value()))
        self.slider.valueChanged.connect(self.moved)
        self.setLayout(row((self.slider, 1), self.number))

    def show_number(self, value):
        if self.text:
            self.number.setText(self.text(value))
        else:
            self.number.setValue(value)

    def moved(self, value):
        self.show_number(value)
        if not self.timer.isActive():
            self.timer.start()

    def set(self, value):
        if not self.timer.isActive() and not self.slider.isSliderDown():
            self.slider.blockSignals(True)
            self.slider.setValue(value)
            self.slider.blockSignals(False)
            self.show_number(value)


class ExposureSlider(QWidget):
    """The exposure, over all that the cameras can do, on a slider that grows by the same factor at every step. From
    one frame of the light (8.33 ms) up it keeps to whole frames. Below, it warns: the light makes its grey levels
    by switching within each frame, so a shorter exposure sees only part of them, and the stripes come out wrong."""
    STEPS = 1000

    def __init__(self, low, high, value, chosen):
        super().__init__()
        self.low, self.high = low, high
        self.slider = calm(QSlider(Qt.Horizontal))
        self.slider.setMinimumHeight(0)
        self.slider.setRange(0, self.STEPS)
        self.number = label("", "head")
        self.number.setMinimumWidth(70)
        self.number.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.note = label("", "faint", True)
        self.slider.setToolTip("From one frame of the light (8.33 ms) up, the exposure keeps to whole frames. A shorter "
                               "exposure sees only part of a frame, so the stripes come out wrong: then the program "
                               "does not scan or calibrate. Shorter exposures are only for looking.")
        self.timer = QTimer(self, singleShot=True, interval=120, timeout=lambda: chosen(self.value()))
        self.slider.valueChanged.connect(self.moved)
        self.setLayout(column(row((self.slider, 1), self.number), self.note, gap=2))
        self.set(value)

    def value(self, position=None):
        """The exposure at this slider position (the slider's own if None), in microseconds."""
        position = self.slider.value() if position is None else position
        exposure = self.low * (self.high / self.low) ** (position / self.STEPS)
        if exposure >= 0.95 * FRAME_US and self.high >= FRAME_US:
            return min(max(1, round(exposure / FRAME_US)), int(self.high / FRAME_US)) * FRAME_US
        return float(np.clip(float(f"{exposure:.2g}"), self.low, self.high))

    def position(self, exposure):
        return round(self.STEPS * math.log(max(exposure, self.low) / self.low) / math.log(self.high / self.low))

    def show_number(self, exposure):
        self.number.setText(exposure_text(exposure))
        frames = whole_frames(exposure)
        warn = exposure < 0.99 * FRAME_US
        self.note.setText(f"{frames} frame{'s' * (frames > 1)} of the light" if frames else
                          "Shorter than one frame of the light: only for looking. Scans and calibration need "
                          "one frame or more" if warn else
                          "Not a whole number of frames of the light")
        self.note.setProperty("role", "warn" if warn else "faint")
        self.note.style().unpolish(self.note)
        self.note.style().polish(self.note)

    def moved(self, position):
        self.show_number(self.value(position))
        if not self.timer.isActive():
            self.timer.start()

    def set(self, exposure, low=None, high=None):
        """Show this exposure, and the range of the cameras if it is given."""
        if self.timer.isActive() or self.slider.isSliderDown():
            return
        if low and high and (low, high) != (self.low, self.high):
            self.low, self.high = low, high
        self.slider.blockSignals(True)
        self.slider.setValue(self.position(exposure))
        self.slider.blockSignals(False)
        self.show_number(exposure)


def spin(low, high, value, changed=None, suffix=""):
    w = calm(QSpinBox())
    w.setRange(low, high)
    w.setValue(value)
    w.setSuffix(suffix)
    if changed:
        w.valueChanged.connect(lambda _: changed())
    return w


def dot(colour, size=10):
    """A round dot as an icon."""
    picture = QPixmap(size, size)
    picture.fill(Qt.transparent)
    painter = QPainter(picture)
    painter.setRenderHint(QPainter.Antialiasing)
    painter.setPen(Qt.NoPen)
    painter.setBrush(QColor(colour))
    painter.drawEllipse(QRectF(1, 1, size - 2, size - 2))
    painter.end()
    return QIcon(picture)


class LightPicker(QWidget):
    """With several lights: the light that the page shows and changes. Only that one is on. Its dot is green if it
    is connected and answers, yellow if it does not answer, red if it is not connected."""

    def __init__(self, rig, text=""):
        super().__init__()
        self.rig, self.dots = rig, {colour: dot(colour) for colour in ("#4ade80", "#fbbf24", "#ff8080")}
        self.buttons = [button(f"Light {k + 1}", partial(rig.select_light, k)) for k in range(MOST_LIGHTS)]
        for b in self.buttons:
            b.setCheckable(True)
        self.setLayout(row(*([label(text)] if text else []), *((b, 1) for b in self.buttons), gap=4))

    def refresh(self):
        rig = self.rig
        self.setVisible(rig.setup.lights > 1)
        for k, b in enumerate(self.buttons):
            link = rig.links[k]
            b.setVisible(k < rig.setup.lights)
            b.setChecked(k == rig.current)
            b.setEnabled(not rig.busy)
            state = ("#4ade80", "connected") if link.light and link.answers else (
                ("#fbbf24", "connected, but it does not answer") if link.light else ("#ff8080", "not connected"))
            b.setIcon(self.dots[state[0]])
            b.setToolTip(f"Light {k + 1}: {state[1]}. Only the chosen light is on.")


def focus_buttons(rig):
    """Two buttons that turn the focus ring of the light for as long as they are held down."""
    out = []
    for text, step in (("⟲  Back", -1), ("Forward  ⟳", 1)):
        b = button(text, partial(rig.turn_focus, step), tip="Hold the button to keep turning")
        b.setAutoRepeat(True)
        b.setAutoRepeatInterval(320)
        out.append(b)
    return row(*((b, 1) for b in out))


THUMB = QSize(84, 84 * 9 // 16)                        # the small pictures on the Light page
FINEST = 5                                             # pixels a small picture needs for one stripe and its gap


def stripe_count(values):
    """How many stripes a card has across the picture: its strongest wave. 0 if the card is even."""
    line = np.frombuffer(values, np.uint8).astype(np.float32)
    waves = np.abs(np.fft.rfft(line - line.mean()))[1:]
    return int(np.argmax(waves)) + 1 if waves.size and waves.max() > 1 else 0


def pixmap(card, width=128):
    """A small picture of a card: (axis, values), or a whole picture. None if it is not known.

    Make it as large as it is shown: when Qt makes a picture of thin stripes smaller, false wide stripes appear.
    Stripes that are too thin even so are shown larger, with "×4" in the corner: the first quarter of the card."""
    height = width * 9 // 16
    zoom = 1
    if card is None:
        picture = np.full((height, width), 34, np.uint8)
    elif isinstance(card, tuple):
        axis, values = card
        n = width if axis == "vertical" else height
        zoom = max(1, math.ceil(FINEST * stripe_count(values) / n))
        line = np.frombuffer(values, np.uint8).astype(np.float32)
        line = line[:math.ceil(len(line) / zoom)]
        line = np.round(cv2.resize(line[None], (n, 1), interpolation=cv2.INTER_AREA)[0]).astype(np.uint8)
        picture = np.tile(line, (height, 1)) if axis == "vertical" else np.tile(line[:, None], (1, width))
    else:
        picture = cv2.resize(card, (width, height), interpolation=cv2.INTER_AREA)
    picture = np.ascontiguousarray(picture)
    out = QPixmap.fromImage(QImage(picture.data, width, height, width, QImage.Format_Grayscale8))
    if card is None:
        painter = QPainter(out)
        painter.setPen(QColor("#707a8a"))
        painter.drawText(out.rect(), Qt.AlignCenter, "?")
        painter.end()
    elif zoom > 1:                                     # say that it is larger than on the wall
        painter = QPainter(out)
        painter.setRenderHint(QPainter.Antialiasing)
        font = painter.font()
        font.setPixelSize(max(9, height // 4))
        font.setBold(True)
        painter.setFont(font)
        text = f"×{zoom}"
        size = painter.fontMetrics().size(0, text)
        box = QRectF(width - size.width() - 9, height - size.height() - 3, size.width() + 6, size.height() + 1)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(20, 24, 30, 215))
        painter.drawRoundedRect(box, 3, 3)
        painter.setPen(QColor("#e8ecf2"))
        painter.drawText(box, Qt.AlignCenter, text)
        painter.end()
    return out


class LiveView(QWidget):
    """A camera picture with notes on it. With tight=True it is only as high as the picture needs."""

    def __init__(self, tight=False):
        super().__init__()
        self.empty, self.image, self.corners, self.dots, self.cross, self.note = "", None, None, [], False, None
        self.setMinimumSize(100, 62)
        self.ratio, policy = 0.625, QSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        policy.setHeightForWidth(tight)
        self.setSizePolicy(policy)

    def heightForWidth(self, width):
        return round(width * self.ratio)

    def show_view(self, view):
        if view is None:
            return
        h, w = view.image.shape[:2]
        self.image = QImage(view.image.data, w, h, 3 * w, QImage.Format_RGB888).copy()
        self.corners = view.corners
        if self.ratio != h / w:
            self.ratio = h / w
            self.updateGeometry()
        self.update()

    def follow(self, camera, text="No camera"):
        """Without a camera, show this text instead of the last picture."""
        if camera and not self.image:
            self.empty = "Waiting for the first picture ..."
        elif not camera:
            self.image, self.corners, self.empty = None, None, text
        self.update()

    def paintEvent(self, _):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setRenderHint(QPainter.SmoothPixmapTransform)
        painter.fillRect(self.rect(), QColor("#0b0d10"))
        if self.image is None:
            painter.setPen(QColor(FAINT))
            painter.drawText(self.rect().adjusted(12, 0, -12, 0), Qt.AlignCenter | Qt.TextWordWrap, self.empty)
            return
        scale = min(self.width() / self.image.width(), self.height() / self.image.height())
        w, h = self.image.width() * scale, self.image.height() * scale
        area = QRectF((self.width() - w) / 2, (self.height() - h) / 2, w, h)
        painter.drawImage(area, self.image)
        if self.cross:
            painter.setPen(QPen(QColor(90, 200, 255, 170), 1))
            painter.drawLine(QPointF(area.center().x(), area.top()), QPointF(area.center().x(), area.bottom()))
            painter.drawLine(QPointF(area.left(), area.center().y()), QPointF(area.right(), area.center().y()))
        painter.setPen(Qt.NoPen)
        for spots, colour, size in ((self.dots, QColor(80, 160, 255, 130), 1.6), (self.corners, QColor("#4ade80"), 2.6)):
            painter.setBrush(colour)
            for x, y in spots if spots is not None else ():
                painter.drawEllipse(QPointF(area.left() + x * w, area.top() + y * h), size, size)
        if self.note:
            text, colour = self.note
            box = painter.fontMetrics().boundingRect(text).adjusted(-9, -5, 9, 5)
            box.moveTopLeft(area.topLeft().toPoint() + QPointF(8, 8).toPoint())
            painter.setBrush(QColor(16, 19, 24, 215))
            painter.drawRoundedRect(box, 6, 6)
            painter.setPen(QColor(colour))
            painter.drawText(box, Qt.AlignCenter, text)


class Trace(QWidget):
    """The last values as a line, newest at the right, and a dashed line at the best one."""

    def __init__(self):
        super().__init__()
        self.values, self.best = [], 0.0
        self.setFixedHeight(40)

    def add(self, value):
        self.values, self.best = self.values[-199:] + [value], max(self.best, value)
        self.update()

    def clear(self):
        self.values, self.best = [], 0.0
        self.update()

    def paintEvent(self, _):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#0b0d10"))
        if len(self.values) < 2:
            return
        w, h = self.width(), self.height()
        best = max(self.best, 1e-9)                    # it is 0 if the lens cap is on
        place = [QPointF(w * (1 + (k - len(self.values) + 1) / 199), h * (1 - 0.8 * v / best))
                 for k, v in enumerate(self.values)]
        painter.setPen(QPen(QColor(FAINT), 1, Qt.DashLine))
        painter.drawLine(QPointF(0, 0.2 * h), QPointF(w, 0.2 * h))
        good = self.values[-1] > 0.93 * self.best
        painter.setPen(QPen(QColor("#4ade80" if good else BLUE), 2))
        painter.drawPolyline(place)


class Pose(QWidget):
    """A drawing of how to hold the calibration board: as the cameras see it."""

    def __init__(self):
        super().__init__()
        self.number = 0
        self.setFixedSize(128, 80)

    def show_number(self, number):
        self.number = number % len(BOARD_POSITIONS)
        self.update()

    def paintEvent(self, _):
        _, moved, angles = BOARD_POSITIONS[self.number]
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setPen(QPen(QColor("#3a424f"), 1))
        painter.setBrush(QColor("#0b0d10"))
        painter.drawRoundedRect(QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5), 5, 5)
        i, j = np.meshgrid(np.linspace(-0.5, 0.5, 9), np.linspace(-0.375, 0.375, 7))
        points = np.stack([i, j, 0 * i], -1) @ board_turn(angles).T + moved
        points = points[..., :2] * (60 * 1.6 / (1.6 + points[..., 2:])) + (self.width() / 2, self.height() / 2)
        painter.setPen(Qt.NoPen)
        for y in range(6):
            for x in range(8):
                painter.setBrush(QColor("#20252e" if (x + y) % 2 else "#e4e8ef"))
                painter.drawPolygon([QPointF(*points[b, a]) for b, a in ((y, x), (y, x + 1), (y + 1, x + 1), (y + 1, x))])


class Page(QWidget):
    """One of the four pages. refresh() is called whenever the state of the rig changes."""

    def __init__(self, rig, title, hint, *right):
        super().__init__()
        self.setObjectName("page")
        self.rig, self.body, self.views, self.subtitle = rig, QVBoxLayout(), [], label(hint, "faint")
        self.setLayout(column(row(label(title, "title"), 10, (self.subtitle, 1), *right), self.body, gap=14, margin=20))
        self.layout().setStretch(1, 1)

    def enter(self):
        for view in self.views:
            view.image = None                          # the last picture may be old

    def leave(self):
        self.rig.set_live(False)

    def refresh(self):
        pass

    def open_page(self, number):
        self.window().go_to(int(number))


# ---------- 1: light ----------
class LightPage(Page):
    def __init__(self, rig):
        self.state, self.off = label(), button("Disconnect", rig.disconnect_light, tip="So that another program can use it")
        super().__init__(rig, "Light", "Everything the light can do", self.state, self.off)

        self.port = drop(chosen=lambda _: self.refresh())
        self.link = button("Connect", lambda: rig.connect_light(self.port.currentData()), "main")
        self.join_title, self.join_text = label("", "head"), label("", "", True)
        self.join = Card("", self.join_title, self.join_text, row((self.port, 1), self.link, gap=10))
        self.picker, self.port_of = LightPicker(rig, "This page shows and changes"), None

        self.led = Choice([("On", True), ("Off", False)], rig.set_led)
        self.brightness = NumberSlider(0, 249, rig.brightness, rig.set_brightness)
        self.mode = drop([(text, MODES[value]) for text, value in (
            ("Normal, stays on", "normal"), ("Normal, off after 3 minutes", "normal-auto-off"),
            ("Test, stays on", "test"), ("Test, off after 3 minutes", "test-auto-off"))], rig.set_mode)
        self.start = drop([("Nothing", -1)] + [(text, number) for number, text in FIXED_CARDS.items()]
                          + [(f"Slot {slot}", slot) for slot in range(SLOTS)], rig.set_start_card)
        self.start.setCurrentIndex(max(0, self.start.findData(rig.start_card)))
        self.start.setToolTip("When the light gets power, it shows this picture. This works while this program is open.\n"
                              "The document explains how to do it without the computer.")
        self.controls = Card(
            "Controls", label("Light"), self.led, 6, label("Brightness"), self.brightness, 6,
            label("Focus. Hold to keep turning"), focus_buttons(rig), 6,
            label("Colour. Only for colour models"), Choice([(c.title(), n) for c, n in COLOURS.items()], rig.set_colour), 6,
            label("Mode"), self.mode, 6,
            label("After power-on, show"), self.start, None, gap=7)
        self.controls.setFixedWidth(312)

        self.tabs, play = QTabWidget(), PlayTab(rig)
        self.sheets = [PicturesTab(rig), StoreTab(rig), play, CommandsTab(rig, play.packet)]
        play.changed.connect(self.sheets[-1].refresh_bytes)
        for sheet, text in zip(self.sheets, ("Show a picture", "Store pictures", "Play", "All commands")):
            self.tabs.addTab(sheet if sheet is self.sheets[-1] else scroll(sheet), text)
        self.body.addLayout(column(self.picker, self.join, (row(self.controls, (self.tabs, 1), gap=14), 1), gap=14))

    def refresh(self):
        rig = self.rig
        ready = bool(rig.light) and not rig.busy
        several, name = rig.setup.lights > 1, rig.called(rig.chosen)
        if rig.light:
            text = f"Connected to {rig.port}" + ("" if rig.answers else f", but {name} does not answer")
        else:
            text = "Connecting ..." if rig.connecting else "Not connected"
        text = f"Light {rig.current + 1}: {text[:1].lower()}{text[1:]}" if several else text
        self.state.setText(f"<span style='color:{'#4ade80' if rig.light and rig.answers else '#fbbf24'}'>●</span>&nbsp; {text}")
        self.off.setVisible(bool(rig.light) and not rig.room)
        self.off.setEnabled(not rig.busy)
        self.picker.refresh()
        self.join_title.setText(f"Connect {name}")
        self.join_text.setText(
            "1. Switch the light on.    2. Plug its USB cable into this computer.    3. Choose its port here and press "
            "Connect. From then on it connects by itself, as long as you use the same USB socket." + (
                " Do this for each light: choose it above. Each light needs a USB socket of its own." if several else ""))

        names, users = [p.device for p in rig.ports], {link.port: link for link in rig.active() if link.light}
        if ([self.port.itemData(k) for k in range(1, self.port.count())] != names or not self.port.count()
                or self.port_of != (rig.current, tuple(users))):
            self.port_of = rig.current, tuple(users)
            self.port.clear()
            self.port.addItem("Choose the port. It appears here when the cable is plugged in", None)
            for p in rig.ports:
                user = users.get(p.device)
                taken = f"   (used by {rig.called(user)})" if user and user is not rig.chosen else ""
                self.port.addItem(f"{p.device}   {p.description if p.description != 'n/a' else 'built-in port'}{taken}",
                                  p.device)
            usual = rig.saved_port()
            self.port.setCurrentIndex(max(0, self.port.findData(usual if usual in names else rig.suggested_port())))
            self.start.setCurrentIndex(max(0, self.start.findData(rig.start_card)))
        self.join.setVisible(not rig.light and not rig.room)
        self.port.setEnabled(bool(names))
        self.link.setEnabled(bool(self.port.currentData()) and not rig.connecting and not rig.busy)

        for k in range(self.start.count()):
            slot = self.start.itemData(k)
            if 0 <= slot < SLOTS and rig.memory.slots[slot]:
                self.start.setItemText(k, f"Slot {slot}: {rig.title(slot)}")
        self.controls.setEnabled(ready)
        self.led.set(rig.led)
        self.brightness.set(rig.brightness)
        self.mode.setCurrentIndex(self.mode.findData(rig.mode))
        for sheet in self.sheets:
            sheet.refresh(ready)


class PicturesTab(QWidget):
    """A small picture of everything in the light. One click shows it."""

    def __init__(self, rig):
        super().__init__()
        self.rig, self.group, self.thumbs, self.known = rig, QButtonGroup(self), {}, {}
        self.now = label("", "faint")
        fixed, stored = QGridLayout(), QGridLayout()
        for grid in (fixed, stored):
            grid.setSpacing(2)
            grid.setColumnStretch(7, 1)
        for k, (number, text) in enumerate(FIXED_CARDS.items()):
            self.add(fixed, k, number, text)
            self.thumbs[number].setIcon(QIcon(pixmap(patterns.fixed_picture(number), THUMB.width())))
        for slot in range(SLOTS):
            self.add(stored, slot, slot, f"Slot {slot}")
        self.setLayout(column(
            row(label("Built in", "head"), 10, label("Drawn from the manual: the real pictures can look a little different.",
                                                     "faint"), None), fixed, 8,
            row(label("Stored in the light", "head"), 10, (self.now, 1), button("◀  Previous", partial(rig.show_next, -1)),
                button("Next  ▶", partial(rig.show_next, 1))), stored,
            label("×4 means: the stripes are too thin for a small picture, so it shows the first quarter of the picture, "
                  "4 times larger. A question mark means: this program did not store the picture, so it cannot know it. "
                  "Click it to see it on the wall.", "faint", True), None, gap=6, margin=14))

    def add(self, grid, k, number, text):
        b = self.thumbs[number] = QToolButton()
        b.setToolButtonStyle(Qt.ToolButtonTextUnderIcon)
        b.setIconSize(THUMB)
        b.setText(text)
        b.setCheckable(True)
        b.setCursor(Qt.PointingHandCursor)
        b.clicked.connect(partial(self.rig.show, number))
        self.group.addButton(b)
        grid.addWidget(b, k // 7, k % 7)

    def refresh(self, ready):
        self.setEnabled(ready)
        for slot, content in enumerate(self.rig.memory.slots):
            if self.known.get(slot, 0) is not content:
                self.known[slot] = content
                self.thumbs[slot].setIcon(QIcon(pixmap(content and content.card, THUMB.width())))
                self.thumbs[slot].setToolTip(f"Slot {slot} = 0x{slot:02X}: {self.rig.title(slot)}")
        self.group.setExclusive(False)
        for number, b in self.thumbs.items():
            b.setChecked(number == self.rig.shown)
        self.group.setExclusive(True)
        shown = self.rig.shown
        where = f"slot {shown}: " if shown is not None and shown < SLOTS else ""
        self.now.setText("The light is off" if not self.rig.led else self.rig.now_playing() or (
            "" if shown is None else f"On the wall now: {where}{self.rig.title(shown)}"))


class StoreTab(QWidget):
    """Write ready-made sets or a picture of your own into the light."""

    def __init__(self, rig):
        super().__init__()
        self.rig, self.file_values, self.stores = rig, None, []
        sets = QGridLayout()
        sets.setHorizontalSpacing(14)
        sets.setVerticalSpacing(4)
        sets.setColumnStretch(1, 1)
        for k, (name, title, text) in enumerate((
                ("scan", "Scan set", "18 pictures. Stored automatically when you scan"),
                ("scan-rows", "Scan set, horizontal", "The same with horizontal stripes, for a light on a bar beside the "
                 "camera. Stored automatically when you scan"),
                ("calibration", "Calibration set", "21 pictures. Stored automatically when you calibrate"),
                ("lines", "Line widths", "21 pictures with three lines, from wide to narrow"),
                ("ramp", "Grey steps", "21 even greys from black to white, to test the brightness"),
                ("factory", "Factory set", "The 23 pictures of a new light, rebuilt from the manual"))):
            self.stores.append(button("Store", partial(self.store_set, name)))
            self.stores[-1].setStyleSheet("padding: 4px 12px;")
            for x, w in enumerate((label(title), label(text, "faint"), self.stores[-1])):
                sets.addWidget(w, k, x)

        self.kind = Choice([("Smooth stripes", "smooth"), ("Sharp stripes", "sharp"), ("Lines", "lines"),
                            ("Grey", "grey"), ("From a file", "file")], self.kind_chosen, "smooth")
        self.axis = Choice([("Vertical", "vertical"), ("Horizontal", "horizontal"), ("Both, as a grid", "both")],
                           lambda _: self.draw(), "vertical")
        self.count, self.rows = spin(1, 320, 16, self.draw), spin(1, 180, 9, self.draw)
        self.shift, self.place = spin(0, 99, 0, self.draw, " %"), spin(0, 100, 50, self.draw, " %")
        self.width_, self.steps = spin(1, 1280, 8, self.draw, " px"), spin(1, 21, 1, self.draw)
        self.low, self.high = spin(0, 255, 0, self.draw), spin(0, 255, 255, self.draw)
        self.slot = spin(0, SLOTS - 1, SLOTS - 1, self.draw)
        self.slot.setPrefix("slot ")
        self.fields = {}
        form = QGridLayout()
        form.setHorizontalSpacing(12)
        form.setVerticalSpacing(8)
        for k, (text, w) in enumerate((("", self.count), ("Rows", self.rows), ("Moved by", self.shift),
                                       ("Steps", self.steps), ("Position", self.place), ("Width", self.width_),
                                       ("Darkest", self.low), ("Brightest", self.high))):
            self.fields[w] = label(text)
            form.addWidget(self.fields[w], k, 0)
            form.addWidget(w, k, 1)
        form.setRowStretch(9, 1)
        self.preview = QLabel()
        self.preview.setFixedSize(320, 180)
        self.note = label("", "faint", True)
        self.save, self.where = button("Store and show", self.store_own, "main"), label("Store it in")
        self.setLayout(column(
            label("Make your own picture", "head"), self.kind, self.axis,
            row(form, 14, column(self.preview, self.note, None), gap=0), row(self.where, self.slot, self.save, None), 16,
            label("Ready-made sets", "head"), sets,
            label("Each picture takes one second. A set replaces the pictures from slot 0 up.", "faint"), None,
            gap=9, margin=16))
        self.draw()

    def refresh(self, ready):
        for b in self.stores + [self.save]:
            b.setEnabled(ready)

    def store_set(self, name):
        self.rig.store(name, patterns.SETS[name](), card_names(name))

    def kind_chosen(self, kind):
        if kind == "file":
            path, _ = QFileDialog.getOpenFileName(self, "Choose a picture", "", "Pictures (*.png *.jpg *.jpeg *.bmp *.tif)")
            data = np.fromfile(path, np.uint8) if path else np.zeros(0, np.uint8)
            picture = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE) if len(data) else None
            if picture is None:
                self.kind.set("smooth")
                if path:
                    self.rig.message.emit("warning", f"Cannot read {os.path.basename(path)}. Is it a picture?")
            else:
                self.file_values = cv2.resize(picture, (patterns.WIDTH, patterns.HEIGHT), interpolation=cv2.INTER_AREA)
        self.draw()

    def grid(self):
        return self.axis.value == "both" and self.kind.value != "grey"

    def cards(self):
        """The pictures as the user described them: one, several steps, or the two halves of a grid."""
        kind, low, high, out = self.kind.value, self.low.value(), self.high.value(), []
        if kind == "grey":
            return [patterns.flat(high)]
        for axis in ("vertical", "horizontal") if self.grid() else (self.axis.value,):
            number = self.rows.value() if self.grid() and axis == "horizontal" else self.count.value()
            if kind == "lines":
                places = [(k + 0.5) / number for k in range(number)] if number > 1 else [self.place.value() / 100]
                out.append(patterns.lines(axis, places, self.width_.value(), low, high))
            elif kind == "file":
                out.append((axis, bytes(self.file_values.mean(0 if axis == "vertical" else 1).round().astype(np.uint8))))
            else:
                steps = 1 if self.grid() else self.steps.value()
                out += [patterns.stripes(axis, number, self.shift.value() / 100 + k / steps, low, high, kind == "sharp")
                        for k in range(steps)]
        return out

    def draw(self):
        kind, grid, cards = self.kind.value, self.grid(), self.cards()
        waves, n = kind in ("smooth", "sharp"), len(cards)
        for w, used in ((self.count, waves or kind == "lines"), (self.rows, grid and kind != "file"), (self.shift, waves),
                        (self.steps, waves and not grid), (self.place, kind == "lines" and self.count.value() == 1),
                        (self.width_, kind == "lines"), (self.low, kind not in ("grey", "file")), (self.high, kind != "file")):
            w.setVisible(used)
            self.fields[w].setVisible(used)
        self.fields[self.count].setText("Columns" if grid else "Number of lines" if kind == "lines" else "Number of stripes")
        self.fields[self.high].setText("Grey, 0 to 255" if kind == "grey" else "Brightest")
        self.axis.setVisible(kind != "grey")
        for w in (self.where, self.slot):
            w.setVisible(not grid)
        if grid:                                       # what the eye sees: the mean of both
            across, down = (np.frombuffer(values, np.uint8).astype(np.float32) for _, values in cards)
            self.preview.setPixmap(pixmap(((across[None] + down[:, None]) / 2).astype(np.uint8), 320))
            self.note.setText("The light can store only stripes. For a grid it shows vertical and horizontal stripes in turn, "
                              "120 times per second, and the eye sees both. This uses slots 0 to 19.")
        else:
            self.slot.setMaximum(SLOTS - n)
            self.preview.setPixmap(pixmap(cards[0], 320))
            notes = ["The light can store only straight stripes, so a picture is averaged along them."] if kind == "file" else []
            if n > 1:
                notes.append(f"{n} pictures in {n} slots. In each one the stripes have moved on by 1/{n} of their distance.")
            if self.slot.value() <= 20:
                notes.append("The program uses slots 0 to 20 itself, for scans, for the calibration and for white light. Your "
                             "picture is safe in slot 21 or 22.")
            self.note.setText(" ".join(notes))
        self.save.setText("Store and play" if grid else "Store and show")

    def store_own(self):
        cards, rig, kind, number = self.cards(), self.rig, self.kind.value, self.count.value()
        text = {"grey": f"grey {self.high.value()}", "file": "from a file"}.get(
            kind, f"{number} {'line' if kind == 'lines' else kind + ' stripe'}{'s' * (number != 1)}")
        if self.grid():
            names = [f"Your grid, {axis}" for axis, _ in cards]
            rig.store("", cards * 10, names * 10, 0, lambda: rig.play(0, 20, 1 / 120, True))
        else:
            slot, n = self.slot.value(), len(cards)
            names = [f"Your picture: {text}" + (f", {axis}" if kind != "grey" else "")
                     + (f", step {k + 1} of {n}" if n > 1 else "") for k, (axis, _) in enumerate(cards)]
            rig.store("", cards, names, slot, lambda: rig.show(slot))


class PlayTab(QWidget):
    changed = Signal()

    def __init__(self, rig):
        super().__init__()
        self.rig = rig
        self.first, self.last = spin(0, SLOTS - 1, 0, self.describe), spin(0, SLOTS - 1, 17, self.describe)
        self.time = drop([(f"{1000 * n / 120:.1f} ms   ({120 / n:g} per second)", n / 120) for n in FRAMES]
                         + [(f"{seconds:g} s", seconds) for seconds in (0.5, 1, 2, 5, 10)])
        self.time.setCurrentIndex(self.time.findData(0.5))
        self.time.currentIndexChanged.connect(lambda _: self.describe())
        self.repeat = tick("Repeat until I press Stop")
        self.start, self.stop = button("▶  Play", self.play, "main"), button("■  Stop", rig.stop_playing, "stop")
        self.note = label("", "faint", True)
        form = QGridLayout()
        form.setHorizontalSpacing(14)
        form.setVerticalSpacing(12)
        for k, (text, w) in enumerate((("From slot", self.first), ("To slot", self.last), ("Time per picture", self.time))):
            form.addWidget(label(text), k, 0)
            form.addWidget(w, k, 1)
        form.setColumnStretch(2, 1)
        self.setLayout(column(label("Play stored pictures one after the other", "head"), form, self.repeat,
                              row(self.start, self.stop, None), self.note, None, gap=14, margin=18))
        self.describe()

    def values(self):
        first, last = self.first.value(), self.last.value()
        return first, last - first + 1, self.time.currentData()

    def describe(self):
        first, count, seconds = self.values()
        if count < 1:
            text = "The last slot must not be smaller than the first one."
        elif count > 21 and seconds <= 0.25:
            text = "The light can play at most 21 pictures in one go."
        else:
            text = f"{count} pictures in {count * seconds:.3g} seconds. " + (
                "The light runs by itself and sends one trigger pulse per picture to the cameras." if seconds <= 0.25 else
                "The computer changes the pictures. This is too slow for the light to do it by itself.")
        self.note.setText(text)
        self.refresh(bool(self.rig.light) and not self.rig.busy)
        self.changed.emit()

    def refresh(self, ready):
        first, count, seconds = self.values()
        self.start.setEnabled(ready and not self.rig.playing and count >= 1 and (count <= 21 or seconds > 0.25))
        self.stop.setEnabled(ready and self.rig.playing)

    def play(self):
        self.rig.play(*self.values(), self.repeat.isChecked())

    def packet(self):
        """The bytes of the play command, or None if the light cannot play this by itself."""
        first, count, seconds = self.values()
        return command(0x07, first, round(seconds * 120), count) if 1 <= count <= 21 and seconds <= 0.25 else None


class CommandsTab(QWidget):
    """The whole command list of the vendor with the exact bytes, a field for other commands, and a log."""

    def __init__(self, rig, play_packet):
        super().__init__()
        self.rig, self.lines, self.last, self.repeats = rig, [], None, 0
        self.slot = spin(0, 255, 0x1C, self.refresh_bytes)
        table = QGridLayout()
        table.setHorizontalSpacing(18)
        table.setVerticalSpacing(4)
        table.setColumnStretch(3, 1)
        entries = [
            ("Light on", lambda: command(0x08, 1)), ("Light off", lambda: command(0x08, 0)),
            ("Brightness as on the slider", lambda: command(0x02, rig.brightness)),
            ("Focus, one step forward", lambda: command(0x03, 1)), ("Focus, one step back", lambda: command(0x03, 2)),
            ("Normal mode, stays on", lambda: command(0x04, 0x0F)),
            ("Normal mode, off after 3 minutes", lambda: command(0x04, 0x00)),
            ("Test mode, stays on", lambda: command(0x04, 0xFF)),
            ("Test mode, off after 3 minutes", lambda: command(0x04, 0xF0)),
            *((f"Colour {name}", partial(command, 0x0A, n)) for name, n in COLOURS.items()),
            *((f"Show {text.lower()}" + ", stripes on some lights" * (n == WHITE), partial(command, 0x01, n))
              for n, text in FIXED_CARDS.items()),
            ("Show picture number", lambda: command(0x01, self.slot.value())),
            ("Play, as set under Play", play_packet)]
        for k, (text, packet) in enumerate(entries):
            shown, send = label("", "mono"), button("Send", lambda p=packet: rig.send(p()))
            send.setStyleSheet("padding: 3px 12px;")
            name = label(text)
            table.addLayout(row(name, self.slot, None), k, 0) if text.endswith("number") else table.addWidget(name, k, 0)
            table.addWidget(shown, k, 1)
            table.addWidget(send, k, 2)
            self.lines.append((shown, packet, send))
        self.own, self.own_bytes = QLineEdit(), label("", "mono")
        self.own.setPlaceholderText("for example 08 01")
        self.own.setFixedWidth(190)
        self.own.textChanged.connect(self.refresh_bytes)
        self.own.returnPressed.connect(self.send_own)
        self.long = tick("Send 11 bytes instead of 10, if your light ignores the commands", rig.long, rig.set_long,
                         "Some examples of the vendor have one more 00 before the last byte.")
        self.own_send = button("Send", self.send_own)
        self.log = QPlainTextEdit(readOnly=True)
        self.log.setFont(QFont("Ubuntu Mono", 10))
        self.log.setMaximumBlockCount(2000)
        self.setLayout(column(
            (scroll(holder(table)), 3), self.long,
            label("Any other command. Type the bytes after 54 80, the rest is added for you", "head"),
            row(self.own, self.own_bytes, self.own_send, None, gap=14),
            row(label("Sent to the light, and its answers", "head"), None, button("Save ...", self.save_log, "link"),
                button("Clear", self.log.clear, "link")),
            (self.log, 2), gap=8, margin=14))
        rig.packet.connect(self.note)
        self.refresh_bytes()

    def own_packet(self):
        """The packet for the typed bytes, or None with the reason in own_bytes."""
        try:
            words = self.own.text().lower().replace("0x", " ").replace(",", " ").split()
            typed = b"".join(bytes.fromhex(word.zfill(2)) for word in words)
        except ValueError:
            self.own_bytes.setText("Use pairs of 0 to 9 and A to F")
            return None
        if typed[:2] == b"\x54\x80":                   # a complete packet: without its start and its checksum
            typed = typed[2:9]
        if not typed:
            self.own_bytes.setText("")
            return None
        if len(typed) > 7 or typed[0] == 0x09:
            self.own_bytes.setText("Use Store pictures for this" if typed[0] == 0x09 else "At most 7 bytes")
            return None
        packet = b"\x54\x80" + typed.ljust(7, b"\0")
        packet += bytes([np.bitwise_xor.reduce(np.frombuffer(packet, np.uint8))])
        self.own_bytes.setText(self.written(packet))
        return packet

    def written(self, packet):
        return (eleven(packet) if self.rig.long else packet).hex(" ").upper()

    def save_log(self):
        path, _ = QFileDialog.getSaveFileName(self, "Save the list", os.path.join(self.rig.folder, "commands.txt"), "Text (*.txt)")
        try:
            if path:
                with open(path, "w") as f:
                    f.write(self.log.toPlainText() + "\n")
        except OSError as error:
            self.rig.report(error)

    def send_own(self):
        if self.own_send.isEnabled():
            self.rig.send(self.own_packet())

    def refresh_bytes(self):
        ready = bool(self.rig.light) and not self.rig.busy
        for shown, packet, send in self.lines:
            packet = packet()
            shown.setText(self.written(packet) if packet else "only up to 250 ms and 21 pictures")
            send.setEnabled(ready and bool(packet))
        self.own_send.setEnabled(ready and bool(self.own_packet()))

    def refresh(self, ready):
        self.refresh_bytes()

    def note(self, number, packet, answer):
        text = packet.hex(" ").upper() if len(packet) < 20 else f"{packet[:7].hex(' ').upper()} ... {len(packet)} bytes"
        if self.rig.setup.lights > 1:
            text = f"light {number + 1}:  {text}"
        text += "   answer: " + (answer.hex(" ").upper() if answer else "none")
        if text == self.last:                          # playing in a loop: count instead of filling the log
            self.repeats += 1
            cursor = self.log.textCursor()
            cursor.movePosition(cursor.MoveOperation.End)
            cursor.select(cursor.SelectionType.BlockUnderCursor)
            cursor.removeSelectedText()
            self.log.appendPlainText(f"{time.strftime('%H:%M:%S')}  {text}   ({self.repeats} times)")
        else:
            self.last, self.repeats = text, 1
            self.log.appendPlainText(f"{time.strftime('%H:%M:%S')}  {text}")


# ---------- 2: cameras ----------
class CamerasPage(Page):
    def __init__(self, rig):
        self.search = button("Search again", rig.look_for_cameras)
        self.swap = button("Swap left and right", self.swap_sides)
        super().__init__(rig, "Cameras", "Aim and focus both cameras, then set the exposure", self.swap, self.search)
        self.picks, self.traces, self.notes, self.traced, self.trace_from, self.used = [], [], [], None, 0.0, None
        self.cards, self.titles = [], []
        sides = QHBoxLayout()
        sides.setSpacing(14)
        for side in CAMERAS:
            view, pick, trace, note = LiveView(), drop(chosen=lambda _: self.refresh()), Trace(), label("", "faint")
            for group, w in ((self.views, view), (self.picks, pick), (self.traces, trace), (self.notes, note)):
                group.append(w)
            self.titles.append(label(f"{side.title()} camera", "head"))
            self.cards.append(Card("", row(self.titles[-1], 10, (pick, 1)), (view, 1), row(label("Sharpness"), (trace, 1)),
                                   note))
            sides.addWidget(self.cards[-1], 1)
        self.use = button("Use these cameras", self.open, "big")
        self.use.setMinimumWidth(320)

        self.cross, self.checker = button("Show the cross", partial(rig.show, 0x18)), button(
            "Show the checkerboard", partial(rig.show, 0x1C))
        middle = tick("Mark the middle of the pictures", False, self.mark_middle)
        red = tick("Show too bright parts in red", True, lambda on: setattr(rig, "mark_bright", on))
        self.auto = button("Find the best exposure", rig.find_exposure)
        self.exposure = ExposureSlider(*rig.exposure_range, rig.exposure, rig.set_exposure)
        self.brightness = NumberSlider(0, 249, rig.brightness, rig.set_brightness)
        sliders = QGridLayout()
        for k, (text, slider) in enumerate((("Exposure", self.exposure), ("Brightness", self.brightness))):
            sliders.addWidget(label(text), k, 0)
            sliders.addWidget(slider, k, 1)
        self.aim, self.focus = label("", "faint", True), label("", "faint", True)
        self.picker = LightPicker(rig)
        self.steps = holder(row(
            (Card("1  Aim", self.aim, self.cross, middle, None, gap=8), 1),
            (Card("2  Focus", self.focus, self.picker, self.checker, focus_buttons(rig), None, gap=8), 1),
            (Card("3  Exposure", self.auto, sliders, red, None, gap=8), 1), gap=14))
        self.body.addLayout(column((sides, 1), row(None, self.use, None), self.steps, gap=12))
        rig.live.connect(self.show_live)

    def enter(self):
        super().enter()
        self.rig.set_live(True)
        if self.rig.light and self.rig.shown is None:
            self.rig.show(WHITE)
        if not any(self.rig.cameras) and not self.rig.found:
            self.rig.look_for_cameras()

    def mark_middle(self, on):
        for view in self.views:
            view.cross = on
            view.update()

    def show_live(self, views):
        if not self.isVisible():
            return
        for k, view in enumerate(views):
            if view is None:
                continue
            self.views[k].show_view(view)
            if time.time() > self.trace_from:
                self.traces[k].add(view.sharp)
            if not self.rig.led:
                text = "The light is off."
            elif view.too_bright > 1:
                text = f"Too bright: {view.too_bright:.0f}% of the picture. Use a shorter exposure or less light."
            elif view.level < 60:
                text = "Dark. Use a longer exposure or more light."
            else:
                text = "Brightness is good."
            self.notes[k].setText(text)

    def chosen(self):
        return [(pick.currentData() or "") if k < self.rig.setup.cameras else "" for k, pick in enumerate(self.picks)]

    def open(self):
        left, right = self.chosen()
        if self.rig.setup.cameras == 1:
            self.rig.open_cameras(left, "")
        elif left == right:
            self.rig.message.emit("warning", "Left and right are the same camera. Choose two different ones.")
        else:
            self.rig.open_cameras(left, right)

    def swap_sides(self):
        self.rig.open_cameras(*self.rig.names[::-1])

    def refresh(self):
        rig, opened = self.rig, any(self.rig.cameras)
        one, several = rig.setup.cameras == 1, rig.setup.lights > 1
        self.subtitle.setText("Aim and focus the camera, then set the exposure" if one else
                              "Aim and focus both cameras, then set the exposure")
        self.aim.setText(
            "The camera looks straight down. Tick the box below, then for each light: choose it in 2, show its cross and "
            "tilt the light until the cross is in the middle of the picture." if several else
            f"Put your object in its place. Turn {'the camera' if one else 'each camera'} until the cross is in the "
            "middle of its picture.")
        self.focus.setText((
            "First each light: choose it, then hold a button until the checkerboard on the object is sharp. "
            if several else "First the light: hold a button until the checkerboard on the object is sharp. ")
            + f"Then turn {'the' if one else 'each'} lens: its line goes up, then down. Turn back until it touches the "
            "dashed line.")
        self.picker.refresh()
        self.cards[1].setVisible(not one)
        self.titles[0].setText("Camera" if one else "Left camera")
        names = rig.found + [n for n in rig.names if n and n not in rig.found]
        for k, pick in enumerate(self.picks):
            if self.used != rig.names or [pick.itemData(i) for i in range(1, pick.count())] != names:
                keep = rig.names[k] or (names[k] if len(names) > k and not any(rig.names) and k < rig.setup.cameras else "")
                pick.clear()
                for text, value in [("No camera", "")] + [(n, n) for n in names]:
                    pick.addItem(text, value)
                pick.setCurrentIndex(max(0, pick.findData(keep)))
            self.views[k].follow(rig.cameras[k], rig.no_camera or rig.searching or (
                "No camera found. Plug it in, then press Search again." if not rig.found else
                "Choose the cameras, then press Use these cameras." if not opened else "No camera"))
            if not rig.cameras[k]:
                self.traces[k].clear()
                self.notes[k].setText("")
        self.used = list(rig.names)
        if self.traced != rig.shown:                   # another picture has another sharpness. It takes a moment to arrive
            self.traced, self.trace_from = rig.shown, time.time() + 1
            for trace in self.traces:
                trace.clear()
        ready = not rig.busy and not rig.searching
        self.use.setVisible(any(self.chosen()) and (not opened or self.chosen() != rig.names))
        for w, usable in ((self.use, True), (self.search, True), (self.swap, all(rig.cameras)), (self.steps, opened)):
            w.setEnabled(ready and usable)
        self.swap.setVisible(not one)
        self.exposure.set(rig.exposure, *rig.exposure_range)
        self.brightness.set(rig.brightness)


# ---------- 3: calibrate ----------
class CalibratePage(Page):
    def __init__(self, rig):
        super().__init__(rig, "Calibrate", "Show the program a board, so that it learns where the light and the cameras are")
        saved = rig.value
        self.cols, self.rows = spin(3, 40, saved("board/columns", 11, int)), spin(3, 40, saved("board/rows", 8, int))
        self.square = calm(QDoubleSpinBox(minimum=1, maximum=200, decimals=2, singleStep=0.1, suffix=" mm"))
        self.square.setValue(saved("board/square", 12.0, float))
        self.setup = rig.setup.key                     # the setup whose board is shown
        self.square.setToolTip("It sets the scale of all scans. Measure ten squares with a caliper and divide by ten.")
        for w in (self.cols, self.rows, self.square):
            w.valueChanged.connect(self.board_changed)
        self.pose, self.next = Pose(), label("", "", True)
        self.next.linkActivated.connect(self.open_page)
        self.take = button("Take position 1", self.take_position, "big", "Or press F5")
        self.auto = tick("Automatically when the board stands still")
        self.exposure = button("Find the best exposure", rig.find_exposure, "link")
        self.calculate = button("Calculate", self.calculate_now, "main")
        self.progress, self.result = label("", "faint", True), label("", "faint", True)
        self.sizes = label("", "faint", True)
        left = holder(column(
            Card("1  The board", label("You need a checkerboard, printed and glued on a flat, stiff plate.", "", True),
                 button("Make a board to print ...", self.print_board),
                 row(label("Inner corners"), (self.cols, 1), label("×"), (self.rows, 1)),
                 row(label("One square"), (self.square, 1)), self.sizes, gap=7),
            Card("2  Take 10 to 13 positions", row(self.pose, (self.next, 1), gap=12), self.take, self.auto, self.exposure,
                 gap=8),
            Card("3  Calculate", self.progress, self.calculate, self.result, gap=8), None, gap=12))
        left = scroll(left, BACK)
        left.setFixedWidth(340)

        self.views = [LiveView(tight=True), LiveView(tight=True)]
        self.titles = [label(f"{side.title()} camera", "head") for side in CAMERAS]
        self.cards = [Card("", title, view) for title, view in zip(self.titles, self.views)]
        cards = row(*((card, 1) for card in self.cards), gap=14)
        self.again = button("Remove all", self.start_again, "link")
        self.table = QGridLayout()
        self.table.setHorizontalSpacing(10)
        self.table.setVerticalSpacing(2)
        self.table.setColumnStretch(1, 1)
        self.table.setColumnStretch(5, 1)
        self.table.setColumnMinimumWidth(3, 24)
        self.hint = label("", "faint", True)
        positions = Card("", row(label("Positions", "head"), None, self.again), self.hint,
                         (scroll(holder(column(self.table, None))), 1), gap=8)
        self.body.addLayout(row(left, (column(cards, (positions, 1), gap=14), 1), gap=14))
        self.hold, self.last, self.still = 0.0, None, None
        rig.live.connect(self.show_live)

    def board(self):
        return self.cols.value(), self.rows.value()

    def board_changed(self):
        if self.setup != self.rig.setup.key:          # the values of another setup are being put in
            return
        for name, w in (("columns", self.cols), ("rows", self.rows), ("square", self.square)):
            self.rig.set_value(f"board/{name}", w.value())
        if self.isVisible():
            self.rig.set_live(True, self.board())

    def enter(self):
        super().enter()
        self.rig.set_live(True, self.board())
        if self.rig.light and (self.rig.shown != WHITE or not self.rig.led):
            self.rig.show(WHITE)
        self.collect_dots()

    def good_positions(self):
        return sum(not any(sides) for _, sides in self.rig.positions())

    def show_live(self, views):
        if not self.isVisible() or time.time() < self.hold:
            return
        seen = [view.corners for view in views if view is not None]
        ready = self.auto.isChecked() and self.take.isEnabled() and seen and all(c is not None for c in seen)
        note = self.wait_for_still(seen) if ready else "Board seen"
        for widget, view in zip(self.views, views):
            if view is not None:
                bright = view.corners is not None and view.too_bright > 3
                widget.note = (("Board seen, but too bright" if bright else note) if view.corners is not None else
                               "No checkerboard seen", "#fbbf24" if view.corners is None or bright else "#4ade80")
                widget.show_view(view)

    def wait_for_still(self, seen):
        """Take a position by itself when the board stands still for 1.5 seconds in a new place."""
        outer, now = [], time.time()
        for corners in seen:                           # the four outer corners of the board in each picture
            for direction in ((1, 1), (1, -1)):
                along = corners @ direction
                outer += [corners[along.argmin()], corners[along.argmax()]]
        place = np.concatenate(outer)
        if self.last is not None and len(self.last) == len(place) and np.abs(place - self.last).max() < 0.012:
            return "Now move the board"
        if self.still is None or len(self.still[0]) != len(place) or np.abs(place - self.still[0]).max() > 0.004:
            self.still = place, now
        elif now - self.still[1] > 1.5:
            self.last, self.still = place, None
            QTimer.singleShot(0, self.take_position)
        return "Hold still"

    def take_position(self):
        self.rig.take_board(*self.board(), self.taken)

    def taken(self, whites, corners, reasons):
        sides = [k for k, camera in enumerate(self.rig.cameras) if camera]
        parts, lights = self.rig.parts(), self.rig.setup.lights > 1
        # with one camera and several lights, its picture tells the first light that had a problem
        notes = [next((f"{part}: {reason}" for part, reason in zip(parts, reasons) if reason), "")] if lights else reasons
        for k, white, found, reason in zip(sides, whites, corners, notes):
            h, w = white.shape
            small = cv2.cvtColor(cv2.resize(white, (900, round(h * 900 / w)), interpolation=cv2.INTER_AREA),
                                 cv2.COLOR_GRAY2RGB)
            self.views[k].show_view(SimpleNamespace(image=small, corners=found))
            self.views[k].note = (reason[:1].upper() + reason[1:], "#ff8080") if reason else ("Board found", "#4ade80")
        self.hold = time.time() + 2.5                  # leave the result on the screen for a moment
        good = not any(reasons)
        if self.auto.isChecked():
            QApplication.beep()
            if self.good_positions() >= len(BOARD_POSITIONS):
                self.auto.setChecked(False)
        reason, part = next(((r, p) for r, p in zip(reasons, parts) if r), ("", ""))
        where = ("in the picture, and every light must light all of it" if lights else
                 "in both pictures" if len(parts) > 1 else "in the picture")
        self.rig.message.emit("good" if good else "warning", "Position taken. Now move the board." if good else (
            f"No checkerboard was found{f' with {part}' if lights else ''}. Put the printed board in place of your "
            f"object. All of it must be {where}, and it must have {self.cols.value()} × {self.rows.value()} inner corners."
            if reason == "board not found" else
            f"This position cannot be used: {f'{part}: ' if lights else ''}{reason.split('.')[0]}. Move the board and "
            "try again."))
        self.collect_dots()
        self.refresh()

    def collect_dots(self):
        """Where the board has been, from all boards found since the program was started."""
        dots, only = [[], []], "" if all(self.rig.names) else CAMERAS[bool(self.rig.names[1])]
        for (path, *_), (corners, _, size) in list(self.rig.boards.items()):
            dots[(only or os.path.basename(path)) == CAMERAS[1]].extend(corners / size)
        for widget, spots in zip(self.views, dots):
            widget.dots = spots

    def calculate_now(self):
        self.rig.calculate(*self.board(), self.square.value())

    def remove(self, folder):
        self.rig.put_away(folder)
        self.last = None
        self.collect_dots()
        self.rig.changed.emit()

    def start_again(self):
        if QMessageBox.question(self, "Remove all", "Remove all positions? Their pictures stay in the folder \"old\"."
                                ) == QMessageBox.Yes:
            self.remove(os.path.join(self.rig.home(), "calibration"))

    def refresh(self):
        rig, places, ready = self.rig, self.rig.positions(), not self.rig.busy
        good = sum(not any(sides) for _, sides in places)
        one, lights = rig.setup.cameras == 1, rig.setup.lights > 1
        if self.setup != rig.setup.key:                # another setup: its board, which board_changed need not save
            for w, name, default in ((self.cols, "columns", 11), (self.rows, "rows", 8), (self.square, "square", 12.0)):
                w.setValue(rig.value(f"board/{name}", default, type(default)))
            self.setup = rig.setup.key
            if self.isVisible():
                rig.set_live(True, self.board())
        device = "the camera" if lights else "the light"
        self.subtitle.setText(f"Show the program a board, so that it learns where the light{'s' * lights} and the "
                              f"camera{'s' * (not one)} are")
        self.sizes.setText("12 × 9 squares have 11 × 8 inner corners. " + (
            "A good size is 6 mm if the bar is 25 cm above the table, 12 mm at 50 cm." if lights else
            "A good size is 5 mm if the light is 20 cm above the table, 12 mm at 45 cm.") + " Measure it after printing.")
        self.hint.setText("The camera must see the whole board, and every light must light all of it. " if lights else
                          "The camera must see the whole board. " if one else "Both cameras must see the whole board. ")
        self.hint.setText(self.hint.text() + "Blue dots show where it has been: fill the whole picture with them. If you "
                          f"move {'the camera' if one else 'a camera'} or {'a light' if lights else 'the light'}, remove "
                          "all positions and start again.")
        self.cards[1].setVisible(not one)
        self.titles[0].setText("Camera" if one else "Left camera")
        while self.table.count():
            gone = self.table.takeAt(0).widget()
            gone.hide()                                # else it shows until it is deleted
            gone.deleteLater()
        half = max(7, (len(places) + 1) // 2)
        for k, (folder, sides) in enumerate(places):
            used = not any(sides)
            mark = label(f"<span style='color:{'#4ade80' if used else '#ff8080'}'>{'✓' if used else '✗'}</span> &nbsp;{k + 1}")
            parts = [f"light {n + 1}" for n in range(len(sides))] if lights else CAMERAS
            why = "; ".join(f"{part}: {reason}" if len(sides) > 1 else reason
                            for part, reason in zip(parts, sides) if reason) or "good"
            error = rig.place_error(folder)
            if used and error:
                why = f"large error of {error[0]:.1f} px, left out" if error[1] else f"good, error {error[0]:.2f} px"
            why = label(why, "faint", True)
            away = button("remove", partial(self.remove, folder), "link", 'Nothing is deleted: it goes to the folder "old"')
            away.setEnabled(ready)
            for x, w in enumerate((mark, why, away)):
                self.table.addWidget(w, k % half, 4 * (k // half) + x)
        self.again.setVisible(bool(places))
        self.again.setEnabled(ready)
        self.pose.show_number(good)
        missing = missing_steps(rig)
        self.next.setText("Before you start:" + missing if missing else
                          f"Put the printed board in place of your object: flat, in the middle, facing {device}." if not good
                          else BOARD_POSITIONS[good][0].replace("the light", device) + "." if good < len(BOARD_POSITIONS)
                          else "That is enough. Press Calculate, or take more positions as you like.")
        self.take.setText(f"Take position {len(places) + 1}")
        seeing = ready and bool(rig.light) and any(rig.cameras)
        for w in (self.take, self.auto, self.exposure):
            w.setEnabled(seeing)
        for w in (self.cols, self.rows, self.square):
            w.setEnabled(ready)
        self.calculate.setEnabled(ready and good >= 5)
        self.progress.setText(f"{good} good position{'s' * (good != 1)}. " + (
            "At least 5 are needed, 10 or more are better." if good < 10 else "That is enough."))
        for camera, view in zip(rig.cameras, self.views):
            view.follow(camera, "No camera. See the Cameras page.")
        cal = rig.calibration
        if not cal:
            self.result.setText("Not calibrated yet.")
        elif "date" in cal and "KL0" in cal:
            count = int(cal["lights"])
            errors = [f"camera {float(cal['error0']):.2f}"] + [f"light {k + 1} {float(cal[f'errorL{k}']):.2f}"
                                                               for k in range(count)]
            apart = [f"light {k + 1} {np.linalg.norm(cal[f'TL{k}']):.0f} mm" for k in range(count)]
            self.result.setText(f"Calibrated on {cal['date']:%d %b %Y, %H:%M}.\nLens error in pixels: {', '.join(errors)}. "
                                f"Below 0.5 is good.\nDistance from the camera: {', '.join(apart)}. Check it with a ruler.")
        elif "date" in cal:
            names = CAMERAS if "K1" in cal else ["camera"]
            errors = [f"{name} {float(cal[f'error{k}']):.2f}" for k, name in enumerate(names)]
            errors.append(f"light {float(cal['error']):.2f}")
            apart = [f"{name} {np.linalg.norm(cal[f'T{k}']):.0f} mm" for k, name in enumerate(names)]
            self.result.setText(f"Calibrated on {cal['date']:%d %b %Y, %H:%M}.\nLens error in pixels: {', '.join(errors)}. "
                                f"Below 0.5 is good.\nDistance from the light: {', '.join(apart)}. Check it with a ruler.")
        else:
            self.result.setText("The demo is calibrated already. You can still try it.")

    def print_board(self):
        cols, rows = self.board()
        square = self.square.value()
        path, _ = QFileDialog.getSaveFileName(self, "Save the board", os.path.join(self.rig.folder, "board.pdf"), "PDF (*.pdf)")
        if not path:
            return
        try:
            fits = save_board(path, cols, rows, square)
        except OSError as error:
            self.rig.report(error)
            return
        self.rig.message.emit("good" if fits else "warning",
                              f"Saved {path}. Print it at 100%, not \"fit to page\", and glue it on a flat plate." if fits else
                              "This board is larger than the largest paper (A0). Use smaller squares.")
        if fits:
            QDesktopServices.openUrl(QUrl.fromLocalFile(path))


def save_board(path, cols, rows, square):
    """A PDF of the calibration board in exact size, on the smallest paper that fits. False if none does."""
    wide, high = (cols + 3) * square, (rows + 3) * square + 12
    for paper in (QPageSize.A4, QPageSize.A3, QPageSize.A2, QPageSize.A1, QPageSize.A0):
        size = QPageSize(paper).size(QPageSize.Millimeter)
        if wide <= size.height() and high <= size.width():
            break
    else:
        return False
    open(path, "wb").close()                           # raises an error if nothing can be written here
    writer = QPdfWriter(path)
    writer.setResolution(1200)
    writer.setPageLayout(QPageLayout(QPageSize(paper), QPageLayout.Landscape, QMarginsF(0, 0, 0, 0)))
    painter = QPainter(writer)
    painter.scale(1200 / 25.4, 1200 / 25.4)            # from here on, everything is in millimetres
    left, top = (size.height() - (cols + 1) * square) / 2, (size.width() - 12 - (rows + 1) * square) / 2
    for j in range(rows + 1):
        for i in range(cols + 1):
            if (i + j) % 2 == 0:
                painter.fillRect(QRectF(left + i * square, top + j * square, square, square), Qt.black)
    y = size.width() - 9
    painter.fillRect(QRectF(left, y, 100, 0.3), Qt.black)
    for x in (left, left + 99.7):
        painter.fillRect(QRectF(x, y - 2, 0.3, 4), Qt.black)
    font = QFont("Ubuntu Sans")
    font.setPixelSize(3)
    painter.setFont(font)
    painter.drawText(QPointF(left, y + 5), f"This line must be exactly 100 mm long. {cols} x {rows} inner corners, "
                                           f"squares of {square:g} mm.")
    painter.end()
    return True


# ---------- 4: scan ----------
class ShortList(QListWidget):
    """A list that takes the place that is left, also if it is only a little."""

    def sizeHint(self):
        return QSize(200, 76)


class StepPicture(QWidget):
    """How to place the part for one step of guided scans: seen from above, with the far side up (turned: the white
    dot shows how far; tilted: the raised side is light, with the wedge under it), or from the side for upside down."""

    def __init__(self, kind, degrees):
        super().__init__()
        self.kind, self.degrees = kind, degrees
        self.setFixedSize(64, 46)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        part, light, line = QColor("#3b6fc4"), QColor("#cfe0ff"), QColor("#7d8797")
        p.translate(self.width() / 2, self.height() / 2)
        if self.kind == "flip":                        # from the side: on the table, an arrow turning it over
            p.setPen(QPen(line, 1.5))
            p.drawLine(QPointF(-28, 17), QPointF(28, 17))
            p.setPen(QPen(light, 1))
            p.setBrush(part)
            p.drawRoundedRect(QRectF(-14, 7, 28, 10), 2, 2)
            self.arrow(p, QRectF(-15, -16, 30, 30), 20, 140)
            return
        if self.kind == "flat" and self.degrees:
            self.arrow(p, QRectF(-27, -21, 54, 42), 35, 110)
        p.rotate(-self.degrees if self.kind == "flat" else 0)
        p.setPen(QPen(light, 1))
        p.setBrush(part)
        p.drawRoundedRect(QRectF(-14, -9, 28, 18), 3, 3)
        if self.kind == "flat":
            p.setBrush(QColor("white"))
            p.setPen(Qt.NoPen)
            p.drawEllipse(QPointF(8, -4), 2.6, 2.6)
            return
        p.rotate(-self.degrees)                        # the raised side to the right, then turned to its place
        half, other = (14, 9) if self.degrees % 180 == 0 else (9, 14)
        pen = QPen(light, 4)
        pen.setCapStyle(Qt.RoundCap)
        p.setPen(pen)
        p.drawLine(QPointF(half - 1.5, 2.5 - other), QPointF(half - 1.5, other - 2.5))
        p.setPen(Qt.NoPen)
        p.setBrush(line)                               # what is put under it
        p.drawRoundedRect(QRectF(half + 2, -5, 5, 10), 1.5, 1.5)

    @staticmethod
    def arrow(p, box, start, span):
        """An arc in this box from start over span degrees (counter-clockwise), with a head at its end."""
        p.setPen(QPen(QColor("#7d8797"), 1.5))
        p.setBrush(Qt.NoBrush)
        p.drawArc(box, int(start * 16), int(span * 16))
        a, rx, ry = math.radians(start + span), box.width() / 2, box.height() / 2
        tip = box.center() + QPointF(rx * math.cos(a), -ry * math.sin(a))
        way = QPointF(-rx * math.sin(a), -ry * math.cos(a))
        way /= math.hypot(way.x(), way.y())
        side = QPointF(-way.y(), way.x())
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#7d8797"))
        p.drawPolygon([tip + way * 5, tip - way * 2 + side * 4, tip - way * 2 - side * 4])


def turned(degrees):
    """A turn seen from above, in words: turned 90° to the left."""
    degrees = (degrees + 180) % 360 - 180
    if abs(degrees) < 0.5:
        return "not turned"
    return "turned 180°" if abs(degrees) > 179.5 else f"turned {abs(degrees):.0f}° to the {'left' if degrees > 0 else 'right'}"


class GuideCard(QFrame):
    """Guided scans: first a choice of plans, then its steps, with the one to scan now marked."""

    def __init__(self, rig):
        super().__init__()
        self.setObjectName("card")
        self.rig, self.choosing, self.key, self.retakes = rig, False, None, []
        self.title = label("Guided scans", "head")
        self.close_link = button("Close", self.close_guide, "link", "Ends the guided scans. The scans stay in Earlier "
                                 "scans.")
        plans, self.choices = [], []
        for name, (title, what, _) in GUIDES.items():
            b, words = button("", partial(self.start, name)), label(what, "faint", True)
            b.setStyleSheet("text-align: left; padding: 8px 10px;")
            plans += [b, words, 4]
            self.choices.append((name, title, b, words))
        self.intro = label("The program tells you how to place the part for each scan, and joins the scans after each "
                           "one. Choose what you scan:", "", True)
        self.plans = holder(column(self.intro, 4, *plans, gap=4))
        self.steps = QVBoxLayout()
        self.steps.setSpacing(4)
        self.steps.setContentsMargins(0, 0, 0, 0)
        self.skip = button("Skip this step", rig.skip_step, "link")
        self.again = button("Start again", self.start_again, "link", "Choose a plan and begin with step 1 again")
        self.end = label("", "faint", True)
        self.setLayout(column(row(self.title, None, self.close_link), self.plans, self.steps, self.end,
                              row(self.skip, None, self.again), gap=8, margin=15))

    def open(self):
        self.choosing = not self.rig.guide
        self.refresh()

    def start(self, name):
        self.choosing = False
        self.rig.start_guide(name)

    def start_again(self):
        self.rig.stop_guide()
        self.choosing = True
        self.refresh()

    def close_guide(self):
        self.rig.stop_guide()
        self.choosing = False
        self.refresh()

    def refresh(self):
        guide, busy = self.rig.guide, bool(self.rig.busy)
        self.setVisible(bool(self.choosing or guide))
        self.plans.setVisible(not guide)
        for name, title, b, words in self.choices:     # the steps depend on the setup. One scan needs no guide
            count = len(self.rig.guide_steps(name))
            b.setText(f"{title}  ({count} scans)")
            b.setVisible(count > 1)
            words.setVisible(count > 1)
        self.title.setText(f"Guided scans: {GUIDES[guide.name][0]}" if guide else "Guided scans")
        for w in [self.close_link, self.skip, self.again, self.plans] + self.retakes:
            w.setEnabled(not busy)
        self.skip.setVisible(bool(guide and guide.at < len(guide.steps)))
        self.skip.setText("Keep the scan before" if guide and retaking(guide) else "Skip this step")
        self.skip.setToolTip("Go on with the scan this step had before" if guide and retaking(guide) else
                             "Go on without a scan for this step")
        self.again.setVisible(bool(guide))
        finished = bool(guide and guide.at >= len(guide.steps))
        self.end.setVisible(finished)
        self.end.setText("All steps are done. The combined scan is shown on the right and kept in Earlier scans." if
                         guide and guide.combined else "All steps are done.")
        key = guide and (guide.name, guide.at, tuple(map(id, guide.done)))
        if key != self.key:
            self.key = key
            self.show_steps(guide)

    def show_steps(self, guide):
        while self.steps.count():
            gone = self.steps.takeAt(0).widget()
            gone.hide()
            gone.deleteLater()
        self.retakes = []
        for k, (kind, degrees, text) in enumerate(guide.steps if guide else ()):
            done, now = guide.done[k], k == guide.at
            if done and done != "skipped":
                moved = ("first scan" if done.first else f"tilted {done.tilt:.0f}°" if kind == "tilt" else
                         "upside down" if kind == "flip" else turned(done.turn))
                measured = moved + ("" if done.first else f", {done.new:.0%} new surface")
            if now and done and done != "skipped":     # taken again: its scan from before is used until then
                words = (f"<b>Step {k + 1}, again.</b> {text}<br><span style='color:#8b95a5'>Until a new scan fits, the "
                         f"one before is used: {measured}.</span>")
            elif now:
                words = f"<b>Step {k + 1}.</b> {text}"
            elif done == "skipped":
                words = f"Step {k + 1}: skipped"
            elif done:
                words = f"✓ Step {k + 1}: {measured}"
            else:
                words = f"Step {k + 1}. {text}"
            words = label(words, "" if now else "faint", True)
            parts = [StepPicture(kind, degrees), (words, 1)]
            if done and not now:
                retake = button("Scan now" if done == "skipped" else "Retake", partial(self.rig.retake_step, k), "link",
                                "Scan this step now" if done == "skipped" else
                                "Scan this step again. Its scan from before is used until the new one fits.")
                retake.setEnabled(not self.rig.busy)
                self.retakes.append(retake)
                parts.append(retake)
            line = holder(row(*parts, gap=10, margin=6))
            line.setObjectName("step")
            line.setStyleSheet(f"QWidget#step {{ background: {'#22304a' if now else 'transparent'}; border-radius: 8px; }}")
            self.steps.addWidget(line)
            if now:
                QTimer.singleShot(50, partial(self.show_line, line))

    def show_line(self, line):
        """Scroll the page so that the step to scan now can be seen."""
        area = self.parentWidget()
        while area is not None and not isinstance(area, QScrollArea):
            area = area.parentWidget()
        try:
            if area is not None and line.parentWidget() is not None:
                area.ensureWidgetVisible(line, 0, 30)
        except RuntimeError:                           # the steps were shown again meanwhile
            pass


class ScanPage(Page):
    def __init__(self, rig):
        super().__init__(rig, "Scan", "Put the object in front of the light and press Scan")
        self.result = None
        self.go = button("Scan", self.scan, "big", "Or press F5")
        self.fast = tick("Fast scan, with trigger wire")
        self.why = label("", "", True)
        self.why.linkActivated.connect(self.open_page)
        self.views = [LiveView(tight=True), LiveView(tight=True)]
        self.exposure = button("Find the best exposure", rig.find_exposure, "link")
        self.size, self.facts = label("", "big", True), label("", "faint", True)
        self.setup = None                              # the setup the texts are for
        self.name = QLineEdit()
        self.name.setPlaceholderText("Give it a name")
        self.name.setMinimumHeight(32)
        self.name.editingFinished.connect(self.rename)
        self.save = [button(text, partial(self.save_as, kind), tip=tip) for text, kind, tip in (
            ("Save surface (.stl)", "stl", "For CAD and 3D printing. Without the tick at Show table, the table is left out"),
            ("Save points (.ply)", "ply", "All measured points, for example for CloudCompare"))]
        for b in self.save:
            b.setStyleSheet("padding: 6px 4px;")
        self.open_folder = button("Open folder", lambda: QDesktopServices.openUrl(QUrl.fromLocalFile(self.result.folder)),
                                  "link")
        self.earlier = ShortList()
        self.earlier.setSelectionMode(QAbstractItemView.ExtendedSelection)
        self.earlier.setToolTip("Click a scan to see it.\nTo choose several, for example to combine them, hold Ctrl or "
                                "Shift while you click.")
        self.earlier.itemClicked.connect(self.clicked_scan)
        self.earlier.itemSelectionChanged.connect(self.chosen_changed)
        delete = QAction("Delete", self.earlier)
        delete.setShortcut(QKeySequence.Delete)
        delete.setShortcutContext(Qt.WidgetShortcut)
        delete.triggered.connect(self.delete_scans)
        self.earlier.addAction(delete)                 # with the Delete key, and with a right click on the list
        self.earlier.setContextMenuPolicy(Qt.ActionsContextMenu)
        self.delete = button("Delete", self.delete_scans, "link", 'Deletes the chosen scans from the list. They go to '
                             'the folder "old" in 3D-Scans, so nothing is lost')
        combine = QAction("Combine", self.earlier)
        combine.triggered.connect(self.combine_scans)
        self.earlier.addAction(combine)
        self.combine = button("Combine", self.combine_scans, "link", "Joins the chosen scans into one surface. They "
                              "must be scans of one object,\nturned or tilted a little between them. Choose 2 or more "
                              "scans with Ctrl or Shift.")
        self.turn = button("Turn the demo part", rig.turn_demo_part, "link", "Turns the part on the table by 45°, as you "
                           "would between scans that you want to combine")
        self.turn.setVisible(bool(rig.room))
        self.guide = GuideCard(rig)
        self.guided = button("Guided scans", self.guide.open, "link", "The program tells you how to place the part "
                             "for each of several scans,\nand joins them into one surface after each scan.")
        self.card = Card("", row(label("Result", "head"), None, self.open_folder), self.size, self.facts, self.name,
                         row(*((b, 1) for b in self.save)), gap=8)
        left = scroll(holder(column(
            Card("", self.go, self.fast, row(*((v, 1) for v in self.views), gap=6), self.why,
                 row(self.exposure, None, self.guided), self.turn, gap=9), self.guide, self.card,
            (Card("", row(label("Earlier scans", "head"), None, self.combine, 12, self.delete), (self.earlier, 1), gap=8),
             1), gap=12)),
            BACK)
        left.setFixedWidth(340)

        self.view = View3D()
        self.view.measured.connect(lambda text: self.hint.setText(text))
        self.look = [button(text, partial(self.view.look, name)) for text, name in (
            ("Tilted", "tilted"), ("Top", "top"), ("Front", "front"), ("Side", "side"))]
        self.colour = Choice([("Height", "height"), ("Photo", "photo"), ("Plain", "plain")], self.view.set_colour, "height")
        self.table = tick("Show table", True, self.view.show_table)
        self.scales = tick("Show scales", True, self.view.show_scales, "Scales in mm along the edges of the scan")
        self.measure = button("Measure", None)
        self.measure.setCheckable(True)
        self.measure.toggled.connect(self.set_measuring)
        self.hint = label("", "faint")
        self.set_measuring(False)
        self.tools = holder(row(*self.look, 14, self.colour, 14, self.table, 10, self.scales, None, self.measure, gap=5))
        self.body.addLayout(row(left, (column((self.view, 1), self.tools, self.hint, gap=10), 1), gap=14))
        rig.live.connect(self.show_live)
        self.list_scans()

    def enter(self):
        super().enter()
        self.rig.set_live(True)
        if self.rig.light and self.rig.shown is None:
            self.rig.show(WHITE)

    def show_live(self, views):
        if self.isVisible():
            for widget, view in zip(self.views, views):
                if view is not None:
                    widget.note = (("Light is off", "#fbbf24") if not self.rig.led else
                                   ("Too bright", "#ff8080") if view.too_bright > 3 else
                                   ("Dark", "#fbbf24") if view.level < 60 else None)
                    widget.show_view(view)

    def set_measuring(self, on):
        self.view.set_measuring(on)
        self.hint.setText("Click two points on the object to see their distance." if on else
                          "Left mouse button turns, right button moves, wheel zooms, double click: first view again.")

    def scan(self):
        self.rig.scan(self.fast.isChecked(), self.show_result)

    def show_result(self, result):
        self.result = result
        self.view.show_surface(result.corners, result.shade, result.faces, result.normals, result.box,
                               table=not result.combined)
        self.table.setEnabled(not result.combined)
        self.table.setToolTip("A combined scan has no table" if result.combined else "")
        if result.size:
            self.size.setText("{:.0f} × {:.0f} × {:.1f} mm".format(*result.size))
        else:
            self.size.setText("Scan shown on the right")
        thing = "combined object" if result.combined else "largest object"
        facts = [f"Length, width and height of the {thing}. The first two are good to about 1 mm."] if result.size else []
        if result.combined:
            fit = f", which fit each other within {result.facts['fit']:.3f} mm" if "fit" in result.facts else ""
            facts.append(f"Combined from {result.combined} scans{fit}.")
        facts.append(f"{result.count:,} points" + (f", check value {result.facts['check']:.3f} mm"
                                                 if "check" in result.facts else ""))
        if not result.table and not result.combined:
            facts.append("No flat table was found, so heights count from the farthest point.")
        self.facts.setText("\n".join(facts))
        self.name.setText(os.path.basename(result.folder)[20:])
        self.list_scans()
        self.refresh()

    def rename(self):
        if not self.result:                            # it was deleted
            return
        folder = self.rig.rename(self.result.folder, self.name.text())
        if folder != self.result.folder:
            self.result.folder = folder
            self.list_scans()
        self.name.setText(os.path.basename(folder)[20:])

    def list_scans(self):
        self.earlier.clear()
        for folder in self.rig.scans():
            stamp = os.path.basename(folder)
            item = QListWidgetItem(f"{stamp[:10]} {stamp[11:19].replace('-', ':')}  {stamp[20:]}")
            item.setData(Qt.UserRole, folder)
            self.earlier.addItem(item)
            if self.result and folder == self.result.folder:
                self.earlier.setCurrentItem(item)

    def open_scan(self, folder):
        if not self.rig.busy:
            self.rig.open_scan(folder, self.show_result)

    def clicked_scan(self, item):
        if not QApplication.keyboardModifiers() & (Qt.ControlModifier | Qt.ShiftModifier):   # those choose several
            self.open_scan(item.data(Qt.UserRole))

    def chosen_changed(self):
        chosen = len(self.earlier.selectedItems())
        self.delete.setEnabled(not self.rig.busy and chosen > 0)
        self.combine.setEnabled(not self.rig.busy and chosen > 1)

    def combine_scans(self):
        chosen = self.earlier.selectedItems()
        if len(chosen) < 2:
            self.rig.message.emit("info", "Choose 2 or more scans of one object with Ctrl or Shift, then press Combine.")
        elif not self.rig.busy:
            self.rig.combine([item.data(Qt.UserRole) for item in chosen], self.show_result)

    def delete_scans(self):
        chosen = self.earlier.selectedItems()
        if not chosen or self.rig.busy:
            return
        question = (f"Delete the scan {chosen[0].text().strip()}? It goes" if len(chosen) == 1 else
                    f"Delete these {len(chosen)} scans? They go")
        if QMessageBox.question(self, "Delete", f'{question} to the folder "old" in 3D-Scans, so you can still get '
                                f'{"it" if len(chosen) == 1 else "them"} back.') != QMessageBox.Yes:
            return
        for item in chosen:
            folder = item.data(Qt.UserRole)
            try:
                self.rig.put_away(folder)
            except OSError as error:
                self.rig.report(error)
                break
            if self.result and folder == self.result.folder:
                self.result = None
                self.view.clear()
        self.list_scans()
        self.rig.changed.emit()

    def save_as(self, kind):
        name = os.path.join(os.path.expanduser("~"), f"{os.path.basename(self.result.folder)}.{kind}")
        path, _ = QFileDialog.getSaveFileName(self, "Save the scan", name, f"*.{kind}")
        if path:
            self.rig.save_as(self.result, path if path.lower().endswith("." + kind) else f"{path}.{kind}",
                             self.table.isChecked() or bool(self.result.combined))

    def refresh(self):
        rig = self.rig
        if self.setup != rig.setup.key:
            self.setup, lights = rig.setup.key, rig.setup.lights > 1
            self.subtitle.setText("Put the object under the camera and press Scan" if lights else
                                  "Put the object in front of the light and press Scan")
            self.fast.setToolTip(
                ("Needs a wire from the trigger output of every light to the camera, joined through diodes. "
                 if lights else "Needs a wire from the trigger output of the light to each camera. ")
                + "It carries pulses of 5 V.\nWithout it, the computer changes the pictures. That takes about 7 seconds"
                + (" per light." if lights else "."))
            self.views[1].setVisible(rig.setup.cameras > 1)
        missing = missing_steps(rig, *([] if rig.calibration else [(2, "Calibrate")]))
        problem = rig.calibration_problem() if rig.calibration and any(rig.cameras) else ""
        self.why.setText("Before you can scan:" + missing if missing else problem)
        self.why.setVisible(bool(self.why.text()))
        self.go.setEnabled(not rig.busy and not missing and not problem)
        guide = rig.guide
        step = guide and guide.at < len(guide.steps)
        self.go.setText(f"Scan step {guide.at + 1} of {len(guide.steps)}{' again' if retaking(guide) else ''}" if step
                        else "Scan")
        self.guide.refresh()
        self.guided.setEnabled(not rig.busy and not guide and not self.guide.choosing)
        self.exposure.setEnabled(not rig.busy and not missing)
        self.turn.setEnabled(not rig.busy)
        for camera, view in zip(rig.cameras, self.views):
            view.follow(camera)
        self.card.setVisible(bool(self.result))
        self.card.setEnabled(not rig.busy)
        self.tools.setEnabled(bool(self.result))
        self.earlier.setEnabled(not rig.busy)
        self.chosen_changed()


# ---------- the window ----------
class NavButton(QPushButton):
    def __init__(self, number, text):
        super().__init__()
        self.setProperty("kind", "nav")
        self.setCheckable(True)
        self.setFixedHeight(62)
        self.setCursor(Qt.PointingHandCursor)
        self.mark, self.state = label(str(number)), label("", "faint")
        self.mark.setFixedSize(28, 28)
        self.mark.setAlignment(Qt.AlignCenter)
        self.setLayout(row(self.mark, (column(None, label(text, "head"), self.state, None, gap=0), 1), gap=11, margin=10))
        self.number = str(number)
        for w in self.findChildren(QLabel):
            w.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.set_state("", False)

    def set_state(self, text, done):
        self.state.setText(text)
        self.mark.setText("✓" if done else self.number)
        self.mark.setStyleSheet("border-radius: 14px; font-weight: 600; " + (
            "background: #1f6b43; color: white;" if done else "background: #2a303a; color: #c5cddb;"))


class Window(QMainWindow):
    def __init__(self, rig):
        super().__init__()
        self.rig = rig
        self.setWindowTitle("3D Scanner" + ("  (demo)" if rig.room else ""))
        self.setWindowIcon(QIcon(pixmap(patterns.stripes("vertical", 3, sharp=True), 64)))
        room = self.screen().availableGeometry()
        self.resize(min(1320, room.width() - 20), min(880, room.height() - 60))
        self.pages = [LightPage(rig), CamerasPage(rig), CalibratePage(rig), ScanPage(rig)]
        self.nav, self.stack, group = [], QStackedWidget(), QButtonGroup(self)
        for k, (page, text) in enumerate(zip(self.pages, ("Light", "Cameras", "Calibrate", "Scan"))):
            b = NavButton(k + 1, text)
            b.clicked.connect(partial(self.go_to, k))
            group.addButton(b)
            self.nav.append(b)
            self.stack.addWidget(page)
            QShortcut(QKeySequence(f"Ctrl+{k + 1}"), self, partial(self.go_to, k))
        QShortcut(QKeySequence("F5"), self, self.main_action)

        side = QFrame()
        side.setObjectName("side")
        side.setFixedWidth(214)
        demo = label("DEMO. Nothing here is real", "", True)
        demo.setStyleSheet("background: #6b4a12; color: #ffe2a8; border-radius: 7px; padding: 7px;")
        demo.setVisible(bool(rig.room))
        try_demo = button("Try it without hardware", self.start_demo, "link")
        try_demo.setVisible(not rig.room)
        title = label("3D Scanner", "big")
        self.setups = drop([(setup.title, key) for key, setup in SETUPS.items()], rig.set_setup)
        self.setups.setToolTip("How the scanner is built. Each setup has its own calibration, cameras and exposure.\n"
                               "The scans of all setups are kept together.")
        side.setLayout(column(title, 10, label("Setup", "faint"), self.setups, 12, *self.nav, None, demo, try_demo,
                              button("Open the scans folder", self.open_folder, "link"), gap=5, margin=14))

        self.note_icon, self.note_text = label(), label("", "", True)
        self.note_text.setTextInteractionFlags(Qt.TextSelectableByMouse)
        close = button("✕", self.hide_note, "link")
        close.setFixedWidth(30)
        self.note = QFrame()
        self.note.setObjectName("note")
        self.note.setLayout(row(self.note_icon, (self.note_text, 1), close, gap=10, margin=8))
        self.note.hide()
        self.note_timer = QTimer(self, singleShot=True, timeout=self.hide_note)

        self.busy_text, self.busy_bar = label(), QProgressBar(textVisible=False)
        self.stop = button("Stop", self.stop_job, "stop")
        self.busy = QFrame()
        self.busy.setObjectName("card")
        self.busy.setLayout(row((self.busy_text, 3), (self.busy_bar, 5), self.stop, gap=16, margin=9))
        strip = holder(column(self.note, self.busy, None, gap=0))      # of fixed height, so that the page never jumps
        strip.setFixedHeight(54)
        edges = column(strip)
        edges.setContentsMargins(20, 0, 20, 12)
        centre = QWidget()
        centre.setObjectName("page")
        centre.setLayout(row(side, (column((self.stack, 1), edges, gap=0), 1), gap=0))
        self.setCentralWidget(centre)

        rig.changed.connect(self.refresh)
        rig.message.connect(self.tell)
        rig.progress.connect(self.show_progress)
        self.go_to(0)

    def go_to(self, k):
        if k != self.stack.currentIndex():
            self.stack.currentWidget().leave()
        self.stack.setCurrentIndex(k)
        self.nav[k].setChecked(True)
        self.refresh()
        self.pages[k].enter()

    def main_action(self):
        page = self.stack.currentWidget()
        for b in (getattr(page, "take", None), getattr(page, "go", None)):
            if b and b.isEnabled():
                b.click()

    def refresh(self):
        rig = self.rig
        cameras = sum(c is not None for c in rig.cameras)
        good = sum(not any(sides) for _, sides in rig.positions())
        cal = rig.calibration
        if rig.room and not rig.busy:                  # the demo: the board while calibrating, else the test part
            rig.room.place(good if self.stack.currentWidget() is self.pages[2] else None)
        self.setups.setCurrentIndex(self.setups.findData(rig.setup.key))
        self.setups.setEnabled(not rig.busy)
        if rig.setup.lights > 1:
            lit = sum(bool(link.light and link.answers) for link in rig.active())
            self.nav[0].set_state(f"{lit} of {rig.setup.lights} connected", lit == rig.setup.lights)
        else:
            self.nav[0].set_state("not connected" if not rig.light else "connected" if rig.answers else "no answer",
                                  bool(rig.light and rig.answers))
        self.nav[1].set_state(f"{cameras} connected" if cameras else "not connected", cameras > 0)
        unfit = bool(cal and cameras and rig.calibration_problem())
        self.nav[2].set_state("not done" if not cal and not good else f"{good} positions" if not cal else
                              "other cameras" if unfit else f"done {cal['date']:%d %b}" if "date" in cal else
                              "ready for the demo", bool(cal) and not unfit)
        scans = len(rig.scans())
        self.nav[3].set_state(f"{scans} scan{'s' * (scans != 1)}" if scans else "no scan yet", False)
        playing = rig.playing and rig.sequence.repeat
        if rig.busy or playing and self.note_timer.isActive():       # the timer runs for good news only
            self.note.hide()
        playing = playing and not rig.busy and self.note.isHidden()
        if playing:
            self.show_progress(rig.now_playing(), -1)
        self.busy.setVisible(bool(rig.busy or playing))
        self.stop.setEnabled(bool(playing or rig.busy and not rig.stopping.is_set()))
        self.stack.currentWidget().refresh()

    def hide_note(self):
        self.note.hide()
        self.refresh()

    def tell(self, kind, text):
        back, front, icon = KINDS[kind]
        self.note.setStyleSheet(f"QFrame#note {{ background: {back}; border: 1px solid {front}; border-radius: 9px; }}")
        self.note_icon.setText(f"<b style='color:{front}'>{icon}</b>")
        self.note_text.setText(text)
        self.busy.setVisible(bool(self.rig.busy))      # there is room for one of them
        self.note.show()
        self.note_timer.stop()
        if kind in ("good", "info"):
            self.note_timer.start(6000)

    def show_progress(self, text, part):
        self.busy_text.setText(text)
        self.busy_bar.setRange(0, 0 if part < 0 else 1000)
        self.busy_bar.setValue(round(1000 * max(part, 0)))

    def stop_job(self):
        if not self.rig.busy:
            self.rig.stop_playing()
            return
        self.rig.stopping.set()
        self.busy_text.setText("Stopping ...")
        self.stop.setEnabled(False)

    def open_folder(self):
        QDesktopServices.openUrl(QUrl.fromLocalFile(self.rig.folder))

    def start_demo(self):
        QProcess.startDetached(sys.executable, [os.path.abspath(__file__), "--demo"])

    def closeEvent(self, event):
        self.hide()
        self.rig.close()
        event.accept()


def make_app():
    app = QApplication(sys.argv[:1])
    app.setApplicationName("3D Scanner")
    app.setStyle("Fusion")
    colours = QPalette()
    for role, colour in ((QPalette.Window, BACK), (QPalette.Base, "#12151a"), (QPalette.Button, "#2a303a"),
                         (QPalette.Text, TEXT), (QPalette.WindowText, TEXT), (QPalette.ButtonText, TEXT),
                         (QPalette.Highlight, BLUE), (QPalette.PlaceholderText, "#6b7585")):
        colours.setColor(role, QColor(colour))
    app.setPalette(colours)
    font = app.font()
    font.setPointSizeF(10.5)
    app.setFont(font)
    app.setStyleSheet(STYLE)
    return app


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--demo", action="store_true", help="a pretend light and cameras instead of real ones")
    ap.add_argument("--folder", default=os.path.join(os.path.expanduser("~"), "3D-Scans"))
    a = ap.parse_args()
    app = make_app()
    window = Window(Rig(os.path.join(a.folder, "demo") if a.demo else a.folder, a.demo))
    window.show()
    code = app.exec()
    sys.stdout.flush()
    os._exit(code)                                     # at once, also when a calculation still runs in the background


if __name__ == "__main__":
    main()
