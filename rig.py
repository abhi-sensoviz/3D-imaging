"""The scanner without its window: the lights, the cameras, and every job that takes time.

Nothing here waits in the thread of the window. Commands for the lights run one after the other in one
thread ("lane"), everything that needs the cameras or calculates in a second one. Results come back as signals.

The scanner can be built in several ways (SETUPS): two cameras with one light, or one camera with two or four lights.
Each setup has its own calibration, cameras and exposure. Light 1 is the same light in all of them.
"""
import datetime
import glob
import json
import os
import queue
import re
import threading
import traceback
from functools import partial
from types import SimpleNamespace

import cv2
import numpy as np
from PySide6.QtCore import QObject, QSettings, Qt, QTimer, Signal
from serial.tools import list_ports

import capture
import scan3d
from capture import FRAME_US
from patterns import CALIBRATION_COLUMNS, CALIBRATION_ROWS, SCAN_COLUMNS, SCAN_ROWS, SETS, flat
from projector import FIXED_CARDS, FRAMES, LAST_WRITABLE_SLOT, MODES, LightLost, Projector

SLOTS = LAST_WRITABLE_SLOT + 1
WHITE = 0x30                                           # in the list of the vendor, but see put_up
OTHER_CAMERAS = "taken with other cameras, or with left and right swapped"
# The ways to build the scanner. folder: where its calibration is kept in the main folder, "" for the main folder
# itself (where it was before there were several setups). Scans of all setups are kept together.
SETUPS = {
    "2c1l": SimpleNamespace(key="2c1l", title="2 cameras, 1 light", cameras=2, lights=1, folder=""),
    "1c2l": SimpleNamespace(key="1c2l", title="1 camera, 2 lights", cameras=1, lights=2, folder="1 camera 2 lights"),
    "1c4l": SimpleNamespace(key="1c4l", title="1 camera, 4 lights", cameras=1, lights=4, folder="1 camera 4 lights")}
MOST_LIGHTS = max(setup.lights for setup in SETUPS.values())
# How to hold the calibration board, as seen from the light. In words, then moved right, down and away (1 = the width
# of the board), then turned around these three directions (degrees).
BOARD_POSITIONS = (
    ("Flat, in the middle, facing the light", (0, 0, 0), (0, 0, 0)),
    ("Left side nearer to the light", (0, 0, 0), (0, -25, 0)),
    ("Right side nearer to the light", (0, 0, 0), (0, 25, 0)),
    ("Top edge nearer to the light", (0, 0, 0), (25, 0, 0)),
    ("Bottom edge nearer to the light", (0, 0, 0), (-25, 0, 0)),
    ("In the top left corner, left side nearer", (-0.24, -0.1, 0), (8, -20, 0)),
    ("In the top right corner, right side nearer", (0.24, -0.1, 0), (8, 20, 0)),
    ("In the bottom left corner, left side nearer", (-0.24, 0.1, 0), (-8, -20, 0)),
    ("In the bottom right corner, right side nearer", (0.24, 0.1, 0), (-8, 20, 0)),
    ("Whole board nearer, and tip the top edge to the light", (0, 0, -0.2), (20, 0, 0)),
    ("Whole board farther away, and tip the bottom edge to the light", (0, 0, 0.2), (-20, 0, 0)),
    ("Turned like a steering wheel, left side nearer", (0, 0, 0), (0, -20, 15)),
    ("Turned the other way, right side nearer", (0, 0, 0), (0, 20, -15)))
# Guided scans: name: (title, what for, steps). A step: (kind, degrees, what to do). kind: "flat" (turned by degrees to
# the left from the first position, seen from above), "tilt" (one side raised by about 30°; degrees tells which, as
# seen from above with the far side up: 0 right, 90 far, 180 left, 270 near) or "flip" (upside down, turned by degrees)
TURN, TILT = "Turn it a quarter turn to the left, seen from above. Keep it in the middle.", "by about 30°: put something under it"
GUIDES = {
    "top": ("Top only", "Circuit boards and flat parts. Fills the shadows behind tall parts.", (
        ("flat", 0, "Lay the part flat in the middle of the light."),
        ("flat", 90, TURN),
        ("flat", 180, "Turn it one more quarter turn to the left."),
        ("flat", 270, "And one more quarter turn to the left."))),
    "sides": ("Top and sides", "3D parts: the top and the walls all around.", (
        ("flat", 0, "Lay the part flat in the middle of the light."),
        ("flat", 90, TURN),
        ("tilt", 270, f"Turn it back as in step 1. Then raise the side nearest to you {TILT}, for example a small block."),
        ("tilt", 90, "Now raise the far side instead."),
        ("tilt", 180, "Now raise the left side."),
        ("tilt", 0, "Now raise the right side."))),
    "around": ("All around", "3D parts, also the bottom: at the end it lies upside down.", (
        ("flat", 0, "Lay the part flat in the middle of the light."),
        ("flat", 90, TURN),
        ("tilt", 270, f"Turn it back as in step 1. Then raise the side nearest to you {TILT}, for example a small block."),
        ("tilt", 90, "Now raise the far side instead."),
        ("tilt", 180, "Now raise the left side."),
        ("tilt", 0, "Now raise the right side."),
        ("flip", 0, "Turn the part upside down, in the middle of the light."),
        ("flip", 90, "Turn it a quarter turn to the left."))),
}


class Stopped(Exception):
    """The user pressed Stop."""


def board_turn(angles):
    """The rotation matrix for the angles of a board position."""
    turn = np.eye(3)
    for axis, angle in zip(np.eye(3), angles):
        turn = turn @ cv2.Rodrigues(np.radians(angle) * axis)[0]
    return turn


def serial_ports():
    """The serial ports that exist. Linux also lists up to 32 built-in ones that are not there: their type is 0."""
    def real(port):
        try:
            with open(f"/sys/class/tty/{port.name}/type") as f:
                return port.vid or f.read().strip() != "0"
        except OSError:
            return True
    return [p for p in list_ports.comports() if real(p)]


def card_names(name):
    """What the cards of a set show, in words."""
    def steps(sets, kind):
        return [f"{count} {kind} stripe{'s' if count > 1 else ''}, step {k + 1} of {n}"
                for count, n in sets for k in range(n)]
    if name == "scan":
        return ["White", "Black"] + steps(SCAN_COLUMNS, "vertical")
    if name == "scan-rows":
        return ["White", "Black"] + steps(SCAN_ROWS, "horizontal")
    if name == "calibration":
        return ["White"] + steps(CALIBRATION_COLUMNS, "vertical") + steps(CALIBRATION_ROWS, "horizontal")
    if name == "ramp":
        return [f"Grey {round(255 * k / 20)}" for k in range(21)]
    if name == "lines":
        return ([f"3 vertical lines, {width} pixels wide" for width in range(220, 0, -20)]
                + [f"3 horizontal lines, {width} pixels wide" for width in range(123, 3, -12)])
    return (steps(((40, 4), (34, 4), (29, 4), (128, 4)), "vertical")
            + [f"Gray code, bit {bit}" for bit in range(6, -1, -1)])


class Lane(QObject):
    """Runs jobs one after the other in a thread of its own, and reports back in the thread of the window."""
    report = Signal(object, object)

    def __init__(self):
        super().__init__()
        self.report.connect(self.deliver, Qt.QueuedConnection)
        self.jobs = queue.SimpleQueue()
        self.thread = threading.Thread(target=self.work, daemon=True)
        self.thread.start()

    def run(self, job, done, failed):
        self.jobs.put((job, done, failed))

    def work(self):
        while (item := self.jobs.get()) is not None:
            job, done, failed = item
            try:
                value, then = job(), done
            except BaseException as error:             # scan3d stops with SystemExit, so catch that too
                value, then = error, failed
            self.report.emit(then, value)

    def deliver(self, then, value):
        then(value)

    def close(self):
        self.jobs.put(None)
        self.thread.join(5)


class Memory:
    """What this program has stored in the light. The light itself cannot be asked. set: the name of the complete set that
    was stored since the light was connected, or ""."""

    def __init__(self, path):
        self.path, self.set, self.slots = path, "", [None] * SLOTS
        try:
            with open(path) as f:
                saved = json.load(f)["slots"]
            self.slots = [s and SimpleNamespace(name=s[0], card=(s[1], bytes.fromhex(s[2]))) for s in saved]
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def put(self, slot, name, card):
        self.slots[slot] = SimpleNamespace(name=name, card=card)

    def save(self):
        with open(self.path, "w") as f:
            json.dump({"slots": [s and (s.name, s.card[0], s.card[1].hex()) for s in self.slots]}, f)


class Link:
    """One light: its serial port, what it does now, and what this program stored in it. number: 0 for light 1. Its
    settings are kept in the group "light" for light 1, as before there were several lights, and "light2" ... for the
    others."""

    def __init__(self, settings, folder, number):
        self.settings, self.number = settings, number
        self.group = "light" if number == 0 else f"light{number + 1}"
        value = self.value
        self.light, self.answers, self.tries, self.asking, self.answered = None, 0, 0, False, False
        self.connecting, self.wanted, self.trouble, self.era = False, True, "", 0     # era: see Rig.release
        self.port = value("port", "", str)
        self.hardware = value("hardware", "", str)     # which device that port was
        self.led, self.shown = True, None
        self.white_at = None                           # the slot that has the white picture, if it is certain
        self.mode = value("mode", MODES["normal"], int)
        self.long = value("long", False, bool)         # commands with 11 bytes
        self.brightness = value("brightness", 150, int)
        self.start_card = value("start_card", -1, int)
        self.memory = Memory(os.path.join(folder, "light_memory.json" if number == 0 else
                                          f"light_memory-{number + 1}.json"))
        self.waiting = set()                           # see Rig.latest

    def value(self, name, default, kind):
        return self.settings.value(f"{self.group}/{name}", default, kind)

    def save(self, name, value):
        self.settings.setValue(f"{self.group}/{name}", value)


def of_chosen(name):
    """A property of the Rig that is this property of the light chosen on the Light page (see Rig.select_light)."""
    return property(lambda rig: getattr(rig.links[rig.current], name),
                    lambda rig, value: setattr(rig.links[rig.current], name, value))


def retaking(guide):
    """Whether the step to scan now of guided scans was done before and is taken again. Its scan from before is
    used until a new one fits."""
    return guide.at < len(guide.steps) and isinstance(guide.done[guide.at], SimpleNamespace)


def next_step(guide):
    """The first step of guided scans that is neither done nor skipped (len(steps) if there is none)."""
    return next((k for k, done in enumerate(guide.done) if done is None), len(guide.steps))


class Rig(QObject):
    changed = Signal()                                 # the state below is different now
    message = Signal(str, str)                         # kind ("info", "good", "warning", "error") and text
    progress = Signal(str, float)                      # what is going on, and how far: 0 to 1, or -1
    packet = Signal(object, object, object)            # the light (0 for light 1), bytes sent to it, and its answer
    live = Signal(object)                              # one view per camera, see look()

    # The window shows and changes the light chosen on the Light page: these are the things of that light.
    light, answers, tries, asking, answered, connecting, wanted, trouble, port, hardware = (of_chosen(name) for name in (
        "light", "answers", "tries", "asking", "answered", "connecting", "wanted", "trouble", "port", "hardware"))
    led, shown, white_at, mode, long, brightness, start_card, memory, waiting = (of_chosen(name) for name in (
        "led", "shown", "white_at", "mode", "long", "brightness", "start_card", "memory", "waiting"))

    def __init__(self, folder, demo=False):
        super().__init__()
        os.makedirs(folder, exist_ok=True)
        self.folder, self.room = folder, None
        self.settings = QSettings(os.path.join(folder, "settings.ini"), QSettings.IniFormat)
        self.setup = SETUPS.get(self.settings.value("setup", "", str), SETUPS["2c1l"])
        self.light_lane, self.camera_lane = Lane(), Lane()
        self.lock = threading.RLock()                  # only one thread talks to the lights
        self.busy, self.stopping = "", threading.Event()

        self.links, self.current = [Link(self.settings, folder, k) for k in range(MOST_LIGHTS)], 0
        self.ports, self.playing = [], False
        self.packet.connect(self.heard)
        if demo:
            from demo import make_room
            self.room = make_room(self.setup.lights)
            self.demo_lights()
        for link in self.links[1:self.setup.lights]:  # see select_light
            link.led = False

        self.found, self.searching, self.cameras, self.no_camera = [], "", [None, None], ""
        self.exposure_range = (20.0, 120 * FRAME_US)  # until the cameras tell theirs
        self.live_on, self.live_waiting, self.misses, self.board = False, False, 0, None
        self.mark_bright = True
        self.boards = {}
        self.load_setup()
        self.guide = None                              # guided scans going on: see start_guide

        self.player = QTimer(self, timerType=Qt.PreciseTimer, timeout=lambda: self.next_picture())
        self.timer = QTimer(self, interval=2000, timeout=self.look_for_light)
        self.timer.start()
        self.camera_timer = QTimer(self, interval=5000, timeout=self.look_again)
        self.camera_timer.start()
        QTimer.singleShot(0, self.look_for_light)
        QTimer.singleShot(0, self.look_for_cameras)

    def close(self):
        for timer in (self.timer, self.camera_timer, self.player):
            timer.stop()
        self.live_on = False
        self.stopping.set()
        self.camera_lane.run(self.close_cameras, lambda _: None, lambda _: None)
        self.camera_lane.close()
        self.light_lane.close()
        for link in self.links:
            if link.light:
                link.light.serial.close()
        self.settings.sync()

    # ---------- setups ----------
    @property
    def chosen(self):
        """The light chosen on the Light page."""
        return self.links[self.current]

    def active(self):
        """The lights of the setup in use."""
        return self.links[:self.setup.lights]

    def called(self, link, start=False):
        """A light in words: "the light" if the setup has one, else "light 2". start: for the start of a sentence."""
        name = "the light" if self.setup.lights == 1 else f"light {link.number + 1}"
        return name[0].upper() + name[1:] if start else name

    def key(self, name):
        """Where a setting of the setup in use is kept. 2 cameras and 1 light use the names of before."""
        return name if self.setup.key == "2c1l" else f"{self.setup.key}/{name}"

    def value(self, name, default, kind):
        """A setting of the setup in use. The board of another setup is taken if this one has none yet."""
        key = self.key(name)
        if name.startswith("board/") and not self.settings.contains(key):
            key = name
        return self.settings.value(key, default, kind)

    def set_value(self, name, value):
        self.settings.setValue(self.key(name), value)

    def home(self):
        """The folder of the calibration of the setup in use."""
        return os.path.join(self.folder, self.setup.folder) if self.setup.folder else self.folder

    def load_setup(self):
        """Read what belongs to the setup in use: its cameras, their exposure, and its calibration."""
        self.names = [self.settings.value(self.key(f"cameras/{side}"), "", str) for side in scan3d.CAMERAS]
        self.names[self.setup.cameras:] = [""] * (2 - self.setup.cameras)
        # exposure in microseconds. Earlier versions kept it in frames of the light, 1/120 s each
        self.exposure = self.value("cameras/exposure_us", 0.0, float) or FRAME_US * self.value("cameras/exposure", 3, int)
        self.fast_frames = self.value("cameras/fast_frames", 1, int)
        self.calibration = self.load_calibration()
        self.check = self.value("calibration/check", 0.0, float)

    def set_setup(self, key):
        """Use another setup (one of SETUPS): its calibration, its cameras and its lights."""
        if key == self.setup.key or key not in SETUPS or self.busy:
            return
        self.stop_playing()
        self.setup, self.current, self.guide = SETUPS[key], 0, None
        self.settings.setValue("setup", key)
        if self.room:                                  # another pretend room, with lights of its own
            from demo import make_room
            for link in self.links:
                self.release(link)
            self.room = make_room(self.setup.lights)
            self.demo_lights()
        for link in self.links[self.setup.lights:]:
            self.release(link)
        for link in self.active():                     # with several lights, only the chosen one is on
            link.led = link is self.chosen
            if link.light:
                self.do(partial(lambda on, light: light.led(on), link.led), link=link)
        self.load_setup()
        self.found, self.searching = [], "Searching ..."

        def done(_):
            self.searching = ""
            self.look_for_cameras()
        self.camera_lane.run(self.close_cameras, done, self.report)
        self.look_for_light()
        self.message.emit("info", f"Setup: {self.setup.title}. " + (
            "Each light has its own place on the Light page." if self.setup.lights > 1 else ""))
        self.changed.emit()

    def demo_lights(self):
        """The pretend lights keep their pictures, like real ones."""
        for link, light in zip(self.links, self.room.lights):
            for slot, (card, name) in enumerate(zip(SETS["factory"](), card_names("factory"))):
                if link.memory.slots[slot]:
                    light.slots[slot] = link.memory.slots[slot].card
                else:
                    link.memory.put(slot, name, card)

    def release(self, link):
        """Close the port of a light that the setup in use does not have, without a word. Its connection is made
        again when a setup with it is chosen. A connection that is being made now is given up (era)."""
        light, link.light, link.answers, link.connecting, link.shown = link.light, None, 0, False, None
        link.asking, link.era = False, link.era + 1
        if light:
            self.light_lane.run(light.serial.close, lambda _: None, lambda _: None)

    def select_light(self, number):
        """Show and change light number (0 for light 1) on the Light page. With several lights only the chosen one
        is on, so that you see what it does. The others are switched on only while they take pictures."""
        if number == self.current or not 0 <= number < self.setup.lights or self.busy:
            return
        self.stop_playing()
        before, on = self.chosen, self.chosen.led
        self.current = number
        if before.light:
            before.led = False
            self.do(lambda light: light.led(False), link=before)
        if on and self.light and not self.led:
            self.set_led(True)
        self.changed.emit()

    # ---------- jobs ----------
    def begin(self, text):
        self.stop_playing()
        self.stopping.clear()
        self.busy = text
        self.progress.emit(text, -1)
        self.changed.emit()

    def finish(self, kind="", text=""):
        self.busy = ""
        self.changed.emit()
        if text:
            self.message.emit(kind, text)
        self.next_live()

    def failed(self, error):
        """A job has stopped early."""
        self.busy = ""
        self.report(error)
        self.next_live()

    def report(self, error):
        """Say what went wrong."""
        if isinstance(error, LightLost):
            self.light_lost(next((link for link in self.links if link.light is not None and
                                  link.light is getattr(error, "light", None)), None))
        elif isinstance(error, Stopped):
            self.message.emit("info", "Stopped.")
        elif isinstance(error, (RuntimeError, SystemExit, ValueError)):
            text = str(error)
            self.message.emit("error", text[:1].upper() + text[1:])
        elif isinstance(error, OSError) and error.filename:
            self.message.emit("error", f"{error.strerror}: {error.filename}")
        else:
            with open(os.path.join(self.folder, "log.txt"), "a") as log:
                print(datetime.datetime.now(), *traceback.format_exception(error), file=log)
            self.message.emit("error", f"Something went wrong, please try again. The details are in {log.name} "
                                       f"({type(error).__name__}: {error})")
        self.changed.emit()

    def step_done(self, text, part):
        """Called by background jobs between two steps."""
        self.progress.emit(text, part)
        if self.stopping.is_set():
            raise Stopped

    # ---------- finding the lights ----------
    def look_for_light(self):
        if self.busy or any(link.connecting for link in self.active()):
            return
        if self.room:
            for link in self.active():
                if not link.light:
                    self.connect_light("demo", link)
            return
        self.light_lane.run(serial_ports, self.ports_found, self.report)

    def ports_found(self, ports):
        before, self.ports = [p.device for p in self.ports], ports
        names = [p.device for p in ports]
        for link in self.active():
            usual = self.suggested_port(link)
            if link.light and link.port not in names:
                self.light_lost(link)
            elif link.light and not link.answered and usual not in before + ["", link.port]:
                link.save("port", usual)
                self.disconnect_light(link)            # the port in use never answered, and now the right one has come
                self.message.emit("info", f"The cable of {self.called(link)} seems to be at {usual}. Press Connect.")
            elif not link.light and link.wanted and not link.connecting:
                same = [p.device for p in ports if p.hwid == link.hardware and (p.vid or p.device == link.port)]
                if same and not self.user(same[0], link):  # only this device: another one could start to move. After
                    self.connect_light(same[0], link)      # the cable was out, its port can have another name
            elif link.light and not self.busy and not self.playing:
                if not link.answers and (link.answered or link.tries < 5):
                    link.tries += 1                    # perhaps it is still starting, or switched off
                    self.hello(link)
                elif link.answers and link.start_card >= 0:        # to notice when it is switched off and on
                    self.do(lambda light, link=link: light.brightness(link.brightness), link=link)
        if names != before:
            self.changed.emit()

    def suggested_port(self, link=None):
        """The port that looks like a light: its serial chip is a CH340 with USB number 1a86. Not one that another
        light of the setup uses."""
        link = link or self.chosen
        taken = {other.port for other in self.active() if other is not link and (other.light or other.connecting)}
        return next((p.device for p in self.ports if p.vid == 0x1A86 and p.device not in taken), "")

    def saved_port(self):
        """The port the chosen light had last time."""
        return self.chosen.value("port", "", str)

    def user(self, port, link):
        """Another light that uses this port now, or None."""
        return next((other for other in self.active() if other is not link and other.port == port and
                     (other.light or other.connecting)), None)

    def connect_light(self, port, link=None):
        link = link or self.chosen
        other = self.user(port, link) if port != "demo" else None
        if other:
            self.message.emit("warning", f"{port} is the port of {self.called(other)}. Choose another one.")
            return
        link.port, link.connecting, link.wanted, link.tries, link.shown = port, True, True, 0, None
        link.hardware = next((p.hwid for p in self.ports if p.device == port), "")
        link.answered = link.value("answered", "", str) == link.hardware != ""      # now, or any time before
        era = link.era
        self.changed.emit()

        def job():
            light = Projector(self.room.lights[link.number] if self.room else port)
            light.watch, light.long = partial(self.packet.emit, link.number), link.long
            try:
                return light, self.greet(light, link)
            except BaseException:
                light.serial.close()
                raise
        self.light_lane.run(job, partial(self.light_ready, link, era), partial(self.light_refused, link, era))

    def greet(self, light, link):
        """The first commands, so that the light does what the window says. Returns how many were answered."""
        link.led = link.led or link.start_card >= 0    # a start picture is of no use in the dark
        replies = [light.mode(link.mode), light.led(link.led), light.brightness(link.brightness)]
        if not link.answers:                           # what another program has stored meanwhile is not known
            link.white_at, link.memory.set = None, ""
        if link.start_card >= 0 and link.shown in (None, link.start_card):     # not if another one was chosen meanwhile
            replies.append(self.put_up(light, link.start_card, link))
            link.shown = link.start_card
        return sum(bool(r) for r in replies)

    def greeted(self, link, answers):
        link.asking = False
        if answers:
            self.message.emit("good", f"{self.called(link, True)} is on and answers.")
            self.it_answers(link, answers)
        self.changed.emit()

    def it_answers(self, link, answers):
        link.answers, link.answered = answers, True
        link.save("answered", link.hardware)
        if self.live_on and link is self.chosen and link.shown in (None, link.start_card):    # the cameras need light
            self.show(WHITE)

    def hello(self, link):
        if not link.asking:
            link.asking = True
            self.do(partial(self.greet, link=link), partial(self.greeted, link), link=link)

    def heard(self, number, packet, answer):
        """Called after every command. Finds out if a light has been switched off or on."""
        link = self.links[number]
        if link.light and answer and not link.answers:
            self.hello(link)
        elif link.light and link.answers and not answer and not link.asking and packet[2] != 0x07:   # play never waits
            link.asking = True
            self.do(lambda light: light.brightness(link.brightness), partial(self.still_there, link), link=link)

    def ask(self, light, link=None):
        """Background: stop the job if the light is switched off. Some lights never answer, then this does nothing."""
        link = link or self.chosen
        if link.answered and not light.brightness(link.brightness):
            raise RuntimeError(f"{self.called(link)} does not answer. Is its 12 V power on?")

    def still_there(self, link, reply):
        link.asking = False
        if not reply and link.light and link.answers:
            link.answers, link.shown = 0, None
            self.message.emit("warning", f"{self.called(link, True)} does not answer any more. Was it switched off? "
                                         "I set it up again as soon as it answers.")
            self.changed.emit()

    def light_ready(self, link, era, result):
        if era != link.era:                            # the setup was changed meanwhile, see release
            self.light_lane.run(result[0].serial.close, lambda _: None, lambda _: None)
            return
        link.light, link.answers = result
        link.connecting, link.trouble, link.asking = False, "", False
        if link.answers or not link.port.startswith("/dev/ttyS"):  # if a built-in port is silent, it is the wrong one
            link.save("port", link.port)
            link.save("hardware", link.hardware)
        if link.answers:
            self.message.emit("good", f"{self.called(link, True)} is connected.")
            self.it_answers(link, link.answers)
        else:
            self.message.emit("warning", f"The port is open, but {self.called(link)} does not answer. Is its 12 V power "
                                         "on? Press White: if the picture changes, all is well. If not, press Disconnect "
                                         "and choose another port.")
        self.changed.emit()

    def light_refused(self, link, era, error):
        if era != link.era:
            return
        link.connecting = False
        text = str(error)
        if "Permission" in text:
            text = ("You have no permission to use the serial port. Run this once in a terminal, then log out and in: "
                    "sudo usermod -aG dialout $USER")
        elif "lock" in text or "busy" in text.lower():
            text = (f"Another program uses {link.port}. Close your old control panel, then this program connects "
                    "by itself.")
        else:
            text = f"Cannot open {link.port}: {text}"
        if text != link.trouble:
            link.trouble = text
            self.message.emit("error", text)
        self.changed.emit()

    def light_lost(self, link=None):
        link = link or self.chosen
        if link.light:
            link.light.serial.close()
        link.light, link.answers, link.shown = None, 0, None
        self.stop_playing()
        self.message.emit("warning", f"{self.called(link, True)} is gone. Check its power and the USB cable. I keep "
                                     "looking for it.")
        self.changed.emit()

    def disconnect_light(self, link=None):
        """Give the port free for another program."""
        link = link or self.chosen
        self.stop_playing()
        light, link.light, link.answers, link.wanted = link.light, None, 0, False
        if light:
            self.light_lane.run(light.serial.close, lambda _: None, lambda _: None)
        self.message.emit("info", f"Disconnected. Other programs can use {self.called(link)} now. To use it here again, "
                                  "press Connect.")
        self.changed.emit()

    # ---------- commands for the lights ----------
    def do(self, job, done=None, link=None):
        """Let job(light) run in the background, with the chosen light or with this link."""
        link = link or self.chosen
        if not link.light:
            link.waiting.clear()
            self.message.emit("warning", f"{self.called(link, True)} is not connected yet. See the Light page.")
            return

        def run(light=link.light):
            with self.lock:
                return job(light)
        self.light_lane.run(run, done or (lambda _: None), self.report)

    def latest(self, name, job):
        """For a slider that moves or a button that is held down: while one such job still waits, do not add more."""
        link = self.chosen
        if name in link.waiting:
            return
        link.waiting.add(name)

        def run(light):
            link.waiting.discard(name)
            job(light)
        self.do(run, link=link)

    def set_led(self, on):
        self.led = on
        self.do(lambda light: light.led(on))
        self.changed.emit()

    def set_brightness(self, value):
        link = self.chosen
        link.brightness = value
        link.save("brightness", value)
        self.changed.emit()
        self.latest("brightness", lambda light: light.brightness(link.brightness))

    def set_colour(self, number):
        self.do(lambda light: light.colour(number))

    def set_mode(self, value):
        self.mode = value
        if value in (MODES["normal"], MODES["normal-auto-off"]):     # test modes are not for every day
            self.chosen.save("mode", value)
        self.do(lambda light: light.mode(value))
        self.changed.emit()

    def set_long(self, on):
        """Send all commands with 11 bytes instead of 10."""
        self.long = on
        self.chosen.save("long", on)
        if self.light:
            self.light.long = on
        self.changed.emit()

    def turn_focus(self, steps):
        self.latest("focus", lambda light: light.focus(steps))

    def set_start_card(self, slot):
        self.start_card = slot
        self.chosen.save("start_card", slot)

    def show(self, slot):
        self.stop_playing()
        if not self.led:                               # nobody wants to see a picture in the dark
            self.set_led(True)
        self.shown, link = slot, self.chosen
        self.do(lambda light: self.put_up(light, slot, link), lambda _: self.changed.emit())
        self.changed.emit()

    def put_up(self, light, number, link=None):
        """Background: show a picture. White is always one that this program has stored, because some lights show stripes
        as number 0x30. It goes into slot 0, where the sets for scan and calibration have it too, or into slot 20 if
        slot 0 is known to have another picture."""
        link = link or self.chosen
        if number == WHITE:
            if link.white_at is None:
                first = link.memory.slots[0]
                self.fill(light, "", [flat(255)], ["White"], 20 if first and first.card != flat(255) else 0,
                          lambda *_: None, link)
            number = link.white_at
        return light.show(number)

    def show_next(self, step):
        """The next or the previous stored picture."""
        now = self.shown if self.shown is not None and self.shown < SLOTS else (-1 if step > 0 else SLOTS)
        self.show((now + step) % SLOTS)

    def send(self, packet):
        """Send a ready-made packet, and remember what it changes."""
        self.stop_playing()
        what, value = packet[2], packet[3]
        if what == 0x01:
            self.shown = value if value != WHITE else None
        elif what == 0x02:
            self.brightness = min(value, 249)
        elif what == 0x04:
            self.mode = value
        elif what == 0x07:
            self.shown = None
        elif what == 0x08:
            self.led = bool(value)
        self.do(lambda light: light.send(packet))
        self.changed.emit()

    def title(self, slot):
        """What a slot shows, in words."""
        if slot in FIXED_CARDS:
            return FIXED_CARDS[slot]
        if slot is None or slot >= SLOTS:
            return "unknown"
        return self.memory.slots[slot].name if self.memory.slots[slot] else "not known, stored by another program"

    # ---------- playing ----------
    def play(self, first, count, seconds, repeat):
        """seconds: time per picture. Up to 0.25 s the light runs by itself. For longer times the PC changes
        the picture."""
        self.stop_playing()
        frames = round(seconds * 120)
        self.playing, self.shown = True, None
        self.sequence = SimpleNamespace(first=first, count=count, frames=frames, repeat=repeat, at=0)
        if frames in FRAMES:
            self.player.setInterval(max(8, int(1000 * count * frames / 120 * 0.975)))
        else:
            self.player.setInterval(int(1000 * seconds))
        self.next_picture()
        if self.playing:
            self.player.start()
        self.changed.emit()

    def next_picture(self):
        s = self.sequence
        if s.at and not s.repeat and (s.frames in FRAMES or s.at == s.count):
            self.stop_playing()
        elif s.frames in FRAMES:
            s.at = 1
            self.do(lambda light: light.play(s.count, s.frames, s.first))
        else:
            slot, s.at = s.first + s.at % s.count, s.at + 1
            self.do(lambda light: light.show(slot))
        if not self.light:
            self.playing = False
            self.player.stop()

    def now_playing(self):
        s = self.playing and self.sequence
        return s and f"Playing slots {s.first} to {s.first + s.count - 1}{', again and again' if s.repeat else ''}"

    def stop_playing(self):
        if self.playing:
            self.playing = False
            self.player.stop()
            self.changed.emit()

    # ---------- storing ----------
    def store(self, name, cards, names, first=0, then=None):
        """Write cards into the chosen light. name: the set they belong to, or "" for a picture of your own."""
        if not self.light:
            self.message.emit("warning", f"{self.called(self.chosen, True)} is not connected yet. See the Light page.")
            return
        self.begin("Storing pictures in the light")
        self.shown, link = None, self.chosen

        def job(light=self.light):
            with self.lock:
                self.fill(light, name, cards, names, first, self.step_done, link)

        def done(_):
            link.shown = 0
            self.finish("good", f"Stored {len(cards)} pictures in {self.called(link)}." if len(cards) > 1 else
                                f"Stored in slot {first}.")
            if then:
                then()
        self.light_lane.run(job, done, self.failed)

    def fill(self, light, name, cards, names, first, tell, link=None):
        link = link or self.chosen
        old = SETS[link.memory.set]() if link.memory.set else []
        if first < len(old) and cards != old[first:first + len(cards)]:
            link.memory.set = ""                       # some pictures of the old set are overwritten
        try:
            for slot, reply in light.store(cards, first, hold=0.02 if self.room else 1.0):
                if not reply:
                    self.ask(light, link)
                k = slot - first
                link.memory.put(slot, names[k], cards[k])
                if cards[k] == flat(255):
                    link.white_at = slot
                elif slot == link.white_at:
                    link.white_at = None
                tell(f"Storing picture {k + 1} of {len(cards)} in {self.called(link)}", (k + 1) / len(cards))
            link.memory.set = name or link.memory.set
        finally:
            link.memory.save()

    # ---------- cameras ----------
    def look_for_cameras(self):
        if self.searching or self.busy:
            return
        self.searching = "Searching ..."
        self.changed.emit()
        search = (lambda: list(self.room.camera_names)) if self.room else capture.camera_names
        self.camera_lane.run(search, self.cameras_found, self.cameras_failed)

    def look_again(self):
        """While a page with live pictures is open: wait for the cameras that were used last time."""
        if self.live_on and any(self.names) and not any(self.cameras):
            self.look_for_cameras()

    def cameras_failed(self, error):
        """The reason is shown in place of the pictures until a camera works."""
        self.searching, self.no_camera = "", str(error)[:1].upper() + str(error)[1:]
        self.changed.emit()

    def cameras_found(self, names):
        self.found, self.searching = names, ""
        if self.room and not any(self.names):
            self.names = (names[:self.setup.cameras] + ["", ""])[:2]
        wanted = [n for n in self.names if n]
        missing = [n for n in wanted if n not in names]
        if missing or not wanted:
            self.no_camera = (f"The camera {missing[0]} is not connected now. Check its cable and its power, or choose "
                              "other cameras." if names and missing else "")
        elif not any(self.cameras):
            self.open_cameras(*self.names)             # the same ones as last time
        self.changed.emit()

    def close_cameras(self):
        cameras, self.cameras = self.cameras, [None, None]
        for camera in cameras:
            if camera:
                camera.close()

    def open_cameras(self, left, right):
        """Use these cameras from now on. An empty name means no camera on this side."""
        self.names, self.searching = [left, right], "Connecting ..."
        self.changed.emit()

        def job():
            self.close_cameras()
            opened = [None, None]
            try:
                for k, name in enumerate(self.names):
                    if name:
                        opened[k] = self.new_camera(name)
                ranges = [camera.exposure_range() for camera in opened if camera]
                if ranges:                             # what both cameras can do
                    self.exposure_range = (max(r[0] for r in ranges), min(r[1] for r in ranges))
                    self.exposure = float(np.clip(self.exposure, *self.exposure_range))
                for camera in opened:
                    if camera:
                        camera.start("Software", self.exposure)
            except Exception as error:
                for camera in opened:
                    if camera:
                        camera.close()
                raise RuntimeError(f"cannot use the camera {name}. Is it open in another program, such as MVS or pylon "
                                   f"Viewer? Then close it there. ({error})")
            self.cameras = opened
            if self.room:                              # every light's trigger wire goes to the cameras
                for light in self.room.lights:
                    light.cameras = [c for c in opened if c]

        def done(_):
            for side, name in zip(scan3d.CAMERAS, self.names):
                self.set_value(f"cameras/{side}", name)
            self.searching, self.no_camera, self.misses = "", "", 0
            self.changed.emit()
            self.next_live()
        self.camera_lane.run(job, done, self.cameras_failed)

    def new_camera(self, name):
        if self.room:
            from demo import VirtualCamera
            return VirtualCamera(self.room, int(name.endswith("B")))
        # the picture size of the calibration, which another program may have changed in the camera
        size = tuple(int(v) for v in self.calibration["size"]) if self.calibration else None
        return capture.Camera(name, size=size)

    def set_exposure(self, exposure_us):
        """In microseconds, within what the cameras can do. Whole frames of the light (8.33 ms) are best: the light
        makes its grey levels by switching within each frame, so a shorter exposure sees only part of them."""
        self.exposure = float(np.clip(exposure_us, *self.exposure_range))
        self.set_value("cameras/exposure_us", self.exposure)
        self.settings.remove(self.key("cameras/exposure"))
        self.camera_lane.run(self.restart_cameras, lambda _: None, self.report)
        self.changed.emit()

    def restart_cameras(self):
        for camera in self.cameras:
            if camera:
                camera.start("Software", self.exposure)

    # ---------- live pictures ----------
    def set_live(self, on, board=None):
        """board: (columns, rows) of inner corners to look for, or None."""
        self.live_on, self.board = on, board
        self.next_live()

    def next_live(self):
        if not self.live_on or self.live_waiting or self.busy or not any(self.cameras):
            return
        self.live_waiting = True

        def job(board=self.board, mark=self.mark_bright):
            for camera in self.cameras:
                if camera:
                    camera.fire()
            return [camera and look(camera.grab(), board, mark) for camera in self.cameras]
        self.camera_lane.run(job, self.live_arrived, self.live_failed)

    def live_arrived(self, views):
        self.live_waiting = False
        self.misses = self.misses + 1 if any(c and not v for c, v in zip(self.cameras, views)) else 0
        if self.misses == 3:
            self.message.emit("warning", "A camera sends no pictures. Check its cable, then press Search again.")
        if self.live_on:
            self.live.emit(views)
        QTimer.singleShot(15, self.next_live)

    def live_failed(self, error):
        self.live_waiting = False
        self.misses += 1
        if self.misses < 3:                            # a picture may arrive incomplete now and then
            QTimer.singleShot(300, self.next_live)
            return
        self.misses = 0
        self.camera_lane.run(self.close_cameras, lambda _: self.changed.emit(), self.report)
        self.message.emit("error", f"A camera stopped working. Check its cable, then press Search again. ({error})")

    def ready_to_photograph(self, stripes=True):
        """stripes: the job photographs stripes, which needs at least one frame of the light."""
        missing = [link for link in self.active() if not link.light]
        if missing:
            self.message.emit("warning", f"{self.called(missing[0], True)} is not connected yet. See the Light page.")
        elif not any(self.cameras):
            self.message.emit("warning", "No camera is connected yet. See the Cameras page.")
        elif stripes and self.exposure < 0.99 * FRAME_US:
            # the light makes its grey levels by switching within each frame: part of a frame shows wrong stripes
            self.message.emit("warning", f"The exposure is {exposure_text(self.exposure)}, shorter than one frame of the "
                                         f"light ({exposure_text(FRAME_US)}). Then the stripes come out wrong. On the "
                                         "Cameras page, set the exposure to one frame or more, and lower the brightness "
                                         "instead.")
        else:
            return not self.busy
        return False

    def photograph(self, name, fast=False, link=None):
        """Background: show every picture of a set with one light (the chosen one) and photograph it. Returns one
        list of pictures per camera. With several lights, the others are dark meanwhile."""
        link = link or self.chosen
        light, cameras, cards = link.light, [c for c in self.cameras if c], SETS[name]()
        with_light = f" with {self.called(link)}" if self.setup.lights > 1 else ""
        with self.lock:
            if link.mode in (MODES["test"], MODES["test-auto-off"]):
                link.mode = MODES["normal"]
            light.mode(link.mode)
            light.brightness(link.brightness)          # it may have been without power since the last time
            self.only(link)
            if not light.led(True):
                self.ask(light, link)
            link.led, known = True, link.memory.set == name
            try:
                if not known:
                    link.shown = None
                    self.fill(light, name, cards, card_names(name), 0, self.step_done, link)
                if fast:
                    images = self.photograph_fast(light, cameras, len(cards))
                else:
                    images = capture.step(light, cameras, len(cards), lambda k: self.step_done(
                        f"Photographing picture {k + 1} of {len(cards)}{with_light}", k / len(cards)))
            finally:
                self.put_up(light, WHITE, link)
                link.shown = WHITE
            if all(starts_white(pictures) for pictures in images):
                return capture.same_size(images)
            link.memory.set = ""
            if known:                                  # perhaps the light lost its pictures: store them again
                self.step_done(f"{self.called(link, True)} did not show the right pictures. Storing them in it again", -1)
                return self.photograph(name, fast, link)
            raise RuntimeError(f"{self.called(link)} does not show the pictures that this program has just stored. "
                               "Switch it off and on, then try again")

    def only(self, link):
        """Background, with the lock: switch the other lights of the setup off, so that the cameras see this one only."""
        for other in self.active():
            if other is not link and other.light:
                other.light.led(False)
                other.led = False

    def photograph_each(self, names, fast=False):
        """Background: photograph a set with each light of the setup in turn, the others dark. names: the set for
        each light. Returns what photograph returns, for each light. Then only the chosen light is on again."""
        try:
            return [self.photograph(name, fast, link) for link, name in zip(self.active(), names)]
        finally:
            if self.setup.lights > 1:
                self.back_to_chosen()

    def back_to_chosen(self):
        """Background: after a job that used all lights, only the chosen one is on, as before."""
        try:
            with self.lock:
                chosen = self.chosen
                self.only(chosen)
                if chosen.light:
                    chosen.light.led(True)
                    chosen.led = True
        except LightLost:                              # it is reported by the job
            pass

    def photograph_fast(self, light, cameras, count):
        """The light triggers the cameras. If a camera is too slow, try again with more time per picture."""
        problem = RuntimeError(f"Fast scan works only with exposures up to {exposure_text((FRAMES[-1] - 1) * FRAME_US)}. "
                               "Use a shorter exposure, or switch off Fast scan")
        try:
            # every card at least one frame longer than the exposure, so that the camera is ready for the next one
            for frames in (n for n in FRAMES if n * FRAME_US >= self.exposure + 0.99 * FRAME_US and n >= self.fast_frames):
                for camera in cameras:
                    camera.start(None, self.exposure)
                self.step_done(f"Fast scan, {1000 * frames / 120:.0f} ms per picture", -1)
                try:
                    images = capture.play(light, cameras, count, frames)
                except capture.MissedPulses as missed:
                    if missed.none:
                        raise RuntimeError("No trigger pulse arrived. Check the trigger wire between light and camera, "
                                           "or switch off Fast scan")
                    problem = missed
                    continue
                self.fast_frames = frames
                return images
            raise problem
        finally:
            self.restart_cameras()

    def find_exposure(self):
        """The longest exposure in whole frames of the light at which the white picture is not too bright. With several
        lights: of the brightest light, as the camera sees it."""
        if not self.ready_to_photograph(stripes=False):
            return
        self.begin("Finding the best exposure")

        longest = max(1, int(min(self.exposure_range[1], 120 * FRAME_US) / FRAME_US))   # at most 1 s, it gets slow

        def job():
            def brightest(exposure):
                self.step_done("Finding the best exposure", -1)
                pictures = []
                for camera in self.cameras:
                    if camera:
                        camera.start("Software", exposure)
                        camera.fire()
                        pictures.append(camera.grab())
                if any(p is None for p in pictures):
                    raise RuntimeError("a camera sends no pictures. Check its cable")
                return max(float(np.percentile(p, 99.5)) for p in pictures)

            def less(level):
                """How much shorter to expose. A white picture grows with the exposure until it is full (255)."""
                return 225 / level if level < 250 else 0.3

            def alone(link):
                """Only this light on, white."""
                with self.lock:
                    self.only(link)
                    link.light.led(True)
                    link.light.brightness(link.brightness)
                    self.put_up(link.light, WHITE, link)
                link.led, link.shown = True, WHITE

            try:
                # Whole frames only. Part of a frame shows wrong stripes: on the real light at 130 µs, smooth waves
                # came out as sharp bands, and some pictures were cut in half where the light changed frames.
                first, brightest_light = -1.0, None
                for link in self.active():
                    alone(link)
                    level = brightest(FRAME_US)
                    if level > first:
                        first, brightest_light = level, link
                if brightest_light is not self.active()[-1]:
                    alone(brightest_light)
                level = first
                frames = int(np.clip(225 / max(level, 1), 1, longest))
                while frames > 1:
                    level = brightest(frames * FRAME_US)
                    if level <= 240:
                        break
                    frames = max(1, min(frames - 1, int(frames * less(level))))
                else:
                    level = first                      # one frame, measured at the start
                return frames * FRAME_US, first, level
            except BaseException:
                self.restart_cameras()                 # with the exposure of before
                raise
            finally:
                if self.setup.lights > 1:
                    self.back_to_chosen()

        def done(result):
            exposure, first, level = result
            self.set_exposure(exposure)
            lenses = "of both lenses" if self.setup.cameras > 1 else "of the lens"
            if level > 240:
                self.finish("warning", f"Too bright even at one frame of the light ({exposure_text(FRAME_US)}), the "
                                       f"shortest exposure that shows the stripes right. Lower the brightness of the "
                                       f"light{'s' * (self.setup.lights > 1)}, or close the aperture {lenses}, then "
                                       "press again. Small red spots where paper or metal mirrors the light do no harm.")
            elif whole_frames(exposure) >= longest and first * longest < 120:
                self.finish("warning", f"The picture is still dark at {exposure_text(exposure)}. Raise the brightness of "
                                       f"the light{'s' * (self.setup.lights > 1)}, or open the lens aperture. You can "
                                       "also set a longer exposure by hand.")
            else:
                self.finish("good", f"Exposure set to {exposure_text(exposure)}.")
        self.camera_lane.run(job, done, self.failed)

    # ---------- calibration ----------
    def load_calibration(self):
        path = os.path.join(self.home(), "calibration.npz")
        try:
            cal = dict(np.load(path))
            cal["date"] = datetime.datetime.fromtimestamp(os.path.getmtime(path))
            return cal if "error" in cal else None
        except Exception:                              # there is none, or the file is damaged
            return self.room and self.room.true_calibration()

    def positions(self):
        """The photographed board positions: folder, and for each side "" if it can be used, or the reason why not."""
        out = []
        for folder in sorted(glob.glob(os.path.join(glob.escape(self.home()), "calibration", "*", ""))):
            try:
                with open(os.path.join(folder, "board.json")) as f:
                    board = json.load(f)
                other = board.get("cameras", self.names) != self.names
                out.append((folder, [OTHER_CAMERAS] if other else board["sides"]))
            except Exception:                          # the file is missing or damaged
                continue
        return out

    def parts(self):
        """What the pictures of one board position are taken with: the cameras, or with one camera the lights."""
        if self.setup.lights > 1:
            return [f"light {k + 1}" for k in range(self.setup.lights)]
        return list(scan3d.CAMERAS[:sum(c is not None for c in self.cameras)])

    def take_board(self, cols, rows, done):
        """Photograph the board where it is now. done(whites, corners, reasons) gets the white picture and the corners
        (as parts of the width and height of the picture) of each camera, and the reason why a part (see parts) cannot
        be used, or "". With one camera and several lights, the camera's corners are those that the first light shows."""
        if not self.ready_to_photograph():
            return
        numbers = [int("".join(c for c in os.path.basename(f[:-1]) if c.isdigit()) or 0) for f, _ in self.positions()]
        folder = os.path.join(self.home(), "calibration", f"pose{max(numbers, default=0) + 1:02d}")
        self.begin("Photographing the board. Keep it still")

        def look_for_board():
            if self.setup.lights > 1:                  # one picture set per light, in folder/light1 ...
                shots = self.photograph_each(["calibration"] * self.setup.lights)
                paths = [capture.save(os.path.join(folder, scan3d.LIGHTS[k]), images)[0] for k, images in enumerate(shots)]
            else:
                shots = [self.photograph("calibration")]
                paths = capture.save(folder, shots[0])
            self.progress.emit("Looking for the board in the pictures", -1)
            corners, reasons = [], []
            for path in paths:
                try:
                    self.boards[path, cols, rows] = board = scan3d.find_board(path, cols, rows)
                    corners.append(board[0] / board[2])
                    reasons.append("")
                except scan3d.NoBoard as problem:
                    corners.append(None)
                    reasons.append(str(problem))
            if self.setup.lights > 1:
                corners = [next((c for c in corners if c is not None), None)]
            return shots[0], corners, reasons

        def job():
            images, corners, reasons = look_for_board()
            if any(reason.startswith("wrong stripes") for reason in reasons):
                for link in self.active():
                    link.memory.set = ""               # so that they are stored again
                self.step_done("The stripes look wrong. Storing the pictures in the light again, then once more", -1)
                images, corners, reasons = look_for_board()
            with open(os.path.join(folder, "board.json"), "w") as f:
                json.dump({"board": [cols, rows], "sides": reasons, "cameras": self.names}, f)
            return [pictures[0] for pictures in images], corners, reasons

        def arrived(result):
            self.finish()
            done(*result)
        self.camera_lane.run(job, arrived, self.failed)

    def place_error(self, folder):
        """The error of a board position in the last calibration, in pixels, and if it was left out. Or None."""
        cal, name = self.calibration or {}, os.path.basename(folder.rstrip(os.sep))
        if name not in cal.get("places", ()) or os.path.getmtime(folder) > cal["date"].timestamp():
            return None                                # not in it, or a new position that got the number of a removed one
        k = list(cal["places"]).index(name)
        return float(cal["place_errors"][k]), bool(cal["place_left_out"][k])

    def put_away(self, path):
        """Move a file or folder of pictures to the folder "old". Nothing is ever deleted."""
        old = os.path.join(self.folder, "old")
        os.makedirs(old, exist_ok=True)
        path = path.rstrip(os.sep)
        stamp = datetime.datetime.now().strftime("%Y-%m-%d %H-%M-%S")
        mine = self.setup.folder and (path + os.sep).startswith(self.home() + os.sep)    # of a setup: say which
        os.rename(path, os.path.join(old, f"{stamp} {self.setup.folder + ' ' if mine else ''}{os.path.basename(path)}"))
        self.boards = {key: board for key, board in self.boards.items()
                       if not (key[0] + os.sep).startswith(path + os.sep)}

    def calculate(self, cols, rows, square):
        self.begin("Calculating the calibration")

        def say(line):
            if line.startswith("  position"):
                number, total = (int(word) for word in line.split()[1::2])
                self.step_done(f"Looking for the board in position {number} of {total}", number / total)
            elif line == "  calculating":
                self.step_done("Calculating. This can take a minute", -1)

        other = [os.path.basename(folder[:-1]) for folder, sides in self.positions() if OTHER_CAMERAS in sides]

        def job():
            cal = scan3d.calibrate(os.path.join(self.home(), "calibration"), cols, rows, square, say, self.boards, other)
            if int(cal.get("lights", 1)) != self.setup.lights:
                raise SystemExit(f"the positions are of {int(cal.get('lights', 1))} light(s), but the setup has "
                                 f"{self.setup.lights}. Remove all positions and take new ones")
            path = os.path.join(self.home(), "calibration.npz")
            np.savez(path + ".new.npz", **cal, names=np.array(self.names))
            if os.path.exists(path):
                self.put_away(path)
            os.rename(path + ".new.npz", path)

        def done(_):
            self.calibration, self.check = self.load_calibration(), 0.0
            self.set_value("calibration/check", 0.0)
            worst = max(float(v) for k, v in self.calibration.items() if k.startswith("error"))
            if worst < 0.5:
                self.finish("good", "Calibration finished and saved. You can scan now.")
            else:
                self.finish("warning", f"Calibration saved, but the lens error of {worst:.2f} pixels is high. Below "
                                       "0.5 is good. Was the board still, flat and sharp in every position?")
        self.camera_lane.run(job, done, self.failed)

    def calibration_problem(self):
        """Why the calibration cannot be used with the cameras in use now, or "" if it can."""
        if not self.calibration:
            return "Calibrate first. See the Calibrate page."
        count = sum(c is not None for c in self.cameras)
        lights = int(self.calibration.get("lights", 1))
        if lights != self.setup.lights:
            return (f"The calibration was made with {lights} light{'s' * (lights > 1)}, but this setup has "
                    f"{self.setup.lights}. Calibrate again.")
        if lights > 1 and count != 1:
            return "This setup has one camera, but two are in use. Choose one on the Cameras page."
        if lights == 1 and count != (2 if "K1" in self.calibration else 1):
            return ("The calibration was made with two cameras, but only one is in use now. Connect the second one, or "
                    "calibrate again." if count == 1 else
                    "The calibration was made with one camera, but two are in use now. Calibrate again.")
        if "names" in self.calibration and list(self.calibration["names"]) != self.names:
            return ("The calibration was made with other cameras, or with left and right swapped. Choose the same "
                    "cameras, or calibrate again.")
        wanted = tuple(int(v) for v in self.calibration["size"])
        for camera in self.cameras:
            size = getattr(camera, "size", None)
            if size and tuple(size) != wanted:
                return (f"The camera {camera.name} makes pictures of {size[0]} × {size[1]} pixels, but the calibration "
                        f"was made with {wanted[0]} × {wanted[1]}. Another camera program may have changed it. Close "
                        "that program and start this one again: it then sets the size back.")
        return ""

    # ---------- scanning ----------
    def scan(self, fast, done):
        """Photograph the object and calculate its surface. done(result). During guided scans this is the scan of
        the current step: it is fitted onto the steps before, and done gets the combined scan."""
        if not self.ready_to_photograph():
            return
        problem = self.calibration_problem()
        if problem:
            self.message.emit("warning", problem)
            return
        guide = self.guide if self.guide and self.guide.at < len(self.guide.steps) else None
        if guide and self.room and guide.steps[guide.at][0] == "flip":
            self.message.emit("info", "The demo part cannot be turned upside down. Press Skip this step.")
            return
        stamp = datetime.datetime.now().strftime("%Y-%m-%d %H-%M-%S")
        folder = os.path.join(self.folder, "scans", f"{stamp} guided {guide.at + 1}" if guide else stamp)
        self.begin(f"Scanning step {guide.at + 1} of {len(guide.steps)}{' again' if retaking(guide) else ''}" if guide
                   else "Scanning")

        def job():
            try:
                result = self.one_scan(folder, fast)
            except SystemExit as problem:              # perhaps a picture in the light is damaged: store them again
                for link in self.active():
                    link.memory.set = ""
                if not isinstance(problem, scan3d.WrongCards):
                    raise
                result = self.one_scan(folder, fast)
            return result, self.fit_step(guide, result) if guide else None

        def arrived(answer):
            result, step = answer
            self.set_value("cameras/fast_frames", self.fast_frames)
            check, too_high = result.facts.get("check", 0), result.facts.get("too_high", False)
            if not self.check and not too_high:        # the first scan after a calibration
                self.check = check
                self.set_value("calibration/check", check)
            advice, shown = result.advice, result
            if guide:
                advice, shown = self.take_step(guide, result, step)
            if too_high or check > max(3 * self.check, 0.05):
                before = f"After the calibration it was {self.check:.3f} mm. " if self.check else ""
                advice = "warning", (f"The check value is {check:.3f} mm. That is too high. {before}Something has moved, "
                                     "or the picture is dark. If it stays high, calibrate again."
                                     + (f" {advice[1]}" if guide else ""))
            self.finish(*advice)
            done(shown)
        self.camera_lane.run(job, arrived, self.failed)

    # ---------- guided scans ----------
    def guide_steps(self, name):
        """The steps of one of the GUIDES for the setup in use. Lights on several sides do what the quarter turns of
        "Top only" do: with 2 lights on a bar two scans light a flat part from 4 sides, with 4 lights one scan does."""
        steps = GUIDES[name][2]
        if self.setup.lights > 1:                      # the part lies under the camera
            steps = tuple((kind, degrees, text.replace("in the middle of the light", "in the middle, under the camera"))
                          for kind, degrees, text in steps)
            if name == "top":
                steps = steps[:4 // self.setup.lights]
        return steps

    def start_guide(self, name):
        """Begin guided scans with one of the GUIDES."""
        steps = self.guide_steps(name)
        self.guide = SimpleNamespace(name=name, steps=steps, at=0, pieces=[], done=[None] * len(steps), combined=None,
                                     standing=True, base=0.0, turn=self.room.turn if self.room else 0.0)
        self.place_demo_part()
        self.changed.emit()

    def skip_step(self):
        """Go on without a scan for this step. For a step taken again: go on with its scan from before."""
        guide = self.guide
        if guide and guide.at < len(guide.steps) and not self.busy:
            number, kept = guide.at + 1, retaking(guide)
            if guide.done[guide.at] is None:
                guide.done[guide.at] = "skipped"
            guide.at = next_step(guide)
            self.place_demo_part()
            self.say_step(f"Step {number}: {'the scan before is kept' if kept else 'skipped'}. ")
            self.changed.emit()

    def retake_step(self, k):
        """Scan step k (from 0) again, one that was done or skipped. A done step keeps its scan until a new one fits."""
        guide = self.guide
        if guide and not self.busy and 0 <= k < len(guide.steps) and guide.done[k] is not None:
            guide.at = k
            self.place_demo_part()
            self.say_step()
            self.changed.emit()

    def say_step(self, before=""):
        """After a link on the guide card: say what to do now, so that the message of the last scan does not point
        to another step."""
        guide = self.guide
        if guide.at >= len(guide.steps):
            combined = f" The combined scan is {short_name(guide.combined)}." if guide.combined else ""
            self.message.emit("info", f"{before}All steps are done.{combined}")
        elif retaking(guide):
            self.message.emit("info", f"{before}Step {guide.at + 1} again: {guide.steps[guide.at][2]} Until a new scan "
                                      f"fits, the scan before is used.")
        else:
            self.message.emit("info", f"{before}Next, step {guide.at + 1}: {guide.steps[guide.at][2]}")

    def stop_guide(self):
        if not self.busy:
            self.guide = None
            self.changed.emit()

    def place_demo_part(self):
        """In the demo, the program moves the test part as the next step says. The room tells which way a turn to the
        left is (room.left): with two cameras the test part is drawn like a picture, with y pointing towards you, so
        turning to the left is turning by minus degrees there."""
        guide = self.guide
        if self.room and guide and guide.at < len(guide.steps):
            kind, degrees, _ = guide.steps[guide.at]
            if kind == "flat":
                self.room.set_part(guide.turn + self.room.left * degrees)
            elif kind == "tilt":
                self.room.set_part(guide.turn, 30.0, self.room.left * degrees % 360)

    def fit_step(self, guide, result):
        """In the thread of the cameras: fit the scan of the current step onto the scans of the steps before, and
        save them all as one combined scan. Returns what happened."""
        import combine                                 # it needs open3d, which takes a moment to load
        self.step_done("Fitting the scan onto the scans before", -1)
        depth = cv2.imread(os.path.join(result.folder, "depth.tiff"), cv2.IMREAD_UNCHANGED)
        try:
            piece = combine.piece(short_name(result.folder), result.corners, result.shade, result.faces, result.table,
                                  depth=depth)
        except SystemExit as problem:
            return SimpleNamespace(piece=None, problem=str(problem), combined=None)
        kind, degrees, _ = guide.steps[guide.at]
        piece.plan = combine.plan(kind, degrees, guide.base)
        old = guide.done[guide.at].piece if retaking(guide) else None   # a step taken again: not its scan before
        pieces = [p for p in guide.pieces if p is not old] + [piece]
        if len(pieces) == 1:
            piece.pose, piece.new, piece.overlap = np.eye(4), 1.0, 1.0
            return SimpleNamespace(piece=piece, problem="", combined=None, motion=(0.0, 0.0))
        try:
            size = combine.fit(pieces, self.step_done)
        except SystemExit:                             # it did not fit onto the only scan before
            size = None
        if piece.pose is None:
            return SimpleNamespace(piece=piece, problem="", combined=None, why=combine.why_not(piece))
        self.step_done("Building one surface from all scans", 0.8)
        fitted = [p for p in pieces if p.pose is not None]
        corners, shade, faces, points, grey = combine.surface(fitted, combine.spacing(size))
        folder = guide.combined
        if not folder or not os.path.isdir(folder):
            folder = os.path.join(self.folder, "scans", f"{datetime.datetime.now():%Y-%m-%d %H-%M-%S} guided combined")
        self.step_done("Saving the combined scan", 0.95)
        combined = self.save_combined(folder, pieces, corners, shade, faces, points, grey, guide.standing)
        return SimpleNamespace(piece=piece, problem="", combined=combined, motion=combine.motion(piece.pose))

    def take_step(self, guide, result, step):
        """In the thread of the window: take the step as done if its scan fitted. Returns the message and the scan to
        show."""
        number, total = guide.at + 1, len(guide.steps)
        again = retaking(guide)
        old = guide.done[guide.at].piece if again else None
        if step.piece is None or step.piece.pose is None:
            why = step.problem if step.piece is None else f"it does not fit onto the scans before: {step.why}"
            keep = (" The scan of this step from before is still used: press Keep the scan before to go on with it."
                    if again else "")
            return ("warning", f"Step {number}: {why}. Place the part again, nearer to the position before, and press "
                               f"Scan again for this step. This scan is kept in Earlier scans.{keep}"), result
        others = [p for p in guide.pieces if p is not old]
        first = not others                             # usually step 1, but that may have been skipped
        if first:
            kind, degrees, _ = guide.steps[guide.at]
            guide.standing, guide.base = bool(result.table), float(degrees) if kind == "flat" else 0.0
        guide.pieces = others + [step.piece]           # the other scans keep their places, also if step 1 was retaken
        turn, tilt = step.motion
        guide.done[guide.at] = SimpleNamespace(folder=result.folder, new=step.piece.new, turn=turn, tilt=tilt,
                                               gap=step.piece.gap, first=first, piece=step.piece)
        guide.combined = step.combined.folder if step.combined else guide.combined
        guide.at = next_step(guide)
        self.place_demo_part()
        kind, degrees, _ = guide.steps[number - 1]
        planned = (degrees - guide.base + 180) % 360 - 180
        hint = (" It was hardly turned: turn it about a quarter turn each time." if kind == "flat" and abs(planned) > 45
                and abs((turn + 180) % 360 - 180) < 20 else
                " It was hardly raised: put something higher under the side, for about 30°." if kind == "tilt"
                and tilt < 20 else "")
        text = (f"Step {number} done." if first else
                f"Step {number}{' (taken again)' if again else ''} fits: {step.piece.new:.0%} of it is new surface.{hint}")
        if guide.at < total:
            text += f" Next, step {guide.at + 1}: {guide.steps[guide.at][2]}"
        else:
            text += f" All steps are done. The combined scan is {short_name(guide.combined)}." if guide.combined else ""
        return ("good", text), step.combined or result

    def one_scan(self, folder, fast):
        cal = self.calibration
        if scan3d.with_lights(cal):                    # each light with the stripes that suit it, in folder/light1 ...
            shots = self.photograph_each(["scan" if scan3d.stripes_for(cal, k) == "columns" else "scan-rows"
                                          for k in range(self.setup.lights)], fast)
            for k, images in enumerate(shots):
                capture.save(os.path.join(folder, scan3d.LIGHTS[k]), images)
        else:
            shots = [self.photograph("scan", fast)]
            capture.save(folder, shots[0])
        self.step_done("Calculating the 3D points. This takes about 10 seconds", -1)
        points, grey, facts = scan3d.scan(folder, cal)
        self.step_done("Joining the points to a surface", -1)
        scan3d.save_ply(os.path.join(folder, "points.ply"), points, grey)
        cv2.imwrite(os.path.join(folder, "depth.tiff"), scan3d.depth_image(points, self.calibration))
        corners, shade, faces = scan3d.surface(points, grey, self.calibration)
        table = scan3d.find_table(corners)
        corners = scan3d.upright(corners, table or (np.array([0.0, 0.0, -1.0]), float(corners[:, 2].max())))
        np.savez(os.path.join(folder, "surface.npz"), corners=corners, shade=shade, faces=faces, table=bool(table),
                 count=len(points), check=facts.get("check", np.nan))
        advice = "good", "Scan finished."
        bright = max(100 * float(np.mean(pictures[0] >= 250)) for images in shots for pictures in images)
        if bright > 3:
            advice = "warning", (f"Scan finished, but {bright:.0f}% of the picture is too bright, so parts may be "
                                 "missing. Use a shorter exposure.")
        return describe_scan(folder, corners, shade, faces, bool(table), len(points), facts, advice)

    def rename(self, folder, name):
        """Give a scan a name. It stands after the date in the name of its folder. Returns the new folder."""
        stamp, name = os.path.basename(folder)[:19], re.sub(r'[\\/:*?"<>|.]+', " ", name).strip()[:60]
        new = os.path.join(os.path.dirname(folder), f"{stamp} {name}".strip())
        try:
            os.rename(folder, new)
            if self.guide and self.guide.combined == folder:
                self.guide.combined = new
            return new
        except OSError as error:
            self.report(error)
            return folder

    def scans(self):
        files = glob.glob(os.path.join(glob.escape(self.folder), "scans", "*", "surface.npz"))
        return sorted((os.path.dirname(f) for f in files), reverse=True)

    def open_scan(self, folder, done):
        self.begin("Opening the scan")

        def job():
            s = np.load(os.path.join(folder, "surface.npz"))
            check, combined = float(s["check"]), int(s["combined"]) if "combined" in s.files else 0
            facts = {} if np.isnan(check) else {"fit" if combined else "check": check}
            return describe_scan(folder, s["corners"], s["shade"], s["faces"], bool(s["table"]), int(s["count"]), facts,
                                 combined=combined)

        def arrived(result):
            self.finish()
            done(result)
        self.camera_lane.run(job, arrived, self.failed)

    def save_as(self, result, path, with_table):
        """Save a scan as .stl (surface) or .ply (points)."""
        self.begin("Saving")

        def job():
            if path.lower().endswith(".stl"):
                faces = result.faces
                if not with_table:
                    faces = faces[(result.corners[:, 2][faces] >= 0.7).any(1)]
                scan3d.save_stl(path, result.corners, faces)
            else:
                with open(os.path.join(result.folder, "points.ply"), "rb") as source:
                    data = source.read()               # first all of it, because it can be the same file
                with open(path, "wb") as target:
                    target.write(data)
        self.camera_lane.run(job, lambda _: self.finish("good", f"Saved {path}"), self.failed)


    def combine(self, folders, done):
        """Join scans of one object, taken in different positions, into one new scan. The oldest of them stays where
        it is; the others are fitted onto it. done(result)"""
        folders = sorted(folders)                      # their names start with the time
        name = os.path.basename(folders[0])[20:]
        name = name if name.endswith("combined") else f"{name} combined".strip()
        folder = os.path.join(self.folder, "scans", f"{datetime.datetime.now():%Y-%m-%d %H-%M-%S} {name}")
        self.begin(f"Combining {len(folders)} scans")

        def job():
            import combine                             # it needs open3d, which takes a moment to load
            pieces, standing = [], True
            for k, path in enumerate(folders):
                self.step_done(f"Reading scan {k + 1} of {len(folders)}", 0.05 * k / len(folders))
                s = np.load(os.path.join(path, "surface.npz"))
                joined = int(s["combined"]) if "combined" in s.files else 0
                depth = os.path.join(path, "depth.tiff")       # to know which space the scan saw empty
                depth = cv2.imread(depth, cv2.IMREAD_UNCHANGED) if not joined and os.path.exists(depth) else None
                pieces.append(combine.piece(short_name(path), s["corners"], s["shade"], s["faces"], bool(s["table"]),
                                            joined, depth=depth))
                if k == 0:
                    standing = bool(s["table"]) or joined > 0
            corners, shade, faces, points, grey = combine.combine(pieces, self.step_done)
            self.step_done("Saving the combined scan", 0.95)
            result = self.save_combined(folder, pieces, corners, shade, faces, points, grey, standing)
            fitted, left = result.combined, [p.name for p in pieces if p.pose is None]
            if left:
                result.advice = ("warning", f"Combined {fitted} of {len(pieces)} scans. "
                                 + ("This scan did not fit and was left out: " if len(left) == 1 else
                                    "These scans did not fit and were left out: ")
                                 + f"{', '.join(left)}. Each scan must show a good part of what another one shows: "
                                 "turn or tilt the object less between two scans.")
            return result

        def arrived(result):
            self.finish(*result.advice)
            done(result)
        self.camera_lane.run(job, arrived, self.failed)

    def save_combined(self, folder, pieces, corners, shade, faces, points, grey, standing):
        """Save a combined scan in this folder (made if needed, the files replaced if it is there) and return it.
        standing: the first scan stood on the table; else the lowest point is put at height 0."""
        if not standing:
            low = np.float32(np.percentile(corners[:, 2], 0.1))
            corners[:, 2] -= low
            points[:, 2] -= low
        fitted = [p for p in pieces if p.pose is not None]
        still = lambda p: p is pieces[0] and np.array_equal(p.pose, np.eye(4))   # not so after step 1 was retaken
        fit = max(p.gap for p in fitted if not still(p))
        os.makedirs(folder, exist_ok=True)
        np.savez(os.path.join(folder, "surface.npz"), corners=corners, shade=shade, faces=faces, table=False,
                 count=len(points), check=fit, combined=len(fitted))
        scan3d.save_ply(os.path.join(folder, "points.ply"), points, grey)
        with open(os.path.join(folder, "combined.txt"), "w") as f:
            print("Combined from these scans. The first stays where it is; overlap is the share of a scan that\n"
                  "lies on the others, gap how far it is from them (mm, root mean square), and empty space the\n"
                  "share that lies where another scan saw nothing. Near 0 is right; above 20% the fit is wrong.",
                  file=f)
            for p in pieces:
                numbers = f"overlap {p.overlap:.0%}, gap {p.gap:.3f} mm, in empty space {p.empty:.0%}"
                state = ("the first" if still(p) else f"did not fit, left out (best try: {numbers})"
                         if p.pose is None else numbers)
                print(f"  {p.name}: {state}", file=f)
        advice = "good", f"Combined {len(fitted)} scans into one surface. They fit each other within {fit:.3f} mm."
        return describe_scan(folder, corners, shade, faces, False, len(points), {"fit": fit}, advice, len(fitted))

    def turn_demo_part(self, degrees=45):
        """In the demo: turn the test part on the table, to try combining scans."""
        if self.room:
            self.room.turn_part(degrees)
            self.message.emit("info", f"The demo part is turned by {degrees}° on the table. Scan it again; then choose "
                                      "the scans with Ctrl and press Combine.")


def short_name(folder):
    """A scan as people see it: its time and its name."""
    stamp = os.path.basename(folder)
    return f"{stamp[11:19].replace('-', ':')} {stamp[20:]}".strip()


def starts_white(pictures):
    """Every set begins with a white picture, so none of the others can be brighter."""
    small = [p[::4, ::4] for p in pictures]
    return small[0].mean() >= 0.8 * np.max(small, axis=0).mean()


def whole_frames(exposure_us):
    """The number of whole frames of the light in this exposure, or 0 if it is not a whole number."""
    frames = round(exposure_us / FRAME_US)
    return frames if frames >= 1 and abs(exposure_us - frames * FRAME_US) < 0.01 * FRAME_US else 0


def exposure_text(exposure_us):
    """An exposure in words: 8.33 ms, 25 ms, 1.5 s, 50 µs."""
    if exposure_us >= 1e6:
        return f"{exposure_us / 1e6:.3g} s"
    return f"{exposure_us / 1000:.3g} ms" if exposure_us >= 1000 else f"{exposure_us:.0f} µs"


def describe_scan(folder, corners, shade, faces, table, count, facts, advice=("", ""), combined=0):
    """combined: the number of scans that were combined into this one, or 0."""
    normals = scan3d.corner_normals(corners, faces)
    if combined:                                       # all of it is the object, with surfaces on top and below
        up = corners[normals[:, 2] > 0.3]
        size = scan3d.object_size(corners, top=up if len(up) >= 3 else None) if len(corners) >= 3 else None
    else:
        part = scan3d.largest_object(corners) if table else None
        size = scan3d.object_size(part) if part is not None and len(part) >= 3 else None
    box = scan3d.scan_box(corners, faces, table or combined > 0, size[2] if size else None)
    return SimpleNamespace(folder=folder, corners=corners, shade=shade, faces=faces, table=table, count=count,
                           facts=facts, size=size, box=box, advice=advice, normals=normals, combined=combined)


def look(picture, board, mark_bright):
    """A live picture made ready for the window: smaller, with too bright pixels in red, and some numbers."""
    if picture is None:
        return None
    h, w = picture.shape
    scale = min(1.0, 900 / w)
    size = round(w * scale), round(h * scale)
    small = cv2.resize(picture, size, interpolation=cv2.INTER_AREA)
    rgb = cv2.cvtColor(small, cv2.COLOR_GRAY2RGB)
    too_bright = picture >= 250
    if mark_bright:
        rgb[cv2.resize(too_bright.astype(np.uint8) * 255, size, interpolation=cv2.INTER_AREA) > 60] = (255, 60, 50)
    middle = picture[h // 4:3 * h // 4, w // 4:3 * w // 4]
    corners = None
    if board:
        ok, corners = cv2.findChessboardCorners(
            small, board, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
        corners = corners.reshape(-1, 2) / size if ok else None
    return SimpleNamespace(image=rgb, too_bright=100 * float(too_bright.mean()), level=float(np.percentile(middle, 99)),
                           sharp=float(cv2.Laplacian(middle, cv2.CV_32F).std() / (middle.mean() + 4)), corners=corners)
