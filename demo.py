"""A projector and two cameras that exist only in the computer, to try app.py without hardware."""
from threading import Lock, Thread

import numpy as np

import simulate as sim
from patterns import HEIGHT, WIDTH, factory_cards, fixed_picture, flat, stripes
from rig import BOARD_POSITIONS, board_turn

FRAME_US = 1e6 / 120
BOARD = dict(cols=11, rows=8, square=12.0)
CAMERA_NAMES = ["Demo camera A", "Demo camera B"]


class VirtualLight:
    """Takes the place of the serial port. It understands the projector's packets and answers like an echo."""

    def __init__(self):
        self.slots = dict(enumerate(factory_cards()))
        self.led, self.brightness, self.shown, self.cameras = 1, 150, 0x30, []
        self.received, self.answer = b"", b""

    def write(self, data):
        self.received += data

    def flush(self):
        pass

    def close(self):
        pass

    def reset_input_buffer(self):
        self.answer = b""

    @property
    def in_waiting(self):
        packet, self.received = self.received, b""
        if packet:
            self.obey(packet)
        return len(self.answer)

    def read(self, size):
        out, self.answer = self.answer[:size], self.answer[size:]
        return out

    def obey(self, packet):
        what, a, b, c = packet[2:6]
        if what == 0x09:
            values = packet[7:]
            horizontal = values[:3] == b"\x00\x01\x02" and values[-557:] == b"\xFF" * 557
            self.slots[a] = ("horizontal", values[3:3 + HEIGHT]) if horizontal else ("vertical", values)
        elif what == 0x01:
            self.shown = a
        elif what == 0x02:
            self.brightness = a
        elif what == 0x08:
            self.led = a
        elif what == 0x07:                           # play: every card triggers the cameras
            for self.shown in range(a, a + c):
                for camera in self.cameras:
                    camera.pulse()
        self.answer = packet[:10]

    def wall(self):
        if self.shown == 0x30:                       # white in the list of the vendor, but a real light showed this
            return stripes("vertical", WIDTH / 26)
        return self.slots.get(self.shown) or ("picture", fixed_picture(self.shown))


class Room:
    """What the virtual cameras look at: a test part on a table, or the calibration board."""

    def __init__(self):
        self.light, self.position, self.traces = VirtualLight(), None, {}
        size, pixel = (1280, 800), 0.00345 * 1.5     # fewer pixels than simulate.py, so that it runs fast
        self.rigs = [sim.Rig(-160.0, lens=12.04, centre=(-4, 5), size=size, pixel=pixel),
                     sim.Rig(160.0, centre=(5, -3), size=size, pixel=pixel)]
        self.part, self.turn, self.rng, self.lock = sim.test_part(), 0.0, np.random.default_rng(5), Lock()
        self.boards, width = [], (BOARD["cols"] + 1) * BOARD["square"]
        for _, moved, angles in BOARD_POSITIONS:
            turn, half = board_turn(angles), np.array([BOARD["cols"] - 1, BOARD["rows"] - 1, 0]) * BOARD["square"] / 2
            self.boards.append((np.array(moved) * width + (0, 0, 450.0) - turn @ half, turn))
        Thread(target=lambda: [self.traced(side) for side in (0, 1)], daemon=True).start()    # takes a few seconds

    def true_calibration(self):
        """The exact calibration of this room, so that the demo can scan at once."""
        a, b = self.rigs
        cal = dict(Kp=a.Kp, dp=a.dp, size=np.array(a.size), mirrored=False, error=0.0, names=np.array(CAMERA_NAMES),
                   R01=b.R.T @ a.R, T01=b.R.T @ (a.T - b.T)[:, None])
        for k, rig in enumerate(self.rigs):
            cal.update({f"K{k}": rig.Kc, f"d{k}": rig.dc, f"R{k}": rig.R, f"T{k}": rig.T[:, None], f"error{k}": 0.0,
                        f"positions{k}": 0})
        return cal

    def turn_part(self, degrees):
        """Turn the test part on the table, as one does between two scans that are to be combined."""
        with self.lock:
            self.turn = (self.turn + degrees) % 360
            self.traces = {key: trace for key, trace in self.traces.items() if key[1] is not None}
        Thread(target=lambda: [self.traced(side) for side in (0, 1)], daemon=True).start()    # takes a few seconds

    def place(self, number=None):
        """Put the board there, in one of its positions, or the test part if there is no number."""
        self.position = None if number is None else number % len(self.boards)

    def traced(self, side):
        """What each pixel of a camera sees. This is worked out once for every position of the board."""
        with self.lock:
            place, rig = self.position, self.rigs[side]
            if (side, place) not in self.traces:
                self.traces = {k: v for k, v in self.traces.items() if k[1] in (None, place)}
                if place is None:
                    hit = sim.part_hits(rig, sim.part_scene(rig, self.part, turn=self.turn), self.part)
                else:
                    origin, rot = self.boards[place]
                    hit = sim.board_hits(rig.to_camera(origin[None])[0], rig.R.T @ rot, **BOARD)
                self.traces[side, place] = sim.trace(rig, hit, 2)
            return self.traces[side, place]

    def photo(self, side, exposure_us):
        traced = self.traced(side)
        level = 0.95 * exposure_us / (3 * FRAME_US) * self.light.brightness / 150
        card = self.light.wall() if self.light.led else flat(0)
        return sim.photograph(traced, [card], self.rng, exposure=level)[0]


class VirtualCamera:
    """Does what capture.Camera does."""

    def __init__(self, room, side):
        self.name, self.room, self.side = CAMERA_NAMES[side], room, side
        self.trigger, self.exposure_us, self.waiting, self.running = "Software", 25000, [], False

    def start(self, trigger, exposure_us):
        self.trigger, self.exposure_us, self.waiting, self.running = trigger, exposure_us, [], True

    def stop(self):
        self.waiting, self.running = [], False

    def fire(self):
        self.waiting = [self.room.photo(self.side, self.exposure_us)]

    def pulse(self):
        if self.running and self.trigger != "Software":
            self.waiting.append(self.room.photo(self.side, self.exposure_us))

    def grab(self, timeout=2.0):
        return self.waiting.pop(0) if self.waiting else None

    def close(self):
        self.stop()
