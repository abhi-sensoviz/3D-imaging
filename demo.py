"""A projector and two cameras that exist only in the computer, to try app.py without hardware. Or one camera with two
or four lights (LightsRoom)."""
from threading import Lock, Thread

import numpy as np

import scan3d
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
    camera_names = CAMERA_NAMES
    sides = (0, 1)                                     # the cameras
    left = -1        # a turn to the left, seen from above, in degrees of set_part: the part is drawn like a picture

    def __init__(self):
        self.light, self.position, self.traces = VirtualLight(), None, {}
        self.lights = [self.light]
        size, pixel = (1280, 800), 0.00345 * 1.5     # fewer pixels than simulate.py, so that it runs fast
        self.rigs = [sim.Rig(-160.0, lens=12.04, centre=(-4, 5), size=size, pixel=pixel),
                     sim.Rig(160.0, centre=(5, -3), size=size, pixel=pixel)]
        self.part, self.turn, self.rng, self.lock = sim.test_part(), 0.0, np.random.default_rng(5), Lock()
        self.lift, self.toward = 0.0, 0.0              # one side of the part raised, as on a wedge: see set_part
        self.boards, width = [], (BOARD["cols"] + 1) * BOARD["square"]
        for _, moved, angles in BOARD_POSITIONS:
            turn, half = board_turn(angles), np.array([BOARD["cols"] - 1, BOARD["rows"] - 1, 0]) * BOARD["square"] / 2
            self.boards.append((np.array(moved) * width + (0, 0, 450.0) - turn @ half, turn))
        Thread(target=lambda: [self.traced(side) for side in self.sides], daemon=True).start()    # takes a few seconds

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
        self.set_part((self.turn + degrees) % 360, self.lift, self.toward)

    def set_part(self, turn, lift=0.0, toward=0.0):
        """Place the test part: turned by turn degrees on the table, and raised by lift degrees on the side that faces
        toward (degrees: 0 is the +x side of the part's table, 90 the +y side)."""
        with self.lock:
            if (turn % 360, lift, toward) == (self.turn, self.lift, self.toward):
                return
            self.turn, self.lift, self.toward = turn % 360, lift, toward
            self.traces = {key: trace for key, trace in self.traces.items() if key[1] is not None}
        Thread(target=lambda: [self.traced(side) for side in self.sides], daemon=True).start()    # takes a few seconds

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
                    if self.lift:
                        part = sim.raised_part(self.part, self.turn, self.lift, self.toward)
                        hit = sim.part_hits(rig, sim.part_scene(rig, part, table=True), part)
                    else:
                        hit = sim.part_hits(rig, sim.part_scene(rig, self.part, turn=self.turn), self.part)
                else:
                    origin, rot = self.boards[place]
                    hit = sim.board_hits(rig.to_camera(origin[None])[0], rig.R.T @ rot, **BOARD)
                self.traces[side, place] = sim.trace(rig, hit, 2)
            return self.traces[side, place]

    def photo(self, side, exposure_us, start=None):
        """start: where in the light's frame the exposure begins (0 to 1), None for anywhere."""
        traced = self.traced(side)
        level = 0.95 * exposure_us / (3 * FRAME_US) * self.light.brightness / 150
        card = self.light.wall() if self.light.led else flat(0)
        frames = exposure_us / FRAME_US
        if card[0] != "picture" and abs(frames - round(frames)) > 0.005:
            start = self.rng.uniform() if start is None else start
            card = card[0], bytes(seen_grey(frames, start)[np.frombuffer(card[1], np.uint8)])
        return sim.photograph(traced, [card], self.rng, exposure=level)[0]


BAR = 500.0                                            # mm from the table up to the bar of LightsRoom
TILT = 21.0                                            # its lights lean this much towards the middle, degrees


class LightsRoom(Room):
    """One camera on a bar, looking straight down, with a light on each side on the same bar. With four lights, two
    bars make a cross. Each light leans TILT degrees towards the middle. Its picture lies on one side of its axis, as
    with the real light, and that side faces the middle, so all lights light the same patch under the camera.

    Table coordinates: mm, Z up, 0 under the camera. The camera's X is the table's X, its Y the table's -Y. Light 1 is
    on the +Y side (the top of the camera's picture), light 2 on the -Y side, lights 3 and 4 on the +X and -X side."""
    camera_names = CAMERA_NAMES[:1]
    sides = (0,)
    left = 1                                           # here the part stands on a table with z up

    def __init__(self, count=2):
        self.lights = [VirtualLight() for _ in range(count)]
        self.light, self.position, self.traces = self.lights[0], None, {}
        size, pixel, lens = (1280, 960), 0.00345 * 1.5, 10.0
        f = lens / pixel
        Kc = np.array([[f, 0, size[0] / 2 + 3], [0, f, size[1] / 2 - 4], [0, 0, 1]])
        dc = np.array([-0.08, 0.10, 0.0003, -0.0002, 0])
        Kp = np.array([[2224.0, 0, 622], [0, 2224, 724], [0, 0, 1]])      # like the real light
        dp = np.array([-0.08, 0.26, 0, 0, 0])
        self.camera_at, self.turned = np.array([0.0, 0.0, BAR]), np.diag([1.0, -1.0, -1.0])   # camera to table
        reach = np.degrees(np.arctan(Kp[1, 2] / Kp[1, 1]))        # the picture reaches this far from the light's axis
        self.out = BAR * (np.tan(np.radians(TILT)) + np.tan(np.radians(TILT + reach))) / 2   # light from the camera
        rays, self.rigs, b = {}, [], np.radians(TILT)
        for k in range(count):
            a = np.radians((90, 270, 0, 180)[k])
            across = np.array([np.cos(a), np.sin(a), 0.0])        # from the camera to the light
            axis = -np.sin(b) * across + np.cos(b) * np.array([0, 0, -1.0])
            down = np.cos(b) * across + np.array([0, 0, -np.sin(b)])   # the light's Y: its picture is on the -Y side
            to_light = np.stack([np.cross(down, axis), down, axis])     # table to light coordinates
            place = self.out * across + (0, 0, BAR)
            self.rigs.append(sim.Rig.placed(Kc, dc, size, Kp, dp, to_light @ self.turned,
                                            to_light @ (self.camera_at - place), np.hypot(self.out, BAR), rays))
        self.part, self.turn, self.rng, self.lock = sim.test_part(), 0.0, np.random.default_rng(5), Lock()
        self.lift, self.toward = 0.0, 0.0
        self.boards, width = [], (BOARD["cols"] + 1) * BOARD["square"]
        for _, moved, angles in BOARD_POSITIONS:           # in camera coordinates, 20 mm above the table
            turn, half = board_turn(angles), np.array([BOARD["cols"] - 1, BOARD["rows"] - 1, 0]) * BOARD["square"] / 2
            self.boards.append((np.array(moved) * width + (0, 0, BAR - 20.0) - turn @ half, turn))
        Thread(target=lambda: self.traced(0), daemon=True).start()     # takes a few seconds

    def seen(self, points):
        """Table coordinates to camera coordinates."""
        return (points - self.camera_at) @ self.turned

    def true_calibration(self):
        cal = dict(layout="lights", lights=len(self.rigs), K0=self.rigs[0].Kc, d0=self.rigs[0].dc, error0=0.0,
                   positions0=0, size=np.array(self.rigs[0].size), mirrored=False, error=0.0, error_together=0.0,
                   names=np.array(CAMERA_NAMES[:1] + [""]))
        for k, rig in enumerate(self.rigs):
            cal.update({f"KL{k}": rig.Kp, f"dL{k}": rig.dp, f"RL{k}": rig.R, f"TL{k}": rig.T[:, None], f"errorL{k}": 0.0,
                        f"positionsL{k}": 0, f"mirroredL{k}": False, f"axisL{k}": scan3d.stripe_axis(rig.Kp, rig.T)})
        return cal

    def traced(self, side):
        """What each pixel of the camera sees, and how each light lights it: one result per light."""
        with self.lock:
            place, rigs = self.position, self.rigs
            if (side, place) not in self.traces:
                self.traces = {k: v for k, v in self.traces.items() if k[1] in (None, place)}
                if place is None:
                    if self.lift:
                        part = sim.raised_part(self.part, self.turn, self.lift, self.toward)
                        scene = sim.part_scene(None, part, table=True, place=self.seen)
                    else:
                        part, scene = self.part, sim.part_scene(None, self.part, turn=self.turn, place=self.seen)
                    hit = sim.part_hits(rigs[0], scene, part, shadows=False)
                else:
                    origin, rot = self.boards[place]
                    hit, scene = sim.board_hits(origin, rot, **BOARD), None
                self.traces[side, place] = sim.trace_lights(rigs, hit, 2, scene)
            return self.traces[side, place]

    def photo(self, side, exposure_us, start=None):
        """The picture of the camera with every light that is on. start: as for Room."""
        traced = self.traced(side)
        total, frames = sim.room_light(traced[0]), exposure_us / FRAME_US
        for light, lit in zip(self.lights, traced):
            if not light.led:
                continue
            card = light.wall()
            if card[0] != "picture" and abs(frames - round(frames)) > 0.005:
                start = self.rng.uniform() if start is None else start
                card = card[0], bytes(seen_grey(frames, start)[np.frombuffer(card[1], np.uint8)])
            total = total + sim.shine(lit, card) * light.brightness / 150
        return sim.expose(total, self.rng, 0.95 * exposure_us / (3 * FRAME_US))


def make_room(lights=1):
    """The demo room for a setup with this many lights: two cameras with one light, or one camera with more."""
    return Room() if lights == 1 else LightsRoom(lights)


def seen_grey(frames, start):
    """The grey levels a camera sees for levels 0 to 255 if it does not take whole frames of the light. The light
    makes grey by switching on and off within each frame: 8 bit planes of 1, 2, 4 ... 128 parts of the frame."""
    ends = np.cumsum(2 ** np.arange(8)) / 255.0
    planes = np.stack([ends - 2 ** np.arange(8) / 255.0, ends], 1)
    whole, part = int(frames), frames - int(frames)
    lit = np.zeros(8)                                  # how long each bit plane is seen in the part of a frame
    for a, b in ((start, min(start + part, 1.0)), (0.0, max(start + part - 1.0, 0.0))):
        lit += np.clip(np.minimum(b, planes[:, 1]) - np.maximum(a, planes[:, 0]), 0, None)
    bits = (np.arange(256)[:, None] >> np.arange(8)) & 1
    seen = whole * np.arange(256) / 255.0 + bits @ lit
    return np.clip(np.round(255 * seen / frames), 0, 255).astype(np.uint8)


class VirtualCamera:
    """Does what capture.Camera does."""

    def __init__(self, room, side):
        self.name, self.room, self.side = CAMERA_NAMES[side], room, side
        self.trigger, self.exposure_us, self.waiting, self.running = "Software", 25000, [], False

    def exposure_range(self):
        return 20.0, 10e6

    def start(self, trigger, exposure_us):
        self.trigger, self.exposure_us, self.waiting, self.running = trigger, exposure_us, [], True

    def stop(self):
        self.waiting, self.running = [], False

    def fire(self):
        self.waiting = [self.room.photo(self.side, self.exposure_us)]

    def pulse(self):
        if self.running and self.trigger != "Software":           # the light's pulse starts a frame
            self.waiting.append(self.room.photo(self.side, self.exposure_us, start=0.0))

    def grab(self, timeout=2.0):
        return self.waiting.pop(0) if self.waiting else None

    def close(self):
        self.stop()
