#!/usr/bin/env python3
"""Control the XX3D-013 projector over its serial port (115200 baud, 8N1).

    python projector.py PORT on                   stay on, LED on
    python projector.py PORT off                  LED off
    python projector.py PORT show 0x1C            show one card (0x1C is a checkerboard)
    python projector.py PORT brightness 150       0 to 249
    python projector.py PORT colour red           white, red, green or blue (colour models only)
    python projector.py PORT focus 5              turn the focus motor 5 small steps (focus -5 turns it back)
    python projector.py PORT mode normal          normal, normal-auto-off, test or test-auto-off
    python projector.py PORT store scan           write a pattern set into the projector
    python projector.py PORT play 18 --frames 4   play cards 0 to 17 once
    python projector.py PORT startup 0x16         everything needed after power-on, then show slot 0x16

PORT is for example /dev/ttyUSB0 or COM6. Pattern sets: scan, calibration, lines, ramp, factory.
Storing a set replaces the patterns in slots 0x00 and up.
"""
import argparse
import time

import serial

from patterns import HEIGHT, SETS, WIDTH

LAST_WRITABLE_SLOT = 0x16
FIXED_CARDS = {0x30: "White", 0x1B: "Black", 0x1C: "Checkerboard", 0x18: "Cross", 0x17: "Small cross",
               0x1A: "3-line cross", 0x19: "Dots"}                       # built in, cannot be rewritten. One light
# showed stripes as number 0x30 and not white. A white card of your own, as in slot 0 of the scan set, is always white.
COLOURS = {"white": 0, "red": 1, "green": 2, "blue": 3}
MODES = {"normal": 0x0F, "normal-auto-off": 0x00, "test": 0xFF, "test-auto-off": 0xF0}
MAX_PLAY = 0x15                          # most cards one play command accepts
FRAMES = [n for n in range(1, 31) if 120 % n == 0]                       # allowed times per card, in 1/120 s


class LightLost(Exception):
    """The serial port stopped working, for example because the cable was pulled out. light: that Projector."""

    def __init__(self, text, light=None):
        super().__init__(text)
        self.light = light


def command(cmd, a=0, b=0, c=0):
    packet = bytes([0x54, 0x80, cmd, a, b, c, 0, 0, 0])
    checksum = 0
    for value in packet:
        checksum ^= value
    return packet + bytes([checksum])


def eleven(packet):
    """The 11-byte form of a command: one more zero before the checksum, which stays the same."""
    return packet[:9] + b"\0" + packet[9:] if len(packet) == 10 else packet


def card(slot, axis, values):
    """1287-byte packet that stores one stripe pattern."""
    if not 0 <= slot <= LAST_WRITABLE_SLOT:
        raise ValueError(f"slot 0x{slot:02X} cannot be rewritten")
    head = bytes([0x54, 0x80, 0x09, slot, 0xFF, 0xFF, 0xFF])
    if axis == "vertical" and len(values) == WIDTH:
        return head + bytes(values)
    if axis == "horizontal" and len(values) == HEIGHT:
        return head + b"\x00\x01\x02" + bytes(values) + b"\xFF" * 557
    raise ValueError(f"{axis} card with {len(values)} values")


class Projector:
    def __init__(self, port):
        """port: a name such as /dev/ttyUSB0, or an open serial port."""
        self.serial = port
        if isinstance(port, str):
            self.serial = serial.Serial(port, 115200, timeout=0.2, write_timeout=2, exclusive=True)
        self.watch = None                          # if set: called with every packet and its answer
        self.long = False                          # True: send commands in their 11-byte form

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.serial.close()

    def send(self, packet, wait=0.3):
        """Send one packet in small chunks and return whatever the projector answers."""
        if self.long:
            packet = eleven(packet)
        try:
            self.serial.reset_input_buffer()
            for i in range(0, len(packet), 64):
                self.serial.write(packet[i:i + 64])
                self.serial.flush()
                time.sleep(0.005)
            time.sleep(wait)
            reply = self.serial.read(self.serial.in_waiting)
        except Exception as error:                 # a lost port shows up as several kinds of errors
            raise LightLost(f"the serial port of the projector stopped working: {error}", self) from error
        if self.watch:
            self.watch(packet, reply)
        return reply

    def show(self, number):
        return self.send(command(0x01, number))

    def brightness(self, value):
        if not 0 <= value <= 249:
            raise ValueError("brightness is 0 to 249")
        return self.send(command(0x02, value))

    def focus(self, steps):
        """Turn the focus motor. Positive is clockwise, negative is back."""
        for _ in range(abs(steps)):
            self.send(command(0x03, 1 if steps > 0 else 2))

    def mode(self, value):
        """One of MODES: normal or test mode, with or without automatic power-off."""
        return self.send(command(0x04, value))

    def stay_on(self):
        return self.mode(MODES["normal"])

    def led(self, on):
        return self.send(command(0x08, int(on)))

    def colour(self, number):
        return self.send(command(0x0A, number))

    def play(self, count, frames=4, first=0):
        """Show `count` consecutive cards once, `frames` / 120 s each, one camera trigger per card."""
        if 120 % frames or not 1 <= count <= MAX_PLAY:
            raise ValueError("frames must divide 120 and count must be 1 to 21")
        return self.send(command(0x07, first, frames, count), wait=0)

    def store(self, cards, first=0, hold=1.0):
        """Write cards to consecutive slots. Yields (slot, reply) as it goes."""
        self.show(0)
        previous = None
        for slot, (axis, values) in enumerate(cards, first):
            if axis == "horizontal" and previous != "horizontal":
                # The control panel found that the first horizontal card after vertical ones is lost,
                # so send a throw-away copy to the last slot, which is rewritten at the end.
                self.send(card(first + len(cards) - 1, axis, values), hold)
            yield slot, self.send(card(slot, axis, values), hold)
            previous = axis
        self.show(0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("action", choices=["on", "off", "show", "brightness", "colour", "focus", "mode", "store", "play",
                                       "startup"])
    ap.add_argument("value", nargs="?", default="0")
    ap.add_argument("--frames", type=int, default=4, help="frames per card when playing (120 per second)")
    ap.add_argument("--brightness", type=int, default=150, help="brightness used by startup")
    a = ap.parse_args()
    for action, names in (("colour", COLOURS), ("mode", MODES), ("store", SETS)):
        if a.action == action and a.value not in names:
            ap.error(f"{action} must be one of: {', '.join(names)}")
    with Projector(a.port) as p:
        if a.action == "on":
            p.stay_on()
            p.led(True)
        elif a.action == "off":
            p.led(False)
        elif a.action == "show":
            p.show(int(a.value, 0))
        elif a.action == "brightness":
            p.brightness(int(a.value, 0))
        elif a.action == "colour":
            p.colour(COLOURS[a.value])
        elif a.action == "focus":
            p.focus(int(a.value, 0))
        elif a.action == "mode":
            p.mode(MODES[a.value])
        elif a.action == "play":
            p.play(int(a.value, 0), a.frames)
        elif a.action == "startup":
            for _ in range(10):          # repeat until it answers, in case it is still starting
                p.stay_on()
                p.led(True)
                p.brightness(a.brightness)
                if p.show(int(a.value, 0)):
                    return
                time.sleep(2)
            raise SystemExit("commands sent, but the projector never answered")
        elif a.action == "store":
            cards = SETS[a.value]()
            for slot, reply in p.store(cards):
                print(f"slot 0x{slot:02X}  {slot + 1}/{len(cards)}  " + ("ok" if reply else "no reply"))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, LightLost) as problem:              # OSError: the port cannot be opened
        raise SystemExit(str(problem))
