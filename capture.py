#!/usr/bin/env python3
"""Show the projector's stored cards and photograph each one, with one or two cameras.

    python capture.py list                                       show the connected cameras
    python capture.py step /dev/ttyUSB0 scan part01              one card, one picture, next card
    python capture.py play /dev/ttyUSB0 scan part01 --frames 4   projector runs the set by itself

step  needs no trigger wire and works with any exposure, but takes about 7 seconds. Start with it.
play  needs a trigger output of the projector wired to the trigger input of each camera.

Store the set first: python projector.py /dev/ttyUSB0 store scan
One camera saves part01/00.png, 01.png, ... Two cameras save into part01/left and part01/right, ready
for scan3d.py. Which camera is called left does not matter, if it is the same for calibration and scan.
Cameras: any USB3 Vision or GigE Vision camera (Hikrobot, Basler, ...) through the Aravis 0.8 library.
"""
import argparse
import ctypes
import ctypes.util
import os
import time

import cv2
import numpy as np

from patterns import SETS
from projector import LightLost, Projector
from scan3d import CAMERAS

FRAME_US = 1e6 / 120                     # one projector frame in microseconds
MONO8 = 0x01080001
ARAVIS = None                            # the camera library, loaded when it is first needed


class GError(ctypes.Structure):
    _fields_ = [("domain", ctypes.c_uint32), ("code", ctypes.c_int), ("message", ctypes.c_char_p)]


class MissedPulses(RuntimeError):
    """Fewer pictures than cards arrived. `none` is True if there were no pictures at all."""

    def __init__(self, text, none):
        super().__init__(text)
        self.none = none


def arv(name, *args, result=None, checked=True):
    """Call an Aravis function. A checked function takes a GError** last, and raises if it is set."""
    global ARAVIS
    if ARAVIS is None:
        try:
            ARAVIS = ctypes.CDLL(ctypes.util.find_library("aravis-0.8") or "libaravis-0.8.so.0")
        except OSError:
            raise RuntimeError("the camera library Aravis 0.8 is not installed on this computer")
    function = getattr(ARAVIS, name)
    function.restype = result
    if not checked:
        return function(*args)
    error = ctypes.POINTER(GError)()
    value = function(*args, ctypes.byref(error))
    if error:
        raise RuntimeError(f"{name}: {error.contents.message.decode()}")
    return value


def camera_names():
    """Connected cameras in name order, so that left and right do not change places."""
    arv("arv_update_device_list", checked=False)
    count = arv("arv_get_n_devices", result=ctypes.c_uint, checked=False)
    return sorted(arv("arv_get_device_id", i, result=ctypes.c_char_p, checked=False).decode() for i in range(count))


class Camera:
    """One mono camera with fixed exposure and gain. It takes one picture per trigger."""

    def __init__(self, name, buffers=25, size=None):
        """size: (width, height) of the pictures, in the middle of the sensor. None keeps what the camera has."""
        pointer = arv("arv_camera_new", name.encode(), result=ctypes.c_void_p)
        self.name, self.camera, self.stream, self.running = name, ctypes.c_void_p(pointer), None, False
        self.exposure_us = 0.0
        try:
            self.prepare(buffers, size)
        except RuntimeError:
            self.release()
            raise

    def window(self, width, height):
        """Pictures of width x height pixels from the middle of the sensor. Another program can change the picture
        size of a camera, and the calibration only fits pictures of the size it was made with."""
        x, y, w, h = (ctypes.c_int() for _ in range(4))
        arv("arv_camera_get_region", self.camera, *(ctypes.byref(v) for v in (x, y, w, h)))
        if (w.value, h.value) == (width, height):
            return
        offsets = arv("arv_camera_is_region_offset_available", self.camera, result=ctypes.c_int)
        if offsets:                                    # first to 0, so that every width is allowed
            arv("arv_camera_set_integer", self.camera, b"OffsetX", ctypes.c_int64(0))
            arv("arv_camera_set_integer", self.camera, b"OffsetY", ctypes.c_int64(0))
        low, most = ctypes.c_int(), ctypes.c_int()
        arv("arv_camera_get_width_bounds", self.camera, ctypes.byref(low), ctypes.byref(most))
        widest = most.value
        arv("arv_camera_get_height_bounds", self.camera, ctypes.byref(low), ctypes.byref(most))
        highest = most.value
        if width > widest or height > highest:
            raise RuntimeError(f"the camera makes pictures of at most {widest} x {highest} pixels, but the calibration "
                               f"was made with {width} x {height}. Calibrate again")
        arv("arv_camera_set_integer", self.camera, b"Width", ctypes.c_int64(width))
        arv("arv_camera_set_integer", self.camera, b"Height", ctypes.c_int64(height))
        if offsets:
            step_x = max(1, arv("arv_camera_get_x_offset_increment", self.camera, result=ctypes.c_int))
            step_y = max(1, arv("arv_camera_get_y_offset_increment", self.camera, result=ctypes.c_int))
            arv("arv_camera_set_integer", self.camera, b"OffsetX", ctypes.c_int64((widest - width) // 2 // step_x * step_x))
            arv("arv_camera_set_integer", self.camera, b"OffsetY", ctypes.c_int64((highest - height) // 2 // step_y * step_y))
        arv("arv_camera_get_region", self.camera, *(ctypes.byref(v) for v in (x, y, w, h)))
        print(f"camera {self.name}: pictures set to {w.value} x {h.value} pixels at {x.value}, {y.value}")

    def prepare(self, buffers, size=None):
        vendor = arv("arv_camera_get_vendor_name", self.camera, result=ctypes.c_char_p).decode().lower()
        # the trigger input that works with 5 V
        self.input = "Line1" if "basler" in vendor else "Line2" if "daheng" in vendor else "Line0"
        self.prefer("string", "ExposureMode", b"Timed")
        self.prefer("string", "ExposureAuto", b"Off")
        self.prefer("string", "GainAuto", b"Off")
        self.prefer("boolean", "GammaEnable", 0)
        self.prefer("boolean", "AcquisitionFrameRateEnable", 0)
        self.prefer("integer", "AcquisitionBurstFrameCount", ctypes.c_int64(1))            # pictures per trigger
        # cameras that can say whether they are ready for the next picture, such as Basler
        self.tells_ready = self.prefer("string", "AcquisitionStatusSelector", b"FrameTriggerWait")
        arv("arv_camera_set_pixel_format", self.camera, MONO8)
        if size:
            self.window(*size)
        x, y, w, h = (ctypes.c_int() for _ in range(4))
        arv("arv_camera_get_region", self.camera, *(ctypes.byref(v) for v in (x, y, w, h)))
        self.size = (w.value, h.value)
        arv("arv_camera_set_acquisition_mode", self.camera, 0)             # 0 = continuous
        network = arv("arv_camera_is_gv_device", self.camera, result=ctypes.c_int, checked=False)
        if network:                                                        # the largest packets the network takes
            arv("arv_camera_gv_auto_packet_size", self.camera, result=ctypes.c_uint)
        self.stream = ctypes.c_void_p(arv("arv_camera_create_stream", self.camera, None, None, result=ctypes.c_void_p))
        if network:                                                        # more patience with lost packets
            arv("g_object_set", self.stream, b"socket-buffer", 1, b"packet-timeout", 40000,
                b"frame-retention", 200000, None, checked=False)
        size = arv("arv_camera_get_payload", self.camera, result=ctypes.c_uint)
        for _ in range(buffers):
            buffer = arv("arv_buffer_new_allocate", ctypes.c_size_t(size), result=ctypes.c_void_p, checked=False)
            arv("arv_stream_push_buffer", self.stream, ctypes.c_void_p(buffer), checked=False)

    def prefer(self, kind, feature, value):
        """Set a feature if the camera has it. Some cameras list a feature and then refuse it."""
        try:
            name = feature.encode()
            has = arv("arv_camera_is_feature_available", self.camera, name, result=ctypes.c_int)
            if has and kind == "string":
                has = arv("arv_camera_is_enumeration_entry_available", self.camera, name, value, result=ctypes.c_int)
            if has:
                arv(f"arv_camera_set_{kind}", self.camera, name, value)
                return True
        except RuntimeError as error:
            print(f"camera {self.name} refuses the setting {feature}: {error}")
        return False

    def exposure_range(self):
        """The shortest and the longest exposure the camera takes, in microseconds."""
        low, high = ctypes.c_double(), ctypes.c_double()
        arv("arv_camera_get_exposure_time_bounds", self.camera, ctypes.byref(low), ctypes.byref(high))
        return low.value, high.value

    def start(self, trigger, exposure_us):
        """trigger: "Software" waits for fire(), "Line0" for pulses on that input (None: the usual input)."""
        self.stop()
        arv("arv_camera_set_exposure_time", self.camera, ctypes.c_double(exposure_us))
        self.exposure_us = exposure_us
        arv("arv_camera_set_trigger", self.camera, (trigger or self.input).encode())       # rising edge
        arv("arv_camera_start_acquisition", self.camera)
        self.running = True

    def stop(self):
        if self.running:
            self.running = False
            arv("arv_camera_stop_acquisition", self.camera)
        self.forget()

    def forget(self):
        """Throw away pictures that nobody has taken."""
        while pointer := arv("arv_stream_try_pop_buffer", self.stream, result=ctypes.c_void_p, checked=False):
            arv("arv_stream_push_buffer", self.stream, ctypes.c_void_p(pointer), checked=False)

    def fire(self):
        self.forget()                                  # a picture that came too late must not be taken for the new one
        end = time.time() + 0.5                        # a camera that still sends the last picture ignores the trigger
        while self.tells_ready and not arv("arv_camera_get_boolean", self.camera, b"AcquisitionStatus",
                                           result=ctypes.c_int):
            self.tells_ready = time.time() < end       # this one never says so
            time.sleep(0.002)
        arv("arv_camera_software_trigger", self.camera)

    def grab(self, timeout=None):
        """Next picture as a 2D array, or None if none arrives in time (by default 2 s after the exposure)."""
        timeout = 2.0 + self.exposure_us / 1e6 if timeout is None else timeout
        pointer = arv("arv_stream_timeout_pop_buffer", self.stream, ctypes.c_uint64(int(timeout * 1e6)),
                      result=ctypes.c_void_p, checked=False)
        if not pointer:
            return None
        buffer = ctypes.c_void_p(pointer)
        complete = arv("arv_buffer_get_status", buffer, result=ctypes.c_int, checked=False) == 0
        if complete:
            w = arv("arv_buffer_get_image_width", buffer, result=ctypes.c_int, checked=False)
            h = arv("arv_buffer_get_image_height", buffer, result=ctypes.c_int, checked=False)
            size = ctypes.c_size_t()
            data = arv("arv_buffer_get_image_data", buffer, ctypes.byref(size), result=ctypes.c_void_p, checked=False)
            image = np.frombuffer(ctypes.string_at(data, w * h), np.uint8).reshape(h, w)
        arv("arv_stream_push_buffer", self.stream, buffer, checked=False)
        if not complete:
            raise RuntimeError(f"camera {self.name}: a picture arrived incomplete. Check the camera cable "
                               "and the network settings")
        return image

    def close(self):
        try:
            self.stop()
            arv("arv_camera_clear_triggers", self.camera)
        except RuntimeError as error:                  # a lost camera must not keep the other one open
            print(f"camera {self.name}: {error}")
        self.release()

    def release(self):
        """Let go of the camera, so that it can be opened again later."""
        for thing in (self.stream, self.camera):
            if thing:
                arv("g_object_unref", thing, checked=False)


def grab_again(camera):
    """The picture of a camera that was just fired. If it got lost on the way, the camera takes it once more."""
    try:
        image = camera.grab()
    except RuntimeError:
        image = None
    if image is None:
        camera.fire()
        image = camera.grab()
    if image is None:
        raise RuntimeError(f"camera {camera.name}: no picture arrived. Check the camera cable")
    return image


def step(projector, cameras, count, progress=lambda k: None):
    """The PC shows card after card. One list of pictures per camera."""
    pairs = []
    for slot in range(count):
        progress(slot)
        projector.show(slot)                           # waits 0.3 s, so the card is steady
        for camera in cameras:
            camera.fire()
        pairs.append([grab_again(camera) for camera in cameras])
    return list(zip(*pairs))


def play(projector, cameras, count, frames):
    """The projector runs through the cards and triggers the cameras. One list of pictures per camera."""
    time.sleep(0.5)                                    # the last camera was started only a moment ago
    projector.play(count, frames)
    end = time.time() + count * frames / 120 + 1.5
    images = [[camera.grab(max(0.05, end - time.time())) for _ in range(count)] for camera in cameras]
    for camera, pictures in zip(cameras, images):
        missing = sum(image is None for image in pictures)
        if missing:
            raise MissedPulses(f"camera {camera.name}: {missing} of {count} pictures did not arrive. Check the "
                               "trigger wire, or use a shorter exposure or more frames per card", missing == count)
    if any(camera.grab(0.2) is not None for camera in cameras):
        raise RuntimeError("more trigger pulses than cards: the pictures cannot be matched to the cards")
    return images


def same_size(images):
    """Two different cameras: the pictures of the larger one are made as small as those of the other one."""
    h, w = min((pictures[0].shape for pictures in images), key=lambda shape: shape[0] * shape[1])
    return [[picture if picture.shape == (h, w) else cv2.resize(picture, (w, h), interpolation=cv2.INTER_AREA)
             for picture in pictures] for pictures in images]


def save(folder, images):
    """Two lists of pictures go to folder/left and folder/right, a single one to the folder itself."""
    paths = [os.path.join(folder, side) for side in CAMERAS] if len(images) == 2 else [folder]
    for path, pictures in zip(paths, images):
        os.makedirs(path, exist_ok=True)
        for k, image in enumerate(pictures):
            cv2.imwrite(os.path.join(path, f"{k:02d}.png"), image)
    return paths


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["list", "step", "play"])
    ap.add_argument("port", nargs="?", help="projector serial port")
    ap.add_argument("set", nargs="?", choices=list(SETS))
    ap.add_argument("folder", nargs="?")
    ap.add_argument("--exposure", type=int, default=3, help="camera exposure in whole projector frames of 8.33 ms")
    ap.add_argument("--frames", type=int, default=4, help="play: how many frames each card is shown")
    ap.add_argument("--cameras", nargs="+", metavar="NAME",
                    help="one name, or the left and the right one, from 'list' (default: all that are connected)")
    ap.add_argument("--line", help="play: camera trigger input (default: Line1 for Basler, Line2 for Daheng, Line0 for others)")
    a = ap.parse_args()
    try:
        names = a.cameras or camera_names()
    except RuntimeError as error:
        raise SystemExit(str(error))
    if not names:
        raise SystemExit("no camera found")
    if a.mode == "list":
        sides = CAMERAS if len(names) == 2 else [""] * len(names)
        print("\n".join(f"{side:6}{name}" for side, name in zip(sides, names)))
        return
    if len(names) > 2:
        ap.error("choose one or two cameras with --cameras")
    if not (a.port and a.set and a.folder):
        ap.error("give the projector port, the pattern set and a folder")
    if a.exposure < 1 or a.mode == "play" and a.exposure >= a.frames:
        ap.error("--exposure must be at least 1, and in play mode smaller than --frames")
    if os.path.isdir(a.folder) and os.listdir(a.folder):
        raise SystemExit(f"{a.folder} is not empty, choose a new folder")

    count, cameras = len(SETS[a.set]()), []
    try:
        with Projector(a.port) as projector:
            if not projector.stay_on():
                print("warning: no answer from the projector. Is it switched on, and is this the right port?")
            projector.led(True)
            try:
                for name in names:
                    cameras.append(Camera(name))
                    cameras[-1].start("Software" if a.mode == "step" else a.line, a.exposure * FRAME_US)
                    print(f"camera {name}: exposure {a.exposure * FRAME_US / 1000:.2f} ms")
                if a.mode == "step":
                    images = step(projector, cameras, count)
                else:
                    images = play(projector, cameras, count, a.frames)
            finally:
                for camera in cameras:
                    camera.close()
    except (RuntimeError, LightLost) as error:
        raise SystemExit(str(error))
    images = same_size(images)
    for folder, pictures in zip(save(a.folder, images), images):
        print(f"saved {count} pictures in {folder}")
        if a.set != "ramp":                        # the first card of the other sets is white or bright
            print(f"first picture: brightest parts {np.percentile(pictures[0], 99):.0f} of 255, "
                  f"{100 * np.mean(pictures[0] >= 250):.1f}% of pixels too bright")


if __name__ == "__main__":
    main()
