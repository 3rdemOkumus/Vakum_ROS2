"""Read the F310 directly through Linux joydev, without ROS or SDL."""
from array import array
import fcntl
import os
from pathlib import Path
from struct import Struct, error as StructError
import time


EVENT = Struct("=IhBB")  # struct js_event from linux/joystick.h
INIT, BUTTON, AXIS = 0x80, 0x01, 0x02
ABS_X, ABS_Y = 0, 1
BTN_WEST, BTN_TL = 0x134, 0x136
DEADZONE = .12


def read_ioctl(fd, number, data):
    request = 0x80000000 | (len(memoryview(data).cast("B")) << 16) | (ord("j") << 8) | number
    fcntl.ioctl(fd, request, data, True)
    return data


def stick(value):
    value = max(-1., min(1., value / 32767.))
    if abs(value) < DEADZONE:
        return 0.
    return (value - (DEADZONE if value > 0 else -DEADZONE)) / (1. - DEADZONE)


class Gamepad:
    def __init__(self, device="auto"):
        self.device = device
        self.fd = None
        self.next_scan = 0.
        self.notice = ""
        self.reset()

    def reset(self):
        self.x = self.y = 0.
        self.lb = self.x_button = False
        self.neutral_seen = self.enabled = self.toggle_leak = False

    def message(self, message):
        if self.notice != message:
            self.notice = message
            print(f"F310 | {message}", flush=True)

    def connect(self):
        candidates = sorted(Path("/dev/input").glob("js*")) if self.device == "auto" else [Path(self.device)]
        failures = []
        for device in candidates:
            fd = None
            try:
                fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK)
                name = bytes(read_ioctl(fd, 0x13, bytearray(128))).split(b"\0", 1)[0].decode(errors="replace")
                if self.device == "auto" and "f310" not in name.lower():
                    continue
                axes = read_ioctl(fd, 0x32, bytearray(64))[:read_ioctl(fd, 0x11, bytearray(1))[0]]
                buttons = read_ioctl(fd, 0x34, array("H", [0]) * 512)[:read_ioctl(fd, 0x12, bytearray(1))[0]]
                self.horizontal = axes.index(ABS_X)
                self.vertical = axes.index(ABS_Y)
                self.enable_button = buttons.index(BTN_TL)
                self.leak_button = buttons.index(BTN_WEST)
                self.reset()
                self.fd, fd = fd, None
                self.message(f"{name} ({device}) bağlı. Sol çubuğu ortaya alıp LB'yi bırak.")
                return
            except (OSError, ValueError) as exc:
                failures.append(f"{device}: {exc}")
            finally:
                if fd is not None:
                    os.close(fd)
        detail = "; ".join(failures) if failures else "F310 için /dev/input/js* bekleniyor"
        self.message(detail)

    def poll(self):
        """Return throttle, steering and a new X press. Held inputs remain valid."""
        self.toggle_leak = False
        if self.fd is None:
            now = time.monotonic()
            if now >= self.next_scan:
                self.next_scan = now + 1.
                self.connect()
            if self.fd is None:
                return 0., 0., False
        try:
            # Bound reads per step, even with a faulty device streaming events.
            for _ in range(4):
                events = os.read(self.fd, EVENT.size * 64)
                if not events:
                    raise OSError("kumanda bağlantısı kapandı")
                for _, value, kind, number in EVENT.iter_unpack(events):
                    self.event(value, kind, number)
        except BlockingIOError:
            pass
        except (OSError, StructError) as exc:
            os.close(self.fd)
            self.fd = None
            self.reset()
            self.message(f"Bağlantı kesildi ({exc}). Yeniden bağlanması bekleniyor.")
        if not self.lb and self.x == self.y == 0.:
            self.neutral_seen = True
        return (-self.y if self.enabled else 0.,
                self.x if self.enabled else 0., self.toggle_leak)

    def event(self, value, kind, number):
        initial = bool(kind & INIT)
        event_type = kind & ~INIT
        if event_type == AXIS:
            if number == self.horizontal:
                self.x = stick(value)
            elif number == self.vertical:
                self.y = stick(value)
        elif event_type == BUTTON:
            pressed = bool(value)
            if number == self.enable_button:
                if not pressed:
                    self.enabled = False
                elif not self.lb and self.neutral_seen and not initial:
                    self.enabled = self.x == self.y == 0.
                self.lb = pressed
            elif number == self.leak_button:
                if pressed and not self.x_button and not initial:
                    self.toggle_leak = not self.toggle_leak
                self.x_button = pressed
