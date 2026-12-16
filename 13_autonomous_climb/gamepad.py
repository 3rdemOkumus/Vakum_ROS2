"""Read the F310 through Linux evdev or joydev, without ROS or SDL."""
import argparse
import errno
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


def read_ioctl(fd, number, data, group="j"):
    request = 0x80000000 | (len(memoryview(data).cast("B")) << 16) | (ord(group) << 8) | number
    fcntl.ioctl(fd, request, data, True)
    return data


def bit_set(bits, key):
    return bool(bits[key // 8] & (1 << (key % 8)))


def abs_value(fd, axis):
    value, low, high, *_ = read_ioctl(fd, 0x40 + axis, array("i", [0]) * 6, "E")
    if high <= low:
        raise ValueError("sol çubuk ekseninin aralığı geçersiz")
    return round(32767 * (2 * (value - low) / (high - low) - 1))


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
        self.next_snapshot = 0.
        self.initial_snapshot = True

    def message(self, message):
        if self.notice != message:
            self.notice = message
            print(f"F310 | {message}", flush=True)

    def candidates(self):
        if self.device != "auto":
            return [Path(self.device)]
        devices = sorted(Path("/dev/input").glob("event*")) + sorted(Path("/dev/input").glob("js*"))
        candidates = []
        for device in devices:
            try:
                name = (Path("/sys/class/input") / device.name / "device/name").read_text()
            except OSError:
                name = ""
            if not name or "f310" in name.lower():
                candidates.append(device)
        return candidates

    def connect(self):
        failures = []
        for device in self.candidates():
            fd = None
            try:
                fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK)
                try:
                    raw_name = read_ioctl(fd, 0x06, bytearray(128), "E")
                    evdev = True
                except OSError as exc:
                    if exc.errno not in (errno.EINVAL, errno.ENOTTY):
                        raise
                    raw_name = read_ioctl(fd, 0x13, bytearray(128))
                    evdev = False
                name = bytes(raw_name).split(b"\0", 1)[0].decode(errors="replace")
                if self.device == "auto" and "f310" not in name.lower():
                    continue
                if evdev:
                    keys = read_ioctl(fd, 0x21, bytearray(96), "E")  # EVIOCGBIT(EV_KEY)
                    if not all(bit_set(keys, k) for k in (BTN_TL, BTN_WEST)):
                        raise ValueError("LB ve X tuşları bulunamadı. F310'un alt anahtarını X konumuna al.")
                    abs_value(fd, ABS_X)
                    abs_value(fd, ABS_Y)
                    self.horizontal, self.vertical = ABS_X, ABS_Y
                    self.enable_button, self.leak_button = BTN_TL, BTN_WEST
                else:
                    axes = read_ioctl(fd, 0x32, bytearray(64))[:read_ioctl(fd, 0x11, bytearray(1))[0]]
                    buttons = read_ioctl(fd, 0x34, array("H", [0]) * 512)[:read_ioctl(fd, 0x12, bytearray(1))[0]]
                    self.horizontal, self.vertical = axes.index(ABS_X), axes.index(ABS_Y)
                    self.enable_button, self.leak_button = buttons.index(BTN_TL), buttons.index(BTN_WEST)
                self.reset()
                self.evdev = evdev
                self.fd, fd = fd, None
                driver = "evdev" if evdev else "joydev"
                self.message(f"{name} ({device}, {driver}) bağlı. Sol çubuğu ortaya alıp LB'yi bırak.")
                return
            except (OSError, ValueError) as exc:
                failures.append(f"{device}: {exc}")
            finally:
                if fd is not None:
                    os.close(fd)
        detail = " / ".join(failures) if failures else "F310 bulunamadı (/dev/input/event* ve js*). USB ve X konumunu kontrol et."
        self.message(detail)

    def read_snapshot(self):
        now = time.monotonic()
        if now < self.next_snapshot:
            return
        self.next_snapshot = now + .02
        keys = read_ioctl(self.fd, 0x18, bytearray(96), "E")  # EVIOCGKEY
        initial = INIT if self.initial_snapshot else 0
        self.event(abs_value(self.fd, ABS_X), AXIS | initial, ABS_X)
        self.event(abs_value(self.fd, ABS_Y), AXIS | initial, ABS_Y)
        self.event(bit_set(keys, BTN_TL), BUTTON | initial, BTN_TL)
        self.event(bit_set(keys, BTN_WEST), BUTTON | initial, BTN_WEST)
        self.initial_snapshot = False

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
            if self.evdev:
                self.read_snapshot()
            else:
                # Bound reads per step, even with a faulty device streaming events.
                for _ in range(4):
                    events = os.read(self.fd, EVENT.size * 64)
                    if not events:
                        raise OSError("kumanda bağlantısı kapandı")
                    for _, value, kind, number in EVENT.iter_unpack(events):
                        self.event(value, kind, number)
        except BlockingIOError:
            pass
        except (OSError, StructError, ValueError) as exc:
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


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="F310 bağlantısını ve tuşlarını denetler. Gazebo açılmaz.")
    parser.add_argument("--joystick", default="auto", help="otomatik veya /dev/input/eventN ya da /dev/input/jsN")
    args = parser.parse_args()
    pad = Gamepad(args.joystick)
    last = None
    try:
        while True:
            pad.poll()
            if pad.fd is not None:
                state = (pad.lb, pad.x_button, round(-pad.y, 2), round(pad.x, 2), pad.enabled)
                if state != last:
                    print(f"F310 | LB={int(pad.lb)} X={int(pad.x_button)} "
                          f"ileri={-pad.y:+.2f} sağ={pad.x:+.2f} sürüş_izni={int(pad.enabled)}", flush=True)
                    last = state
            else:
                last = None
            time.sleep(.02)
    except KeyboardInterrupt:
        if pad.fd is not None:
            os.close(pad.fd)
