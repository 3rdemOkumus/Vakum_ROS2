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
BTN_NORTH, BTN_WEST, BTN_TL = 0x133, 0x134, 0x136
BTN_TRIGGER, BTN_TOP2, BTN_SOUTH = 0x120, 0x124, 0x130
LOGITECH = 0x046d
F310_MODES = {0xc216: "D", 0xc21d: "X"}
DEADZONE = .12


def read_ioctl(fd, number, data, group="j"):
    request = 0x80000000 | (len(memoryview(data).cast("B")) << 16) | (ord(group) << 8) | number
    fcntl.ioctl(fd, request, data, True)
    return data


def bit_set(bits, key):
    return bool(bits[key // 8] & (1 << (key % 8)))


def f310_mode(vendor, product, name=""):
    if vendor == LOGITECH and product in F310_MODES:
        return F310_MODES[product]
    label = name.lower()
    if "logitech" in label and "dual action" in label:
        return "D"
    if "f310" in label:
        return "D" if "dinput" in label or "directinput" in label else "X"
    return None


def sysfs_mode(device, name):
    identity = Path("/sys/class/input") / device.resolve().name / "device/id"
    try:
        vendor = int((identity / "vendor").read_text(), 16)
        product = int((identity / "product").read_text(), 16)
    except (OSError, ValueError):
        vendor = product = None
    return f310_mode(vendor, product, name)


def drive_buttons(mode, available):
    # DInput reports button 4 as LB and button 0 as X. Linux HID can
    # enumerate this bank in either the joystick or the gamepad range.
    if mode == "D":
        layouts = ((BTN_TOP2, BTN_TRIGGER), (BTN_WEST, BTN_SOUTH))
    elif mode == "X":
        layouts = ((BTN_TL, BTN_NORTH),)
    else:
        layouts = ((BTN_TL, BTN_NORTH), (BTN_TL, BTN_WEST))
    for lb, x in layouts:
        if lb in available and x in available:
            return lb, x
    raise ValueError(f"LB ve X eşlemesi bulunamadı ({mode or 'bilinmeyen'} mod)")


def usb_f310_modes():
    for product_path in Path("/sys/bus/usb/devices").glob("*/idProduct"):
        try:
            vendor = int(product_path.with_name("idVendor").read_text(), 16)
            product = int(product_path.read_text(), 16)
        except (OSError, ValueError):
            continue
        mode = f310_mode(vendor, product)
        if mode:
            yield f"{mode} (046d:{product:04x})"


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
            if not name or sysfs_mode(device, name):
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
                mode = sysfs_mode(device, name)
                if evdev:
                    try:
                        _, vendor, product, _ = read_ioctl(fd, 0x02, array("H", [0]) * 4, "E")
                    except OSError as exc:
                        if exc.errno not in (errno.EINVAL, errno.ENOTTY):
                            raise
                    else:
                        mode = f310_mode(vendor, product, name) or mode
                if self.device == "auto" and mode is None:
                    continue
                if evdev:
                    keys = read_ioctl(fd, 0x21, bytearray(96), "E")  # EVIOCGBIT(EV_KEY)
                    lb, x = drive_buttons(mode, {code for code in range(0x120, 0x140) if bit_set(keys, code)})
                    abs_value(fd, ABS_X)
                    abs_value(fd, ABS_Y)
                    self.horizontal, self.vertical = ABS_X, ABS_Y
                    self.enable_button, self.leak_button = lb, x
                else:
                    axes = read_ioctl(fd, 0x32, bytearray(64))[:read_ioctl(fd, 0x11, bytearray(1))[0]]
                    buttons = read_ioctl(fd, 0x34, array("H", [0]) * 512)[:read_ioctl(fd, 0x12, bytearray(1))[0]]
                    lb, x = drive_buttons(mode, buttons)
                    self.horizontal = axes.index(ABS_X)
                    self.vertical = axes.index(ABS_Y)
                    self.enable_button, self.leak_button = buttons.index(lb), buttons.index(x)
                self.reset()
                self.evdev = evdev
                self.fd, fd = fd, None
                driver = "evdev" if evdev else "joydev"
                profile = f", {mode} modu" if mode else ""
                self.message(f"{name} ({device}, {driver}{profile}) bağlı. Sol çubuğu ortaya alıp LB'yi bırak.")
                return
            except (OSError, ValueError) as exc:
                failures.append(f"{device}: {exc}")
            finally:
                if fd is not None:
                    os.close(fd)
        if failures:
            detail = " / ".join(failures)
        else:
            modes = ", ".join(usb_f310_modes())
            detail = (f"F310 USB'de görünüyor: {modes}. Linux giriş aygıtı bulunamadı."
                      if modes else "F310 USB veya Linux giriş aygıtları arasında bulunamadı.")
        if self.device != "auto" and not failures:
            detail = f"{self.device}: uyumlu giriş aygıtı bulunamadı."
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
        self.event(bit_set(keys, self.enable_button), BUTTON | initial, self.enable_button)
        self.event(bit_set(keys, self.leak_button), BUTTON | initial, self.leak_button)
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
