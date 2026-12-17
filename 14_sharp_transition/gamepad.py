"""Logitech F310 eşlemesi (arkadaki anahtar X konumunda, Linux). ROS gerektirmez."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "13_autonomous_climb"))
from physics import V_MAX

DEFAULTS = dict(left_axis=1, right_axis=4, lb=4, l3=9, r3=10)
DEADZONE = 0.10


def shape(value):
    """Ölü bölge; kalan aralık 0..1'e yeniden ölçeklenir."""
    if not math.isfinite(value) or abs(value) <= DEADZONE:
        return 0.0
    return math.copysign(min(1.0, (abs(value) - DEADZONE) / (1 - DEADZONE)), value)


class Gamepad:
    """Sol kol → sol palet, sağ kol → sağ palet, L3 → ön oda, R3 → arka oda, LB → emniyet.

    LB basılı değilken paletler durur ve oda düğmeleri işlenmez. LB bırakılınca vakum
    DURUMU KORUNUR: duvardaki robot emniyet tuşu yüzünden bırakılmaz.
    """

    def __init__(self, speed=V_MAX, **mapping):
        unknown = set(mapping) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"unknown mapping: {sorted(unknown)}")
        self.map = dict(DEFAULTS, **mapping)
        self.speed = max(0.0, min(V_MAX, speed))
        self.front = False
        self.rear = False
        self.enabled = False
        self.previous = None
        self.axes = (0.0, 0.0)

    def update(self, axes, buttons):
        m = self.map
        if (max(m["left_axis"], m["right_axis"]) >= len(axes)
                or max(m["lb"], m["l3"], m["r3"]) >= len(buttons)):
            self.enabled = False
            return
        now = (bool(buttons[m["l3"]]), bool(buttons[m["r3"]]))
        self.enabled = bool(buttons[m["lb"]])
        # İlk mesajda basılı duran düğme "yeni basış" sayılmaz.
        previous = self.previous if self.previous is not None else now
        if self.enabled:
            if now[0] and not previous[0]:
                self.front = not self.front
            if now[1] and not previous[1]:
                self.rear = not self.rear
        self.previous = now
        self.axes = (shape(axes[m["left_axis"]]), shape(axes[m["right_axis"]]))

    def disconnect(self):
        self.enabled = False
        self.previous = None
        self.axes = (0.0, 0.0)

    def command(self):
        k = self.speed if self.enabled else 0.0
        return dict(left=k * self.axes[0], right=k * self.axes[1], front=self.front, rear=self.rear)
