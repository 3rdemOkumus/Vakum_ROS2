"""Logitech F310 eşlemesi (Linux `joy`). Arkadaki anahtar X veya D konumunda."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "13_autonomous_climb"))
from physics import V_MAX

# F310 iki ayrı kimlikle görünür ve eksen/düğme numaraları değişir:
#   X (XInput, "Logitech Gamepad F310"): 8 eksen, 11 düğme. Sağ kol dikey = eksen 4.
#   D (DirectInput, "Logitech Dual Action"): 6 eksen, 12 düğme. Sağ kol dikey = eksen 3;
#     eksen 4-5 D-pad'dir, L3/R3 iki düğme kayar.
LAYOUTS = dict(
    x=dict(left_axis=1, right_axis=4, lb=4, l3=9, r3=10, hinge_axis=7, hinge_sign=1, rb=5),
    d=dict(left_axis=1, right_axis=3, lb=4, l3=10, r3=11, hinge_axis=5, hinge_sign=-1, rb=5),
)
DEFAULTS = LAYOUTS["x"]
DEADZONE = 0.10
HINGE_MIN, HINGE_MAX = -0.35, 1.92   # rad; menteşe sınırları (SDF ile aynı)
HINGE_RATE = 0.5                      # rad/s, D-pad basılı tutuldukça


def detect_layout(axes, buttons):
    """Gelen /joy mesajının boyundan kumanda modunu seç."""
    return "d" if len(buttons) >= 12 or len(axes) <= 6 else "x"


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

    def __init__(self, speed=V_MAX, layout=None, **mapping):
        unknown = set(mapping) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"unknown mapping: {sorted(unknown)}")
        if layout is not None and layout not in LAYOUTS:
            raise ValueError(f"layout must be one of {sorted(LAYOUTS)}")
        # Elle verilen numaralar her zaman kazanır; gerisi moda göre doldurulur.
        self.overrides = {name: value for name, value in mapping.items() if value is not None}
        self.requested = layout
        self.layout = layout
        self.map = dict(LAYOUTS[layout or "x"], **self.overrides)
        self.speed = max(0.0, min(V_MAX, speed))
        self.front = False
        self.rear = False
        self.hinge = 0.0
        self.hinge_soft = False
        self.enabled = False
        self.previous = None
        self.axes = (0.0, 0.0)

    def update(self, axes, buttons, dt=0.05):
        if self.requested is None:
            found = detect_layout(axes, buttons)
            if found != self.layout:
                # Mod değişti: basılı duran düğmeler yeni basış sayılmasın.
                self.layout = found
                self.map = dict(LAYOUTS[found], **self.overrides)
                self.previous = None
        m = self.map
        if (max(m["left_axis"], m["right_axis"], m["hinge_axis"]) >= len(axes)
                or max(m["lb"], m["l3"], m["r3"], m["rb"]) >= len(buttons)):
            self.enabled = False
            return
        now = (bool(buttons[m["l3"]]), bool(buttons[m["r3"]]), bool(buttons[m["rb"]]))
        self.enabled = bool(buttons[m["lb"]])
        # İlk mesajda basılı duran düğme "yeni basış" sayılmaz.
        previous = self.previous if self.previous is not None else now
        if self.enabled:
            if now[0] and not previous[0]:
                self.front = not self.front
            if now[1] and not previous[1]:
                self.rear = not self.rear
            if now[2] and not previous[2]:
                self.hinge_soft = not self.hinge_soft
        self.previous = now
        self.axes = (shape(axes[m["left_axis"]]), shape(axes[m["right_axis"]]))
        pad = axes[m["hinge_axis"]] * m["hinge_sign"] if self.enabled else 0.0
        if math.isfinite(pad) and abs(pad) > 0.5:
            self.hinge = min(HINGE_MAX, max(HINGE_MIN, self.hinge + math.copysign(HINGE_RATE * dt, pad)))

    def disconnect(self):
        self.enabled = False
        if self.requested is None:
            self.layout = None
        self.previous = None
        self.axes = (0.0, 0.0)

    def command(self):
        k = self.speed if self.enabled else 0.0
        return dict(left=k * self.axes[0], right=k * self.axes[1], front=self.front, rear=self.rear,
                    waist=self.hinge, waist_soft=self.hinge_soft)
