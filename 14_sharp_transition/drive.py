"""Palet motoru hız kontrolü: enkoder (tahrik mili hızı) geri beslemeli PI.

13_autonomous_climb/MotorControl gövde hızını kullanır ve integrali küçük olduğu için
köşede takılınca anma torkunun yarısına bile çıkamaz. Elle sürüşte tam kol, motorun
anma torkunun tamamını isteyebilmelidir.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "13_autonomous_climb"))
from physics import TORQUE, OMEGA, PITCH_RADIUS


def clip(x, lo, hi):
    return max(lo, min(hi, x))


class TrackMotor:
    KP = 0.12        # Nm/(rad/s); 1 ms adımda hafif kasnak için kararlı
    KI = 8.0         # Nm/rad
    SLEW = 30.0      # Nm/s

    def __init__(self):
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.torque = 0.0

    def update(self, target, omega, dt):
        """target: palet hızı m/s; omega: ölçülen tahrik mili hızı rad/s."""
        if not all(math.isfinite(v) for v in (target, omega, dt)) or dt <= 0:
            self.reset()
            return 0.0
        error = clip(target / PITCH_RADIUS, -OMEGA, OMEGA) - omega
        integral = clip(self.integral + self.KI * error * dt, -TORQUE, TORQUE)
        raw = integral + self.KP * error
        # Doygunlukta integrali büyütme (anti-windup).
        if abs(raw) <= TORQUE or error * raw < 0:
            self.integral = integral
        torque = clip(raw, -TORQUE, TORQUE)
        self.torque = clip(torque, self.torque - self.SLEW * dt, self.torque + self.SLEW * dt)
        return self.torque
