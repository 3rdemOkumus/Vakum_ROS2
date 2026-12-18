"""Zemin -> rampa/duvar geçişinin geometrisi (x-z düzleminde) ve oda sızdırmazlığı (FAX tasarımı)."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "13_autonomous_climb"))
from fax_physics import seal_quality  # 0–10 mm tam, 25 mm'de sıfır, 15° hizalama sınırı

ANGLES = (30, 60, 90)
FLOOR_LENGTH = 2.0      # köşeden geriye düz zemin, m
RAMP_LENGTH = 1.5       # köşeden sonraki eğimli yüzey, m
WIDTH = 1.20
START_X = -0.60         # robot merkezinin köşeye en az uzaklığı
LIP_Z = 0.0             # conta düzlemi = oda bağlantısının çatısı (FAX: build_fax.py öyle kurar)
LIP_HALF = 0.11         # conta yarı boyu


def profile(angle_deg, radius=0.0):
    """Yüzey kırık çizgisi. radius=0 keskin köşe; >0 ise küçük parçalı yay."""
    if angle_deg not in ANGLES:
        raise ValueError(f"angle must be one of {ANGLES}")
    if not 0 <= radius <= 1.0:
        raise ValueError("radius must be 0..1 m")
    a = math.radians(angle_deg)
    c, s = math.cos(a), math.sin(a)
    points = [(-FLOOR_LENGTH, 0.0)]
    if radius > 0:
        tangent = radius * math.tan(a / 2)
        n = max(3, math.ceil(radius * a / 0.02))
        for i in range(n + 1):
            t = a * i / n
            points.append((-tangent + radius * math.sin(t), radius * (1 - math.cos(t))))
    else:
        points.append((0.0, 0.0))
    points.append((RAMP_LENGTH * c, RAMP_LENGTH * s))
    return points


def tangent_length(angle_deg, radius):
    """Yayın köşeden geriye/ileriye kapladığı mesafe."""
    return radius * math.tan(math.radians(angle_deg) / 2)


def start_x(angle_deg, radius):
    """Robot her zaman düz zeminde başlasın."""
    return min(START_X, -(tangent_length(angle_deg, radius) + 0.45))


def segments(points):
    """(başlangıç, bitiş, eğim açısı) listesi."""
    return [(a, b, math.atan2(b[1] - a[1], b[0] - a[0])) for a, b in zip(points, points[1:])]


def nearest(segs, x, z):
    """En yakın yüzey parçası: (işaretli boşluk, yüzey açısı, parçanın üstünde mi)."""
    best = None
    for a, b, th in segs:
        tx, tz = math.cos(th), math.sin(th)
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        u = (x - a[0]) * tx + (z - a[1]) * tz
        uc = max(0.0, min(length, u))
        dist = math.hypot(x - a[0] - uc * tx, z - a[1] - uc * tz)
        if best is None or dist < best[0] - 1e-12:
            gap = -(x - a[0]) * tz + (z - a[1]) * tx
            best = (dist, gap, th, abs(u - uc) < 0.03)
    return best[1], best[2], best[3]


def chamber_seal(segs, lips, up):
    """Odanın üç conta noktasının en kötüsü belirler; köşeye binen oda hava kaçırır.

    lips: [(x, y, z)] arka, orta, ön conta noktaları; up: gövdenin yukarı vektörü (x, z).
    Dönüş: (kalite 0..1, ortadaki boşluk, ortadaki yüzey açısı).
    """
    quality = 1.0
    for x, y, z in lips:
        gap, th, inside = nearest(segs, x, z)
        align = -up[0] * math.sin(th) + up[1] * math.cos(th)
        inside = inside and abs(y) <= WIDTH / 2 - LIP_HALF
        quality = min(quality, seal_quality(gap, align, inside))
    gap, th, _ = nearest(segs, lips[1][0], lips[1][2])
    return quality, gap, th
