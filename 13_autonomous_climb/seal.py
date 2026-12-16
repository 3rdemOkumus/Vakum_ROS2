"""Full-speed two-chamber experiment. SI internally except explicitly named units."""
from dataclasses import dataclass
from math import cos, isfinite, sin, sqrt, pi

from physics import AREA, ETA_NORMAL, G, MASS, MU, DRAG, SAFETY, SPANS, limits

WALL = SPANS[-1][0]
WALL_START = WALL.s + .30
LEAK_START = WALL.s + .52
STATIC_PA = 6000.
AIR_DENSITY = 1.20
VISCOSITY = 1.81e-5
CD = .62
VOLUME = AREA * .055             # effective plenum estimate, m³
LIP_Z = -.067                    # chamber-local CAD bottom
HALF = .105                      # middle of 200/220 mm square lip
PATH = .010                      # radial seal width
N = 8                            # perimeter intervals per side
DL = 2*HALF/N
RIM = tuple((x, y) for i in range(N) for x, y in (
    (-HALF+i*DL, -HALF), (HALF, -HALF+i*DL),
    (HALF-i*DL, HALF), (-HALF, HALF-i*DL)))


@dataclass(frozen=True)
class SealConfig:
    reach_mm: float = 0.         # extra compliant travel below CAD lip
    front_mm2: float = 0.        # additional opening per chamber
    rear_mm2: float = 0.
    leak_on_wall: bool = False
    wall_only: bool = False
    flow_scale: float = 1.       # sensitivity to fan / duct flow derating

    def __post_init__(self):
        for x in (self.reach_mm, self.front_mm2, self.rear_mm2, self.flow_scale):
            if not isfinite(x) or x < 0:
                raise ValueError("finite non-negative seal parameters required")
        if self.reach_mm > 25 or max(self.front_mm2, self.rear_mm2) > AREA*1e6:
            raise ValueError("reach <= 25 mm and each opening <= chamber area")
        if not 0 < self.flow_scale <= 1:
            raise ValueError("flow-scale must be in (0, 1]")


def fan_flow(p):
    """m³/h at 24 V. Piecewise linear interpolation of WS7040AL-24-V200 data."""
    if p <= 5000:
        return 21. - 11.*max(p, 0.)/5000.
    return max(0., (STATIC_PA-p)*.01)


def hole_flow(p, area_mm2):
    """Short opening, m³/h. Area is geometric, Cd is applied once."""
    return 3600.*CD*area_mm2*1e-6*sqrt(2.*p/AIR_DENSITY)


def flow_terms(openings):
    """Parallel slit elements. Combine viscous and entrance losses in series."""
    return [(3600.*DL*h, 12.*VISCOSITY*PATH/(h*h)) for h in openings if h > 1e-10]


def leakage(p, area_mm2, terms):
    # dp = a*u + rho*u²/(2*Cd²), positive root in cancellation-free form.
    b = 2.*AIR_DENSITY*p/(CD*CD)
    return hole_flow(p, area_mm2) + sum(
        width_h*2.*p/(a+sqrt(a*a+b)) for width_h, a in terms)


def pressure(area_mm2, terms=(), scale=1., previous=0., dt=None, speed=1.):
    """Steady Qfan=Qleak or implicit isothermal plenum update in Pa."""
    if speed <= 0:
        return 0.
    cap = STATIC_PA*speed*speed
    if not terms and not area_mm2 and (dt is None or previous >= cap-1.e-5):
        return cap
    storage = 0. if dt is None else VOLUME*3600./(101325.*dt)
    lo, hi = 0., max(cap, previous if dt is not None else 0.)
    for _ in range(24):
        p = (lo+hi)/2.
        supply = scale*speed*fan_flow(p/(speed*speed))
        if supply > leakage(p, area_mm2, terms) + storage*(p-previous):
            lo = p
        else:
            hi = p
    return (lo+hi)/2.


def tile_planes(segments):
    """Upper faces of the actual Gazebo boxes on this convex profile."""
    planes = []
    for a, b in segments:
        th = (a.theta+b.theta)/2
        nx, nz = -sin(th), cos(th)
        planes.append((a.s, b.s, nx, nz, nx*a.x+nz*a.z))
    return planes


def distances(planes, s, center, forward, left):
    """Normal clearance of every rim sample, including roll/yaw via world axes."""
    # The surface is the upper envelope of its tile planes. Adjacent faces
    # within 0.25 m cover the 0.149 m rim radius plus the contact envelope.
    local = [(nx*center[0]+nz*center[1]-d,
              nx*forward[0]+nz*forward[1], nx*left[0]+nz*left[1])
             for start, end, nx, nz, d in planes if start <= s+.25 and end >= s-.25]
    return [min(c+x*f+y*l for c, f, l in local) for x, y in RIM]


def wall_budget(p1, p2, mu=MU):
    climb = limits(pi/2, p1, p2, mu)
    hold = min(climb["traction"], climb["motor"])/(MASS*G)
    return hold, climb["safety_ratio"]


def report():
    print("90° | iki odada eşit ek açıklık | kapalı conta çevresi | %100 fan")
    print("mm²/oda    Pa/oda    m³/h/oda   N_etkin   S_tut   S_çık")
    for area in (0, 25, 50, 60, 65, 75, 100, 125, 150, 200):
        p = pressure(area)
        hold, climb = wall_budget(p, p)
        print(f"{area:7} {p:9.1f} {hole_flow(p, area):10.2f} "
              f"{2*AREA*ETA_NORMAL*p:9.2f} {hold:7.2f} {climb:7.2f}")
    for name, load in (("S≥2 çıkış", SAFETY*(MASS*G+DRAG)),
                       ("S=1 çıkış", MASS*G+DRAG), ("S=1 tutunma", MASS*G)):
        p = load/(2*MU*AREA*ETA_NORMAL)
        print(f"{name}: {p:.1f} Pa/oda, {fan_flow(p)/hole_flow(p, 1.):.2f} mm²/oda")


if __name__ == "__main__":
    report()
