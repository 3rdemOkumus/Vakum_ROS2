"""Common SI units, geometry and conservative design calculations."""
import math
from dataclasses import dataclass

G = 9.81
MASS = 6.069
AREA = .04                 # each chamber, m²
ETA_NORMAL = .70           # experimental load-transfer factor
PRESSURE = 5000.0         # Pa gauge depression, selected operating point
MU = .60                  # assumed dry track/surface friction, not measured
GEAR_TORQUE = 1.96        # Nm, rated gearbox output
RATIO = 2.0
ETA_DRIVE = .85
TORQUE = GEAR_TORQUE * RATIO * ETA_DRIVE
OMEGA = 41 / RATIO * 2 * math.pi / 60
RADIUS = .038             # rolling-envelope approximation
PITCH_RADIUS = .0315
V_MAX = OMEGA * PITCH_RADIUS
DRAG = 12.0               # N total seal drag assumption, opposes movement
SAFETY = 2.0
MOTOR_SAFETY = 1.7
SPEED = .045
WIDTH = 1.20
CURVE_R = 4.0
START = .85

@dataclass(frozen=True)
class Point:
    s: float
    x: float
    z: float
    theta: float

def build_course():
    """Single concave-up strip, tangent-continuous 0/30/60/90 transitions."""
    points = [Point(0., -.85, 0., 0.)]
    def segment(length, end_theta):
        p = points[-1]
        n = math.ceil(length / .025)
        k = (end_theta-p.theta)/length
        for i in range(1, n+1):
            ds = length*i/n
            th = p.theta+k*ds
            if abs(k) < 1e-12:
                x, z = p.x+ds*math.cos(th), p.z+ds*math.sin(th)
            else:
                x = p.x+(math.sin(th)-math.sin(p.theta))/k
                z = p.z+(math.cos(p.theta)-math.cos(th))/k
            points.append(Point(p.s+ds,x,z,th))
    segment(1.85, 0.)
    for degrees in (30, 60, 90):
        th = math.radians(degrees)
        segment(CURVE_R*math.pi/6,th)
        segment(1.0 if degrees < 90 else 1.45,th)
    return tuple(points)

COURSE = build_course()
GOAL = COURSE[-1].s-.55

def project(x, y, z):
    """Nearest finite surface segment; signed distance along outward normal."""
    best = None
    for a, b in zip(COURSE, COURSE[1:]):
        dx,dz = b.x-a.x,b.z-a.z
        u = max(0.,min(1.,((x-a.x)*dx+(z-a.z)*dz)/(dx*dx+dz*dz)))
        px,pz = a.x+u*dx,a.z+u*dz
        dist2 = (x-px)**2+(z-pz)**2
        if best is None or dist2 < best[0]:
            th = a.theta+u*(b.theta-a.theta)
            gap = -(x-px)*math.sin(th)+(z-pz)*math.cos(th)
            edge = (x-px)*math.cos(th)+(z-pz)*math.sin(th)
            best = (dist2,a.s+u*(b.s-a.s),th,gap,edge)
    _,s,theta,gap,edge = best
    return s,theta,gap,abs(y) <= WIDTH/2-.11 and abs(edge) < .03

def seal_quality(gap, aligned, inside):
    """Idealized compliant seal: 0–10 mm full, 25 mm release, 15° cutoff."""
    if not inside or gap < -.012 or aligned < math.cos(math.radians(15)):
        return 0.
    return max(0., min(1.,(.025-max(0.,gap))/.015))

def limits(theta, p1, p2, mu=MU):
    normal = max(0., MASS*G*math.cos(theta)+ETA_NORMAL*AREA*(p1+p2))
    required = abs(MASS*G*math.sin(theta))+DRAG
    traction = mu*normal
    motor = 2*TORQUE/RADIUS
    return dict(normal=normal, required=required, traction=traction,
                motor=motor, safety_ratio=min(traction,motor)/required,
                friction_ratio=traction/required,
                axle_required=required*RADIUS/2,
                pressure_required=max(0.,(SAFETY*required/mu-MASS*G*math.cos(theta)) / (2*ETA_NORMAL*AREA)) if mu>0 else math.inf)

def report():
    print(f'M={MASS:.3f} kg | axle torque={TORQUE:.3f} Nm each | max v={V_MAX:.4f} m/s')
    print('deg   N_total   F_required   F_friction   ratio   Pa/chamber for S=2')
    for deg in (0,30,60,90):
        a=limits(math.radians(deg),PRESSURE,PRESSURE)
        print(f'{deg:3} {a["normal"]:9.2f} {a["required"]:12.2f} {a["traction"]:12.2f} {a["safety_ratio"]:7.3f} {a["pressure_required"]:12.0f}')
    print('90° single chamber:',limits(math.pi/2,PRESSURE,0))
    print(f'Course: {COURSE[-1].s:.2f} m; start={START:.2f}, wall target={GOAL:.2f} m')

if __name__ == '__main__':
    report()
