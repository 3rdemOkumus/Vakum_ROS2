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
SPEED = .060
PRESSURE_MIN = 350.0
PRESSURE_MARGIN = 350.0
LOOKAHEAD = .30
BELT_STIFFNESS = 2.0  # Nm/rad equivalent elastic transmission
BELT_DAMPING = .025 # Nm/(rad/s)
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

def course_spans():
    """Exact seven analytic sections of the sampled route."""
    spans=[]
    start=COURSE[0]
    curved=None
    for a,b in zip(COURSE,COURSE[1:]):
        turn=abs(b.theta-a.theta)>1e-10
        if curved is not None and turn!=curved:
            spans.append((start,a,curved))
            start=a
        curved=turn
    spans.append((start,COURSE[-1],curved))
    return tuple(spans)

SPANS=course_spans()

def theta_at_s(s):
    for a,b,_ in SPANS:
        if s<=b.s:
            u=max(0.,min(1.,(s-a.s)/(b.s-a.s)))
            return a.theta+u*(b.theta-a.theta)
    return SPANS[-1][1].theta

def project(x, y, z, spans=SPANS):
    """Exact line/arc projection, 7 spans instead of ~464 scans per chamber."""
    best=None
    for a,b,curved in spans:
        if curved:
            cx=a.x-CURVE_R*math.sin(a.theta)
            cz=a.z+CURVE_R*math.cos(a.theta)
            angle=math.atan2(x-cx,cz-z)
            th=max(a.theta,min(b.theta,angle))
            # atan2 branch cut / opposite side: test both endpoints too.
            candidates=[(a.x,a.z,a.theta,a.s),(b.x,b.z,b.theta,b.s),
                        (cx+CURVE_R*math.sin(th),cz-CURVE_R*math.cos(th),
                         th,a.s+CURVE_R*(th-a.theta))]
        else:
            u=max(0.,min(b.s-a.s,(x-a.x)*math.cos(a.theta)+(z-a.z)*math.sin(a.theta)))
            candidates=[(a.x+u*math.cos(a.theta),a.z+u*math.sin(a.theta),a.theta,a.s+u)]
        for px,pz,th,s in candidates:
            dist2=(x-px)**2+(z-pz)**2
            if best is None or dist2<best[0]:
                gap=-(x-px)*math.sin(th)+(z-pz)*math.cos(th)
                edge=(x-px)*math.cos(th)+(z-pz)*math.sin(th)
                best=(dist2,s,th,gap,edge)
    _,s,theta,gap,edge=best
    return s,theta,gap,abs(y)<=WIDTH/2-.11 and abs(edge)<.03

def wheel_targets(speed, lateral, yaw):
    """Small lateral/yaw feedback, with per-side physical speed bounds."""
    if abs(speed)<1e-6:
        return 0.,0.
    turn=-1.0*math.copysign(1.,speed)*lateral-1.2*yaw
    turn=max(-.12,min(.12,turn))
    half_track=.1735
    return tuple(max(-V_MAX,min(V_MAX,v)) for v in
                 (speed-half_track*turn,speed+half_track*turn))

def belt_transfer(rear_angle, front_angle, rear_omega, front_omega):
    """Passive internal transmission: +T front, -T rear; no extra motor."""
    error=math.remainder(rear_angle-front_angle,2*math.pi)
    tau=BELT_STIFFNESS*error+BELT_DAMPING*(rear_omega-front_omega)
    return max(-TORQUE,min(TORQUE,tau))

def pressure_targets(theta, q_front=1., q_rear=1., floor=PRESSURE_MIN, margin=PRESSURE_MARGIN):
    """Per-chamber demand, compensating modeled seal quality twice."""
    baseline=max(floor,limits(theta,0.,0.)["pressure_required"]+margin)
    return tuple(min(PRESSURE,baseline/max(.01,min(1.,q)**2)) for q in (q_front,q_rear))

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
