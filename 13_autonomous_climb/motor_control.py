"""Torque-limited body-speed controller for the low-inertia CAD wheels."""
import math
from physics import MASS, G, RADIUS, TORQUE, OMEGA

def clip(x, lo, hi):
    return max(lo,min(hi,x))

class MotorControl:
    # The old 2.8 Nm/(rad/s) instantaneous wheel P gain was far too
    # aggressive for a 0.00014 kg m² wheel at a 1 ms physics step.
    BODY_KP=2.0            # Nm / (m/s)
    BODY_KI=3.0            # Nm / m
    WHEEL_DAMPING=.035     # Nm / (rad/s), small instantaneous stabilizer
    SLEW=15.0               # Nm / s motor command
    FILTER_TAU=.025        # s, body-speed filtering

    def __init__(self):
        self.reset()

    def reset(self):
        self.integral=0.
        self.torque=0.
        self.filtered=0.
        self.last_target=0.

    def update(self, target, actual, omega, theta, drag, dt, attached=True):
        if not attached:
            self.reset()
            return 0.
        if not all(math.isfinite(x) for x in (target,actual,omega,theta,drag,dt)) or dt<=0:
            self.reset()
            return 0.
        self.filtered+=(actual-self.filtered)*(-math.expm1(-dt/self.FILTER_TAU))
        if target*self.last_target<0 or (abs(target)<1e-6 and abs(self.last_target)>=1e-6):
            self.integral=0.
        self.last_target=target
        err=target-self.filtered
        target_omega=clip(target/RADIUS,-OMEGA,OMEGA)
        ff=(MASS*G*math.sin(theta)+drag*math.tanh(target/.008))*RADIUS/2
        candidate=clip(self.integral+err*dt,-.3,.3)
        raw=ff+self.BODY_KP*err+self.BODY_KI*candidate+self.WHEEL_DAMPING*(target_omega-omega)
        # Traction control: excessive wheel surface speed relative to the
        # body is slip. Reduce torque rather than winding up the body PI.
        slip=omega*RADIUS-self.filtered
        if abs(target)>1e-6 and slip*target>0 and abs(slip)>.012:
            raw-=math.copysign(min(.6,12.*(abs(slip)-.012)),slip)
            if err*target>0:
                candidate=self.integral*math.exp(-dt/.35)
        saturated=clip(raw,-TORQUE,TORQUE)
        # Smooth power taper in the last 0.25 rad/s instead of full-power
        # on/off chatter at the hard angular speed limit.
        if saturated*omega>0:
            saturated*=clip((OMEGA-abs(omega))/.25,0.,1.)
        if abs(raw)<=TORQUE or err*raw<0:
            self.integral=candidate
        # Do not keep accelerating a slipping wheel beyond the selected speed.
        # A speed-limiting brake can still oppose its rotation.
        if abs(omega)>=OMEGA and saturated*omega>0:
            saturated=0.
            if err*omega>0:
                self.integral*=math.exp(-dt/.20)
        torque=clip(saturated,self.torque-self.SLEW*dt,self.torque+self.SLEW*dt)
        if abs(omega)>=OMEGA and torque*omega>0:
            torque=0.
        self.torque=clip(torque,-TORQUE,TORQUE)
        return self.torque
