"""Deterministic autonomous supervisor, independent of ROS/Gazebo bindings."""
import math
from physics import (START, GOAL, SPEED, PRESSURE, PRESSURE_MIN, PRESSURE_MARGIN,
                     LOOKAHEAD, theta_at_s, pressure_targets)

class Policy:
    def __init__(self, cycles=0, fault=None, speed=SPEED, pressure_min=PRESSURE_MIN,
                 pressure_margin=PRESSURE_MARGIN, lookahead=LOOKAHEAD,
                 wall_only=False, finish_at_wall=False):
        self.wall_only = wall_only
        self.finish_at_wall = finish_at_wall
        self.phase = "PRECHARGE"
        self.cycles = cycles
        self.speed=speed
        self.pressure_min=pressure_min
        self.pressure_margin=pressure_margin
        self.lookahead=lookahead
        self.completed = 0
        self.fault = fault
        self.fault_active = False
        self.reason = ""
        self.since = None
        self.progress = None
        self.bad_since = None
        self.hold_s = None
        self.visited = set()
        self.retries=0
        self.recover_phase=None
        self.recover_s=None
        self.recover_until=None
        self.slip_since=None

    def transition(self, phase, state):
        self.phase = phase
        self.since = state["t"]
        self.progress = (state["s"],state["t"])
        self.bad_since = None
        if phase == "HOLD": self.hold_s = state["s"]
        if phase == "ASCEND":
            self.visited=set()
            self.retries=0
            self.recover_until=None
        self.slip_since=None

    def begin_recovery(self, a):
        if self.retries>=2:
            self.stop("TRACTION_RETRY_LIMIT")
            return
        self.retries+=1
        self.recover_phase=self.phase
        self.recover_s=a["s"]
        # Don't call transition("ASCEND") on resume; preserve observed plateaus.
        self.phase="RECOVER"
        self.since=a["t"]
        self.slip_since=None

    def stop(self, reason):
        self.phase = "FAIL"
        self.reason = reason

    def update(self, a):
        t,s = a["t"],a["s"]
        if self.since is None:
            self.transition("PRECHARGE",a)
        if t < self.since:
            self.stop("SIM_RESET")
        if self.phase not in ("FAIL","DONE"):
            if not a["attached"] or abs(a["y"]) > .35:
                self.stop("SURFACE_LOST")
            elif self.phase != "PRECHARGE":
                unsafe = a["ratio"] < 2 or min(a["quality_front"],a["quality_rear"]) < .5
                if unsafe:
                    if self.bad_since is None: self.bad_since = t
                    if t-self.bad_since > 1.: self.stop("INSUFFICIENT_ADHESION")
                else: self.bad_since = None
        # Feed-forward: use current slope plus upcoming slope, so the chambers
        # can build pressure before entering a steeper section.
        theta=max(math.radians(abs(a["theta"])),abs(math.radians(a["body_pitch"])))
        if self.phase in ("PRECHARGE","ASCEND") or (self.phase=="RECOVER" and self.recover_phase=="ASCEND"):
            theta=max(theta,theta_at_s(s+self.lookahead))
        # Extra nominal headroom at steep slopes; still limited to the fan's
        # selected operating point, never higher than 5000 Pa.
        steep=max(0.,min(1.,(math.degrees(theta)-45.)/25.))
        p1,p2=pressure_targets(theta,a["quality_front"],a["quality_rear"],
                               self.pressure_min,self.pressure_margin+450.*steep)
        if self.recover_until is not None:
            direction=1 if self.phase=="ASCEND" else -1
            if self.phase in ("ASCEND","DESCEND") and direction*(s-self.recover_until)>=0:
                self.recover_until=None
            else:
                p1=p2=PRESSURE
        if self.phase == "PRECHARGE":
            if (a["p_front"] >= .85*p1 and a["p_rear"] >= .85*p2
                    and min(a["quality_front"],a["quality_rear"])>=.5 and a["ratio"] >= 2):
                self.transition("ASCEND",a)
            elif t-self.since > 12:
                self.stop("PRECHARGE_TIMEOUT")
        elif self.phase == "ASCEND":
            for deg in (0,30,60,90):
                if abs(a["theta"]-deg)<.5 and abs(a["body_pitch"]-deg)<4:
                    self.visited.add(deg)
            if s >= GOAL and a["theta"] >= 89 and abs(a["body_pitch"]-90)<4:
                if self.visited == ({90} if self.wall_only else {0,30,60,90}): self.transition("HOLD",a)
                else: self.stop("MISSED_SLOPE")
            elif s > GOAL+.12:
                self.stop("WALL_ALIGNMENT")
        elif self.phase == "RECOVER":
            # Pause forward travel, rebuild vacuum & hold with motor torque.
            p1=p2=PRESSURE
            direction=1 if self.recover_phase=="ASCEND" else -1
            if direction*(s-self.recover_s)<-.18:
                self.stop("RECOVERY_ROLLBACK")
            elif t-self.since>6.:
                self.stop("RECOVERY_TIMEOUT")
            elif (t-self.since>=1.5 and abs(a["v"])<.012 and a["ratio"]>=2.
                    and min(a["p_front"],a["p_rear"])>=.92*PRESSURE
                    and min(a["quality_front"],a["quality_rear"])>=.5):
                self.phase=self.recover_phase
                self.since=t
                self.progress=(s,t)
                self.recover_until=self.recover_s+direction*.55
                self.slip_since=None
        elif self.phase == "HOLD":
            if abs(s-self.hold_s) > .08 or abs(a["body_pitch"]-90)>4:
                self.stop("VERTICAL_HOLD_SLIP")
            elif t-self.since >= 5 and abs(a["v"]) <= .01 and self.bad_since is None:
                self.transition("DONE" if self.finish_at_wall else "DESCEND",a)
            elif t-self.since > 8: self.stop("VERTICAL_HOLD_UNSTABLE")
        elif self.phase == "DESCEND":
            if s <= START+.025:
                self.transition("BOTTOM",a)
        elif self.phase == "BOTTOM" and t-self.since >= 2:
            self.completed += 1
            self.transition("DONE" if self.cycles and self.completed>=self.cycles else "ASCEND",a)
        if self.phase in ("ASCEND","DESCEND"):
            old,stamp = self.progress
            direction = 1 if self.phase=="ASCEND" else -1
            # Sustained real slip or rollback, not just a single noisy sample.
            traction_lost=(abs(a.get("slip",0.))>.018 or direction*a["v"]<-.015)
            if a["theta"]>=35 and traction_lost and not self.fault_active:
                if self.slip_since is None: self.slip_since=t
                elif t-self.slip_since>=.25: self.begin_recovery(a)
            else: self.slip_since=None
            if self.phase in ("ASCEND","DESCEND"):
                if direction*(s-old)>=.04: self.progress=(s,t)
                elif t-stamp>8:
                    if a["theta"]>=35 and not self.fault_active: self.begin_recovery(a)
                    else: self.stop("NO_PROGRESS")
            if self.phase=="RECOVER": p1=p2=PRESSURE
        # An unrelated motor stall on flat ground is not a vacuum fault.
        # Keep maximum suction on a slope or inadequate adhesion, never
        # increase drag unnecessarily after a horizontal NO_PROGRESS.
        if self.bad_since is not None or (self.phase=="FAIL" and
                (theta>=math.radians(10) or self.reason in ("INSUFFICIENT_ADHESION","SURFACE_LOST"))):
            p1=p2=PRESSURE
        if self.fault and a["theta"]>=85: self.fault_active = True
        if self.fault=="rear" and self.fault_active:
            p2=0.
        if self.fault=="front" and self.fault_active:
            p1=0.
        # Reserve wheel speed/torque on steep sections; a retry crosses its
        # previous trouble spot slowly, without teleporting/repositioning.
        speed=self.speed*(1.-.40*max(0.,min(1.,(math.degrees(theta)-35.)/25.)))
        if self.recover_until is not None: speed=min(speed,.025)
        v = speed if self.phase=="ASCEND" else -speed if self.phase=="DESCEND" else 0.
        if self.bad_since is not None: v=0.
        # Terminal faults keep intact chamber(s) evacuated. Do not restart automatically.
        return dict(v=v,p_front=p1,p_rear=p2,phase=self.phase,retries=self.retries)
