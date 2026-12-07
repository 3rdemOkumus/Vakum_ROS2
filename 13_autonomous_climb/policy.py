"""Deterministic autonomous supervisor, independent of ROS/Gazebo bindings."""
import math
from physics import (START, GOAL, SPEED, PRESSURE, PRESSURE_MIN, PRESSURE_MARGIN,
                     LOOKAHEAD, theta_at_s, pressure_targets)

class Policy:
    def __init__(self, cycles=0, fault=None, speed=SPEED, pressure_min=PRESSURE_MIN,
                 pressure_margin=PRESSURE_MARGIN, lookahead=LOOKAHEAD):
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

    def transition(self, phase, state):
        self.phase = phase
        self.since = state["t"]
        self.progress = (state["s"],state["t"])
        self.bad_since = None
        if phase == "HOLD": self.hold_s = state["s"]
        if phase == "ASCEND": self.visited = set()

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
        if self.phase in ("PRECHARGE","ASCEND"):
            theta=max(theta,theta_at_s(s+self.lookahead))
        p1,p2=pressure_targets(theta,a["quality_front"],a["quality_rear"],
                               self.pressure_min,self.pressure_margin)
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
                if self.visited == {0,30,60,90}: self.transition("HOLD",a)
                else: self.stop("MISSED_SLOPE")
            elif s > GOAL+.12:
                self.stop("WALL_ALIGNMENT")
        elif self.phase == "HOLD":
            if abs(s-self.hold_s) > .08 or abs(a["body_pitch"]-90)>4:
                self.stop("VERTICAL_HOLD_SLIP")
            elif t-self.since >= 5 and abs(a["v"]) <= .01:
                self.transition("DESCEND",a)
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
            if direction*(s-old)>=.04: self.progress=(s,t)
            elif t-stamp > 8: self.stop("NO_PROGRESS")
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
        v = self.speed if self.phase=="ASCEND" else -self.speed if self.phase=="DESCEND" else 0.
        if self.bad_since is not None: v=0.
        # Terminal faults keep intact chamber(s) evacuated. Do not restart automatically.
        return dict(v=v,p_front=p1,p_rear=p2,phase=self.phase)
