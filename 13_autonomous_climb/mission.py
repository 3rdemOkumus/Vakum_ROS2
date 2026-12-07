"""Fault injection and degraded/retreat mission states around the normal policy."""
import math
import random
from physics import START, GOAL, PRESSURE, V_MAX, limits
from battery import return_energy_wh
from policy import Policy

class Mission(Policy):
    def __init__(self, *args, fault_mode=None, seed=42, min_angle=35., max_angle=85., **kw):
        super().__init__(*args, fault=None, **kw)
        self.fault_mode=fault_mode
        rng=random.Random(seed)
        self.fault_side=rng.choice(("front","rear")) if fault_mode=="random" else fault_mode
        self.fault_angle=rng.uniform(min_angle,max_angle) if fault_mode=="random" else min_angle
        self.faults=set()
        self.fault_event=False
        self.fault_handled=False
        self.mission_reason=""
        self.mission_start=None
        self.mission_progress=None
        self.mission_slip=None
        self.returning=False
        self.max_fault_angle=0.
        self.return_reserve=0.

    def inject(self, choice):
        if choice not in ("front","rear","both"): return False
        before=len(self.faults)
        self.faults.update(("front","rear") if choice=="both" else (choice,))
        if len(self.faults)>before: self.fault_event=True
        return True

    def command_faults(self, command):
        command.update(fault_front="front" in self.faults,
                       fault_rear="rear" in self.faults)
        if "front" in self.faults: command["p_front"]=0.
        if "rear" in self.faults: command["p_rear"]=0.
        return command

    def enter_mission(self, phase, a, reason):
        self.phase=phase
        self.mission_start=a["t"]
        self.mission_progress=(a["s"],a["t"])
        self.mission_slip=None
        self.mission_reason=reason
        if phase in ("RETREAT","EMERGENCY"): self.returning=True

    def update(self, a):
        t,s=a["t"],a["s"]
        self.return_reserve=return_energy_wh(s)
        # A fault detected by simulator remains latched, even if commands change.
        for side in ("front","rear"):
            if a.get("fault_"+side,False) and side not in self.faults: self.inject(side)
        if (self.fault_side and not self.faults and self.phase=="ASCEND"
                and a["theta"]>=self.fault_angle):
            self.inject(self.fault_side)
        if self.faults: self.max_fault_angle=max(self.max_fault_angle,a["theta"])

        if a.get("battery_empty",False):
            self.stop("BATTERY_EMPTY")
        if self.phase=="FAIL":
            p=0. if a.get("battery_empty",False) else (self.pressure_min if
                not self.faults and self.reason=="NO_PROGRESS" and a["theta"]<10 else PRESSURE)
            return self.command_faults(dict(v=0.,p_front=p,p_rear=p,phase="FAIL",retries=self.retries))
        if self.fault_event:
            self.fault_event=False
            if len(self.faults)==2:
                self.enter_mission("EMERGENCY",a,"DOUBLE_VACUUM_FAULT")
            elif self.phase in ("DESCEND","RETREAT","EMERGENCY") or self.returning:
                self.enter_mission("RETREAT",a,"SINGLE_FAULT_RETURN")
            else:
                self.enter_mission("FAULT_HOLD",a,"SINGLE_VACUUM_FAULT")
        if not self.returning and self.phase not in ("DONE","SAFE_RETURN","FAIL"):
            if a.get("battery_soc",100.)<=25. or a.get("battery_wh",math.inf)<=self.return_reserve:
                self.enter_mission("RETREAT",a,"BATTERY_RESERVE")
        mission_phases=("FAULT_HOLD","DEGRADED","RETREAT","EMERGENCY","SAFE_RETURN")
        if self.phase not in mission_phases:
            return self.command_faults(super().update(a))
        if self.phase=="SAFE_RETURN":
            return self.command_faults(dict(v=0.,p_front=350.,p_rear=350.,phase=self.phase,retries=self.retries))
        if not a["attached"] or abs(a["y"])>.35:
            self.stop("SURFACE_LOST")
        theta=math.radians(abs(a["theta"]))
        # Exclude residual pressure from failed chamber when deciding to move.
        eff=[0. if side in self.faults else a.get("effective_"+side,a["p_"+side])
             for side in ("front","rear")]
        ratio=limits(theta,*eff)["safety_ratio"]
        healthy=[side for side in ("front","rear") if side not in self.faults]
        ready=all(a["p_"+side]>=.90*PRESSURE and a["quality_"+side]>=.5 for side in healthy)
        if self.phase=="FAULT_HOLD":
            if s<=START+.025 and a["theta"]<5:
                self.enter_mission("SAFE_RETURN",a,"FAULT_AT_BASE")
            elif t-self.mission_start>=1.2:
                if ready and ratio>=1.15 and abs(a["v"])<.025:
                    self.enter_mission("DEGRADED",a,"SINGLE_CHAMBER_TRIAL")
                else: self.enter_mission("RETREAT",a,"INSUFFICIENT_SINGLE_CHAMBER_MARGIN")
        if self.phase=="DEGRADED":
            slip=abs(a.get("slip",0.))>.018 or a["v"]<-.015
            if slip:
                if self.mission_slip is None: self.mission_slip=t
            else: self.mission_slip=None
            old,stamp=self.mission_progress
            if s-old>=.03: self.mission_progress=(s,t); stamp=t
            if ratio<1.15 or not ready or (self.mission_slip is not None and t-self.mission_slip>=.3) or t-stamp>5:
                self.enter_mission("RETREAT",a,"DEGRADED_TRACTION_LOSS")
            elif s>=GOAL:
                self.enter_mission("RETREAT",a,"DEGRADED_GOAL_REACHED")
        if self.phase in ("RETREAT","EMERGENCY"):
            old,stamp=self.mission_progress
            if old-s>=.03: self.mission_progress=(s,t); stamp=t
            if s<=START+.025 and a["theta"]<5:
                self.enter_mission("SAFE_RETURN",a,self.mission_reason)
            elif abs(a["v"])>.14:
                self.stop("UNCONTROLLED_SLIDE")
            elif t-stamp>8:
                self.stop("RETURN_NO_PROGRESS")
        v=.025 if self.phase=="DEGRADED" else -.035 if self.phase=="RETREAT" else -V_MAX if self.phase=="EMERGENCY" else 0.
        p=350. if self.phase=="SAFE_RETURN" else PRESSURE
        return self.command_faults(dict(v=v,p_front=p,p_rear=p,phase=self.phase,retries=self.retries))
