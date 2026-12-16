"""Gazebo-only, self-contained ascent trial. No ROS command publisher needed."""
import csv
import json
import math
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

from generate import course_segments
from mission import Mission
from physics import AREA, ETA_NORMAL, PRESSURE, SPANS, WIDTH, limits
from seal import (LEAK_START, WALL, WALL_START, HALF, distances, flow_terms,
                  leakage, pressure, tile_planes)


class SealTrial:
    def __init__(self, config, output=None, manual=False):
        self.config = config
        self.manual = manual
        segments = [(SPANS[-1][0], SPANS[-1][1])] if manual and config.wall_only else course_segments()
        self.planes = tile_planes(segments)
        self.policy = Mission(cycles=1, pressure_min=PRESSURE, speed=.065,
                              wall_only=config.wall_only, finish_at_wall=True)
        self.has_holes = max(config.front_mm2, config.rear_mm2) > 0.
        self.opened = self.has_holes and not config.leak_on_wall and not manual
        self.wall_triggered = False
        self.first = True
        self.elapsed = 0.
        self.metrics = {}
        self.end = False
        self.last_print = -math.inf
        self.last_status = None
        self.peak_angle = 0.
        self.peak_s = 0.
        self.leak_s = None
        self.max_rollback = 0.
        self.max_torque = 0.
        self.max_gap_mm = 0.
        self.max_drift = 0.
        self.min_ratio = None
        self.hold_start = None
        self.writer = None
        folder = output or Path(__file__).resolve().parent/"logs"
        folder.mkdir(exist_ok=True)
        self.path = folder/datetime.now().strftime("seal_%Y%m%d_%H%M%S_%f.csv")

    def prepare(self, dt, s, toggle_leak=False):
        self.elapsed += dt
        if self.has_holes and self.config.leak_on_wall and s >= LEAK_START and not self.wall_triggered:
            self.opened = True
            self.wall_triggered = True
        if self.manual and toggle_leak and self.has_holes:
            self.opened = not self.opened
        self.metrics = dict(seal_test=True, opening_active=self.opened)

    def chamber(self, index, s, center, forward, left, inside, previous, dt, powered):
        """Positions are world (x,y,z). Geometric leakage is independent of extra holes."""
        cfg = self.config
        side = ("front", "rear")[index]
        area = (cfg.front_mm2, cfg.rear_mm2)[index] if self.opened else 0.
        clear = distances(self.planes, s, center[::2], forward[::2], left[::2])
        valid = (inside and abs(center[1])+HALF*(abs(forward[1])+abs(left[1])) <= WIDTH/2
                 and min(clear) >= -.012 and max(clear) <= .025)
        gaps = [max(0., d-.001*cfg.reach_mm) for d in clear]
        terms = flow_terms(gaps)
        speed = 1. if cfg.wall_only else -math.expm1(-self.elapsed/.4)
        precharged = self.first and cfg.wall_only
        p = pressure(area, terms, cfg.flow_scale, previous,
                     None if precharged else dt, speed) if valid and powered else 0.
        self.metrics.update({
            "extra_mm2_"+side: area,
            "cad_max_mm_"+side: 1000*max(clear),
            "open_max_mm_"+side: 1000*max(gaps),
            "leak_m3h_"+side: leakage(p, area, terms),
        })
        # Aperture already changes p. Do not penalize pressure twice.
        return p, float(valid)

    def record(self, a):
        a.update(self.metrics)
        a["vacuum_n"] = ETA_NORMAL*AREA*(a["effective_front"]+a["effective_rear"])
        a["normal_n"] = limits(math.radians(a["theta"]), a["effective_front"],
                               a["effective_rear"])["normal"]
        if self.end:
            return 0., self.policy.phase
        t = a["t"]
        if not self.manual and self.config.wall_only and a["s"] < WALL_START-.08:
            self.policy.stop("WALL_START_SLIP")
        if self.opened and self.leak_s is None:
            self.leak_s = a["s"]
        self.max_gap_mm = max(self.max_gap_mm, a["cad_max_mm_front"], a["cad_max_mm_rear"])
        if self.manual:
            phase, reason, target_v = a["phase"], a["manual_reason"], a["manual_target_v"]
        else:
            cmd = self.policy.update(a)
            phase, reason, target_v = self.policy.phase, self.policy.reason or self.policy.mission_reason, cmd["v"]
        self.peak_angle = max(self.peak_angle, a["theta"])
        self.peak_s = max(self.peak_s, a["s"])
        self.max_rollback = max(self.max_rollback, self.peak_s-a["s"])
        self.max_torque = max(self.max_torque, abs(a["torque_left"]), abs(a["torque_right"]))
        if phase != "PRECHARGE":
            self.min_ratio = a["ratio"] if self.min_ratio is None else min(self.min_ratio, a["ratio"])
        if phase == "HOLD" and self.hold_start is None:
            self.hold_start = t
        if self.hold_start is not None:
            self.max_drift = max(self.max_drift, abs(a["s"]-self.policy.hold_s))
        a.update(supervisor=phase, rollback_m=self.peak_s-a["s"], reason=reason, target_v=target_v)
        if self.writer is None:
            self.file = self.path.open("x", newline="")
            self.writer = csv.DictWriter(self.file, fieldnames=list(a))
            self.writer.writeheader()
            mode = "F310" if self.manual else "otomatik"
            print(f"SEAL {mode} {asdict(self.config)} -> {self.path}", flush=True)
        self.writer.writerow(a)
        status = (phase, reason, self.opened)
        if t-self.last_print >= 2 or status != self.last_status:
            self.file.flush()
            self.last_print, self.last_status = t, status
            hole = f' açıklık={a["extra_mm2_front"]:g}/{a["extra_mm2_rear"]:g} mm²' if self.manual else ''
            print(f'SEAL {t:.1f}s {phase} {a["theta"]:.2f}° s={a["s"]:.3f} '
                  f'v={a["v"]:.3f} P={a["p_front"]:.0f}/{a["p_rear"]:.0f} Pa '
                  f'gap={a["open_max_mm_front"]:.3f}/{a["open_max_mm_rear"]:.3f} mm '
                  f'Q={a["leak_m3h_front"]:.2f}/{a["leak_m3h_rear"]:.2f} m³/h '
                  f'N={a["normal_n"]:.1f} N S={a["ratio"]:.3f} {a["reason"]}{hole}', flush=True)
        if phase in ("FAIL", "DONE", "SAFE_RETURN"):
            self.end = True
            self.file.close()
            summary = dict(config=asdict(self.config), csv=self.path.name, status=phase, reason=a["reason"],
                           max_angle_deg=self.peak_angle, time_s=t, peak_s_m=self.peak_s,
                           wall_rise_m=max(0., self.peak_s-(WALL_START if self.config.wall_only else WALL.s)),
                           max_cad_gap_mm=self.max_gap_mm, max_rollback_m=self.max_rollback,
                           slid_over_8cm=self.max_rollback > .08, max_torque_nm=self.max_torque,
                           net_after_open_m=None if self.leak_s is None else a["s"]-self.leak_s,
                           min_ratio=self.min_ratio, hold_drift_m=self.max_drift,
                           hold_s=0. if self.hold_start is None else t-self.hold_start,
                           final_p_pa=[a["p_front"], a["p_rear"]], final_ratio=a["ratio"])
            self.path.with_suffix(".json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
            print("SEAL RESULT "+json.dumps(summary), flush=True)
        return target_v, phase
