"""Gazebo Sim Python sistemi: elle sürülen iki palet ve iki bağımsız vakum odası.

Komut (/ramp/command, JSON): {"left": m/s, "right": m/s, "front": bool, "rear": bool}
Durum (/climb/state, JSON): 10 Hz telemetri. Sürüşe hiçbir otomatik müdahale yoktur.
"""
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
for folder in (HERE, HERE.parent / "13_autonomous_climb"):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

from gz.sim import Model, Link, Joint
from gz.math import Vector3d
from gz.transport import Node
from gz.msgs.stringmsg_pb2 import StringMsg
from physics import AREA, ETA_NORMAL, PRESSURE, DRAG, V_MAX, PITCH_RADIUS
from course import profile, segments, chamber_seal, LIP_Z, LIP_HALF
from drive import TrackMotor, belt_force
from waist import HINGE, FRONT_BODY, HINGE_EFFORT

WAIST_KP = 60.0        # Nm/rad, konum tutma
WAIST_KP_SOFT = 6.0    # Nm/rad, yüzeyi takip eden yumuşak mod
WAIST_KD = 8.0         # Nm/(rad/s)
WAIST_RATE = 0.6       # rad/s, servo hedefinin değişme hızı
WAIST_STRAIGHTEN = 0.12  # rad/s, tırmanırken mafsalın düzelme hızı
WATCHDOG = 0.5  # s; komut kesilirse paletler durur, vakum olduğu gibi kalır


def clamp(value, low, high):
    return max(low, min(high, value))


class RampSystem:
    def configure(self, entity, sdf, ecm, event_mgr):
        # trial.py için: komut yerine sim saatiyle sürülen betik.
        script = os.environ.get("RAMP_SCRIPT")
        self.script = json.loads(script) if script else None
        folder = Path(os.environ["RAMP_DIR"])
        self.history = (folder / "history.jsonl").open("w") if script else None
        self.config = config = json.loads((folder / "course.json").read_text())
        self.segments = segments(profile(config["angle"], config["radius"]))
        self.front_ratio = float(config.get("front_scale", 1.0))
        self.ramp_angle = math.radians(config["angle"])

        model = Model(entity)
        self.base = Link(model.link_by_name(ecm, "base_link"))
        self.base.enable_velocity_checks(ecm)
        self.chambers = [Link(model.link_by_name(ecm, "vacuum_" + side)) for side in ("front", "rear")]
        self.waist = None
        if config.get("waist"):
            # Her parçada bir tahrikli, bir pasif kasnak: dört motor varsayımı.
            names = [[(f"{side}_{seg}_drive_wheel_joint",
                       [(f"{side}_{seg}_wheel_joint", self.front_ratio if seg == "front" else 1.0)])
                      for seg in ("rear", "front")] for side in ("left", "right")]
            self.waist = Joint(model.joint_by_name(ecm, HINGE))
            self.waist.enable_velocity_check(ecm)
            self.waist.enable_position_check(ecm)
            self.front_body = Link(model.link_by_name(ecm, FRONT_BODY))
            self.front_body.enable_velocity_checks(ecm)
        else:
            # Eğimli ön yüzde alt koşuyu düz tutan ara kasnak da kayışla sürülür.
            passives = [("{side}_front_wheel_joint", self.front_ratio)]
            if config.get("wedge"):
                passives.insert(0, ("{side}_mid_wheel_joint", 1.0))
            names = [[(f"{side}_rear_wheel_joint",
                       [(name.format(side=side), ratio) for name, ratio in passives])]
                     for side in ("left", "right")]
        self.pairs = [[(Joint(model.joint_by_name(ecm, drive)),
                        [(Joint(model.joint_by_name(ecm, name)), ratio) for name, ratio in passive])
                       for drive, passive in side] for side in names]
        for side in self.pairs:
            for drive, passives in side:
                for joint in [drive] + [p for p, _ in passives]:
                    joint.enable_velocity_check(ecm)
                    joint.enable_position_check(ecm)
        self.motors = [[TrackMotor() for _ in side] for side in self.pairs]
        self.hinge_effort = float(config.get("hinge_effort", HINGE_EFFORT))
        self.lock = threading.Lock()
        self.reset_state()
        self.node = Node()
        self.pub = self.node.advertise("/climb/state", StringMsg)
        if not self.node.subscribe(StringMsg, "/ramp/command", self.command):
            raise RuntimeError("Cannot subscribe to /ramp/command")
        print(f"RAMP {config['angle']}°: two tracks / two chambers ready", flush=True)

    def reset_state(self):
        for side in self.motors:
            for motor in side:
                motor.reset()
        with self.lock:
            self.speed = [0.0, 0.0]
            self.vacuum = [False, False]
            self.waist_target = 0.0
            self.waist_soft = False
            self.last_command = -math.inf
        self.waist_cmd = 0.0
        self.phase = "YAKLAS" if self.script else "ELLE"
        self.phase_since = 0.0
        self.pressure = [0.0, 0.0]
        self.sealed = False
        self.belt = [0.0, 0.0]
        self.last_pub = -math.inf

    def command(self, msg):
        try:
            data = json.loads(msg.data)
            left, right = float(data["left"]), float(data["right"])
            front, rear = data["front"] is True, data["rear"] is True
            if not (math.isfinite(left) and math.isfinite(right)):
                return
        except (ValueError, TypeError, KeyError):
            return
        with self.lock:
            self.speed = [clamp(left, -V_MAX, V_MAX), clamp(right, -V_MAX, V_MAX)]
            self.vacuum = [front, rear]
            self.waist_target = clamp(float(data.get("waist", 0.0)), -0.35, 1.92)
            self.waist_soft = data.get("waist_soft") is True
            self.last_command = time.monotonic()

    def front_pitch(self, ecm):
        """Ön parçanın yere göre eğimi (mafsalsız gövdede gövdeyle aynı)."""
        link = self.front_body if self.waist is not None else self.base
        pose = link.world_pose(ecm)
        if pose is None:
            return 0.0
        forward = pose.rot().rotate_vector(Vector3d(1, 0, 0))
        return math.degrees(math.atan2(forward.z(), forward.x()))

    def set_phase(self, name, t):
        if name != self.phase:
            self.phase = name
            self.phase_since = t
            print(f"RAMP {name} @ {t:.1f}s", flush=True)

    def run_script(self, t, velocity, forward):
        """Otomatik geçiş manevrası (mafsallı gövde).

        Sıra önemli: ön parça duvara VARMADAN bükülmeli. Düz gövdeyle yanaşırsan
        gövdenin kendisi robotu duvardan uzak tutar ve conta duvara hiç ulaşmaz.
        """
        speed = float(self.script.get("speed", V_MAX))
        front, rear = self.script["front"], self.script["rear"]
        if not self.script.get("gait"):
            return ([speed, speed] if t >= 1.5 else [0.0, 0.0]), [front, rear], 0.0, False
        along = velocity.x() * forward.x() + velocity.z() * forward.z()
        if t < 1.5:
            return [0.0, 0.0], [False, rear], 0.0, False
        if self.phase in ("WAIT", "ELLE", "YAKLAS", "BUK"):
            if self.phase != "BUK":
                self.set_phase("BUK", t)
            # Ön parçayı yüzey açısına kaldır; paletler dursun.
            if abs(self.waist_cmd - self.ramp_angle) < 0.02:
                self.set_phase("YANAS", t)
            return [0.0, 0.0], [False, rear], self.ramp_angle, False
        if self.phase == "YANAS":
            # Bükülü halde duvara yanaş; ön oda açık ki değdiği an tutsun.
            if self.pressure[0] > 3000 and self.sealed:
                self.set_phase("TIRMAN", t)
            elif t - self.phase_since > 25:
                self.set_phase("TIRMAN", t)   # tutmadı; yine de dene, kayda girsin
            return [speed, speed], [front, rear], self.ramp_angle, False
        # TIRMAN: ön oda duvarda tutarken mafsalı yavaşça düzelt, paletler ilerlesin.
        straighten = max(0.0, self.ramp_angle - WAIST_STRAIGHTEN * (t - self.phase_since))
        return [speed, speed], [front, rear], straighten, False

    def pre_update(self, info, ecm):
        if info.paused:
            return
        dt = info.dt.total_seconds()
        t = info.sim_time.total_seconds()
        if dt <= 0:
            return
        if t < self.last_pub:
            self.reset_state()
        pose = self.base.world_pose(ecm)
        velocity = self.base.world_linear_velocity(ecm)
        if pose is None or velocity is None:
            return
        pos, rot = pose.pos(), pose.rot()
        forward = rot.rotate_vector(Vector3d(1, 0, 0))
        with self.lock:
            speed = list(self.speed)
            vacuum = list(self.vacuum)
            stale = time.monotonic() - self.last_command > WATCHDOG
        if stale:
            speed = [0.0, 0.0]
        waist_target, waist_soft = self.waist_target, self.waist_soft
        if self.script:
            speed, vacuum, waist_target, waist_soft = self.run_script(t, velocity, forward)
            stale = False

        effective, gaps, qualities, angles = [], [], [], []
        for i, link in enumerate(self.chambers):
            cp = link.world_pose(ecm)
            quality, gap, theta = 0.0, 1.0, 0.0
            if cp is not None:
                lips = []
                for dx in (-LIP_HALF, 0.0, LIP_HALF):
                    p = cp.pos() + cp.rot().rotate_vector(Vector3d(dx, 0, LIP_Z))
                    lips.append((p.x(), p.y(), p.z()))
                up = cp.rot().rotate_vector(Vector3d(0, 0, 1))
                quality, gap, theta = chamber_seal(self.segments, lips, (up.x(), up.z()))
            demand = PRESSURE if vacuum[i] else 0.0
            target = demand * quality
            tau = 0.4 if target >= self.pressure[i] else 0.15
            self.pressure[i] += (target - self.pressure[i]) * (-math.expm1(-dt / tau))
            ep = self.pressure[i] * quality
            force = ETA_NORMAL * AREA * ep
            if force > 0:
                link.add_world_force(ecm, Vector3d(force * math.sin(theta), 0, -force * math.cos(theta)))
            if i == 0:
                self.sealed = quality >= 0.5
            effective.append(ep)
            gaps.append(gap)
            qualities.append(quality)
            angles.append(theta)

        # Conta sürtünmesi yalnız yapışan oda kadar; harekete ters, ileri iten bir kuvvet değil.
        for i, link in enumerate(self.chambers):
            drag = DRAG / 2 * effective[i] / PRESSURE
            tx, tz = math.cos(angles[i]), math.sin(angles[i])
            vt = velocity.x() * tx + velocity.z() * tz
            if drag > 0:
                f = -drag * math.tanh(vt / 0.008)
                link.add_world_force(ecm, Vector3d(f * tx, 0, f * tz))

        torques, rates = [], []
        for i, side in enumerate(self.pairs):
            total, first = 0.0, 0.0
            for segment, (drive, passives) in enumerate(side):
                values = drive.velocity(ecm)
                if not values:
                    continue
                omega = values[0]
                torque = self.motors[i][segment].update(speed[i], omega, dt)
                # Pasif kasnaklar kayışla sürülür; ilave motor yok.
                reaction = 0.0
                position = drive.position(ecm)
                for passive, ratio in passives:
                    pp, pv = passive.position(ecm), passive.velocity(ecm)
                    force = (belt_force(position[0], pp[0], omega, pv[0], ratio)
                             if position and pp and pv else 0.0)
                    passive.set_force(ecm, [force * PITCH_RADIUS * ratio])
                    reaction += force * PITCH_RADIUS
                drive.set_force(ecm, [torque - reaction])
                total += torque
                if segment == 0:
                    first = omega
                    self.belt[i] += omega * PITCH_RADIUS * dt
            torques.append(total)
            rates.append(first)

        self.waist_cmd += clamp(waist_target - self.waist_cmd, -WAIST_RATE * dt, WAIST_RATE * dt)
        waist_angle, waist_rate, waist_torque = 0.0, 0.0, 0.0
        if self.waist is not None:
            position, rate = self.waist.position(ecm), self.waist.velocity(ecm)
            if position and rate:
                waist_angle, waist_rate = position[0], rate[0]
                gain = WAIST_KP_SOFT if waist_soft else WAIST_KP
                waist_torque = clamp(gain * (self.waist_cmd - waist_angle) - WAIST_KD * waist_rate,
                                     -self.hinge_effort, self.hinge_effort)
                self.waist.set_force(ecm, [waist_torque])

        if t - self.last_pub >= 0.1:
            self.last_pub = t
            up = rot.rotate_vector(Vector3d(0, 0, 1))
            msg = StringMsg()
            msg.data = json.dumps(dict(
                t=t, angle=self.config["angle"], x=pos.x(), y=pos.y(), z=pos.z(),
                pitch=math.degrees(math.atan2(forward.z(), forward.x())),
                up_y=up.y(), up_z=up.z(), yaw=math.degrees(math.atan2(forward.y(), forward.x())),
                v=velocity.x() * forward.x() + velocity.y() * forward.y() + velocity.z() * forward.z(),
                cmd_left=speed[0], cmd_right=speed[1],
                vac_front=vacuum[0], vac_rear=vacuum[1],
                p_front=effective[0], p_rear=effective[1],
                seal_front=qualities[0], seal_rear=qualities[1],
                gap_front=gaps[0], gap_rear=gaps[1],
                torque_left=torques[0], torque_right=torques[1],
                omega_left=rates[0], omega_right=rates[1],
                belt_left=self.belt[0], belt_right=self.belt[1],
                waist_deg=math.degrees(waist_angle), waist_hedef_deg=math.degrees(self.waist_cmd),
                waist_torque=waist_torque, waist_soft=waist_soft,
                front_pitch=self.front_pitch(ecm), phase=self.phase,
                watchdog=stale), allow_nan=False)
            self.pub.publish(msg)
            if self.history:
                self.history.write(msg.data + "\n")
                self.history.flush()


def get_system():
    return RampSystem()
