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

WATCHDOG = 0.5  # s; komut kesilirse paletler durur, vakum olduğu gibi kalır


def clamp(value, low, high):
    return max(low, min(high, value))


class RampSystem:
    def configure(self, entity, sdf, ecm, event_mgr):
        model = Model(entity)
        self.base = Link(model.link_by_name(ecm, "base_link"))
        self.base.enable_velocity_checks(ecm)
        self.chambers = [Link(model.link_by_name(ecm, "vacuum_" + side)) for side in ("front", "rear")]
        self.joints = [Joint(model.joint_by_name(ecm, side + "_rear_wheel_joint")) for side in ("left", "right")]
        self.front_joints = [Joint(model.joint_by_name(ecm, side + "_front_wheel_joint")) for side in ("left", "right")]
        for j in self.joints + self.front_joints:
            j.enable_velocity_check(ecm)
            j.enable_position_check(ecm)
        # trial.py için: {"front": bool, "rear": bool}. Komutlar yerine sim saatiyle sürülür.
        script = os.environ.get("RAMP_SCRIPT")
        self.script = json.loads(script) if script else None
        self.history = (Path(os.environ["RAMP_DIR"]) / "history.jsonl").open("w") if script else None
        config = json.loads((Path(os.environ["RAMP_DIR"]) / "course.json").read_text())
        self.config = config
        self.segments = segments(profile(config["angle"], config["radius"]))
        self.front_ratio = float(config.get("front_scale", 1.0))
        self.motors = [TrackMotor(), TrackMotor()]
        self.lock = threading.Lock()
        self.reset_state()
        self.node = Node()
        self.pub = self.node.advertise("/climb/state", StringMsg)
        if not self.node.subscribe(StringMsg, "/ramp/command", self.command):
            raise RuntimeError("Cannot subscribe to /ramp/command")
        print(f"RAMP {config['angle']}°: two tracks / two chambers ready", flush=True)

    def reset_state(self):
        for motor in self.motors:
            motor.reset()
        with self.lock:
            self.speed = [0.0, 0.0]
            self.vacuum = [False, False]
            self.last_command = -math.inf
        self.pressure = [0.0, 0.0]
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
            self.last_command = time.monotonic()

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
        if self.script:
            target = float(self.script.get("speed", V_MAX))
            speed = [target, target] if t >= 1.5 else [0.0, 0.0]  # önce vakum oluşsun
            vacuum = [self.script["front"], self.script["rear"]]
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
        for i, joint in enumerate(self.joints):
            front = self.front_joints[i]
            values = joint.velocity(ecm)
            if not values:
                torques.append(0.0)
                rates.append(0.0)
                continue
            omega = values[0]
            torque = self.motors[i].update(speed[i], omega, dt)
            # Pasif palet: arka kasnağın torku ön kasnağa aktarılır (ikinci motor yok).
            rp, fp, fv = joint.position(ecm), front.position(ecm), front.velocity(ecm)
            force = belt_force(rp[0], fp[0], omega, fv[0], self.front_ratio) if rp and fp and fv else 0.0
            belt = force * PITCH_RADIUS
            joint.set_force(ecm, [torque - belt])
            front.set_force(ecm, [belt * self.front_ratio])
            self.belt[i] += omega * PITCH_RADIUS * dt
            torques.append(torque)
            rates.append(omega)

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
                watchdog=stale), allow_nan=False)
            self.pub.publish(msg)
            if self.history:
                self.history.write(msg.data + "\n")
                self.history.flush()


def get_system():
    return RampSystem()
