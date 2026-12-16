"""Gazebo Sim 10 (Jetty) Python system: forces and rear motor torque only."""
import json
import math
import threading
import time
from functools import partial
from pathlib import Path
from battery import Battery
from gz.sim import Model, Link, Joint
from gz.math import Vector3d
from gz.transport import Node
from gz.msgs.stringmsg_pb2 import StringMsg
from motor_control import MotorControl
from seal import LIP_Z, WALL_START, SealConfig
from seal_trial import SealTrial
from physics import (MASS, G, AREA, ETA_NORMAL, PRESSURE, DRAG, TORQUE, OMEGA,
                     RADIUS, PITCH_RADIUS, V_MAX, GOAL, SAFETY, SPANS, project, seal_quality, limits, belt_transfer, wheel_targets)


def clamp(value, low, high):
    return max(low, min(high, value))


class ClimbSystem:
    def configure(self, entity, sdf, ecm, event_mgr):
        model = Model(entity)
        self.base = Link(model.link_by_name(ecm, "base_link"))
        self.base.enable_velocity_checks(ecm)
        self.chambers = [Link(model.link_by_name(ecm, "vacuum_"+side))
                         for side in ("front", "rear")]
        self.joints = [Joint(model.joint_by_name(ecm, side+"_rear_wheel_joint"))
                       for side in ("left", "right")]
        self.front_joints = [Joint(model.joint_by_name(ecm, side+"_front_wheel_joint"))
                             for side in ("left", "right")]
        for j in self.joints+self.front_joints:
            j.enable_velocity_check(ecm)
            j.enable_position_check(ecm)
        self.belt_distance=[0.,0.]
        self.lock = threading.Lock()
        self.last = -math.inf
        self.target = [0., 0., 0.]
        self.faults=[False,False]
        config=Path(__file__).resolve().parent/".runtime"/"battery.json"
        if sdf.has_element("seal_battery"):
            self.battery_config = json.loads(sdf.get_string("seal_battery"))
        else:
            self.battery_config=json.loads(config.read_text()) if config.exists() else {}
        self.battery=Battery(**self.battery_config)
        self.p = [0., 0.]
        self.motors = [MotorControl(),MotorControl()]
        self.phase = "WAIT"
        self.last_pub = -math.inf
        self.node = Node()
        self.pub = self.node.advertise("/climb/state", StringMsg)
        self.trial = None
        self.gamepad = None
        self.project = project
        if sdf.has_element("joystick"):
            from gamepad import Gamepad
            self.gamepad = Gamepad(sdf.get_string("joystick"))
        if sdf.has_element("seal_test"):
            self.start_trial(SealConfig(**json.loads(sdf.get_string("seal_test"))))
        elif not self.node.subscribe(StringMsg, "/climb/command", self.command):
            raise RuntimeError("Cannot subscribe to /climb/command")
        print("CLIMB: rear torque / two pressure chambers ready", flush=True)

    def start_trial(self, config):
        self.trial = SealTrial(config, manual=self.gamepad is not None)
        self.precharged = False
        if self.gamepad:
            self.gamepad.reset()
            if config.wall_only:
                self.project = partial(project, spans=SPANS[-1:])
        self.target = [0., PRESSURE, PRESSURE]  # full fan requests, not measured Pa
        self.phase = "PRECHARGE"
        if config.wall_only:
            for motor in self.motors:
                motor.torque = MASS*G*RADIUS/2  # initial holding torque, no pose lock

    def command(self, msg):
        try:
            data = json.loads(msg.data)
            v, p1, p2 = [float(data[k]) for k in ("v", "p_front", "p_rear")]
            if not all(math.isfinite(x) for x in (v,p1,p2)):
                return
        except (ValueError, TypeError, KeyError):
            return
        with self.lock:
            self.last = time.monotonic()
            self.target = [clamp(v,-V_MAX,V_MAX),clamp(p1,0,PRESSURE),clamp(p2,0,PRESSURE)]
            self.phase = str(data.get("phase","MANUAL"))[:40]
            self.faults[0]=self.faults[0] or data.get("fault_front") is True
            self.faults[1]=self.faults[1] or data.get("fault_rear") is True

    def pre_update(self, info, ecm):
        if info.paused:
            return
        dt = info.dt.total_seconds()
        t = info.sim_time.total_seconds()
        if dt <= 0:
            return
        if t < self.last_pub:  # a world reset must not preserve motor state
            for motor in self.motors: motor.reset()
            self.p = [0.,0.]
            self.belt_distance=[0.,0.]
            self.last_pub = -math.inf
            with self.lock:
                self.last = -math.inf
                self.target = [0.,0.,0.]
                self.faults=[False,False]
            self.battery=Battery(**self.battery_config)
            if self.trial:
                if self.trial.writer and not self.trial.end:
                    self.trial.file.close()
                self.start_trial(self.trial.config)
        pose = self.base.world_pose(ecm)
        vel = self.base.world_linear_velocity(ecm)
        if pose is None or vel is None:
            return
        pos = pose.pos()
        normal = pose.rot().rotate_vector(Vector3d(0,0,1))
        forward = pose.rot().rotate_vector(Vector3d(1,0,0))
        s,theta,base_gap,inside = self.project(pos.x(),pos.y(),pos.z())
        tx,tz = math.cos(theta),math.sin(theta)
        vt = vel.x()*tx+vel.z()*tz
        heading = forward.x()*tx+forward.z()*tz
        body_pitch = math.degrees(math.atan2(forward.z(),forward.x()))
        with self.lock:
            v,p1,p2 = self.target
            stale = time.monotonic()-self.last > 1.5
            phase = self.phase
            faults=tuple(self.faults)
        throttle = steer = 0.
        toggle_leak = False
        if self.gamepad:
            throttle, steer, toggle_leak = self.gamepad.poll()
        if self.trial:
            stale = False  # in-process supervisor running on the simulation clock
            self.trial.prepare(dt, s, toggle_leak)
            left = pose.rot().rotate_vector(Vector3d(0,1,0))
            axes = [(a.x(), a.y(), a.z()) for a in (forward, left)]
        if faults[0] or self.battery.empty: p1=0.
        if faults[1] or self.battery.empty: p2=0.
        if self.battery.empty: v=0.
        if stale:
            v = 0.  # keep last pressure demand; never vent a hanging robot
        effective, gaps, qualities = [], [], []
        for i,(link,demand) in enumerate(zip(self.chambers,(p1,p2))):
            cp = link.world_pose(ecm)
            if cp is None:
                gap, quality, th = 1.,0.,theta
            else:
                # CAD seal plane is 67 mm below chamber link origin.
                lip = cp.pos()+cp.rot().rotate_vector(Vector3d(0,0,LIP_Z))
                lip_s,th,gap,lateral = self.project(lip.x(),lip.y(),lip.z())
                align = normal.x()*(-math.sin(th))+normal.z()*math.cos(th)
                quality = seal_quality(gap,align,lateral)
            if self.trial:
                if cp is None:
                    lip_s, lip, lateral = s, pos, False
                self.p[i], quality = self.trial.chamber(
                    i, lip_s, (lip.x(), lip.y(), lip.z()), *axes,
                    lateral and quality > 0., self.p[i], dt, demand > 0.)
            else:
                target_p = demand*quality
                tau = .4 if target_p >= self.p[i] else .15
                self.p[i] += (target_p-self.p[i])*(-math.expm1(-dt/tau))
            ep = self.p[i]*quality
            # No contact / alignment => zero adhesion, even if residual pressure exists.
            f = ETA_NORMAL*AREA*ep
            if f > 0.:
                link.add_world_force(ecm,Vector3d(f*math.sin(th),0,-f*math.cos(th)))
            effective.append(ep); gaps.append(gap); qualities.append(quality)
        if self.trial:
            self.trial.first = False
        budget = limits(theta,*effective)
        attached = inside and -.01 <= base_gap <= .12 and heading > .8
        # Opposes actual movement, not a force toward the goal.
        # Seal compression drag increases with actual suction. DRAG remains
        # the conservative worst case in the safety calculation.
        drag_load=DRAG*min(1.,sum(effective)/(2*PRESSURE))
        if attached:
            drag = -drag_load*math.tanh(vt/.008)*max(qualities)
            self.base.add_world_force(ecm,Vector3d(drag*tx,0,drag*tz))
        manual_reason = ""
        if self.gamepad:
            if min(self.p) >= .85*PRESSURE and budget["safety_ratio"] >= SAFETY and attached:
                self.precharged = True
            # Reuse the contact, torque and adhesion constraints used by the automatic experiment.
            v = throttle*.065*(1.-.40*max(0.,min(1.,(math.degrees(theta)-35.)/25.)))
            phase = "F310_DRIVE"
            if not attached:
                manual_reason = "SURFACE_LOST"
            elif self.battery.empty:
                manual_reason = "BATTERY_EMPTY"
            elif min(qualities)<.5 or budget["safety_ratio"]<SAFETY:
                manual_reason = "LOW_GRIP"
            elif not self.precharged:
                manual_reason = "PRECHARGE"
            elif self.gamepad.fd is None:
                manual_reason = "NO_PAD"
            elif not self.gamepad.enabled:
                manual_reason = "LB_RELEASED"
            elif (s >= GOAL and v > 0.
                  or self.trial.config.wall_only and s <= WALL_START and v < 0.):
                manual_reason = "WALL_LIMIT"
            elif v == 0.:
                manual_reason = "NEUTRAL"
            if manual_reason:
                phase, v = "F310_HOLD", 0.
        # Enforce safety locally as well as in ROS: don't drive on inadequate adhesion.
        # Nominal motion requires S>=2. Degraded motion is a separately
        # bounded laboratory trial; return attempts can never create traction
        # or suction that does not physically exist.
        if not attached or self.battery.empty:
            v=0.
        elif phase=="DEGRADED" and sum(faults)==1:
            survivor=0 if faults[1] else 1
            single=limits(theta,0. if faults[0] else effective[0],
                          0. if faults[1] else effective[1])["safety_ratio"]
            if qualities[survivor]<.5 or single<1.15: v=0.
            v=clamp(v,0.,.025)
        elif phase in ("RETREAT","EMERGENCY"):
            v=clamp(v,-V_MAX if phase=="EMERGENCY" and all(faults) else -.035,0.)
        elif min(qualities)<.5 or budget["safety_ratio"]<2. or any(faults):
            v=0.
        if not attached:
            for motor in self.motors: motor.reset()
        yaw=math.atan2(forward.y(),heading)
        targets=wheel_targets(v,pos.y(),yaw+.10*steer)
        torques, rates, transfer = [], [], []
        for i,j in enumerate(self.joints):
            front=self.front_joints[i]
            omega_values = j.velocity(ecm)
            if not omega_values:
                torques.append(0.); rates.append(0.); transfer.append(0.)
                j.set_force(ecm,[0.]); front.set_force(ecm,[0.])
                continue
            omega = omega_values[0]
            # Outer loop follows the measured chassis velocity instead of
            # driving the tiny wheel inertia with a high-gain wheel PI.
            torque=self.motors[i].update(targets[i],vt,omega,theta,drag_load,dt,attached and not self.battery.empty)
            # Internal passive belt torque transfers rear drive to front. Equal
            # and opposite torques cancel; there is no independent front motor.
            rp,fp,fv=j.position(ecm),front.position(ecm),front.velocity(ecm)
            belt=belt_transfer(rp[0],fp[0],omega,fv[0]) if rp and fp and fv else 0.
            j.set_force(ecm,[torque-belt])
            front.set_force(ecm,[belt])
            self.belt_distance[i]+=omega*PITCH_RADIUS*dt
            torques.append(torque); rates.append(omega); transfer.append(belt)
        self.battery.step(dt,(p1,p2),torques)
        if t-self.last_pub >= .1:
            self.last_pub = t
            msg = StringMsg()
            state = dict(t=t,s=s,theta=math.degrees(theta),x=pos.x(),
                y=pos.y(),z=pos.z(),v=vt,heading=heading,body_pitch=body_pitch,base_gap=base_gap,
                gap_front=gaps[0],gap_rear=gaps[1],quality_front=qualities[0],
                quality_rear=qualities[1],p_front=self.p[0],p_rear=self.p[1],
                effective_front=effective[0],effective_rear=effective[1],
                ratio=budget["safety_ratio"],torque_left=torques[0],
                torque_right=torques[1],omega_left=rates[0],omega_right=rates[1],
                belt_left=self.belt_distance[0],belt_right=self.belt_distance[1],
                belt_torque_left=transfer[0],belt_torque_right=transfer[1],drag_n=drag_load,
                target_left=targets[0],target_right=targets[1],yaw_error_deg=math.degrees(yaw),
                slip=(rates[0]+rates[1])/2*RADIUS-vt,attached=attached,
                watchdog=stale,phase=phase,fault_front=faults[0],fault_rear=faults[1],
                **self.battery.state())
            if self.gamepad:
                state.update(pad_connected=self.gamepad.fd is not None, pad_enabled=self.gamepad.enabled,
                             pad_throttle=throttle, pad_steer=steer, manual_reason=manual_reason,
                             manual_target_v=v)
                self.trial.record(state)
            elif self.trial:
                self.target[0], self.phase = self.trial.record(state)
            msg.data = json.dumps(state, allow_nan=False)
            self.pub.publish(msg)


def get_system():
    return ClimbSystem()
