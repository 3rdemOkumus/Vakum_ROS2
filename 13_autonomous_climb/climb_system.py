"""Gazebo Sim 10 (Jetty) Python system: forces and rear motor torque only."""
import json
import math
import threading
import time
from gz.sim import Model, Link, Joint
from gz.math import Vector3d
from gz.transport import Node
from gz.msgs.stringmsg_pb2 import StringMsg
from physics import (MASS, G, AREA, ETA_NORMAL, PRESSURE, DRAG, TORQUE, OMEGA,
                     RADIUS, PITCH_RADIUS, V_MAX, project, seal_quality, limits, belt_transfer, wheel_targets)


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
        self.p = [0., 0.]
        self.integral = [0., 0.]
        self.phase = "WAIT"
        self.last_pub = -math.inf
        self.node = Node()
        self.pub = self.node.advertise("/climb/state", StringMsg)
        if not self.node.subscribe(StringMsg, "/climb/command", self.command):
            raise RuntimeError("Cannot subscribe to /climb/command")
        print("CLIMB: rear torque / two pressure chambers ready", flush=True)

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

    def pre_update(self, info, ecm):
        if info.paused:
            return
        dt = info.dt.total_seconds()
        t = info.sim_time.total_seconds()
        if dt <= 0:
            return
        if t < self.last_pub:  # a world reset must not preserve motor state
            self.integral = [0.,0.]
            self.p = [0.,0.]
            self.belt_distance=[0.,0.]
            self.last_pub = -math.inf
            with self.lock:
                self.last = -math.inf
                self.target = [0.,0.,0.]
        pose = self.base.world_pose(ecm)
        vel = self.base.world_linear_velocity(ecm)
        if pose is None or vel is None:
            return
        pos = pose.pos()
        normal = pose.rot().rotate_vector(Vector3d(0,0,1))
        forward = pose.rot().rotate_vector(Vector3d(1,0,0))
        s,theta,base_gap,inside = project(pos.x(),pos.y(),pos.z())
        tx,tz = math.cos(theta),math.sin(theta)
        vt = vel.x()*tx+vel.z()*tz
        heading = forward.x()*tx+forward.z()*tz
        body_pitch = math.degrees(math.atan2(forward.z(),forward.x()))
        with self.lock:
            v,p1,p2 = self.target
            stale = time.monotonic()-self.last > 1.5
            phase = self.phase
        if stale:
            v = 0.  # keep last pressure demand; never vent a hanging robot
        effective, gaps, qualities = [], [], []
        for i,(link,demand) in enumerate(zip(self.chambers,(p1,p2))):
            cp = link.world_pose(ecm)
            if cp is None:
                gap, quality, th = 1.,0.,theta
            else:
                # CAD seal plane is 67 mm below chamber link origin.
                lip = cp.pos()+cp.rot().rotate_vector(Vector3d(0,0,-.067))
                _,th,gap,lateral = project(lip.x(),lip.y(),lip.z())
                align = normal.x()*(-math.sin(th))+normal.z()*math.cos(th)
                quality = seal_quality(gap,align,lateral)
            target_p = demand*quality
            tau = .4 if target_p >= self.p[i] else .15
            self.p[i] += (target_p-self.p[i])*(-math.expm1(-dt/tau))
            ep = self.p[i]*quality
            # No contact / alignment => zero adhesion, even if residual pressure exists.
            f = ETA_NORMAL*AREA*ep
            if f > 0.:
                link.add_world_force(ecm,Vector3d(f*math.sin(th),0,-f*math.cos(th)))
            effective.append(ep); gaps.append(gap); qualities.append(quality)
        budget = limits(theta,*effective)
        attached = inside and -.01 <= base_gap <= .12 and heading > .8
        # Opposes actual movement, not a force toward the goal.
        # Seal compression drag increases with actual suction. DRAG remains
        # the conservative worst case in the safety calculation.
        drag_load=DRAG*min(1.,sum(effective)/(2*PRESSURE))
        if attached:
            drag = -drag_load*math.tanh(vt/.008)*max(qualities)
            self.base.add_world_force(ecm,Vector3d(drag*tx,0,drag*tz))
        # Enforce safety locally as well as in ROS: don't drive on inadequate adhesion.
        if not attached or min(qualities) < .5 or budget["safety_ratio"] < 2.:
            v = 0.
        if not attached:
            self.integral = [0.,0.]
        yaw=math.atan2(forward.y(),heading)
        targets=wheel_targets(v,pos.y(),yaw)
        torques, rates, transfer = [], [], []
        for i,j in enumerate(self.joints):
            front=self.front_joints[i]
            omega_values = j.velocity(ecm)
            if not omega_values:
                torques.append(0.); rates.append(0.); transfer.append(0.)
                j.set_force(ecm,[0.]); front.set_force(ecm,[0.])
                continue
            omega = omega_values[0]
            target=clamp(targets[i]/RADIUS,-OMEGA,OMEGA)
            err = target-omega
            # Feedforward compensates tangential gravity only through motor torque.
            ff = ((MASS*G*math.sin(theta)+drag_load*math.tanh(v/.008))*RADIUS/2
                  if attached else 0.)
            candidate = clamp(self.integral[i]+err*dt,-2.,2.)
            raw = ff + 2.8*err + 1.4*candidate
            torque = clamp(raw,-TORQUE,TORQUE) if attached else 0.
            if abs(raw) <= TORQUE or err*raw < 0:
                self.integral[i] = candidate
            # Internal passive belt torque transfers rear drive to front. Equal
            # and opposite torques cancel; there is no independent front motor.
            rp,fp,fv=j.position(ecm),front.position(ecm),front.velocity(ecm)
            belt=belt_transfer(rp[0],fp[0],omega,fv[0]) if rp and fp and fv else 0.
            j.set_force(ecm,[torque-belt])
            front.set_force(ecm,[belt])
            self.belt_distance[i]+=omega*PITCH_RADIUS*dt
            torques.append(torque); rates.append(omega); transfer.append(belt)
        if t-self.last_pub >= .1:
            self.last_pub = t
            msg = StringMsg()
            msg.data = json.dumps(dict(t=t,s=s,theta=math.degrees(theta),x=pos.x(),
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
                watchdog=stale,phase=phase),allow_nan=False)
            self.pub.publish(msg)


def get_system():
    return ClimbSystem()
