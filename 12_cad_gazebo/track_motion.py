#!/usr/bin/env python3
"""Gazebo Jetty transport companion: rear sprocket speed + visual track pads.

Rear motor velocity is commanded from TrackedVehicle targets; measured rear
angular velocity drives the native TrackController. Its belt displacement
animates visual pads. No independent front motor or extra traction force.
"""
import argparse
import math
import signal
import threading
import time

SIDES = ("left", "right")
HALF_LENGTH = .230
PAD_RADIUS = .038
PULLEY_RADIUS = .0315
PAD_COUNT = 44
PERIMETER = 4 * HALF_LENGTH + 2 * math.pi * PAD_RADIUS
MODEL = "vacuum_cad_v1"
NAMESPACE = "vacuum_track_pads"


def pad_pose(distance):
    """Return x,z,pitch along capsule; positive distance: top moves forward."""
    s = distance % PERIMETER
    straight = 2 * HALF_LENGTH
    arc = math.pi * PAD_RADIUS
    if s < straight:
        return s - HALF_LENGTH, PAD_RADIUS, 0.
    s -= straight
    if s < arc:
        a = s / PAD_RADIUS
        return HALF_LENGTH + PAD_RADIUS * math.sin(a), PAD_RADIUS * math.cos(a), a
    s -= arc
    if s < straight:
        return HALF_LENGTH - s, -PAD_RADIUS, math.pi
    a = math.pi + (s - straight) / PAD_RADIUS
    return -HALF_LENGTH + PAD_RADIUS * math.sin(a), PAD_RADIUS * math.cos(a), a


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", action="store_true", help="Check Gazebo Python bindings.")
    parser.add_argument("--no-markers", action="store_true", help="Only synchronize rear pulleys (headless).")
    args = parser.parse_args()
    try:
        from gz.transport import Node
        from gz.msgs.double_pb2 import Double
        from gz.msgs.odometry_pb2 import Odometry
        from gz.msgs.model_pb2 import Model
        from gz.msgs.twist_pb2 import Twist
        if not args.no_markers:
            from gz.msgs.marker_pb2 import Marker
            from gz.msgs.marker_v_pb2 import Marker_V
            from gz.msgs.boolean_pb2 import Boolean
    except ImportError as exc:
        print(f"CAD motion: Gazebo Jetty Python bindings unavailable: {exc}", flush=True)
        return 2
    if args.probe:
        print("CAD motion: Gazebo Python bindings OK")
        return 0

    node = Node()
    lock = threading.Lock()
    state = {side: (0., 0., 0.) for side in SIDES}
    stop = threading.Event()
    targets = dict.fromkeys(SIDES, 0.)
    measured = dict.fromkeys(SIDES, 0.)
    last_joint = 0.
    last_cmd = 0.

    def on_twist(_msg):
        nonlocal last_cmd
        with lock:
            last_cmd = time.monotonic()

    def on_joints(msg):
        nonlocal last_joint
        if msg.name != MODEL:
            return
        values = {j.name: j.axis1.velocity for j in msg.joint if j.HasField("axis1")}
        if all(f"{side}_rear_wheel_joint" in values for side in SIDES):
            with lock:
                for side in SIDES:
                    value = values[f"{side}_rear_wheel_joint"]
                    measured[side] = value if math.isfinite(value) else 0.
                last_joint = time.monotonic()

    def target_callback(side):
        def on_target(msg):
            if math.isfinite(msg.data):
                with lock:
                    targets[side] = max(-.65, min(.65, msg.data))
        return on_target

    def callback(side):
        def on_odom(msg):
            distance = msg.pose.position.x
            speed = msg.twist.linear.x
            if math.isfinite(distance) and math.isfinite(speed):
                with lock:
                    state[side] = (distance, speed, time.monotonic())
        return on_odom

    motor_publishers = {}
    track_publishers = {}
    if not node.subscribe(Model, "/vacuum_sim/joint_states", on_joints):
        return 1
    if not node.subscribe(Twist, "/vacuum_sim/cmd_vel", on_twist):
        return 1
    for side in SIDES:
        topic = f"/vacuum_sim/{side}_track/odom"
        if not node.subscribe(Odometry, topic, callback(side)):
            print(f"CAD motion: could not subscribe to {topic}", flush=True)
            return 1
        if not node.subscribe(Double, f"/vacuum_sim/{side}_rear_target", target_callback(side)):
            return 1
        # Only the rear joint receives a motor velocity command.
        motor_publishers[side] = node.advertise(f"/vacuum_sim/{side}_rear_motor/cmd_vel", Double)
        track_publishers[side] = node.advertise(f"/vacuum_sim/{side}_track/cmd_vel", Double)

    def request_markers(snapshot, delete=False):
        req = Marker_V()
        if delete:
            m = req.marker.add()
            m.ns = NAMESPACE
            m.action = Marker.DELETE_ALL
        else:
            for index, side in enumerate(SIDES):
                distance = snapshot[side][0]
                for i in range(PAD_COUNT):
                    x, z, pitch = pad_pose(distance + i * PERIMETER / PAD_COUNT)
                    m = req.marker.add()
                    m.ns = NAMESPACE
                    m.id = 1 + index * PAD_COUNT + i
                    m.parent = f"{MODEL}::{side}_track"
                    m.action = Marker.ADD_MODIFY
                    m.type = Marker.BOX
                    m.pose.position.x = x
                    m.pose.position.z = z
                    m.pose.orientation.y = math.sin(pitch / 2)
                    m.pose.orientation.w = math.cos(pitch / 2)
                    m.scale.x = .017
                    m.scale.y = .056
                    m.scale.z = .003
                    for color in (m.material.ambient, m.material.diffuse):
                        color.r, color.g, color.b, color.a = .26, .27, .29, 1.
        try:
            result, response = node.request("/marker_array", req, Marker_V, Boolean, 120)
            return bool(result and response.data)
        except Exception:
            # GUI marker service may be absent or not fully started. Drive continues.
            return False

    def send_motor(side, speed):
        msg = Double()
        msg.data = max(-30., min(30., speed / PULLEY_RADIUS))
        motor_publishers[side].publish(msg)

    def send_track(side, motor_angular_speed):
        msg = Double()
        msg.data = max(-.65, min(.65, motor_angular_speed * PULLEY_RADIUS))
        track_publishers[side].publish(msg)

    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    marker_warning = False
    marker_enabled = not args.no_markers
    first_data_time = None
    marker_time = 0.
    last_marker_pose = None
    print("CAD motion: waiting for rear motor feedback and track odometry...", flush=True)
    try:
        while not stop.is_set():
            now = time.monotonic()
            with lock:
                snapshot = dict(state)
                joint_fresh = (now-last_joint < .5)
                command_fresh = (now-last_cmd < 4.)
                target_snapshot = dict(targets)
                measured_snapshot = dict(measured)
            active = all(snapshot[side][2] > 0 for side in SIDES)
            if active and first_data_time is None:
                first_data_time = now
                print("CAD motion: rear motor feedback -> track velocity active.", flush=True)
            for side in SIDES:
                send_motor(side, target_snapshot[side] if joint_fresh and command_fresh else 0.)
                send_track(side, measured_snapshot[side] if joint_fresh and command_fresh else 0.)
            if marker_enabled and active and now-first_data_time > 1.0 and now-marker_time >= .066:
                phases = tuple(snapshot[side][0] for side in SIDES)
                moving = last_marker_pose is None or any(abs(a-b)>.0001 for a,b in zip(phases,last_marker_pose))
                if moving:
                    ok = request_markers(snapshot)
                    if ok:
                        last_marker_pose = phases
                    elif not marker_warning:
                        print("CAD motion: /marker_array not ready; animation will retry.", flush=True)
                        marker_warning = True
                marker_time = now
            # Avoid leaving a companion behind after the simulator exits.
            if active and all(now-snapshot[side][2]>8 for side in SIDES):
                # Gazebo may be paused; retain process and zero motor commands.
                stop.wait(.3)
            else:
                stop.wait(.025)
    finally:
        for side in SIDES:
            send_motor(side, 0.)
            send_track(side, 0.)
        if marker_enabled and first_data_time is not None:
            request_markers({}, delete=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
