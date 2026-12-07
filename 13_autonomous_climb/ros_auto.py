"""ROS 2 autonomous ascent, wall hold, reverse descent and repeat."""
import argparse
import csv
import json
from pathlib import Path
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from policy import Policy
from physics import SPEED, V_MAX, PRESSURE, PRESSURE_MIN, PRESSURE_MARGIN, LOOKAHEAD


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cycles",type=int,default=0,help="0: repeat continuously")
    parser.add_argument("--fault",choices=["front","rear"],help="vent selected chamber above 85°")
    parser.add_argument("--speed",type=float,default=SPEED,help="m/s, bounded by selected motor")
    parser.add_argument("--pressure-min",type=float,default=PRESSURE_MIN,help="Pa per chamber")
    parser.add_argument("--pressure-margin",type=float,default=PRESSURE_MARGIN,help="Pa above calculated minimum")
    parser.add_argument("--lookahead",type=float,default=LOOKAHEAD,help="m of slope preview")
    args=parser.parse_args()
    if not 0.01<=args.speed<=V_MAX: parser.error(f"speed must be 0.01..{V_MAX:.5f} m/s")
    if not 0<=args.pressure_min<=PRESSURE: parser.error("pressure-min must be 0..5000 Pa")
    if not 0<=args.pressure_margin<=PRESSURE: parser.error("pressure-margin must be 0..5000 Pa")
    if not 0<=args.lookahead<=1.: parser.error("lookahead must be 0..1 m")
    if args.cycles<0: parser.error("--cycles must be nonnegative")
    rclpy.init()
    node=rclpy.create_node("autonomous_climb")
    publisher=node.create_publisher(String,"/climb/command",10)
    policy=Policy(args.cycles,args.fault,args.speed,args.pressure_min,args.pressure_margin,args.lookahead)
    out=Path(__file__).resolve().parent/"logs"
    out.mkdir(exist_ok=True)
    path=out/time.strftime("climb_%Y%m%d_%H%M%S.csv")
    file=path.open("w",newline="")
    writer=None
    last_state=None
    last_rx=time.monotonic()
    command=dict(v=0.,p_front=args.pressure_min,p_rear=args.pressure_min,phase="WAIT")
    last_print=-1e9
    last_phase=""
    max_slope=0.
    max_body_pitch=0.
    min_ratio=float("inf")
    max_torque=0.
    def send():
        msg=String()
        msg.data=json.dumps(command)
        publisher.publish(msg)
    def receive(msg):
        nonlocal writer,last_state,last_rx,command,last_print,last_phase,max_slope,max_body_pitch,min_ratio,max_torque
        try:
            a=json.loads(msg.data)
            if last_state is not None and a["t"] < last_state["t"]:
                policy.stop("SIM_RESET")
            command=policy.update(a)
        except (ValueError, KeyError, TypeError) as e:
            node.get_logger().error(f"Invalid state: {e}")
            return
        last_state=a
        last_rx=time.monotonic()
        max_slope=max(max_slope,a["theta"])
        max_body_pitch=max(max_body_pitch,a["body_pitch"])
        if policy.phase!="PRECHARGE": min_ratio=min(min_ratio,a["ratio"])
        max_torque=max(max_torque,abs(a["torque_left"]),abs(a["torque_right"]))
        a.update(supervisor=policy.phase,cycles=policy.completed,reason=policy.reason,
                 retries=policy.retries,target_v=command["v"],target_front=command["p_front"],target_rear=command["p_rear"])
        if writer is None:
            writer=csv.DictWriter(file,fieldnames=list(a))
            writer.writeheader()
        writer.writerow(a)
        if a["t"]-last_print>=2 or last_phase!=policy.phase:
            last_print=a["t"]; last_phase=policy.phase
            file.flush()
            node.get_logger().info(f'{policy.phase} | {a["theta"]:.1f}° | s={a["s"]:.2f} m | '
                 f'v={a["v"]:.3f}/{command["v"]:.3f} m/s | P={a["p_front"]:.0f}/{a["p_rear"]:.0f} Pa '
                 f'(hedef {command["p_front"]:.0f}/{command["p_rear"]:.0f}) | S={a["ratio"]:.2f} | '
                 f'T={a["torque_left"]:.2f}/{a["torque_right"]:.2f} Nm | '
                 f'ω={a["omega_left"]:.2f}/{a["omega_right"]:.2f} rad/s | '
                 f'kayma={a["slip"]:.3f} | WD={a["watchdog"]} | tekrar={policy.retries}/2 | tur={policy.completed} {policy.reason}' )
    subscription=node.create_subscription(String,"/climb/state",receive,10)
    def tick():
        nonlocal command
        if time.monotonic()-last_rx>3:
            # Do not accept movement based on stale telemetry.
            if last_state is not None:
                policy.stop("TELEMETRY_TIMEOUT")
            command=dict(command,v=0.,phase="WAIT" if last_state is None else "FAIL")
        send()
    timer=node.create_timer(.1,tick)
    node.get_logger().info(f'Waiting for Gazebo telemetry. CSV: {path}')
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.2)
            # Continue broadcasting hold after completion/failure until Ctrl+C.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        command=dict(command,v=0.,phase="STOP")
        if rclpy.ok(): send()
        file.close()
        summary=dict(status=policy.phase,reason=policy.reason,cycles=policy.completed,
                     max_slope_deg=max_slope,max_body_pitch_deg=max_body_pitch,min_safety_ratio=None if min_ratio==float("inf") else min_ratio,
                     max_commanded_axle_torque_nm=max_torque,simulated=last_state is not None,
                     csv=str(path))
        path.with_suffix(".json").write_text(json.dumps(summary,indent=2)+"\n")
        print(json.dumps(summary,indent=2),flush=True)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=="__main__": main()
