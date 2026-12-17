"""ROS 2 düğümü: /joy (F310) → /ramp/command, ve ekrana durum + CSV kaydı."""
import argparse
import csv
import json
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from gamepad import Gamepad, LAYOUTS, DEFAULTS, V_MAX

JOY_TIMEOUT = 0.5


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", type=float, default=V_MAX, help="tam kolda palet hızı, m/s")
    parser.add_argument("--buttons", action="store_true", help="basılan düğme/eksen numaralarını yazdır")
    parser.add_argument("--mod", choices=sorted(LAYOUTS), default=None,
                        help="kumanda modu; verilmezse /joy mesajından bulunur")
    for name in DEFAULTS:
        parser.add_argument("--" + name.replace("_", "-"), type=int, default=None,
                            help="eşlemeyi elle ez")
    args = parser.parse_args()
    pad = Gamepad(args.speed, args.mod, **{name: getattr(args, name) for name in DEFAULTS})

    rclpy.init()
    node = rclpy.create_node("f310_ramp_teleop")
    publisher = node.create_publisher(String, "/ramp/command", 10)
    logs = Path(__file__).resolve().parent / "logs"
    logs.mkdir(exist_ok=True)
    path = logs / time.strftime("ramp_%Y%m%d_%H%M%S.csv")
    file = path.open("w", newline="")
    writer = None
    last_joy = None
    layout = None
    last_print = 0.0
    shown = None

    def on_joy(msg):
        nonlocal last_joy, shown, layout
        now = time.monotonic()
        pad.update(list(msg.axes), list(msg.buttons), min(0.2, now - (last_joy or now - 0.05)))
        last_joy = now
        if pad.layout != layout:
            layout = pad.layout
            node.get_logger().info(
                f"Kumanda modu {layout.upper()} ({len(msg.axes)} eksen, {len(msg.buttons)} dugme): "
                f"sag kol=eksen {pad.map['right_axis']}, LB={pad.map['lb']}, "
                f"L3={pad.map['l3']}, R3={pad.map['r3']}, D-pad dikey=eksen "
                f"{pad.map['hinge_axis']}. Yanlissa --buttons ile bak.")
        if args.buttons:
            view = ([i for i, b in enumerate(msg.buttons) if b],
                    [i for i, a in enumerate(msg.axes) if abs(a) > 0.5])
            if view != shown:
                shown = view
                print(f"dugmeler={view[0]} eksenler={view[1]}", flush=True)

    def on_state(msg):
        nonlocal writer, last_print
        try:
            a = json.loads(msg.data)
            if writer is None:
                writer = csv.DictWriter(file, fieldnames=list(a), extrasaction="ignore")
                writer.writeheader()
            writer.writerow(a)
            if time.monotonic() - last_print >= 1.0:
                last_print = time.monotonic()
                file.flush()
                node.get_logger().info(
                    f"{a['angle']}° | LB={'BASILI' if pad.enabled else '-'} | egim={a['pitch']:.1f}° "
                    f"x={a['x']:.2f} z={a['z']:.2f} | palet={a['cmd_left']:.3f}/{a['cmd_right']:.3f} "
                    f"v={a['v']:.3f} | on oda={'ACIK' if a['vac_front'] else 'kapali'} "
                    f"{a['p_front']:.0f}Pa | arka oda={'ACIK' if a['vac_rear'] else 'kapali'} "
                    f"{a['p_rear']:.0f}Pa | tork={a['torque_left']:.2f}/{a['torque_right']:.2f}"
                    + (f" | mafsal={a['waist_deg']:.0f}°/{a['waist_hedef_deg']:.0f}° "
                       f"{a['waist_torque']:+.1f}Nm{' SERBEST' if a['waist_soft'] else ''}"
                       if abs(a.get('waist_deg', 0)) > 0.05 or pad.hinge else ""))
        except (ValueError, KeyError, TypeError) as error:
            node.get_logger().error(f"Invalid state: {error}")

    node.create_subscription(Joy, "/joy", on_joy, 10)
    node.create_subscription(String, "/climb/state", on_state, 10)

    def tick():
        if last_joy is None or time.monotonic() - last_joy > JOY_TIMEOUT:
            pad.disconnect()
        publisher.publish(String(data=json.dumps(pad.command())))

    node.create_timer(0.05, tick)
    node.get_logger().info(f"LB=emniyet, sol/sag kol=paletler, L3=on oda, R3=arka oda. CSV: {path}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
