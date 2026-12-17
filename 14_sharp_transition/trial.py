"""Joystick olmadan, ekransız Gazebo denemesi: iki palet tam ileri, odalar sabit.

Gazebo Python ortamında çalışır (rgz ramp-trial 60 ...). Elle sürüşün yerini tutmaz;
"hiç çıkabiliyor mu?" sorusunu tekrarlanabilir şekilde yanıtlar.
"""
import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "13_autonomous_climb"))
from course import ANGLES, tangent_length
from world import generate, runtime_dir, NOSES, FRONT_SCALE
from waist import HINGE_EFFORT
from physics import V_MAX, MU

VACUUM = {"yok": (False, False), "ikisi": (True, True), "on": (True, False), "arka": (False, True)}


def environment(folder):
    env = dict(os.environ)
    env["RAMP_DIR"] = str(folder)
    env["GZ_PARTITION"] = f"ramp_trial_{os.getpid()}_{folder.name}"

    def prepend(name, value):
        env[name] = value + (os.pathsep + env[name] if env.get(name) else "")
    prepend("GZ_SIM_RESOURCE_PATH", str(HERE.parent / "src"))
    prepend("GZ_SIM_SYSTEM_PLUGIN_PATH", str(HERE))
    prepend("PYTHONPATH", str(HERE))
    return env


def classify(history, angle, radius=0.0):
    """İlk kesin olaya göre: (CIKTI | DEVRILDI | TAKILDI, o ana kadarki kayıt)."""
    a = math.radians(angle)
    for i, h in enumerate(history):
        along = h["x"] * math.cos(a) + h["z"] * math.sin(a)
        tipped = abs(h["up_y"]) > 0.7 or h["up_z"] < -0.3  # yana yattı / ters döndü
        if tipped or h["pitch"] > angle + 30 or h["pitch"] < -30 or h["z"] < -0.3:
            return "DEVRILDI", history[:i + 1]
        if along >= max(0.32, tangent_length(angle, radius) + 0.1) and abs(h["pitch"] - angle) <= 5:
            return "CIKTI", history[:i + 1]
    return "TAKILDI", history


def run(angle, vacuum, nose="cad", radius=0.0, seconds=None, mu=MU, front_scale=FRONT_SCALE, speed=V_MAX,
        waist=False, hinge_effort=HINGE_EFFORT, front_angle=0.0, gait=True):
    seconds = seconds or (45.0 + 25.0 * radius)
    folder = runtime_dir(angle, radius, nose, mu, front_scale, waist, front_angle).with_name(
        f"trial{angle}_r{round(radius * 1000)}_{nose}_mu{round(mu * 100)}"
        f"_k{round(front_scale * 100)}_a{round(front_angle)}_v{round(speed * 1000)}"
        f"{'_mafsal' + str(round(hinge_effort)) if waist else ''}_{vacuum}")
    (folder / "history.jsonl").unlink(missing_ok=True)
    world = generate(angle, radius, nose, rtf=0.0, output=folder, mu=mu, front_scale=front_scale,
                     waist=waist, hinge_effort=hinge_effort, front_angle=front_angle)
    env = environment(folder)
    front, rear = VACUUM[vacuum]
    env["RAMP_SCRIPT"] = json.dumps(dict(front=front, rear=rear, speed=speed, gait=waist and gait))
    with (folder / "gazebo.log").open("w") as log:
        subprocess.run(["gz", "sim", "-s", "-r", "-v", "3", "--iterations", str(round(seconds * 1000)),
                        str(world)], env=env, stdout=log, stderr=subprocess.STDOUT, timeout=900, check=True)
    path = folder / "history.jsonl"
    history = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
    if not history or history[-1]["t"] < seconds - 0.5:
        raise RuntimeError(f"Gazebo telemetry incomplete, see {folder / 'gazebo.log'}")
    result, used = classify(history, angle, radius)
    a = math.radians(angle)
    summary = dict(
        angle=angle, vacuum=vacuum, nose=nose, radius=radius, mu=mu, front_scale=front_scale, front_angle=front_angle, speed=speed, waist=waist,
        hinge_effort=hinge_effort if waist else None, result=result,
        sim_s=round(used[-1]["t"], 1),
        max_pitch=round(max(h["pitch"] for h in used), 1),
        end_pitch=round(used[-1]["pitch"], 1),
        along_ramp_m=round(used[-1]["x"] * math.cos(a) + used[-1]["z"] * math.sin(a), 3),
        max_torque=round(max(max(abs(h["torque_left"]), abs(h["torque_right"])) for h in used), 2),
        max_front_pitch=round(max(h["front_pitch"] for h in used), 1),
        max_waist_deg=round(max(h["waist_deg"] for h in used), 1),
        max_waist_torque=round(max(abs(h["waist_torque"]) for h in used), 2),
        phase=used[-1]["phase"],
    )
    (folder / "summary.json").write_text(json.dumps(summary))
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("angle", type=int, choices=ANGLES)
    parser.add_argument("--vakum", choices=list(VACUUM), default="ikisi")
    parser.add_argument("--burun", choices=NOSES, default="cad")
    parser.add_argument("--radius", type=float, default=0.0)
    parser.add_argument("--sure", type=float, default=None, help="en çok simülasyon süresi, s")
    parser.add_argument("--mu", type=float, default=MU)
    parser.add_argument("--on-kasnak", type=float, default=FRONT_SCALE, dest="front_scale",
                        help="ön kasnak yarıçapı arka kasnağın kaç katı")
    parser.add_argument("--hiz", type=float, default=V_MAX, dest="speed", help="palet hızı, m/s")
    parser.add_argument("--on-aci", type=float, default=0.0, dest="front_angle",
                        help="paletin ön yüzünün yerle yaptığı açı, derece")
    parser.add_argument("--mafsal", action="store_true", help="iki parçalı gövde")
    parser.add_argument("--mafsal-tork", type=float, default=HINGE_EFFORT, dest="hinge_effort")
    args = parser.parse_args()
    print(json.dumps(run(args.angle, args.vakum, args.burun, args.radius, args.sure, args.mu, args.front_scale, args.speed,
                          args.mafsal, args.hinge_effort, args.front_angle)), flush=True)
