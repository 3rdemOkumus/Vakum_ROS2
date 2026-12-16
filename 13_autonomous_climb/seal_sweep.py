"""Repeatable, isolated Gazebo Jetty runs. An experimental FAIL is a valid result."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from datetime import datetime
from uuid import uuid4

from generate import generate, HERE, ROOT
from seal import SealConfig


def wall(hole, scale=1.):
    return SealConfig(5.5, hole, hole, leak_on_wall=True, wall_only=True, flow_scale=scale)


# Time limits in simulated seconds. No motion is prescribed by this runner.
CASES = {
    "cad": (SealConfig(), 15),
    "cad-wall": (SealConfig(wall_only=True), 3),
    "ramp-5.5": (SealConfig(5.5), 45),
    "ramp-11": (SealConfig(11.), 90),
    "ramp-12": (SealConfig(12., 50., 50., leak_on_wall=True), 270),
    "ramp-12-continuous": (SealConfig(12., 50., 50.), 270),
    **{f"wall-{h}": (wall(h), 30) for h in (0, 50, 60, 61, 62, 65, 150)},
    "front-100": (SealConfig(5.5, 100., 0., leak_on_wall=True, wall_only=True), 30),
    "derated-50": (wall(50, .8), 30),
}


def run_case(name):
    cfg, seconds = CASES[name]
    env = os.environ.copy()
    env["GZ_PARTITION"] = "seal_"+uuid4().hex
    for key, path in (("GZ_SIM_RESOURCE_PATH", ROOT/"src"), ("GZ_SIM_SYSTEM_PLUGIN_PATH", HERE),
                      ("PYTHONPATH", HERE)):
        env[key] = os.pathsep.join(filter(None, (str(path), env.get(key))))
    print(f"Gazebo | {name} | {cfg}", flush=True)
    with TemporaryDirectory() as tmp:
        world = generate(rtf=5., seal=cfg, output_dir=Path(tmp))
        result = subprocess.run(["gz", "sim", "-s", "-r", "-v", "2", "--iterations",
                                 str(1000*seconds), str(world)], env=env,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    lines = result.stdout.splitlines()
    summaries = [json.loads(line[len("SEAL RESULT "):]) for line in lines if line.startswith("SEAL RESULT ")]
    if result.returncode or len(summaries) != 1:
        raise RuntimeError(f"{name}: incomplete Gazebo run (exit {result.returncode}, "
                           f"limit {seconds} s)\n"+"\n".join(lines[-20:]))
    summary = summaries[0]
    p1, p2 = summary.pop("final_p_pa")
    print(f'{name} | {summary["status"]} {summary["reason"]} | '
          f'{p1:.0f}/{p2:.0f} Pa | S={summary["final_ratio"]:.3f}', flush=True)
    return dict(case=name, **summary.pop("config"), **summary, front_pa=p1, rear_pa=p2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="*", help="all or a subset of "+", ".join(CASES))
    args = parser.parse_args()
    names = list(CASES) if args.cases == ["all"] else args.cases or ["cad", "wall-50", "wall-65", "wall-150"]
    if any(n not in CASES for n in names):
        parser.error("unknown case, see --help")
    log = HERE/"logs"/datetime.now().strftime("sweep_%Y%m%d_%H%M%S_%f.csv")
    log.parent.mkdir(exist_ok=True)
    print(f"CSV | {log}", flush=True)
    with log.open("x", newline="") as stream:
        for i, name in enumerate(names):
            row = run_case(name)
            if not i:
                writer = csv.DictWriter(stream, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            stream.flush()


if __name__ == "__main__":
    main()
