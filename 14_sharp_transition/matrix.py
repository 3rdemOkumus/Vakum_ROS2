"""Bütün açı / vakum / burun birleşimlerini dener ve tablo basar."""
import argparse
import itertools
import json
from concurrent.futures import ProcessPoolExecutor

from course import ANGLES
from trial import run, VACUUM, NOSES, FRONT_SCALE


def one(case):
    return run(*case)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--radius", type=float, default=0.0)
    parser.add_argument("--on-kasnak", type=float, default=FRONT_SCALE, dest="front_scale")
    parser.add_argument("--paralel", type=int, default=2)
    parser.add_argument("--acilar", type=int, nargs="+", choices=ANGLES, default=list(ANGLES))
    args = parser.parse_args()
    cases = [(a, v, n, args.radius, None, 0.6, args.front_scale)
             for a, n, v in itertools.product(args.acilar, NOSES, VACUUM)]
    with ProcessPoolExecutor(args.paralel) as pool:
        results = list(pool.map(one, cases))
    for r in results:
        print(json.dumps(r))


if __name__ == "__main__":
    main()
