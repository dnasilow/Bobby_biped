"""Watch a trained gait in the PyBullet window.

    python sim/replay.py runs/<time>/best.json
    python sim/replay.py runs/<time>/best.json --duration 20 --randomize
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from bobby_sim import BobbySim, GaitSpace, SimConfig


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("gait", type=Path, help="a best.json written by train.py")
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--randomize", action="store_true", help="use randomized physics for this run")
    ap.add_argument("--loops", type=int, default=3, help="how many times to replay")
    args = ap.parse_args()

    space, x = GaitSpace.from_dict(json.loads(args.gait.read_text())["params"])
    sim = BobbySim(gui=True, cfg=SimConfig(duration_s=args.duration))
    rng = np.random.default_rng() if args.randomize else None
    for _ in range(args.loops):
        r = sim.evaluate(space, x, rng=rng, realtime=True)
        print(f"forward {r['dx_m']:+.3f} m, sideways {r['dy_m']:+.3f} m, "
              f"{r['speed_m_s'] * 100:.1f} cm/s, fell={r['fell']}")
    sim.close()


if __name__ == "__main__":
    main()
