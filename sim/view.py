"""Pose Bobby by hand: one slider per servo, angles in degrees from the model's zero pose.

    python sim/view.py           # robot stands on the floor
    python sim/view.py --fixed   # body pinned in the air, handy for checking the linkages
"""
from __future__ import annotations

import argparse
import math
import time

import numpy as np

from bobby_sim import ACTUATED, SERVO_IDS, BobbySim


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--fixed", action="store_true", help="pin the body in place")
    args = ap.parse_args()

    sim = BobbySim(gui=True, fixed_base=args.fixed)
    pb = sim.pb
    pb.configureDebugVisualizer(pb.COV_ENABLE_GUI, 1)
    sliders = [pb.addUserDebugParameter(f"{sid} {name} (deg)", -50, 50, 0) for sid, name in zip(SERVO_IDS, ACTUATED)]
    sim.follow_camera()
    last = None
    while pb.isConnected():
        q = np.array([math.radians(pb.readUserDebugParameter(s)) for s in sliders])
        sim.command(q)
        pb.stepSimulation()
        if last is None or np.abs(q - last).max() > 1e-3:
            print("  ".join(f"{sid}:{math.degrees(v):+5.1f}" for sid, v in zip(SERVO_IDS, q)), flush=True)
            last = q
        time.sleep(sim.cfg.dt)


if __name__ == "__main__":
    main()
