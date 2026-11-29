"""Play a gait learned in the simulator on the real Bobby. Run on the Le Potato:

    python3 walk.py --stand                                   # stand up straight, hold, relax
    python3 walk.py best.json --amplitude 0.3 --speed 0.5     # first try: small and slow
    python3 walk.py best.json                                 # the gait as trained, 10 s
    python3 walk.py best.json --log walk.csv                  # also record measured angles

Before starting, hold Bobby upright with both feet on the floor: the servos switch on where
they are, then Bobby moves to the straight stand (legs straight down) over 3 seconds.
Ctrl+C at any time brings Bobby back to the straight stand.

--amplitude scales every joint's motion (0 = stand still, 1 = as trained) and --speed scales
time. Anything other than 1.0 is a different gait from the one the simulator tested, so use
them only to creep up on the real thing.
"""
from __future__ import annotations

import argparse
import csv
import math
import time
from pathlib import Path

from bobby import (DEFAULT_CALIBRATION, JOINTS, SERVO_IDS, connect, gait_targets, health, load_calibration,
                   load_gait, read_angles, sim_to_servo, wait_until)


class Walker:
    def __init__(self, args):
        self.args = args
        self.cal = load_calibration(Path(args.calibration))
        self.period = 1.0 / args.rate
        self.move_ms = int(self.period * 1000)
        self.servos = None
        self.last = None      # last commanded {servo_id: deg}
        self.log = None
        self.overruns = 0
        self.ticks = 0
        self.max_temp, self.min_vin = 0, 99.0

    # ------------------------------------------------------------ safety
    def check_targets(self, gait: dict | None) -> None:
        """Refuse to start if any target over a full gait cycle is outside a servo's limits."""
        poses = [[0.0] * 6]
        if gait:
            cycle = 1.0 / gait["freq_hz"]
            poses += [[self.args.amplitude * a for a in gait_targets(gait, cycle * i / 200)] for i in range(200)]
        bad = []
        for q in poses:
            for sid, deg in sim_to_servo(self.cal, q).items():
                lo, hi = self.cal[sid]["limits_deg"]
                if not (max(0.0, lo) + 1 <= deg <= min(240.0, hi) - 1):
                    bad.append((sid, round(deg, 1), lo, hi))
        if bad:
            worst = {}
            for sid, deg, lo, hi in bad:
                worst.setdefault(sid, (deg, lo, hi))
            lines = "\n".join(f"  servo {sid}: needs {d} deg, allowed {lo}..{hi}" for sid, (d, lo, hi) in worst.items())
            raise SystemExit(f"Refusing to start, targets outside servo limits:\n{lines}\n"
                             f"Try a smaller --amplitude or re-run calibrate.py.")

    def check_health(self, sids=None) -> None:
        sids = sids or SERVO_IDS
        for sid in sids:
            temp, vin = self.servos[sid].get_temp(), self.servos[sid].get_vin() / 1000
            self.max_temp, self.min_vin = max(self.max_temp, temp), min(self.min_vin, vin)
            if temp >= self.args.max_temp:
                raise RuntimeError(f"servo {sid} is at {temp} C (limit {self.args.max_temp} C)")
            if vin < self.args.min_volts:
                raise RuntimeError(f"supply dropped to {vin:.2f} V at servo {sid} (limit {self.args.min_volts} V)")

    # ------------------------------------------------------------ motion
    def send(self, deg: dict, phase: str, t: float) -> None:
        for sid in SERVO_IDS:
            self.servos[sid].move(round(deg[sid], 2), time=self.move_ms)
        self.last = deg
        if self.log:
            # Read two servos per tick (round robin) so logging doesn't stall the loop.
            k = self.ticks % 3
            measured = {sid: "" for sid in SERVO_IDS}
            for sid in SERVO_IDS[2 * k: 2 * k + 2]:
                try:
                    measured[sid] = round(self.servos[sid].get_physical_angle(), 2)
                except Exception:  # a missed reading shouldn't stop the walk; leave it blank
                    pass
            self.log.writerow([f"{t:.3f}", phase] + [round(deg[s], 2) for s in SERVO_IDS]
                              + [measured[s] for s in SERVO_IDS])

    def tick_loop(self, seconds: float, pose_at, phase: str, check_every_s: float | None = None) -> None:
        """Call pose_at(t) -> {servo_id: deg} at the loop rate for `seconds`, on a real clock."""
        start = time.monotonic()
        next_check, check_idx = check_every_s, 0
        n = 0
        while True:
            t = time.monotonic() - start
            if t >= seconds:
                break
            self.send(pose_at(t), phase, t)
            if check_every_s and t >= next_check:  # one servo per check, round robin
                self.check_health([SERVO_IDS[check_idx % 6]])
                check_idx += 1
                next_check += check_every_s
            n += 1
            self.ticks += 1
            deadline = start + n * self.period
            if time.monotonic() > deadline:
                self.overruns += 1
            wait_until(deadline)

    def blend(self, frm: dict, to: dict, seconds: float, phase: str) -> None:
        def pose(t):
            s = 0.5 - 0.5 * math.cos(math.pi * min(1.0, t / seconds))  # smooth start and stop
            return {sid: frm[sid] + s * (to[sid] - frm[sid]) for sid in SERVO_IDS}
        self.tick_loop(seconds, pose, phase)
        self.send(to, phase, seconds)

    def stand_pose(self) -> dict:
        return sim_to_servo(self.cal, [0.0] * 6)

    def hold_here(self) -> dict:
        """Switch each servo's torque on and at once tell it to hold where it is.

        The servos were opened limp. A servo may still remember an old target, so each one is
        told its current angle right after its torque comes on, instead of a few hundred ms later.
        """
        now = read_angles(self.servos)
        for sid in SERVO_IDS:
            lo, hi = self.cal[sid]["limits_deg"]
            now[sid] = min(max(now[sid], max(0.0, lo) + 1), min(240.0, hi) - 1)  # move() refuses outside
            self.servos[sid].enable_torque()
            self.servos[sid].move(round(now[sid], 2), time=300)
        self.last = now
        return now

    def safe_stop(self, why: str) -> None:
        print(f"\nStopping: {why}. Returning to the straight stand...")
        try:
            if self.last:
                self.blend(self.last, self.stand_pose(), 1.5, "stop")
        except Exception as e:
            print(f"Could not finish returning to the stand: {e}")

    def relax(self) -> None:
        if self.args.dry_run:
            return
        try:
            input("\nHold Bobby, then press Enter to switch the servos off (Ctrl+C keeps them holding). ")
        except KeyboardInterrupt:
            print("\nServos left holding. Power off Bobby to release them.")
            return
        for s in self.servos.values():
            s.disable_torque()
        print("Servos off.")

    # ------------------------------------------------------------ main sequence
    def run(self) -> None:
        a = self.args
        gait = None if a.stand else load_gait(Path(a.gait))
        self.check_targets(gait)
        self.servos = connect(a.port, a.dry_run, torque=False)
        self.check_health()
        print(f"Supply {self.min_vin:.2f} V, hottest servo {self.max_temp} C.")
        log_file = None
        if a.log:
            log_file = open(a.log, "w", newline="")
            self.log = csv.writer(log_file)
            self.log.writerow(["t", "phase"] + [f"cmd_{s}" for s in SERVO_IDS] + [f"meas_{s}" for s in SERVO_IDS])
        try:
            now = self.hold_here()
            print("Standing up (3 s)...")
            self.blend(now, self.stand_pose(), 3.0, "stand_up")
            self.tick_loop(1.0, lambda t: self.stand_pose(), "hold")
            if gait is None:
                if not a.dry_run:
                    input("Standing. Press Enter to finish. ")
            else:
                def gait_pose(t):
                    return sim_to_servo(self.cal, [a.amplitude * v for v in gait_targets(gait, a.speed * t)])
                print(f"Walking {a.duration:.0f} s at amplitude {a.amplitude}, speed {a.speed} "
                      f"({gait['freq_hz'] * a.speed:.2f} steps/s)...")
                self.blend(self.stand_pose(), gait_pose(0.0), 1.0, "ramp_in")
                self.tick_loop(a.duration, gait_pose, "walk", check_every_s=1.0)
                self.blend(self.last, self.stand_pose(), 1.0, "ramp_out")
                print("Done. Measure how far Bobby walked and whether it drifted sideways.")
            self.check_health()
        except KeyboardInterrupt:
            self.safe_stop("Ctrl+C")
        except Exception as e:
            self.safe_stop(str(e))
        finally:
            if log_file:
                log_file.close()
                print(f"Log saved to {a.log}")
            late = 100 * self.overruns / max(1, self.ticks)
            print(f"Loop: {self.ticks} ticks at {a.rate} Hz, {late:.0f}% late. "
                  f"Hottest servo {self.max_temp} C, lowest supply {self.min_vin:.2f} V.")
            self.relax()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("gait", nargs="?", help="best.json from sim/train.py")
    ap.add_argument("--stand", action="store_true", help="only stand up straight and hold")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--calibration", default=str(DEFAULT_CALIBRATION))
    ap.add_argument("--duration", type=float, default=10.0, help="walking time in seconds")
    ap.add_argument("--amplitude", type=float, default=1.0, help="scale the motion: 0 = stand, 1 = as trained")
    ap.add_argument("--speed", type=float, default=1.0, help="scale time: 0.5 = half speed")
    ap.add_argument("--rate", type=float, default=30.0, help="servo update rate (Hz)")
    ap.add_argument("--log", help="write commanded and measured angles to this CSV")
    ap.add_argument("--max-temp", type=int, default=65, help="stop if a servo reaches this temperature (C)")
    ap.add_argument("--min-volts", type=float, default=5.5, help="stop if the supply drops below this (V)")
    ap.add_argument("--dry-run", action="store_true", help="no hardware: fake servos, no prompts")
    args = ap.parse_args()
    if not args.stand and not args.gait:
        ap.error("give a gait file, or --stand")
    if not 0 <= args.amplitude <= 1.0:
        ap.error("--amplitude must be between 0 and 1")
    Walker(args).run()


if __name__ == "__main__":
    main()
