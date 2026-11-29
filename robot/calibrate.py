"""Calibrate Bobby's servos against the simulator. Run on the Le Potato:

    python3 calibrate.py                 # servos on /dev/ttyUSB0
    python3 calibrate.py --port COM4     # from a laptop

The servos are switched OFF (limp) the whole time, so hold Bobby or lay it on its back with
the legs free. The battery must be connected and on: the servos need power to report angles.
You will:
  1. pose both legs straight down and parallel  -> each servo's zero angle
  2. swing one joint at a time in a named direction -> which way is positive
It also checks that each instruction moved the servo it should (catches swapped IDs), and
whether each knee servo measures the shin against the thigh (like the simulator) or against
the body. Writes calibration.json next to this script.
"""
from __future__ import annotations

import argparse
import json
import math
import time

from bobby import DEFAULT_CALIBRATION, JOINTS, SERVO_IDS, connect, health, read_angles, servo_to_sim

# (servo, instruction, sign of the sim angle for that motion). In the simulator a positive
# hip angle moves the foot to Bobby's left; positive thigh/knee moves the foot backward.
STEPS = [
    (11, "LEFT HIP:  swing the left leg OUTWARD, away from the right leg (~15 deg).", +1),
    (12, "LEFT THIGH: keep the knee straight and swing the whole left leg BACKWARD at the hip,\n"
         "foot towards the heel side (~25 deg).", +1),
    (13, "LEFT KNEE: hold the thigh still and bend the knee so the foot moves BACKWARD (~25 deg).", +1),
    (21, "RIGHT HIP: swing the right leg OUTWARD, away from the left leg (~15 deg).", -1),
    (22, "RIGHT THIGH: keep the knee straight and swing the whole right leg BACKWARD at the hip (~25 deg).", +1),
    (23, "RIGHT KNEE: hold the thigh still and bend the knee so the foot moves BACKWARD (~25 deg).", +1),
]
KNEE_OF_THIGH = {12: 13, 22: 23}
OLD_STAND_2023 = {11: 163.44, 12: 60.48, 13: 199.44, 21: 161.76, 22: 106.32, 23: 112.08}

# --dry-run only: how the fake servos are mounted (+1/-1) and whether a fake knee servo
# turns with its thigh. Tests change these.
FAKE_SIGN = {11: 1, 12: -1, 13: 1, 21: 1, 22: -1, 23: 1}
FAKE_FOLLOWS_THIGH = {13: 0, 23: 0}


def fake_motion(servos: dict, sid: int, sim_dir: int, zero: dict) -> None:
    """--dry-run: pretend the person moved joint `sid` by 20 deg in the asked direction."""
    servos[sid].angle = zero[sid] + 20 * sim_dir * FAKE_SIGN[sid]
    knee = KNEE_OF_THIGH.get(sid)
    if knee and FAKE_FOLLOWS_THIGH[knee]:
        servos[knee].angle = zero[knee] + 20 * sim_dir * FAKE_SIGN[knee]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--out", default=str(DEFAULT_CALIBRATION))
    ap.add_argument("--dry-run", action="store_true", help="no hardware: fake servos, no prompts")
    args = ap.parse_args()

    def ask(msg: str) -> None:
        print(msg)
        if not args.dry_run:
            input("   ...press Enter when ready ")

    servos = connect(args.port, args.dry_run, torque=False)
    temp, vin = health(servos)
    print(f"\nAll 6 servos answered. Supply {vin:.2f} V, hottest servo {temp} C. Torque is OFF.\n")
    limits = {}
    for sid, name in zip(SERVO_IDS, JOINTS):
        lo, hi = servos[sid].get_angle_limits(poll_hardware=True)
        limits[sid] = [lo, hi]
        print(f"  servo {sid} ({name:16s}) stored angle limits {lo:6.1f} .. {hi:6.1f} deg")

    print("\nStep 1/2: zero pose")
    ask("Hold Bobby up (or lay it on its back) and pose BOTH legs straight down: thighs and shins\n"
        "in one straight line, legs parallel (not splayed), feet flat. This is the simulator's zero pose.")
    zero = read_angles(servos, samples=5)
    for sid in SERVO_IDS:
        print(f"  servo {sid}: {zero[sid]:6.1f} deg")

    print("\nStep 2/2: directions (forward = where the toes point, the longer end of the foot)")
    sign, knee_ratio = {}, {}
    for sid, text, sim_dir in STEPS:
        for attempt in range(3):
            ask(f"\n{text}\nHold it there.")
            if args.dry_run:
                fake_motion(servos, sid, sim_dir, zero)
            moved = read_angles(servos, samples=3)
            delta = {s: moved[s] - zero[s] for s in SERVO_IDS}
            if abs(delta[sid]) < 5:
                print(f"  Servo {sid} only moved {delta[sid]:+.1f} deg. Move the joint further and try again.")
                continue
            # Swinging a thigh may also turn that leg's knee servo (if it measures the shin against
            # the body), so the knee is left out of the "did the wrong servo move?" check here.
            rivals = {s: d for s, d in delta.items() if s not in (sid, KNEE_OF_THIGH.get(sid))}
            biggest = max(rivals, key=lambda s: abs(rivals[s]))
            if abs(rivals[biggest]) > 0.5 * abs(delta[sid]):
                print(f"  Servo {biggest} moved {rivals[biggest]:+.1f} deg along with servo {sid} "
                      f"({delta[sid]:+.1f} deg). Either another joint moved too or the servo IDs are "
                      f"swapped. Trying again.")
                continue
            sign[sid] = sim_dir * (1 if delta[sid] > 0 else -1)
            print(f"  servo {sid}: {delta[sid]:+.1f} deg -> sign {sign[sid]:+d}")
            if sid in KNEE_OF_THIGH:
                knee = KNEE_OF_THIGH[sid]
                knee_ratio[knee] = delta[knee] / delta[sid]
                print(f"  (knee servo {knee} moved {delta[knee]:+.1f} deg with it)")
            if args.dry_run:
                for s in SERVO_IDS:
                    servos[s].angle = zero[s]
            ask("Put the leg back in the straight zero pose.")
            break
        else:
            raise SystemExit(f"Could not calibrate servo {sid}. Nothing was saved.")

    # Thigh swing of t (sim) with a straight knee: thigh servo reads sign_t * t, knee servo reads
    # sign_k * f * t, where f = 1 if the knee servo measures the shin against the body, 0 if
    # against the thigh (as in the simulator). So f = ratio * sign_t * sign_k.
    follows = {}
    for thigh, knee in KNEE_OF_THIGH.items():
        f = knee_ratio[knee] * sign[thigh] * sign[knee]
        if abs(f) < 0.35:
            follows[knee] = 0
        elif abs(f - 1) < 0.35:
            follows[knee] = 1
        else:
            raise SystemExit(f"When the thigh (servo {thigh}) swung, knee servo {knee} turned "
                             f"{100 * f:.0f}% as much; expected about 0% or 100%. Re-run and keep the "
                             f"knee straight while swinging the thigh. Nothing was saved.")

    servo_cal = {}
    for sid, name in zip(SERVO_IDS, JOINTS):
        servo_cal[str(sid)] = {"joint": name, "zero_deg": round(zero[sid], 2), "sign": sign[sid],
                               "limits_deg": limits[sid]}
        if sid in follows:
            servo_cal[str(sid)]["follows_thigh"] = follows[sid]
    cal = {
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "supply_v": vin,
        "note": "servo_deg = zero_deg + sign * degrees(sim_angle); a knee with follows_thigh=1 "
                "gets sim thigh + knee angle",
        "servos": servo_cal,
    }
    with open(args.out, "w") as f:
        json.dump(cal, f, indent=2)

    print(f"\nSaved {args.out}\n")
    print("  servo  joint              zero   sign")
    for sid, name in zip(SERVO_IDS, JOINTS):
        print(f"  {sid:5d}  {name:16s} {zero[sid]:6.1f}  {sign[sid]:+4d}")
    for knee, f in follows.items():
        how = ("against the BODY: it turns with the thigh. walk.py converts for this"
               if f else "against the thigh, as in the simulator")
        print(f"  Knee servo {knee} measures the shin {how}.")

    stand = servo_to_sim({int(k): v for k, v in servo_cal.items()}, OLD_STAND_2023)
    print("\nYour 2023 standing pose (home_stand) in simulator angles "
          "(+ thigh/knee = foot backward, + hip = foot to Bobby's left):")
    print("  " + "  ".join(f"{sid}:{math.degrees(a):+6.1f}" for sid, a in zip(SERVO_IDS, stand)))
    print("  For comparison, stable_v1's average pose is thigh +13, knee -17 (hip about 0).")
    print("\nPaste this whole output back to Claude.")


if __name__ == "__main__":
    main()
