"""Shared helpers for running Bobby's real servos from the Le Potato.

Plain Python 3.9+ plus pyserial (no numpy), so it runs on the robot as-is. Copy the whole
robot/ folder over. Servo library: the bundled lx16a.py (PyLX-16A by Ethan Lipson, MIT licence,
see LICENSE-PyLX-16A), the same version the 2023 code used, so its API is known.

Angles:
  * sim angle (radians): 0 = the model's zero pose (legs straight down and parallel).
    Positive hip = foot swings to Bobby's LEFT; positive thigh/knee = foot swings BACKWARD
    (towards the heel). "Forward" is where the toes point (the longer end of the foot).
    The sim knee angle is the shin measured against the THIGH.
  * servo angle (degrees, 0..240): what the LX-16A reads and takes.
  calibration.json links them: servo_deg = zero_deg + sign * degrees(sim_angle). If calibration
  found that a knee servo measures the shin against the BODY instead (it turns when only the
  thigh swings), that knee has "follows_thigh": 1 and its servo gets thigh + knee.
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

JOINTS = ("left_hip", "left_leg_top", "left_leg_bottom", "right_hip", "right_leg_top", "right_leg_bottom")
SERVO_IDS = (11, 12, 13, 21, 22, 23)
HERE = Path(__file__).resolve().parent
DEFAULT_CALIBRATION = HERE / "calibration.json"


# ---------------------------------------------------------------- servo connection
class FakeServo:
    """Stands in for an LX-16A in --dry-run mode: moves instantly, never overheats."""

    def __init__(self, id_: int, disable_torque: bool = False):
        self.id_ = id_
        self.angle = 120.0
        self.torque = not disable_torque

    def move(self, angle: float, time: int = 0, relative: bool = False, wait: bool = False) -> None:
        if not self.torque:  # the real library refuses too
            raise RuntimeError(f"Servo {self.id_}: torque must be enabled to move")
        if not 0 <= angle <= 240:
            raise ValueError(f"Servo {self.id_}: angle {angle} outside 0..240")
        self.angle = angle

    def get_physical_angle(self) -> float:
        return self.angle

    def get_temp(self) -> int:
        return 35

    def get_vin(self) -> int:
        return 7400

    def get_angle_limits(self, poll_hardware: bool = False) -> tuple:
        return 0.0, 240.0

    def enable_torque(self) -> None:
        self.torque = True

    def disable_torque(self) -> None:
        self.torque = False


def connect(port: str, dry_run: bool = False, torque: bool = True) -> dict:
    """Open the serial bus and return {servo_id: servo}. torque=False leaves the legs limp."""
    if dry_run:
        return {sid: FakeServo(sid, disable_torque=not torque) for sid in SERVO_IDS}
    from lx16a import LX16A  # the bundled copy, next to this file
    LX16A.initialize(port, 0.1)
    servos = {}
    for sid in SERVO_IDS:
        try:
            servos[sid] = LX16A(sid, disable_torque=not torque)
        except Exception as e:  # ServoTimeoutError and friends
            raise SystemExit(f"Servo {sid} is not responding ({e}). Check power and wiring.")
    return servos


def read_angles(servos: dict, samples: int = 1) -> dict:
    """Servo angles in degrees, averaged over a few readings."""
    out = {}
    for sid, s in servos.items():
        vals = [s.get_physical_angle() for _ in range(samples)]
        out[sid] = sum(vals) / len(vals)
    return out


def health(servos: dict) -> tuple[int, float]:
    """(hottest servo temperature in C, lowest supply voltage in V)."""
    temps = [s.get_temp() for s in servos.values()]
    vins = [s.get_vin() / 1000 for s in servos.values()]
    return max(temps), min(vins)


# ---------------------------------------------------------------- calibration
def load_calibration(path: Path = DEFAULT_CALIBRATION) -> dict:
    if not Path(path).exists():
        raise SystemExit(f"No calibration at {path}. Run calibrate.py first.")
    cal = json.loads(Path(path).read_text())
    return {int(k): v for k, v in cal["servos"].items()}


def sim_to_servo(cal: dict, q: list) -> dict:
    """Six sim angles (rad, JOINTS order) -> {servo_id: degrees}."""
    out = {}
    for i, sid in enumerate(SERVO_IDS):
        a = q[i]
        if cal[sid].get("follows_thigh"):  # knee servo sees the shin against the body
            a += q[i - 1]                  # JOINTS order: hip, thigh, knee per leg
        out[sid] = cal[sid]["zero_deg"] + cal[sid]["sign"] * math.degrees(a)
    return out


def servo_to_sim(cal: dict, deg: dict) -> list:
    q = [math.radians((deg[sid] - cal[sid]["zero_deg"]) * cal[sid]["sign"]) for sid in SERVO_IDS]
    for i, sid in enumerate(SERVO_IDS):
        if cal[sid].get("follows_thigh"):
            q[i] -= q[i - 1]
    return q


# ---------------------------------------------------------------- gait
def load_gait(path: Path) -> dict:
    d = json.loads(Path(path).read_text())
    return d.get("params", d)  # train.py writes {"params": {...}, ...}


def gait_targets(params: dict, t: float) -> list:
    """Same formula as sim/bobby_sim.py GaitSpace.targets: six sim angles (rad) at time t (s)."""
    w = 2 * math.pi * params["freq_hz"]
    joints = params["joints"]

    def wave(name: str, tt: float) -> float:
        c = joints[name]
        return c["a"] + c["b"] * math.sin(w * tt + c["c"]) + c["d"] * math.sin(2 * w * tt + c["e"])

    if params["symmetric"]:
        half = 0.5 / params["freq_hz"]
        left = JOINTS[:3]
        q = [wave(j, t) for j in left] + [wave(j, t + half) for j in left]
        q[3] = -q[3]  # right hip roll mirrors the left
    else:
        q = [wave(j, t) for j in JOINTS]
    clamp = params.get("clamp_rad", 0.9)
    return [max(-clamp, min(clamp, v)) for v in q]


def wait_until(deadline: float) -> None:
    left = deadline - time.monotonic()
    if left > 0:
        time.sleep(left)
