"""Bobby the biped in PyBullet: model loading, sine-wave gait, and gait evaluation.

What this fixes compared with the 2023 hill climber (legacy/2023/):
  * Motors are capped at the LX-16A's real torque and speed. The old code passed no force,
    so PyBullet's huge default let the robot fling itself around.
  * The four-bar linkages are closed once, from the model's own geometry, instead of eight
    hand-typed (and duplicated) constraints.
  * Every trial starts from the same saved snapshot (positions and velocities), so trials
    don't leak momentum into each other.
  * Time is simulated seconds, so a gait frequency means the same thing on the real robot.
  * Fitness is forward (+x) progress, minus penalties for falling and drifting sideways.
"""
from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pybullet as p
import pybullet_data
from pybullet_utils import bullet_client

ASSETS = Path(__file__).resolve().parent / "assets"
URDF_PATH = ASSETS / "bobby.urdf"
CAD_MASS_KG = 0.8218  # sum of the link masses in bobby.urdf

# Actuated joints in servo order: IDs 11, 12, 13 (left leg) and 21, 22, 23 (right leg).
ACTUATED = ("left_hip", "left_leg_top", "left_leg_bottom",
            "right_hip", "right_leg_top", "right_leg_bottom")
SERVO_IDS = (11, 12, 13, 21, 22, 23)
ROLL_JOINTS = {"left_hip", "right_hip"}  # rotate about x, so they mirror between the legs

# Hiwonder LX-16A at 6 V: 17 kg*cm stall torque, 0.19 s per 60 degrees.
SERVO_TORQUE = 1.667  # N*m
SERVO_SPEED = 5.5     # rad/s

# Closed kinematic loops that URDF can't express: (parent link, child link, point on the
# child in its own link frame). Link Mid's front end rides on the knee axis, and Link
# Bottom's lower end pins to the foot, which keeps each foot parallel to the hips.
LOOPS = (
    ("left_leg_top", "left_mid_link", (0.03581, 0.0, 0.0)),
    ("left_feet", "left_bottom_link", (0.0, 0.0, -0.095)),
    ("right_leg_top", "right_mid_link", (0.03581, 0.0, 0.0)),
    ("right_feet", "right_bottom_link", (0.0, 0.0, -0.095)),
)


class GaitSpace:
    """Maps a flat parameter vector to the six servo targets (radians).

        theta_j(t) = a_j + b_j*sin(w*t + c_j) + d_j*sin(2*w*t + e_j),   w = 2*pi*freq

    symmetric=True searches only the left leg. The right leg plays the mirror image half a
    period later (pitch joints copy the angle, the hip roll flips sign). That halves the
    search space and rules out lopsided gaits. symmetric=False searches all six joints.
    """

    def __init__(self, symmetric: bool = True, clamp: float = 0.9):
        self.symmetric = symmetric
        self.clamp = clamp  # rad; hard limit on any target, roughly the servos' safe window
        self.joints = ACTUATED[:3] if symmetric else ACTUATED
        lo, hi, wrap, names = [0.3], [1.5], [False], ["freq_hz"]
        for j in self.joints:
            roll = j in ROLL_JOINTS
            a, b, d = (0.25, 0.25, 0.10) if roll else (0.6, 0.5, 0.25)
            lo += [-a, 0.0, 0.0, 0.0, 0.0]
            hi += [a, b, 2 * math.pi, d, 2 * math.pi]
            wrap += [False, False, True, False, True]
            names += [f"{j}.{k}" for k in "abcde"]
        self.lower, self.upper = np.array(lo), np.array(hi)
        self.wrap, self.names = np.array(wrap), names

    @property
    def size(self) -> int:
        return len(self.lower)

    def random(self, rng: np.random.Generator) -> np.ndarray:
        return rng.uniform(self.lower, self.upper)

    def clip(self, x: np.ndarray) -> np.ndarray:
        x = np.array(x, dtype=float)
        span = self.upper - self.lower
        w = self.wrap
        x[w] = self.lower[w] + np.mod(x[w] - self.lower[w], span[w])
        x[~w] = np.clip(x[~w], self.lower[~w], self.upper[~w])
        return x

    def targets(self, x: np.ndarray, t: float) -> np.ndarray:
        """Joint targets (rad) at time t (s), in ACTUATED order."""
        w = 2 * math.pi * x[0]
        coef = np.asarray(x[1:]).reshape(-1, 5)

        def wave(k: int, tt: float) -> float:
            a, b, c, d, e = coef[k]
            return a + b * math.sin(w * tt + c) + d * math.sin(2 * w * tt + e)

        if self.symmetric:
            half = 0.5 / x[0]
            q = [wave(k, t) for k in range(3)] + [wave(k, t + half) for k in range(3)]
            q[3] = -q[3]  # right hip roll mirrors the left
        else:
            q = [wave(k, t) for k in range(6)]
        return np.clip(q, -self.clamp, self.clamp)

    def to_dict(self, x: np.ndarray) -> dict:
        coef = np.asarray(x[1:]).reshape(-1, 5)
        return {
            "symmetric": self.symmetric,
            "clamp_rad": self.clamp,
            "freq_hz": float(x[0]),
            "joints": {j: dict(zip("abcde", map(float, coef[k]))) for k, j in enumerate(self.joints)},
        }

    @staticmethod
    def from_dict(d: dict) -> tuple["GaitSpace", np.ndarray]:
        space = GaitSpace(symmetric=d["symmetric"], clamp=d.get("clamp_rad", 0.9))
        x = [d["freq_hz"]]
        for j in space.joints:
            x += [d["joints"][j][k] for k in "abcde"]
        return space, np.array(x, dtype=float)


@dataclass
class SimConfig:
    dt: float = 1 / 240          # physics step (s)
    control_hz: float = 60.0     # how often servo targets are updated
    settle_s: float = 1.0        # let the robot settle once at start, then snapshot
    ramp_s: float = 0.5          # blend from the standing pose into the gait
    duration_s: float = 10.0     # gait time per trial
    friction: float = 0.8        # foot/ground friction
    position_gain: float = 0.5   # stiffness of the simulated servo position loop
    latency_s: float = 0.03      # delay between computing a target and the servo acting on it
    total_mass_kg: float | None = None  # real weighed mass; None keeps the CAD masses
    push_n: float = 0.0          # randomized trials: peak sideways/forward shove on the body (N)
    fall_height: float = 0.20    # body centre of mass below this (m) counts as a fall
    fall_tilt_deg: float = 45.0  # body tilted more than this counts as a fall
    drift_weight: float = 0.5    # penalty per metre of sideways drift
    tilt_weight: float = 0.0     # penalty per degree of average body tilt (wobble)
    fall_penalty: float = 1.0    # penalty (m) for falling


class BobbySim:
    def __init__(self, gui: bool = False, cfg: SimConfig | None = None, fixed_base: bool = False):
        self.cfg = cfg or SimConfig()
        self.gui = gui
        pb = self.pb = bullet_client.BulletClient(p.GUI if gui else p.DIRECT)
        if gui:
            pb.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        pb.setGravity(0, 0, -9.81)
        pb.setTimeStep(self.cfg.dt)
        # numSolverIterations=50 keeps the linkages closed within ~0.03 mm.
        # deterministicOverlappingPairs=1 is required for saveState/restoreState to replay
        # exactly: without it a trial's result depends on which trial ran before it, and the
        # hill climber ends up keeping lucky runs.
        pb.setPhysicsEngineParameter(numSolverIterations=50, deterministicOverlappingPairs=1)
        self.plane = pb.loadURDF("plane.urdf")
        # No URDF_USE_INERTIA_FROM_FILE: the file's inertia tensors are zero, so PyBullet
        # must estimate them from the collision shapes.
        self.robot = pb.loadURDF(str(URDF_PATH), [0, 0, 0.002], [0, 0, 0, 1], useFixedBase=fixed_base)
        n = pb.getNumJoints(self.robot)
        self.joint = {pb.getJointInfo(self.robot, i)[1].decode(): i for i in range(n)}
        self.act = [self.joint[name] for name in ACTUATED]
        passive = [i for name, i in self.joint.items() if name not in ACTUATED]
        # PyBullet puts a velocity motor on every joint; switch them off on the linkage joints.
        pb.setJointMotorControlArray(self.robot, passive, p.VELOCITY_CONTROL, forces=[0.0] * len(passive))
        self._close_loops()
        self.links = [-1] + list(range(n))
        mass_fix = (self.cfg.total_mass_kg / CAD_MASS_KG) if self.cfg.total_mass_kg else 1.0
        self.nominal_mass = {i: pb.getDynamicsInfo(self.robot, i)[0] * mass_fix for i in self.links}
        self.torque_scale = 1.0
        self.position_gain = self.cfg.position_gain
        self.latency_s = self.cfg.latency_s
        self.push = None
        self.set_physics()
        self.command(np.zeros(6))
        for _ in range(int(self.cfg.settle_s / self.cfg.dt)):
            pb.stepSimulation()
        self.snapshot = pb.saveState()

    # ---------------------------------------------------------------- setup helpers
    def _com_frame_point(self, link: int, world_point) -> tuple:
        s = self.pb.getLinkState(self.robot, link, computeForwardKinematics=True)
        inv_pos, inv_orn = self.pb.invertTransform(s[0], s[1])
        return self.pb.multiplyTransforms(inv_pos, inv_orn, world_point, [0, 0, 0, 1])[0]

    def _close_loops(self) -> None:
        pb = self.pb
        for parent_name, child_name, point in LOOPS:
            parent, child = self.joint[parent_name], self.joint[child_name]
            s = pb.getLinkState(self.robot, child, computeForwardKinematics=True)
            world_pt = pb.multiplyTransforms(s[4], s[5], point, [0, 0, 0, 1])[0]
            # createConstraint wants pivots relative to each link's centre-of-mass frame.
            pb.createConstraint(self.robot, parent, self.robot, child, p.JOINT_POINT2POINT, [0, 0, 0],
                                self._com_frame_point(parent, world_pt), self._com_frame_point(child, world_pt))

    def set_physics(self, friction: float | None = None, mass_scale: float = 1.0, torque_scale: float = 1.0,
                    position_gain: float | None = None, latency_s: float | None = None) -> None:
        """Set ground friction, scale every link's mass, and set servo strength, stiffness and delay."""
        mu = self.cfg.friction if friction is None else friction
        self.pb.changeDynamics(self.plane, -1, lateralFriction=1.0)
        for i in self.links:
            self.pb.changeDynamics(self.robot, i, lateralFriction=mu, mass=self.nominal_mass[i] * mass_scale)
        self.torque_scale = torque_scale
        self.position_gain = self.cfg.position_gain if position_gain is None else position_gain
        self.latency_s = self.cfg.latency_s if latency_s is None else latency_s
        self.push = None

    def randomize(self, rng: np.random.Generator, duration: float) -> dict:
        """Domain randomization: vary the physics so gaits don't overfit the model.

        Covers what we can't measure well: floor grip, weight, servo strength, how stiffly the
        servos hold position, command delay on the serial bus, and (if push_n > 0) one shove.
        """
        r = dict(friction=rng.uniform(0.5, 1.0), mass_scale=rng.uniform(0.9, 1.1),
                 torque_scale=rng.uniform(0.8, 1.0), position_gain=rng.uniform(0.3, 0.8),
                 latency_s=rng.uniform(0.01, 0.05))
        self.set_physics(**r)
        if self.cfg.push_n > 0 and duration > 2:
            angle = rng.uniform(0, 2 * math.pi)
            force = rng.uniform(0.3, 1.0) * self.cfg.push_n
            self.push = (rng.uniform(1.0, duration - 1.0), 0.2, [force * math.cos(angle), force * math.sin(angle), 0.0])
            r["push"] = {"at_s": self.push[0], "force_n": self.push[2][:2]}
        return r

    # ---------------------------------------------------------------- running
    def command(self, q: np.ndarray) -> None:
        for idx, target in zip(self.act, q):
            self.pb.setJointMotorControl2(self.robot, idx, p.POSITION_CONTROL, targetPosition=float(target),
                                          force=SERVO_TORQUE * self.torque_scale, maxVelocity=SERVO_SPEED,
                                          positionGain=self.position_gain)

    def body_pose(self) -> tuple[np.ndarray, float]:
        """Body centre-of-mass position and its tilt from vertical (degrees)."""
        pos, orn = self.pb.getBasePositionAndOrientation(self.robot)
        up_z = self.pb.getMatrixFromQuaternion(orn)[8]
        return np.array(pos), math.degrees(math.acos(max(-1.0, min(1.0, up_z))))

    def follow_camera(self) -> None:
        pos, _ = self.body_pose()
        self.pb.resetDebugVisualizerCamera(cameraDistance=0.9, cameraYaw=45, cameraPitch=-20,
                                           cameraTargetPosition=[pos[0], pos[1], 0.15])

    def evaluate(self, space: GaitSpace, x: np.ndarray, rng: np.random.Generator | None = None,
                 duration: float | None = None, realtime: bool = False) -> dict:
        """Run one trial of gait x and score it. Pass rng to randomize the physics."""
        cfg, pb = self.cfg, self.pb
        duration = cfg.duration_s if duration is None else duration
        pb.restoreState(self.snapshot)
        physics = self.randomize(rng, duration) if rng is not None else (self.set_physics() or {})
        # restoreState doesn't reset motor targets. Re-issue the snapshot's standing pose, or the
        # servos hold the previous trial's last target until the first delayed command arrives.
        self.command(np.zeros(6))
        every = max(1, round(1 / (cfg.control_hz * cfg.dt)))
        delay = round(self.latency_s / cfg.dt)
        ramp_steps = int(cfg.ramp_s / cfg.dt)
        total = ramp_steps + int(duration / cfg.dt)
        q_start = space.targets(x, 0.0)
        pending: deque = deque()  # (step at which the servos receive it, targets)
        start = None
        energy, tilt_sum, tilt_n, fell, t_fall = 0.0, 0.0, 0, False, None

        for k in range(total):
            if k % every == 0:
                if k < ramp_steps:
                    q = (k / ramp_steps) * q_start  # blend from the standing pose (all zeros)
                else:
                    q = space.targets(x, (k - ramp_steps) * cfg.dt)
                pending.append((k + delay, q))
                pos, tilt = self.body_pose()
                if not np.all(np.isfinite(pos)):
                    return {"fitness": -1e9, "fell": True, "error": "simulation blew up"}
                if pos[2] < cfg.fall_height or tilt > cfg.fall_tilt_deg:
                    fell, t_fall = True, max(0.0, (k - ramp_steps) * cfg.dt)
                    break
                if k >= ramp_steps:
                    tilt_sum, tilt_n = tilt_sum + tilt, tilt_n + 1
            while pending and pending[0][0] <= k:
                self.command(pending.popleft()[1])
            if k == ramp_steps:
                start = self.body_pose()[0]
            if self.push is not None:
                at, length, force = self.push
                t = (k - ramp_steps) * cfg.dt
                if at <= t < at + length:
                    pos, _ = pb.getBasePositionAndOrientation(self.robot)
                    pb.applyExternalForce(self.robot, -1, force, pos, p.WORLD_FRAME)
            pb.stepSimulation()
            if k >= ramp_steps:  # mechanical work done by the servos, every physics step
                for _, vel, _, torque in pb.getJointStates(self.robot, self.act):
                    energy += abs(vel * torque) * cfg.dt
            if realtime:
                if k % 8 == 0:
                    self.follow_camera()
                time.sleep(cfg.dt)

        end = self.body_pose()[0]
        if start is None:  # fell during the ramp
            start = end
        dx, dy = float(end[0] - start[0]), float(end[1] - start[1])
        walked = t_fall if fell else duration
        # A fall costs between fall_penalty (immediate) and half of it (right at the end), so
        # staying up longer always scores better. Without that, every early random gait
        # scores the same and the climber only learns to fall forward further.
        penalty = cfg.fall_penalty * (1.0 - 0.5 * walked / duration) if fell else 0.0
        mean_tilt = tilt_sum / tilt_n if tilt_n else 0.0
        fitness = dx - cfg.drift_weight * abs(dy) - cfg.tilt_weight * mean_tilt - penalty
        return {
            "fitness": fitness,
            "dx_m": dx,
            "dy_m": dy,
            "speed_m_s": dx / walked if walked > 0 else 0.0,
            "fell": fell,
            "fall_time_s": t_fall,
            "mean_tilt_deg": mean_tilt,
            "energy_j": energy,
            "physics": physics,
        }

    def close(self) -> None:
        self.pb.disconnect()
