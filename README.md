# Bobby

Simulation training of Bobby the bipedal robot, and the code that plays the learned gait on
the real one.

Bobby is a 37 cm, 0.8 kg biped built in Columbia's Robotics Studio (spring 2023):
a Libre Computer "Le Potato" board driving six Hiwonder LX-16A bus servos, three per leg.
No other sensors: only the servos' own angle readback.

**Status (November 2026):** a gait trained for stability walks in the simulator. The
calibration and walking scripts for the real robot are ready and pass dry runs with fake
servos, but haven't run on Bobby yet.

| Servo ID | Joint (sim name)                       | Moves                     |
|----------|----------------------------------------|---------------------------|
| 11 / 21  | `left_hip` / `right_hip`               | hip roll (sideways sway)  |
| 12 / 22  | `left_leg_top` / `right_leg_top`       | thigh pitch               |
| 13 / 23  | `left_leg_bottom` / `right_leg_bottom` | knee pitch                |

Each leg also has passive four-bar linkages that keep the foot parallel to the hips.

## Layout

```
sim/                  runs on your PC
  assets/bobby.urdf   robot model (fixed copy of the 2023 Myrobot.urdf) + meshes/
  bobby_sim.py        PyBullet model, sine-wave gait, gait scoring
  train.py            parallel hill climber that learns a gait
  replay.py           watch a learned gait
  view.py             pose the robot with sliders
robot/                copy this folder to the Le Potato
  calibrate.py        match servo angles to simulator angles (writes calibration.json)
  walk.py             play a learned gait on the real robot, safely
  bobby.py            shared helpers; lx16a.py = bundled PyLX-16A servo library
  gaits/              learned gaits ready for the robot (stable_v1.json)
runs/                 training results, one folder per run (not in git)
legacy/2023/          the original 2023 files, untouched
```

`robot/calibration.json` is made on the robot by `calibrate.py` and is not in git: it belongs
to one physical build and must be redone if a servo horn is re-mounted.

## Setup on the PC (Windows)

PyBullet has no prebuilt Windows packages, so pip compiles it. That needs Visual Studio's
"Desktop development with C++" workload and takes about 10 minutes. Tested with Python 3.13.

```powershell
git clone https://github.com/dnasilow/Bobby_biped.git
cd Bobby_biped
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
```

On Linux or macOS use `.venv/bin/python`; pip may find a prebuilt PyBullet there, and
otherwise compiles it with the system C++ compiler.

## Learning a gait in the simulator

```powershell
.venv\Scripts\python sim\train.py                          # goal "stable" (default), 8 workers
.venv\Scripts\python sim\train.py --mass 0.95              # once Bobby is weighed (kg)
.venv\Scripts\python sim\train.py --init runs\<time>\best.json   # keep improving a gait
.venv\Scripts\python sim\train.py --goal fast              # later: speed over robustness
.venv\Scripts\python sim\replay.py runs\<time>\best.json   # watch it
.venv\Scripts\python sim\view.py                           # pose the robot with sliders
```

**The gait.** Every servo follows `a + b*sin(w*t + c) + d*sin(2*w*t + e)` with one shared
frequency. By default only the left leg is searched and the right leg mirrors it half a
period later (`--free` searches all six). Targets are clamped to +/-0.9 rad.

**The score.** Forward progress along +x over 10 s, minus 0.5 x sideways drift, minus a fall
penalty (body below 20 cm or tilted past 45 degrees) that shrinks the longer Bobby stays up.
With `--goal stable` each gait is scored as its **average over 5 fixed conditions**: nominal
physics plus 4 variations of floor grip, weight (+/-10%), servo strength (80-100%), servo
stiffness and servo command delay (10-50 ms), each with one random shove of up to 1 N. Falls
cost double and average body tilt is penalized. Every candidate faces the same 5 conditions, so
scores are comparable; the winner is then tested on **20 conditions it never saw**, which is
the number to trust. Bobby standing still survives every 1 N shove and falls from about 2 N,
so 1 N is a fair test.

Trials are repeatable: the same gait and seed always give the same score. That needs PyBullet's
`deterministicOverlappingPairs` and re-commanding the standing pose after each restore;
without them a trial's result depended on the previous trial and the climber kept lucky runs.

## Running on the real Bobby

1. **Get `robot/` onto the Le Potato**, either by copying it from the PC:
   `scp -r robot <user>@<le-potato-address>:~/bobby`
   or by cloning the repo on the Le Potato and working in `Bobby_biped/robot`
   (then `git pull` fetches new gaits):
   `git clone https://github.com/dnasilow/Bobby_biped.git`
   It already contains the current best gait, `gaits/stable_v1.json`. It needs Python 3.9+ and
   pyserial (`pip3 install -r requirements.txt` inside `robot/`), and uses the bundled
   `lx16a.py` (the PyLX-16A version the 2023 code used). If opening `/dev/ttyUSB0` says
   "Permission denied", run `sudo usermod -aG dialout $USER` and log in again.
2. **Calibrate once** (battery on, servos stay limp): `python3 calibrate.py`. You pose both legs
   straight down, then swing each joint in a named direction. It also finds out whether each
   knee servo measures the shin against the thigh (as in the simulator) or against the body,
   and `walk.py` converts if needed. Re-run it if you re-mount a servo horn.
3. **Stand test:** `python3 walk.py --stand`, holding Bobby upright with its feet on the floor.
   It should end up standing straight, legs vertical.
4. **Air test:** hold Bobby up with its feet off the floor and run
   `python3 walk.py gaits/stable_v1.json --amplitude 0.3 --speed 0.5`. Compare with
   `sim\replay.py robot\gaits\stable_v1.json` on the PC: both feet should sway sideways together,
   and the legs should never hit a mechanical stop or each other.
5. **First steps, small and slow:** the same command with Bobby on the floor, a hand ready to
   catch. Then `--amplitude 0.6`, then the gait as trained (no flags).
6. **Record what happens:** `python3 walk.py gaits/stable_v1.json --log walk.csv` logs
   commanded vs measured servo angles. That tells us how closely the servos follow, which is
   the main thing to match in the simulator.

### Current best gait: `robot/gaits/stable_v1.json`

0.94 steps/s, small motions (hip sway about +/-2 deg, thigh +/-5 deg, knee +/-20 deg). In the
simulator it walks 0.70 m in 10 s with 1.8 deg average body tilt. On 20 unseen conditions it
falls 5 times without shoves and 10 times with them, mostly after forward/backward shoves:
Bobby's 9.6 cm feet make front-to-back balance the weak axis, and a gait with no sensors
can't react to a push. Treat it as a first real-world test, not a finished gait.

`walk.py` refuses targets outside each servo's stored limits, switches each servo on holding
where it already is (so nothing jumps), checks temperature (stops at 65 C) and supply voltage
(stops below 5.5 V) every second, and on Ctrl+C or any error returns Bobby to the straight stand.

## What was wrong with the 2023 simulation

1. **The hill climber never kept its best gait.** `best_para = motion_para` stored a reference,
   so every rejected mutation also changed the "best". It was effectively a random walk; two
   different "best" gaits in the notebook report the exact same distance.
2. **Unlimited motor torque.** No force was passed to `setJointMotorControl2`, so PyBullet used
   its very large default instead of the LX-16A's 1.67 N*m. A 0.8 kg robot could catapult itself.
3. **The body's centre of mass was at foot level.** The CAD value was relative to the mesh,
   which sits 0.30 m above the link frame, so the robot behaved like a bottom-weighted toy.
4. **Wrong score.** Straight-line distance from the origin including height, in any
   direction: falling, sliding or bouncing all counted as walking.
5. **Wrong time base.** 2000 steps at 1/240 s is 8.3 s, but speed was divided by 20 s, and the
   gait clock (0.01 per step) didn't match real time.
6. **Leaky resets and duplicated constraints.** Body velocity wasn't reset between trials, the
   four linkage constraints were each created twice, and trials weren't repeatable.
7. **Targets beyond the servos.** Offsets and amplitudes allowed angles up to about 5 rad.
8. **On the robot,** the 2023 loop advanced its clock by 0.1 per pass regardless of real time,
   so the gait's speed depended on serial delays. `walk.py` runs on a real clock.

## Still to do

- **Weigh Bobby** with the battery and train with `--mass`.
- **Battery:** `calibrate.py` prints the supply voltage; LX-16A torque and speed depend on it.
- **Photos** (front and side) to confirm the build matches the CAD, including which way is forward.
- **Match the servo model** to the logged real-robot angles (`walk.py --log`). Today the servo
  stiffness and delay are guessed ranges, and those guesses alone cause a quarter of the falls.
- **More training conditions** (`--trials 12`): with 4 the gait partly fits those 4.
- **A better optimizer** (CMA-ES) instead of the hill climber, for more gait per CPU hour.
- **Feedback from the servo encoders** (or a cheap IMU later) so Bobby can react to pushes.

## Credits

- Bobby was designed and built in Columbia University's Robotics Studio, spring 2023.
- `robot/lx16a.py` is [PyLX-16A](https://github.com/ethanlipson/PyLX-16A) by Ethan Lipson,
  MIT licence (`robot/LICENSE-PyLX-16A`); a copy of the original folder is in
  `legacy/2023/hardware/PyLX-16A/`.
- Physics by [PyBullet](https://pybullet.org).

## Licence

MIT, see [LICENSE](LICENSE). The bundled PyLX-16A files (`robot/lx16a.py` and
`legacy/2023/hardware/PyLX-16A/`) keep their own MIT licence and copyright notice.
