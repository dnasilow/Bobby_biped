"""Teach Bobby to walk with parallel hill climbers.

Each worker process runs its own hill climber: start from the best of a few random gaits,
then repeatedly nudge 1-3 parameters and keep the change if the gait scores at least as well.
The best gait from all workers is checked under randomized physics and saved to runs/<time>/.

    python sim/train.py                                  # --goal stable (default): survive first
    python sim/train.py --goal fast                      # nominal physics, just go far
    python sim/train.py --mass 0.95                      # use Bobby's weighed mass (kg)
    python sim/train.py --init runs/<time>/best.json     # continue from an earlier gait

--goal stable scores every gait as its average over 5 fixed conditions: nominal physics plus
4 variations of friction, weight, servo strength/stiffness/delay, each with one random shove.
Falls cost double and body tilt is penalized. The winner is then tested on 20 conditions it
never saw during training.
"""
from __future__ import annotations

import argparse
import csv
import json
import multiprocessing as mp
import os
import time
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

import numpy as np

from bobby_sim import BobbySim, GaitSpace, SimConfig

ROOT = Path(__file__).resolve().parent.parent
SCENARIO_SEED = 1000   # training conditions
HOLDOUT_SEED = 50000   # conditions the final check uses, never seen in training


def climb(job: dict) -> dict:
    rng = np.random.default_rng(job["seed"])
    sim = BobbySim(cfg=SimConfig(**job["cfg"]))
    if job["init"]:
        space, best = GaitSpace.from_dict(job["init"])
    else:
        space, best = GaitSpace(symmetric=job["symmetric"]), None

    # Every candidate faces the same fixed conditions: nominal physics, plus (when randomizing)
    # `trials` randomized variations, each with its own shove. Fresh random draws per candidate
    # made the score noisy, and a lucky draw set a bar that honest candidates couldn't beat.
    conditions = [None] + ([SCENARIO_SEED + i for i in range(job["trials"])] if job["randomize"] else [])

    def score(x: np.ndarray) -> float:
        return float(np.mean([sim.evaluate(space, x, rng=None if s is None else np.random.default_rng(s))["fitness"]
                              for s in conditions]))

    tag = f"[worker {job['worker']}]"
    if best is None:
        starts = [space.random(rng) for _ in range(job["random_starts"])]
        scores = [score(x) for x in starts]
        best, best_f = starts[int(np.argmax(scores))], max(scores)
    else:
        best_f = score(best)
    print(f"{tag} start fitness {best_f:+.3f}", flush=True)

    span = space.upper - space.lower
    history = []
    t0 = time.time()
    for it in range(1, job["iters"] + 1):
        cand = best.copy()  # a new array: rejected mutations can never touch `best`
        idx = rng.choice(space.size, size=int(rng.integers(1, 4)), replace=False)
        cand[idx] += rng.normal(0.0, job["sigma"], size=len(idx)) * span[idx]
        cand = space.clip(cand)
        f = score(cand)
        if f >= best_f:
            if f > best_f + 1e-4:
                print(f"{tag} iter {it:5d}  fitness {f:+.3f}  ({time.time() - t0:.0f}s)", flush=True)
            best, best_f = cand, f
        history.append(best_f)
    sim.close()
    return {"worker": job["worker"], "seed": job["seed"], "fitness": best_f,
            "params": space.to_dict(best), "history": history}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iters", type=int, default=1500, help="hill-climb steps per worker")
    ap.add_argument("--workers", type=int, default=max(1, min(8, (os.cpu_count() or 2) // 2)))
    ap.add_argument("--duration", type=float, default=10.0, help="simulated seconds per trial")
    ap.add_argument("--random-starts", type=int, default=20, help="random gaits tried before climbing")
    ap.add_argument("--sigma", type=float, default=0.05, help="mutation size, as a fraction of each range")
    ap.add_argument("--goal", choices=["stable", "fast"], default="stable",
                    help="stable: randomized physics + shoves + tilt penalty (default); fast: nominal physics")
    ap.add_argument("--randomize", action="store_true", help="with --goal fast: randomize physics too")
    ap.add_argument("--trials", type=int, default=4, help="randomized conditions per score, on top of nominal")
    ap.add_argument("--push", type=float, default=1.0, help="--goal stable: peak shove force in newtons")
    ap.add_argument("--mass", type=float, help="Bobby's weighed mass in kg (default: CAD mass 0.82 kg)")
    ap.add_argument("--free", action="store_true", help="search all 6 joints instead of a mirrored gait")
    ap.add_argument("--init", type=Path, help="start every worker from this best.json")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    stable = args.goal == "stable"
    cfg = SimConfig(duration_s=args.duration, total_mass_kg=args.mass, push_n=args.push if stable else 0.0,
                    tilt_weight=0.05 if stable else 0.0, fall_penalty=2.0 if stable else 1.0)
    randomize = stable or args.randomize
    init = json.loads(args.init.read_text())["params"] if args.init else None
    jobs = [{"worker": w, "seed": args.seed * 1000 + w, "cfg": asdict(cfg), "iters": args.iters,
             "random_starts": args.random_starts, "sigma": args.sigma, "randomize": randomize,
             "trials": args.trials, "symmetric": not args.free, "init": init}
            for w in range(args.workers)]

    t0 = time.time()
    if args.workers == 1:
        results = [climb(jobs[0])]
    else:
        with mp.get_context("spawn").Pool(args.workers) as pool:
            results = pool.map(climb, jobs)
    best = max(results, key=lambda r: r["fitness"])

    # Re-check the winner: nominal physics, then 20 randomized conditions (with shoves) that
    # training never used. This is the honest estimate of how sturdy the gait is.
    space, x = GaitSpace.from_dict(best["params"])
    sim = BobbySim(cfg=SimConfig(**{**asdict(cfg), "push_n": args.push}))
    nominal = sim.evaluate(space, x)
    robust = [sim.evaluate(space, x, rng=np.random.default_rng(HOLDOUT_SEED + i)) for i in range(20)]
    sim.close()

    out = ROOT / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S")
    out.mkdir(parents=True)
    summary = {
        "fitness": best["fitness"],
        "nominal": nominal,
        "randomized": {
            "falls": sum(r["fell"] for r in robust),
            "mean_dx_m": float(np.mean([r["dx_m"] for r in robust])),
            "min_dx_m": float(np.min([r["dx_m"] for r in robust])),
        },
        "params": best["params"],
        "args": {k: (str(v) if isinstance(v, Path) else v) for k, v in vars(args).items()},
        "sim_config": asdict(cfg),
        "workers": [{"worker": r["worker"], "seed": r["seed"], "fitness": r["fitness"]} for r in results],
        "minutes": round((time.time() - t0) / 60, 1),
    }
    (out / "best.json").write_text(json.dumps(summary, indent=2))
    with open(out / "history.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["iteration"] + [f"worker_{r['worker']}" for r in results])
        for i, row in enumerate(zip(*[r["history"] for r in results]), start=1):
            w.writerow([i, *(f"{v:.4f}" for v in row)])

    print(f"\nBest fitness {best['fitness']:+.3f} from worker {best['worker']}")
    print(f"Nominal run: {nominal['dx_m']:+.3f} m forward in {args.duration:.0f} s "
          f"({nominal['speed_m_s'] * 100:.1f} cm/s), fell={nominal['fell']}, "
          f"average tilt {nominal.get('mean_tilt_deg', 0):.1f} deg")
    r = summary["randomized"]
    print(f"20 unseen randomized conditions with shoves: falls={r['falls']}/20, "
          f"forward mean {r['mean_dx_m']:+.3f} m, worst {r['min_dx_m']:+.3f} m")
    print(f"Saved {out / 'best.json'}  ({summary['minutes']} min)")
    print(f"Watch it:  python sim/replay.py {out.relative_to(ROOT) / 'best.json'}")


if __name__ == "__main__":
    main()
