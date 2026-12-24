"""Run the two assignments of each PushPairs case with a fresh policy per goal."""
import argparse
import copy
import csv
import hashlib
import importlib.util
import json
import math
import os
import sys
import time
from pathlib import Path
from collections import Counter
from concurrent.futures import ProcessPoolExecutor

for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"

from sim import World

ROOT = Path(__file__).resolve().parent
SUITES = json.loads((ROOT / "scenes/manifest.json").read_text())
BUDGET = 10.0
COLUMNS = [
    "policy",
    "suite",
    "pair",
    "goal",
    "result",
    "steps",
    "cpu_seconds",
    "final_sha256",
]


def digest(x):
    return hashlib.sha256(
        json.dumps(x, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()


def load_suite(name):
    data = (ROOT / "scenes" / f"{name}.json").read_bytes()
    if hashlib.sha256(data).hexdigest() != SUITES[name]["sha256"]:
        raise ValueError("Changed suite file: " + name)
    return json.loads(data)


def load_policy(path):
    if not path.is_file():
        raise FileNotFoundError(
            f"{path} missing. For reference policies run python build.py first."
        )
    spec = importlib.util.spec_from_file_location("pushpairs_controller", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod.Policy


def run_episode(factory, obs):
    w = World(obs)
    start = time.process_time()
    policy = factory()
    cpu = time.process_time() - start
    moves = []
    result = "horizon"
    while w.k < obs["limit"] and not w.success():
        obs_t = copy.deepcopy(w.obs())
        start = time.process_time()
        a = tuple(map(float, policy.act(obs_t)))
        cpu += time.process_time() - start
        if cpu > BUDGET:
            result = "cpu"
            break
        if len(a) != 2 or not math.isfinite(math.hypot(*a)):
            raise ValueError("Expected a finite 2-vector")
        w.step(a)
        moves.append(a)
    if w.success():
        result = "success"
    return (
        dict(result=result, steps=w.k, cpu_seconds=cpu, final_sha256=digest(w.obs())),
        moves,
    )


def pair(job):
    path, label, name, row, save = job
    factory = load_policy(path)
    outcomes = []
    for i, obs in enumerate(row["obs"]):
        stats, moves = run_episode(factory, obs)
        r = dict(policy=label, suite=name, pair=row["id"], goal=i, **stats)
        if save:
            dest = save / f"{name}_{row['id']}_{i}.json"
            dest.write_text(
                json.dumps(dict(**r, initial=obs, actions=moves), separators=(",", ":"))
            )
        outcomes.append(r)
    return outcomes


def verify(path):
    record = json.loads(path.read_text())
    w = World(record["initial"])
    for a in record["actions"]:
        if w.success() or w.k >= w.scene["limit"]:
            raise ValueError("Extra commands after termination")
        w.step(a)
    if (
        digest(w.obs()) != record["final_sha256"]
        or record["steps"] != w.k
        or w.success() != (record["result"] == "success")
        or record["result"] not in ("success", "horizon", "cpu")
        or (record["result"] == "horizon" and w.k != w.scene["limit"])
    ):
        raise ValueError(f"Replay mismatch in {path}")
    print(path.name, "verified", w.k, record["result"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--suite", choices=[*SUITES, "all"], default="reorder")
    p.add_argument(
        "--policy",
        default="astra",
        help="astra, blocked, or path to a trusted policy.py",
    )
    p.add_argument("--id", help="only this pair, e.g. shuffle3-005")
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--out", type=Path, help="write one row per episode")
    p.add_argument("--save", type=Path, help="write action traces in this directory")
    p.add_argument(
        "--verify",
        nargs="+",
        type=Path,
        help="replay saved commands instead of planning",
    )
    args = p.parse_args()
    if args.verify:
        for file in args.verify:
            verify(file)
        return
    if args.jobs < 1:
        p.error("--jobs must be positive")
    if args.policy in ("astra", "blocked"):
        path = ROOT / "build" / args.policy / "policy.py"
        label = args.policy
    else:
        path = Path(args.policy).resolve()
        label = path.stem
    if not path.is_file():
        p.error(f"Cannot find {path}. Run python build.py for reference policies.")
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)
    jobs = [
        (path, label, name, row, args.save)
        for name in (list(SUITES) if args.suite == "all" else [args.suite])
        for row in load_suite(name)
        if args.id is None or row["id"] == args.id
    ]
    if not jobs:
        p.error("Pair not found in selected suite")
    pool = ProcessPoolExecutor(args.jobs) if args.jobs > 1 else None
    stats = {}
    output = None
    try:
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            output = args.out.open("w", newline="")
            writer = csv.DictWriter(output, fieldnames=COLUMNS)
            writer.writeheader()
        for i, rows in enumerate((pool.map if pool else map)(pair, jobs), 1):
            s = stats.setdefault(rows[0]["suite"], Counter())
            n = sum(r["result"] == "success" for r in rows)
            s.update(
                both=int(n == 2),
                solved=n,
                pairs=1,
                cpu=sum(r["result"] == "cpu" for r in rows),
            )
            if output:
                writer.writerows(rows)
                output.flush()
            if args.id:
                for r in rows:
                    print(
                        r["pair"],
                        r["goal"],
                        r["result"],
                        r["steps"],
                        "steps",
                        round(r["cpu_seconds"], 3),
                        "CPU s",
                    )
            elif i % 20 == 0:
                print(f"{i}/{len(jobs)} pairs", file=sys.stderr, flush=True)
    finally:
        if pool:
            pool.shutdown(cancel_futures=True)
        if output:
            output.close()
    for name, s in stats.items():
        print(
            f"{name}: both goals {s['both']}/{s['pairs']} | episodes {s['solved']}/{2*s['pairs']} | CPU timeouts {s['cpu']}"
        )


if __name__ == "__main__":
    main()
