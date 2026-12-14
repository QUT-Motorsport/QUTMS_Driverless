#!/usr/bin/env python3
"""step up fake cones until each algorithm fails

ros2 run track_eval ramp.py --algos corridor+mppi,centreline+pp --jobs 4
ros2 run track_eval ramp.py --axis plausibility --level 3 --algos corridor+pp
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import threading
import time

from ament_index_python.packages import get_package_prefix, get_package_share_path


def eval_binary():
    return str(Path(get_package_prefix("track_eval")) / "lib" / "track_eval" / "eval")


def all_tracks():
    d = get_package_share_path("vehicle_dynamics_sim") / "tracks"
    return sorted(p.stem for p in d.glob("*.csv"))


class Ramp:
    def __init__(self, a):
        self.a = a
        self.lock = threading.Lock()
        self.out = Path(a.out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.runs = open(self.out / "runs.jsonl", "a")
        self.threads = max(1, (os.cpu_count() or 4) // a.jobs)

    def eval(self, algo, track, step, seed, time_limit, clean=False):
        a = self.a
        level, plaus = (step, a.plausibility) if a.axis == "quantity" else (a.level, step)
        if clean:
            level = 0
        cmd = [
            eval_binary(),
            "--algo",
            algo,
            "--track",
            track,
            "--level",
            str(level),
            "--mix",
            a.mix,
            "--plausibility",
            str(plaus),
            "--seed",
            str(seed),
            "--laps",
            str(a.laps),
            "--time-limit",
            str(time_limit),
            "--set",
            f"threads={self.threads}",
        ]
        for s in a.set:
            cmd += ["--set", s]
        p = subprocess.run(cmd, capture_output=True, text=True)
        try:
            r = json.loads(p.stdout.strip().splitlines()[-1])
        except (IndexError, ValueError):
            r = {"algo": algo, "track": track, "outcome": "error", "laps": [], "error": (p.stdout + p.stderr)[-300:]}
        r["step"] = step
        with self.lock:
            self.runs.write(json.dumps(r) + "\n")
            self.runs.flush()
        return r

    def chain(self, algo, track):
        a = self.a
        clean = self.eval(algo, track, 0.0, 1, a.time_limit, clean=True)
        if clean["outcome"] != "ok" or not clean["laps"]:
            self.log(f"{algo:28} {track:26} fails clean: {clean['outcome']}")
            return {"algo": algo, "track": track, "score": None, "why": "clean " + clean["outcome"], "clean": None}
        ref = statistics.mean(clean["laps"])
        limit = a.laps * ref * a.slow + 20
        passed, why = None, "passed all"
        for step in a.steps:
            results = [self.eval(algo, track, step, seed, limit) for seed in range(1, a.seeds + 1)]
            bad = [r for r in results if r["outcome"] != "ok"]
            slow = [r for r in results if r["outcome"] == "ok" and max(r["laps"]) > a.slow * ref]
            if bad or slow:
                r = (bad or slow)[0]
                why = (r["outcome"] if bad else f"slow {max(r['laps']):.1f} s") + f" at {step:g} (seed {r['seed']})"
                break
            passed = step
        self.log(f"{algo:28} {track:26} clean {ref:6.2f} s  passed {passed if passed is not None else '-':>4}  {why}")
        return {"algo": algo, "track": track, "score": passed, "why": why, "clean": ref}

    def log(self, s):
        with self.lock:
            print(s, flush=True)


def table(results, algos, tracks, a):
    unit = "level" if a.axis == "quantity" else "plausibility"
    lines = [
        f"Highest {unit} passed ({a.axis}, mix {a.mix if a.axis == 'quantity' else 'decoys'}, "
        f"{a.seeds} seeds, {a.laps} laps, slower than {a.slow:g}x clean fails)",
        "",
    ]
    short = [t.replace("trackdrive_", "") for t in tracks]
    lines.append("| algorithm | median | " + " | ".join(short) + " |")
    lines.append("|---|---|" + "---|" * len(tracks))
    by = {(r["algo"], r["track"]): r for r in results}
    for algo in algos:
        cells, scores = [], []
        for t in tracks:
            r = by.get((algo, t))
            if not r or r["score"] is None:
                cells.append("fail" if r and r["clean"] is None else "-")
                scores.append(0)
            else:
                cells.append(f"{r['score']:g}")
                scores.append(r["score"])
        lines.append(f"| {algo} | {statistics.median(scores):g} | " + " | ".join(cells) + " |")
    lines += ["", "First failure:", ""]
    for algo in algos:
        for t in tracks:
            r = by.get((algo, t))
            if r:
                lines.append(f"- {algo} on {t}: {r['why']}" + (f", clean lap {r['clean']:.2f} s" if r["clean"] else ""))
    return "\n".join(lines)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--algos", default="corridor+pp,centreline+pp,corridor+mppi,centreline+mppi")
    p.add_argument("--tracks", default="all", help="comma separated, or all of vehicle_dynamics_sim/tracks")
    p.add_argument("--axis", choices=["quantity", "plausibility"], default="quantity")
    p.add_argument("--mix", default="all", help="all, or one of false_cones swapped clusters isolated patterns decoys")
    p.add_argument("--steps", default=None, help="comma separated; default 0.5..8 levels, or 0..1 plausibility")
    p.add_argument("--level", type=float, default=3, help="decoy level held while plausibility ramps")
    p.add_argument("--plausibility", type=float, default=0.5, help="decoy plausibility held while quantity ramps")
    p.add_argument("--seeds", type=int, default=3)
    p.add_argument("--laps", type=int, default=2)
    p.add_argument("--slow", type=float, default=1.5, help="a lap this many times the clean one fails")
    p.add_argument("--time-limit", type=float, default=120)
    p.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) // 4))
    p.add_argument("--set", action="append", default=[], help="name=value for every algorithm")
    p.add_argument("--out", default=f"track_eval_{time.strftime('%Y%m%d_%H%M%S')}")
    a = p.parse_args()
    if a.axis == "plausibility":
        a.mix = "decoys"
    default = "0.5,1,2,3,4,6,8" if a.axis == "quantity" else "0,0.2,0.4,0.6,0.8,1"
    a.steps = [float(s) for s in (a.steps or default).split(",")]
    algos = a.algos.split(",")
    tracks = all_tracks() if a.tracks == "all" else a.tracks.split(",")

    ramp = Ramp(a)
    print(f"{len(algos)} algorithms x {len(tracks)} tracks, {a.jobs} at once, results in {ramp.out}", flush=True)
    t0 = time.time()
    with ThreadPoolExecutor(a.jobs) as pool:
        futures = [pool.submit(ramp.chain, algo, t) for algo in algos for t in tracks]
        results = [f.result() for f in futures]
    summary = table(results, algos, tracks, a)
    (ramp.out / "summary.md").write_text(summary + "\n")
    print("\n" + summary)
    print(f"\n{(time.time() - t0) / 60:.1f} min", file=sys.stderr)


if __name__ == "__main__":
    main()
