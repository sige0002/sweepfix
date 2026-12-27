"""Compare fixed-time OpenArm repairs with OMPL RRTConnect. See docs/ompl.md."""

import argparse
import json
import subprocess
import sys
from contextlib import contextmanager
from importlib.metadata import version
from math import dist
from pathlib import Path
from statistics import fmean, median

SEEDS = (104729, 1337, 66557)
RANGE = 1.4
MOTION_BUDGET = 4096
METRICS = (
    "jointRad",
    "wristMm",
    "lengthRad",
    "knots",
    "bends",
    "peakRad",
    "maxSpeedFraction",
)


@contextmanager
def oracle():
    """Use one Node process so every motion sees exactly the same JS checker."""
    command = ["node", str(Path(__file__).with_name("ompl-oracle.js"))]
    with subprocess.Popen(
        command, text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE
    ) as proc:

        def ask(*args):
            print(json.dumps(args, allow_nan=False), file=proc.stdin, flush=True)
            reply = proc.stdout.readline()
            if not reply:
                raise RuntimeError(f"Validation failed for {args[:3]}")
            return json.loads(reply)

        yield ask
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("The collision checker exited with an error")


def plan(ask, spec, q0, q1, reduced):
    from ompl import base as ob
    from ompl import geometric as og

    axes = spec["axes"]
    duration = spec["T"]
    delta = spec["options"]["maxDelta"]
    length = dist(q0, q1)
    # Search in scaled progress plus deviations. OMPL interpolation in these
    # coordinates is also linear interpolation in (time, physical joints).
    indices = [i for i in range(len(axes)) if not reduced or q0[i] != q1[i]]
    n = len(indices) + 1

    def decode(state):
        s = state[0] / length
        if s == 0 or s == 1:
            q = list(q0 if s == 0 else q1)
        else:
            q = [a + (b - a) * s for a, b in zip(q0, q1)]
        for j, i in enumerate(indices, 1):
            q[i] += state[j]
        return s * duration, q

    def valid(q):
        return all(a["min"] <= v <= a["max"] for a, v in zip(axes, q))

    calls = 0

    class Edges(ob.MotionValidator):
        def checkMotion(self, a, b):
            nonlocal calls
            calls += 1
            t, q = decode(a)
            u, r = decode(b)
            # RRTConnect checks edges in forward order on both trees.
            return (
                u > t
                and valid(q)
                and valid(r)
                and all(
                    abs(v - w) <= (u - t) * axis["velocity"]
                    for axis, v, w in zip(axes, q, r)
                )
                and ask("edge", q, r)
            )

    def point(state):
        _, q = decode(state)
        return valid(q) and ask("pose", q)

    space = ob.RealVectorStateSpace(n)
    bounds = ob.RealVectorBounds(n)
    bounds.setLow(-delta)
    bounds.setHigh(delta)
    bounds.setLow(0, 0)
    bounds.setHigh(0, length)
    space.setBounds(bounds)
    si = ob.SpaceInformation(space)
    si.setStateValidityChecker(point)
    motions = Edges(si)
    si.setMotionValidator(motions)
    si.setup()
    start, goal = space.allocState(), space.allocState()
    for i in range(n):
        start[i] = goal[i] = 0
    goal[0] = length
    problem = ob.ProblemDefinition(si)
    problem.setStartAndGoalStates(start, goal)
    planner = og.RRTConnect(si)
    planner.setProblemDefinition(problem)
    planner.setRange(RANGE)
    planner.setup()
    status = planner.solve(
        ob.PlannerTerminationCondition(lambda: calls >= MOTION_BUDGET)
    )
    if status.getStatus() != ob.PlannerStatus.EXACT_SOLUTION:
        return None
    path = problem.getSolutionPath()
    helper = og.PathSimplifier(si)
    helper.reduceVertices(path, 20, 5, 1.0)
    helper.ropeShortcutPath(path, 0.25, 0.1)
    helper.partialShortcutPath(path, 80, 24, 1.0)
    helper.reduceVertices(path, 20, 5, 1.0)
    return [decode(s) for s in path.getStates()]


def cases(spec):
    for group, batch in spec["cases"].items():
        for index, row in enumerate(batch):
            yield (group, index), row


def trial(seed, mode):
    from ompl import util as ou

    ou.RNG.setSeed(seed)
    ou.setLogLevel(ou.LOG_NONE)
    outcomes = []
    with oracle() as ask:
        spec = ask("spec")
        for key, row in cases(spec):
            path = plan(ask, spec, **row, reduced=mode == "reduced")
            outcomes.append(ask("ompl", *key, path) if path else {})
    return outcomes


def extra_scores(ask, keys, filename):
    rows = {}
    for line in filename.read_text().splitlines():
        entry = json.loads(line)
        key = entry["group"], entry["index"]
        if type(key[1]) is not int or key not in keys or key in rows:
            raise ValueError(f"Unexpected or duplicate case {key}")
        frames = entry["frames"]
        rows[key] = None if frames is None else ask("external", *key, frames)
    if rows.keys() != set(keys):
        raise ValueError("Supply every case once. Use null frames for failures.")
    return [rows[k] for k in keys]


def aggregate(values, reference=None):
    valid = [v for v in values if v is not None]
    result = {"attempted": len(values), "passed": len(valid)}
    if not valid:
        return result
    for name, fn in (("mean", fmean), ("median", median)):
        result[name] = {k: round(fn(v[k] for v in valid), 7) for k in METRICS}
    if reference is not None:
        pairs = [(a, b) for a, b in zip(reference, values, strict=True) if a and b]
        result["paired"] = len(pairs)
        result["sweepfixLower"] = {
            k: sum(a[k] < b[k] - 1e-10 for a, b in pairs) for k in METRICS
        }
    return result


def benchmark(args):
    with oracle() as ask:
        spec = ask("spec")
        keys = [key for key, _ in cases(spec)]
        sweep = [ask("sweep", *key) for key in keys]
        tracked = [ask("track", *key) for key in keys]
        plans = {"sweepfix": [sweep], "tracked": [tracked]}
        if args.external:
            plans["external"] = [extra_scores(ask, keys, args.external)]
    run = {
        k: spec[k] for k in ("modelSha256", "inputSha256", "options", "T", "samples")
    }
    runs = []
    if not args.skip_ompl:
        run.update(
            ompl=version("ompl"),
            seeds=SEEDS,
            plannerRange=RANGE,
            motionBudget=MOTION_BUDGET,
        )
        portfolio = [[] for _ in keys]
        wrists = [None] * len(keys)
        for mode in ("full", "reduced"):
            for seed in SEEDS:
                # OMPL seeds the shared generator before allocating samplers.
                # Start a fresh process per run. Use the fixed file order.
                cmd = [sys.executable, __file__, "--trial", str(seed), mode]
                rows = json.loads(subprocess.check_output(cmd))
                misses = [key for key, row in zip(keys, rows, strict=True) if not row]
                meta = {"mode": mode, "seed": seed, "misses": misses}
                for stage in ("simplified", "contracted"):
                    scores = [r.get(stage) for r in rows]
                    plans.setdefault(f"{mode}_{stage}", []).append(scores)
                    meta[stage] = aggregate(scores).get("mean")
                    for i, score in enumerate(scores):
                        if score is None:
                            continue
                        portfolio[i].append(score)
                        if (args.best_wrist or args.browser) and (
                            wrists[i] is None
                            or score["wristMm"] < wrists[i]["metrics"]["wristMm"]
                        ):
                            wrists[i] = {
                                "seed": seed,
                                "mode": mode,
                                "stage": stage,
                                "metrics": score,
                                "frames": rows[i]["frames"][stage],
                            }
                runs.append(meta)
        for name, key in (
            ("bestJoint", "jointRad"),
            ("bestWrist", "wristMm"),
            ("shortest", "lengthRad"),
        ):
            plans[name] = [
                [min(pool, key=lambda x: x[key], default=None) for pool in portfolio]
            ]

        if args.browser:
            bundle = {}
            for (group, index), winner in zip(keys, wrists, strict=True):
                entries = bundle.setdefault(group, [])
                if len(entries) != index or not winner:
                    raise ValueError("The browser comparison requires all paths")
                # Original endpoints are already in challenges.json.
                entries.append(winner["frames"][1:-1])
            args.browser.write_text(
                json.dumps(bundle, allow_nan=False, separators=(",", ":")) + "\n"
            )

        if args.best_wrist:
            with args.best_wrist.open("w") as file:
                for (group, index), winner in zip(keys, wrists, strict=True):
                    print(
                        json.dumps(
                            {
                                "group": group,
                                "index": index,
                                **(winner or {"frames": None}),
                            }
                        ),
                        file=file,
                    )

    def summarize(indices):
        summary = {}
        for name, batches in plans.items():
            values = [batch[i] for batch in batches for i in indices]
            reference = [sweep[i] for i in indices] * len(batches)
            summary[name] = aggregate(values, None if name == "sweepfix" else reference)
            if name not in ("sweepfix", "tracked"):
                paired = [
                    (a, b)
                    for a, b in zip(
                        [tracked[i] for i in indices] * len(batches),
                        values,
                        strict=True,
                    )
                    if a and b
                ]
                summary[name]["trackedLower"] = {
                    k: sum(a[k] < b[k] - 1e-10 for a, b in paired) for k in METRICS
                }
        return summary

    if args.rows:
        with args.rows.open("w") as file:
            for i, (group, index) in enumerate(keys):
                metrics = {
                    name: [batch[i] for batch in batches]
                    for name, batches in plans.items()
                }
                print(
                    json.dumps({"group": group, "index": index, "metrics": metrics}),
                    file=file,
                )
    return {
        "run": run,
        "trials": runs,
        "all": summarize(range(len(keys))),
        "development": summarize(
            [i for i, (_, index) in enumerate(keys) if index % 5 != 4]
        ),
        "reserved": summarize(
            [i for i, (_, index) in enumerate(keys) if index % 5 == 4]
        ),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="Write the summary to a JSON file")
    parser.add_argument(
        "--rows", type=Path, help="Save per-case metrics in JSON Lines format"
    )
    parser.add_argument(
        "--external", type=Path, help="Score another planner's JSON Lines output"
    )
    parser.add_argument(
        "--skip-ompl",
        action="store_true",
        help="Only score SweepFix and any external paths",
    )
    parser.add_argument(
        "--best-wrist",
        type=Path,
        help="Export the OMPL paths with the smallest wrist RMS as JSON Lines",
    )
    parser.add_argument(
        "--browser",
        type=Path,
        help="Export best wrist paths to the browser example JSON",
    )
    parser.add_argument("--trial", nargs=2, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if (args.best_wrist or args.browser) and args.skip_ompl:
        parser.error("--best-wrist and --browser require OMPL")
    if args.trial:
        seed, mode = args.trial
        print(json.dumps(trial(int(seed), mode)))
        return
    text = json.dumps(benchmark(args), indent=2, allow_nan=False)
    if args.out:
        args.out.write_text(text + "\n")
    else:
        print(text)


if __name__ == "__main__":
    main()
