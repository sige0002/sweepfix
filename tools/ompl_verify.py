"""Independent FK and STL comparison for two full OpenArm JSON Lines exports."""

import argparse
import json
from pathlib import Path

import numpy as np
from mesh_bench import DEMO, Checker, verify
from scipy.spatial.transform import Rotation


def wrists(checker, joints):
    """URDF link origins before applying each STL's collision placement."""
    fk = {"world": (np.eye(3), np.zeros(3))}
    for parent, child, r, p, index, axis in checker.chain:
        R, x = fk[parent]
        x = x + R @ p
        R = R @ r
        if index is not None:
            R = R @ Rotation.from_rotvec(joints[:, index, None] * axis).as_matrix()
        fk[child] = R, x
    return np.stack(
        [fk["openarm_left_ee_base_link"][1], fk["openarm_right_ee_base_link"][1]],
        axis=1,
    )


def load(filename, expected):
    paths = {}
    for line in filename.read_text().splitlines():
        row = json.loads(line)
        key = row["group"], row["index"]
        verify(key not in paths and type(key[1]) is int, "duplicate or invalid key")
        paths[key] = row["frames"]
    verify(paths.keys() == expected.keys(), "the export must include every challenge")
    return paths


def evaluate(checker, frames, q0, q1, reference, mesh_samples):
    verify(frames is not None, "this paired comparison requires a path for every case")
    knots = np.asarray([f["t"] for f in frames])
    q = np.asarray([f["q"] for f in frames])
    lo, hi, velocity = np.asarray(checker.limits).T
    verify(
        knots[0] == 0 and knots[-1] == 1.5 and np.all(np.diff(knots) > 0),
        "timestamps changed",
    )
    verify(np.array_equal(q[0], q0) and np.array_equal(q[-1], q1), "endpoints changed")
    verify(np.all((lo <= q) & (q <= hi)), "joint outside URDF limits")
    verify(
        np.all(abs(np.diff(q, axis=0)) <= velocity * np.diff(knots)[:, None] + 1e-12),
        "speed exceeded",
    )
    verify(
        np.all(abs(q - q0 - (q1 - q0) * knots[:, None] / 1.5) <= 0.5 + 1e-12),
        "trajectory deviation exceeded",
    )
    grid = np.linspace(0, 1.5, 1025)
    sampled = np.stack([np.interp(grid, knots, a) for a in q.T], axis=1)
    d2 = np.sum((wrists(checker, sampled) - reference) ** 2, axis=2)
    metrics = [1000 * np.sqrt(d2[::8].mean()), 1000 * np.sqrt(d2.mean())]
    if mesh_samples:
        hits, near = checker.check(
            sampled[::8] if mesh_samples == 129 else sampled, 0.005
        )
        metrics.extend([hits.sum(), near.sum()])
    return metrics


def summarize(keys, rows, mesh_samples):
    values = np.asarray(rows)
    result = {}
    for i, count in enumerate([129, 1025]):
        a, b = values[:, :, i].T
        result[f"wristRmsMm{count}"] = {
            "paths": len(a),
            "trackedMean": round(float(a.mean()), 8),
            "omplMean": round(float(b.mean()), 8),
            "trackedLower": int((a < b).sum()),
            "omplLower": int((b < a).sum()),
            "maxTracked": round(float(a.max()), 8),
            "maxOmpl": round(float(b.max()), 8),
        }
    if mesh_samples:
        result["mesh"] = {
            "samplesPerPath": mesh_samples,
            "samplesPerMethod": len(keys) * mesh_samples,
        }
        for i, name in enumerate(["tracked", "ompl"]):
            c = values[:, i, 2:]
            result["mesh"][name] = {
                "contacts": int(c[:, 0].sum()),
                "within5mm": int(c[:, 1].sum()),
                "pathsWithin5mm": int((c[:, 1] > 0).sum()),
            }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="pinned openarm_description source")
    parser.add_argument("tracked", type=Path, help="SweepFix tracked path export")
    parser.add_argument("ompl", type=Path, help="OMPL best wrist path export")
    parser.add_argument(
        "--mesh-samples",
        type=int,
        choices=[0, 129, 1025],
        default=1025,
        help="uniform STL samples per path, 0 for FK only",
    )
    args = parser.parse_args()
    spec = json.loads((DEMO / "model.json").read_text())
    cases = json.loads((DEMO / "challenges.json").read_text())
    expected = {
        (g, i): case for g, batch in cases.items() for i, case in enumerate(batch)
    }
    names = [a["name"] for a in spec["joints"] if a["type"] != "fixed"]
    checker = Checker(args.source, spec, names)
    files = [load(path, expected) for path in [args.tracked, args.ompl]]
    rows = {}
    for key, case in expected.items():
        a, b = np.asarray(case["q0"]), np.asarray(case["q1"])
        ref = wrists(checker, np.linspace(a, b, 1025))
        rows[key] = [
            evaluate(checker, f[key], a, b, ref, args.mesh_samples) for f in files
        ]
    result = {"model": checker.meta}
    for name, keys in [
        ("all", list(rows)),
        ("development", [k for k in rows if k[1] % 5 != 4]),
        ("reserved", [k for k in rows if k[1] % 5 == 4]),
    ]:
        result[name] = summarize(keys, [rows[k] for k in keys], args.mesh_samples)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
