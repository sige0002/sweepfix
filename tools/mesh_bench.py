"""Independent OpenArm STL checks for every challenge. See docs/mesh.md."""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import subprocess
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree

import coal
import numpy as np
import scipy
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
DEMO = ROOT / "examples" / "openarm"
URDF = "assets/robot/openarm_v2.0/urdf/example/v2.urdf"
REVISION = "1717c4fa8948cb8156fb1eea48307f5634a269e2"
ASSETS_DIGEST = "14cc5061922133143ecbba2cb5d1ac4af654f839ca89525cf8d91dd9f8c41f4d"


def verify(condition, message):
    if not condition:
        raise ValueError(message)


def vector(text):
    return np.fromstring(text, sep=" ")


def origin(element):
    node = element.find("origin")
    if node is None:
        return np.eye(3), np.zeros(3)
    rotation = Rotation.from_euler("xyz", vector(node.get("rpy", "0 0 0")))
    return rotation.as_matrix(), vector(node.get("xyz", "0 0 0"))


def digest(base, paths):
    # Pin exactly the URDF and unique STLs used in the experiment.
    h = hashlib.sha256()
    for path in sorted(paths):
        h.update(path.relative_to(base).as_posix().encode() + b"\0")
        h.update(hashlib.sha256(path.read_bytes()).digest())
    return h.hexdigest()


@dataclass
class Mesh:
    link: str
    rotation: np.ndarray
    translation: np.ndarray
    bvh: object
    center: np.ndarray
    halfsize: np.ndarray


def geometry(base, tree, included, capsules):
    inputs = {base / URDF}
    entries = []
    for link in tree.findall("link"):
        name = link.get("name")
        if name not in included:
            continue
        for col in link.findall("collision"):
            mesh = col.find("geometry/mesh")
            rel = mesh.get("filename").removeprefix("package://openarm_description/")
            verify(
                rel.startswith("assets/") and ".." not in Path(rel).parts,
                "unexpected mesh path",
            )
            path = base / rel
            inputs.add(path)
            entries.append(
                (name, path, vector(mesh.get("scale", "1 1 1")), *origin(col))
            )
    verify(digest(base, inputs) == ASSETS_DIGEST, f"Use OpenArm revision {REVISION}")
    bodies, slacks = [], []
    for (name, path, scale, rot, pos), capsule in zip(entries, capsules, strict=True):
        # Load each instance independently. Left and right links reuse files
        # with different scales, including reflections.
        shape = coal.MeshLoader().load(str(path), scale)
        shape.computeLocalAABB()
        lo, hi = shape.aabb_local.min_, shape.aabb_local.max_
        bodies.append(Mesh(name, rot, pos, shape, (lo + hi) / 2, (hi - lo) / 2))
        verify(
            capsule["link"] == name, "capsule order differs from the collision elements"
        )
        # Verify the exported enclosure against the loaded collision vertices.
        vertex = shape.vertices() @ rot.T + pos
        a = np.asarray(capsule["a"])
        axis = np.asarray(capsule["b"]) - a
        t = np.clip((vertex - a) @ axis / max(1e-30, axis @ axis), 0, 1)
        radial = np.linalg.norm(vertex - a - np.outer(t, axis), axis=1)
        slacks.append(float(capsule["r"] - radial.max()))
    verify(min(slacks) >= 0, "a mesh vertex escaped its capsule")
    return bodies, {
        "upstreamRevision": REVISION,
        "assetsSha256": ASSETS_DIGEST,
        "distinctStls": len(inputs) - 1,
        "meshInstances": len(bodies),
        "mirroredInstances": sum(int(np.prod(item[2]) < 0) for item in entries),
        "triangles": sum(b.bvh.num_tris for b in bodies),
        "minVertexSlackMeters": round(min(slacks), 12),
    }


class Checker:
    """Use URDF frames independently of the JavaScript kinematics and capsule bounds."""

    def __init__(self, base, model, joint_names):
        tree = ElementTree.parse(base / URDF)
        links = {node.get("name") for node in tree.findall("link")}
        included = {
            link for link in links if "camera" not in link and "zed" not in link
        }
        self.chain = []
        observed = []
        self.limits = []
        for joint in tree.findall("joint"):
            parent = joint.find("parent").get("link")
            child = joint.find("child").get("link")
            if child not in included or parent not in included:
                continue
            name = joint.get("name")
            index, direction = None, None
            # Finger prismatic joints and their mimics remain at zero travel.
            if joint.get("type") != "fixed" and "finger_joint" not in name:
                verify(joint.get("type") == "revolute", "unexpected movable joint")
                index = len(observed)
                observed.append(name)
                direction = vector(joint.find("axis").get("xyz"))
                direction /= np.linalg.norm(direction)
                self.limits.append(
                    [
                        float(joint.find("limit").get(s))
                        for s in ("lower", "upper", "velocity")
                    ]
                )
            self.chain.append((parent, child, *origin(joint), index, direction))
        verify(observed == joint_names, "joint order changed")
        self.bodies, self.meta = geometry(base, tree, included, model["bodies"])
        ignored = {frozenset(pair) for pair in model["ignore"]}
        names = [b.link for b in self.bodies]
        self.pairs = np.asarray(
            [
                (i, j)
                for i, j in itertools.combinations(range(len(names)), 2)
                if names[i] != names[j]
                and frozenset((names[i], names[j])) not in ignored
            ]
        )
        self.meta.update(checkedPairs=len(self.pairs), ignoredLinkPairs=len(ignored))
        self.contact_request = coal.CollisionRequest()
        self.contact_request.security_margin = 0
        self.distance_request = coal.DistanceRequest()

    def poses(self, q):
        fk = {
            "world": (np.broadcast_to(np.eye(3), (len(q), 3, 3)), np.zeros((len(q), 3)))
        }
        for parent, child, r, p, k, axis in self.chain:
            rot, xyz = fk[parent]
            xyz = xyz + rot @ p
            rot = rot @ r
            if k is not None:
                rot = rot @ Rotation.from_rotvec(q[:, k, None] * axis).as_matrix()
            fk[child] = (rot, xyz)
        centers, extents, transforms = [], [], []
        for b in self.bodies:
            rot, xyz = fk[b.link]
            xyz = xyz + rot @ b.translation
            rot = rot @ b.rotation
            transforms.append((rot, xyz))
            centers.append(xyz + rot @ b.center)
            extents.append(np.abs(rot) @ b.halfsize)
        return np.array(centers), np.array(extents), transforms

    def check(self, q, margin):
        # AABB separation by more than margin on any world coordinate
        # eliminates that triangle pair. This broad phase uses no capsules.
        c, e, tf = self.poses(q)
        a, b = self.pairs.T
        possible = np.all(np.abs(c[a] - c[b]) <= e[a] + e[b] + margin + 1e-10, axis=2)
        collision, near = np.zeros(len(q), bool), np.zeros(len(q), bool)
        for index, sample in np.argwhere(possible):
            if collision[sample]:
                continue
            i, j = self.pairs[index]
            p1, v1 = tf[i]
            p2, v2 = tf[j]
            inputs = (
                self.bodies[i].bvh,
                coal.Transform3s(p1[sample], v1[sample]),
                self.bodies[j].bvh,
                coal.Transform3s(p2[sample], v2[sample]),
            )
            if coal.collide(*inputs, self.contact_request, coal.CollisionResult()):
                collision[sample] = near[sample] = True
            elif not near[sample]:
                d = coal.distance(*inputs, self.distance_request, coal.DistanceResult())
                verify(np.isfinite(d), "nonfinite mesh distance")
                near[sample] = d <= margin
        return collision, near

    def inspect(self, frames, samples, gaps, margin):
        t = np.array([f["t"] for f in frames])
        q = np.array([f["q"] for f in frames])
        lo, hi, v = np.asarray(self.limits).T
        verify(np.all((lo <= q) & (q <= hi)), "joint limit violation")
        verify(np.all(np.diff(t) > 0), "times must increase")
        verify(
            np.all(np.abs(np.diff(q, axis=0)) <= np.diff(t)[:, None] * v + 1e-12),
            "velocity cap violation",
        )
        sections = [np.linspace(x, y, samples)[:-1] for x, y in itertools.pairwise(q)]
        grid = np.vstack([*sections, q[-1]])
        verify(len(grid) == len(gaps), "inconsistent sample counts")
        mesh, near = self.check(grid, margin)
        contact = np.asarray(gaps) <= 0
        buffered = np.asarray(gaps) <= margin
        return {
            "paths": 1,
            "meshHitPaths": int(mesh.any()),
            "capsuleHitPaths": int(contact.any()),
            "meshMarginPaths": int(near.any()),
            "capsuleMarginPaths": int(buffered.any()),
            "meshEndpointHits": int(mesh[0]) + int(mesh[-1]),
            "capsuleEndpointHits": int(contact[0]) + int(contact[-1]),
            "samples": len(grid),
            "meshHits": int(mesh.sum()),
            "capsuleHits": int(contact.sum()),
            "capsuleOnly": int((contact & ~mesh).sum()),
            "meshOnly": int((mesh & ~contact).sum()),
            "meshWithinMargin": int(near.sum()),
            "capsuleWithinMargin": int(buffered.sum()),
            "capsuleOnlyAtMargin": int((buffered & ~near).sum()),
            "meshOnlyAtMargin": int((near & ~buffered).sum()),
        }, mesh


def benchmark(base):
    raw = subprocess.check_output(
        ["node", str(ROOT / "tools/check-mesh.js"), "--export"], cwd=ROOT, text=True
    )
    run = json.loads(raw)
    model = json.loads((DEMO / "model.json").read_text())
    cases = json.loads((DEMO / "challenges.json").read_text())
    checker = Checker(base, model, run["joints"])
    samples = run["samplesPerSegment"]
    options = run["options"]
    margin = options["margin"]
    result = {
        "libraries": {
            "coal": coal.__version__,
            "numpy": np.__version__,
            "scipy": scipy.__version__,
        },
        "geometry": checker.meta,
        "run": {k: v for k, v in run.items() if k not in ("joints", "outcomes")},
        "results": {},
    }
    tally = {k: {"original": Counter(), "repaired": Counter()} for k in [*cases, "all"]}
    detail = {
        k: {"midpointMisses": {}, "unrepaired": [], "insertedKnots": Counter()}
        for k in cases
    }
    verified = []
    expected = [(k, i) for k, v in cases.items() for i in range(len(v))]
    for (group, index), outcome in zip(expected, run["outcomes"], strict=True):
        verify(
            group == outcome["group"] and index == outcome["index"],
            "case order changed",
        )
        case = cases[group][index]
        path = [{"t": 0, "q": case["q0"]}, {"t": run["duration"], "q": case["q1"]}]
        before, mask = checker.inspect(path, samples, outcome["originalGaps"], margin)
        if mask.any() and not mask[samples // 2]:
            detail[group]["midpointMisses"][str(index)] = {
                "capsuleGapMeters": round(outcome["originalGaps"][samples // 2], 9),
                "meshHitIndices": np.flatnonzero(mask).tolist(),
            }
        for key in [group, "all"]:
            tally[key]["original"].update(before)
        if outcome["status"] != "repaired":
            detail[group]["unrepaired"].append(index)
            continue
        frames = outcome["frames"]
        verified.append(outcome["verification"])
        verify(frames[0] == path[0] and frames[-1] == path[-1], "changed endpoint")
        detail[group]["insertedKnots"][str(len(frames) - 2)] += 1
        for frame in frames:
            t = frame["t"] / run["duration"]
            direct = (1 - t) * np.array(case["q0"]) + t * np.array(case["q1"])
            verify(
                np.max(np.abs(direct - frame["q"])) <= options["maxDelta"] + 1e-12,
                "excessive deviation",
            )
        after, _ = checker.inspect(frames, samples, outcome["repairedGaps"], margin)
        for key in [group, "all"]:
            tally[key]["repaired"].update(after)
    result["results"] = tally
    result["caseDetails"] = detail
    if verified:
        result["repairedExtrema"] = {
            "maxChangeRadians": round(max(v["delta"] for v in verified), 9),
            "maxVelocityFraction": round(
                max(v["velocityFraction"] for v in verified), 9
            ),
            "minLowerBoundMeters": round(min(v["lowerBound"] for v in verified), 9),
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "source", type=Path, help="pinned openarm_description source folder"
    )
    parser.add_argument("--out", type=Path, help="optional new JSON file")
    args = parser.parse_args()
    text = json.dumps(benchmark(args.source), indent=2, allow_nan=False)
    if args.out is not None:
        with args.out.open("x", encoding="utf-8") as stream:
            print(text, file=stream)
    print(text)


if __name__ == "__main__":
    main()
