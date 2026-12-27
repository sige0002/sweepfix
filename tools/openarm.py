"""Prepare OpenArm v2 geometry locally from enactic/openarm_description.

Usage: python tools/openarm.py SOURCE_DIRECTORY
SOURCE_DIRECTORY holds an Apache-2.0 OpenArm checkout (assets/) at REF.
Trimesh, pycollada, fast-simplification, numpy and scipy are required.
"""

from __future__ import annotations

import base64
import itertools
import json
import sys
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

REF = "1717c4fa8948cb8156fb1eea48307f5634a269e2"
OUT = Path(__file__).resolve().parents[1] / "examples/openarm"
ROOT = Path(sys.argv[1])
NAME = "assets/robot/openarm_v2.0/urdf/example/v2.urdf"


def vec(s):
    return [float(t) for t in s.split()]


def capsule(x):
    """Enclose vertices, hence triangles, in a single convex capsule."""
    best = None
    for d in np.vstack([np.eye(3), np.linalg.eigh(np.cov(x.T))[1].T]):
        a = np.cross(d, np.eye(3)[np.argmin(abs(d))])
        a /= np.linalg.norm(a)
        basis = np.column_stack([d, a, np.cross(d,a)])
        p = x @ basis
        m = (p.min(axis=0)+p.max(axis=0))/2
        p -= m
        radial = np.sum(p[:,1:]**2,axis=1)
        for factor in (1.0,1.02,1.05,1.1,1.2,1.4):
            r = factor*np.sqrt(radial.max())+1e-9
            z = np.sqrt(r*r-radial)
            lo,hi = min(p[:,0]+z),max(p[:,0]-z)
            if lo>hi:
                lo=hi=(lo+hi)/2
            score = r*r*(hi-lo+4*r/3)
            if best is None or score < best[0]:
                best=score,(m+[lo,0,0]) @ basis.T,(m+[hi,0,0]) @ basis.T,r
    _,a,b,r = best
    t = np.clip((x-a) @ (b-a) / max(1e-30,np.sum((b-a)**2)),0,1)
    assert np.linalg.norm((x-a)-np.outer(t,b-a),axis=1).max()<=r+1e-9
    return dict(a=a.round(8).tolist(),b=b.round(8).tolist(),r=float(round(r+2e-7,8)))


def local(node):
    org=node.find("origin")
    if org is None:
        return [0.,0.,0.], [0.,0.,0.]
    return vec(org.get("xyz","0 0 0")),vec(org.get("rpy","0 0 0"))


def shape(node):
    entry=node.find("geometry/mesh")
    path=ROOT/entry.get("filename").split("openarm_description/")[1]
    scale=vec(entry.get("scale","1 1 1"))
    shift,rpy=local(node)
    x=np.eye(4)
    x[:3,:3]=Rotation.from_euler("xyz",rpy).as_matrix() @ np.diag(scale)
    x[:3,3]=shift
    return path,x


def pack(x,dtype):
    return base64.b64encode(np.asarray(x,dtype=dtype).tobytes()).decode("ascii")


def prepare():
    tree=ElementTree.parse(ROOT/NAME)
    spec=dict(name="OpenArm 2.0",joints=[],bodies=[],ignore=[])
    visuals=dict(geometry={},links=[])
    included={l.get("name") for l in tree.findall("link")
              if not any(k in l.get("name") for k in ("camera","zed"))}
    for j in tree.findall("joint"):
        name=j.get("name")
        parent=j.find("parent").get("link")
        child=j.find("child").get("link")
        if child not in included or parent not in included:
            continue
        xyz,rpy=local(j)
        # Static gripper aperture. The example exposes only the arm channels.
        kind="fixed" if "finger_joint" in name else j.get("type")
        entry=dict(name=name,parent=parent,child=child,type=kind,xyz=xyz,rpy=rpy)
        if kind!="fixed":
            limit=j.find("limit")
            entry.update(axis=vec(j.find("axis").get("xyz")),min=float(limit.get("lower")),
                         max=float(limit.get("upper")),velocity=float(limit.get("velocity")))
        spec["joints"].append(entry)
    for l in tree.findall("link"):
        link=l.get("name")
        if link not in included:
            continue
        for c in l.findall("collision"):
            path,x=shape(c)
            mesh=trimesh.load_mesh(path)
            pts=trimesh.transform_points(mesh.vertices,x)
            spec["bodies"].append(dict(link=link,**capsule(pts)))
        for v in l.findall("visual"):
            path,x=shape(v)
            if path.stem not in visuals["geometry"]:
                scene=trimesh.load_scene(path)
                groups=[]
                for node in scene.graph.nodes_geometry:
                    matrix, index=scene.graph[node]
                    part=scene.geometry[index].copy()
                    tone=int(part.visual.material.main_color[0])
                    part.apply_transform(matrix)
                    if len(part.faces)>600:
                        part=part.simplify_quadric_decimation(face_count=max(580,len(part.faces)//3))
                    assert len(part.vertices)<65536
                    groups.append(dict(vertices=pack(part.vertices,"<f4"),indices=pack(part.faces,"<u2"),tone=tone))
                visuals["geometry"][path.stem]=groups
            visuals["links"].append(dict(link=link,shape=path.stem,matrix=x.T.flatten().tolist()))

    def group(name):
        if "body" in name:
            return ("body",0)
        arm=name.split("_")[1]
        # Mounts share the base. Gripper fingers are fixed in this example.
        if "_ee_" in name:
            return (arm,7)
        if "_base_" in name:
            return ("body",0)
        return arm,int(name[-1])

    links=sorted(set(b["link"] for b in spec["bodies"]))
    for l,r in itertools.combinations(links,2):
        a,i=group(l)
        b,j=group(r)
        if (a==b and abs(i-j)<=2) or (min(i,j)==0 and max(i,j)<=2):
            spec["ignore"].append([l,r])
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/"model.json").write_text(json.dumps(spec,indent=2)+"\n")
    (OUT/"visuals.json").write_text(json.dumps(visuals,separators=(",",":"))+"\n")
    (OUT/"LICENSE.txt").write_bytes((ROOT/"LICENSE.txt").read_bytes())


if __name__=="__main__":
    prepare()
