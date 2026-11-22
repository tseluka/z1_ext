#!/usr/bin/env python3
"""Bake the flattened Z1-on-rail URDF into Z1 Studio's runtime assets.

    python3 tools/bake_model.py <flat.urdf> <z1_dae_dir> <rail_stl_dir> <out_assets_dir>

Usually run through tools/flatten_urdf.sh, which makes <flat.urdf> with xacro in the z1sim
container and copies the meshes out.

Writes
    <out>/model.json          links, joints (origin, axis, limits), one mesh per link
    <out>/meshes/<link>.z1m   every visual of the link merged into one mesh, in the link frame

Why bake: the app then has no COLLADA / STL / xacro dependency on any OS, and one mesh per
link makes mouse picking a link trivial.

.z1m layout (little-endian):
    char[4] "Z1M1", uint32 vertex_count, uint32 index_count,
    vertex_count x { float32 px,py,pz, nx,ny,nz; uint8 r,g,b,a },
    index_count  x uint32
"""
import json
import math
import os
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np

ARM_COLOR = (0.80, 0.81, 0.83, 1.0)      # z1_description has no materials; Unitree's light grey
ARM_DARK = (0.22, 0.23, 0.25, 1.0)       # base and gripper read better a bit darker
DARK_LINKS = {"link00", "gripperStator", "gripperMover"}


# ---------------------------------------------------------------- math
def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def origin_tf(el):
    T = np.eye(4)
    if el is None:
        return T
    xyz = [float(v) for v in el.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in el.get("rpy", "0 0 0").split()]
    T[:3, :3] = rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


# ---------------------------------------------------------------- mesh sources
def load_dae(path):
    """Positions/normals of every <triangles> in the visual scene, node transforms applied."""
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    root = ET.parse(path).getroot()
    unit = root.find("c:asset/c:unit", ns)
    scale = float(unit.get("meter", "1")) if unit is not None else 1.0
    up = root.find("c:asset/c:up_axis", ns)
    if up is not None and up.text.strip() != "Z_UP":
        raise SystemExit(f"{path}: up_axis {up.text} not handled")

    def floats(src_id, geom):
        src = geom.find(f".//c:source[@id='{src_id}']", ns)
        arr = np.array(src.find("c:float_array", ns).text.split(), dtype=np.float64)
        stride = int(src.find(".//c:accessor", ns).get("stride"))
        return arr.reshape(-1, stride)

    geoms = {}
    for geom in root.findall("c:library_geometries/c:geometry", ns):
        mesh = geom.find("c:mesh", ns)
        verts = mesh.find("c:vertices", ns)
        vpos = verts.find("c:input[@semantic='POSITION']", ns).get("source")[1:]
        P_all, N_all = [], []
        for tri in mesh.findall("c:triangles", ns):
            inputs = tri.findall("c:input", ns)
            stride = max(int(i.get("offset")) for i in inputs) + 1
            p = np.array(tri.find("c:p", ns).text.split(), dtype=np.int64).reshape(-1, stride)
            pos = norm = None
            for i in inputs:
                off = int(i.get("offset"))
                if i.get("semantic") == "VERTEX":
                    pos = floats(vpos, geom)[p[:, off]]
                elif i.get("semantic") == "NORMAL":
                    norm = floats(i.get("source")[1:], geom)[p[:, off]]
            if norm is None:
                norm = flat_normals(pos)
            P_all.append(pos)
            N_all.append(norm)
        if mesh.findall("c:polylist", ns) or mesh.findall("c:polygons", ns):
            raise SystemExit(f"{path}: polylist/polygons not handled (re-export triangulated)")
        geoms[geom.get("id")] = (np.vstack(P_all), np.vstack(N_all))

    out_p, out_n = [], []

    def walk(node, T):
        for child in node:
            tag = child.tag.split("}")[1]
            if tag == "matrix":
                T = T @ np.array(child.text.split(), dtype=np.float64).reshape(4, 4)
            elif tag == "translate":
                M = np.eye(4)
                M[:3, 3] = [float(v) for v in child.text.split()]
                T = T @ M
            elif tag == "scale":
                T = T @ np.diag([float(v) for v in child.text.split()] + [1.0])
            elif tag == "rotate":
                x, y, z, deg = (float(v) for v in child.text.split())
                M = np.eye(4)
                M[:3, :3] = axis_angle(np.array([x, y, z]), math.radians(deg))
                T = T @ M
        for child in node:
            tag = child.tag.split("}")[1]
            if tag == "instance_geometry":
                P, N = geoms[child.get("url")[1:]]
                out_p.append(apply(T, P))
                out_n.append(normals_apply(T, N))
            elif tag == "node":
                walk(child, T)

    for scene in root.findall("c:library_visual_scenes/c:visual_scene", ns):
        walk(scene, np.eye(4))
    return np.vstack(out_p) * scale, np.vstack(out_n)


def load_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    n = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * n:
        rec = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                            count=n, offset=84)
        P = rec["v"].reshape(-1, 3).astype(np.float64)
    else:   # ASCII
        P = np.array([[float(x) for x in line.split()[1:4]]
                      for line in data.decode("ascii", "replace").splitlines()
                      if line.strip().startswith("vertex")])
    return P, flat_normals(P)


def axis_angle(a, ang):
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def flat_normals(P):
    t = P.reshape(-1, 3, 3)
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return np.repeat(n, 3, axis=0)


def apply(T, P):
    return P @ T[:3, :3].T + T[:3, 3]


def normals_apply(T, N):
    M = np.linalg.inv(T[:3, :3]).T
    N = N @ M.T
    return N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)


def box(sx, sy, sz):
    P, N = [], []
    h = np.array([sx, sy, sz]) / 2
    for axis in range(3):
        for sign in (-1, 1):
            n = np.zeros(3)
            n[axis] = sign
            u, v = [i for i in range(3) if i != axis]
            corners = []
            for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                c = np.zeros(3)
                c[axis] = sign * h[axis]
                c[u] = a * h[u]
                c[v] = b * h[v]
                corners.append(c)
            q = [corners[i] for i in (0, 1, 2, 0, 2, 3)]
            if np.dot(np.cross(q[1] - q[0], q[2] - q[0]), n) < 0:
                q = [q[0], q[2], q[1], q[3], q[5], q[4]]
            P += q
            N += [n] * 6
    return np.array(P), np.array(N)


def cylinder(r, length, seg=40):
    P, N = [], []
    z0, z1 = -length / 2, length / 2
    for i in range(seg):
        a0, a1 = 2 * math.pi * i / seg, 2 * math.pi * (i + 1) / seg
        c0, s0, c1, s1 = math.cos(a0), math.sin(a0), math.cos(a1), math.sin(a1)
        p00, p01 = [r * c0, r * s0, z0], [r * c1, r * s1, z0]
        p10, p11 = [r * c0, r * s0, z1], [r * c1, r * s1, z1]
        P += [p00, p01, p11, p00, p11, p10]
        N += [[c0, s0, 0], [c1, s1, 0], [c1, s1, 0], [c0, s0, 0], [c1, s1, 0], [c0, s0, 0]]
        P += [[0, 0, z1], p10, p11]
        N += [[0, 0, 1]] * 3
        P += [[0, 0, z0], p01, p00]
        N += [[0, 0, -1]] * 3
    return np.array(P, dtype=np.float64), np.array(N, dtype=np.float64)


# ---------------------------------------------------------------- output
def weld(P, N, C):
    """Indexed mesh: merge identical (position, normal, colour) corners."""
    key = np.hstack([np.round(P, 7), np.round(N, 4), C.astype(np.float64)])
    uniq, inverse = np.unique(key, axis=0, return_inverse=True)
    return uniq[:, :3], uniq[:, 3:6], uniq[:, 6:10].astype(np.uint8), inverse.reshape(-1).astype(np.uint32)


def write_z1m(path, P, N, C):
    Pv, Nv, Cv, idx = weld(P, N, C)
    vert = np.zeros(len(Pv), dtype=np.dtype([("p", "<f4", 3), ("n", "<f4", 3), ("c", "u1", 4)]))
    vert["p"], vert["n"], vert["c"] = Pv, Nv, Cv
    with open(path, "wb") as f:
        f.write(b"Z1M1" + struct.pack("<II", len(vert), len(idx)))
        f.write(vert.tobytes())
        f.write(idx.astype("<u4").tobytes())
    return len(vert), len(idx) // 3


def main():
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    urdf, dae_dir, stl_dir, out = sys.argv[1:]
    os.makedirs(os.path.join(out, "meshes"), exist_ok=True)
    root = ET.parse(urdf).getroot()

    links = []
    for link in root.findall("link"):
        name = link.get("name")
        Ps, Ns, Cs = [], [], []
        for vis in link.findall("visual"):
            g = vis.find("geometry")[0]
            if g.tag == "mesh":
                fn = os.path.basename(g.get("filename"))
                src = os.path.join(dae_dir if fn.endswith(".dae") else stl_dir, fn)
                P, N = load_dae(src) if fn.endswith(".dae") else load_stl(src)
                P = P * np.array([float(s) for s in g.get("scale", "1 1 1").split()])
            elif g.tag == "box":
                P, N = box(*(float(v) for v in g.get("size").split()))
            elif g.tag == "cylinder":
                P, N = cylinder(float(g.get("radius")), float(g.get("length")))
            else:
                print(f"  {name}: skip {g.tag}")
                continue
            T = origin_tf(vis.find("origin"))
            col = vis.find("material/color")
            rgba = [float(v) for v in col.get("rgba").split()] if col is not None else \
                (ARM_DARK if name in DARK_LINKS else ARM_COLOR)
            Ps.append(apply(T, P))
            Ns.append(normals_apply(T, N))
            Cs.append(np.tile(np.round(np.array(rgba) * 255), (len(P), 1)))
        entry = {"name": name}
        if Ps:
            fn = f"meshes/{name}.z1m"
            nv, nt = write_z1m(os.path.join(out, fn), np.vstack(Ps), np.vstack(Ns), np.vstack(Cs))
            entry["mesh"] = fn
            print(f"  {name:14s} {nv:7d} verts {nt:7d} tris")
        links.append(entry)

    joints = []
    for j in root.findall("joint"):
        o = j.find("origin")
        lim = j.find("limit")
        ax = j.find("axis")
        joints.append({
            "name": j.get("name"),
            "type": j.get("type"),
            "parent": j.find("parent").get("link"),
            "child": j.find("child").get("link"),
            "xyz": [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()],
            "rpy": [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()],
            "axis": [float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split()],
            "lower": float(lim.get("lower", 0)) if lim is not None else 0.0,
            "upper": float(lim.get("upper", 0)) if lim is not None else 0.0,
            "velocity": float(lim.get("velocity", 0)) if lim is not None else 0.0,
        })

    with open(os.path.join(out, "model.json"), "w") as f:
        json.dump({"source": os.path.basename(urdf), "links": links, "joints": joints}, f, indent=1)
    print(f"wrote {out}/model.json ({len(links)} links, {len(joints)} joints)")


if __name__ == "__main__":
    main()
