#!/usr/bin/env python3
"""Load mesh geometry (COLLADA .dae, STL, boxes) into world-frame triangles.

Handles COLLADA scene-graph node transforms (<matrix>, <translate>, <rotate>, <scale>),
<unit meter>, triangles / polylist / polygons primitives, binary and ASCII STL,
and Gazebo poses (x y z roll pitch yaw, R = Rz(yaw) Ry(pitch) Rx(roll)).
"""
import struct
import xml.etree.ElementTree as ET

import numpy as np


def pose_matrix(x, y, z, roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    R = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                  [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                  [-sp, cp * sr, cp * cr]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def apply(T, tris):
    return tris @ T[:3, :3].T + T[:3, 3]


def _geometry_triangles(mesh, ns):
    sources = {s.get("id"): s for s in mesh.iterfind("c:source", ns)}
    verts = mesh.find("c:vertices", ns)
    pos_id = verts.find("c:input[@semantic='POSITION']", ns).get("source")[1:]
    src = sources[pos_id]
    acc = src.find("c:technique_common/c:accessor", ns)
    stride_v = int(acc.get("stride", 3)) if acc is not None else 3
    pos = np.array(src.find("c:float_array", ns).text.split(), dtype=np.float64).reshape(-1, stride_v)[:, :3]
    out = []
    for prim in mesh:
        tag = prim.tag.split("}")[1]
        if tag not in ("triangles", "polylist", "polygons"):
            continue
        inputs = prim.findall("c:input", ns)
        if not inputs:
            continue
        stride = max(int(i.get("offset", 0)) for i in inputs) + 1
        voff = int([i for i in inputs if i.get("semantic") == "VERTEX"][0].get("offset", 0))
        if tag == "polygons":
            polys = [np.array(p.text.split(), dtype=np.int64).reshape(-1, stride)[:, voff]
                     for p in prim.findall("c:p", ns) if p.text]
        else:
            ptag = prim.find("c:p", ns)
            if ptag is None or not ptag.text:
                continue
            p = np.array(ptag.text.split(), dtype=np.int64).reshape(-1, stride)[:, voff]
            if tag == "triangles":
                out.append(pos[p.reshape(-1, 3)])
                continue
            vc = np.array(prim.find("c:vcount", ns).text.split(), dtype=np.int64)
            if (vc == 3).all():
                out.append(pos[p.reshape(-1, 3)])
                continue
            starts = np.concatenate([[0], np.cumsum(vc)[:-1]])
            polys = [p[s:s + n] for s, n in zip(starts, vc)]
        fan = [pos[[q[0], q[k], q[k + 1]]] for q in polys for k in range(1, len(q) - 1)]
        if fan:
            out.append(np.array(fan))
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


def _node_transform(node, ns):
    T = np.eye(4)
    for ch in node:
        tag = ch.tag.split("}")[1]
        v = np.array(ch.text.split(), dtype=np.float64) if ch.text else None
        M = np.eye(4)
        if tag == "matrix":
            M = v.reshape(4, 4)
        elif tag == "translate":
            M[:3, 3] = v
        elif tag == "scale":
            M[:3, :3] = np.diag(v)
        elif tag == "rotate":
            ax, ang = v[:3] / np.linalg.norm(v[:3]), np.radians(v[3])
            K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
            M[:3, :3] = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
        else:
            continue
        T = T @ M
    return T


def load_dae(path):
    """Triangles of a COLLADA file in the file's root frame (meters)."""
    root = ET.parse(path).getroot()
    ns = {"c": root.tag.split("}")[0].strip("{")}
    unit = root.find("c:asset/c:unit", ns)
    scale = float(unit.get("meter", 1.0)) if unit is not None else 1.0
    up = root.find("c:asset/c:up_axis", ns)
    geoms = {g.get("id"): g.find("c:mesh", ns) for g in root.iterfind(".//c:library_geometries/c:geometry", ns)}
    lib_nodes = {n.get("id"): n for n in root.iterfind(".//c:library_nodes/c:node", ns)}
    cache = {}
    out = []

    def walk(node, T):
        T = T @ _node_transform(node, ns)
        for ig in node.iterfind("c:instance_geometry", ns):
            gid = ig.get("url")[1:]
            if geoms.get(gid) is None:
                continue
            if gid not in cache:
                cache[gid] = _geometry_triangles(geoms[gid], ns)
            if len(cache[gid]):
                out.append(apply(T, cache[gid]))
        for inode in node.iterfind("c:instance_node", ns):
            ln = lib_nodes.get(inode.get("url")[1:])
            if ln is not None:
                walk(ln, T)
        for child in node.iterfind("c:node", ns):
            walk(child, T)

    scenes = list(root.iterfind(".//c:library_visual_scenes/c:visual_scene", ns))
    if scenes:
        for n in scenes[0].iterfind("c:node", ns):
            walk(n, np.eye(4))
    else:  # no scene graph: take every geometry as is
        out = [_geometry_triangles(m, ns) for m in geoms.values() if m is not None]
    tris = np.concatenate(out) * scale
    upaxis = up.text.strip() if up is not None else "Z_UP"
    return tris, upaxis


def load_stl(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", 9), ("a", "<u2")]))
            return rec["v"].reshape(-1, 3, 3).astype(np.float64)
    v = [list(map(float, l.split()[1:4])) for l in data.decode().splitlines() if l.strip().startswith("vertex")]
    return np.array(v).reshape(-1, 3, 3)


def box_triangles(size):
    sx, sy, sz = np.array(size) / 2.0
    c = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return c[np.array(faces)]
