#!/usr/bin/env python3
"""
Compute the "100 % explored" value of the explored_volume metric published by
visualization_tools_node, for a Gazebo mesh world.

What the metric measures (see visualization_tools.cpp + voxblox tsdf_server.cc):
  - input  = voxblox surface_pointcloud: centers of TSDF voxels (size Vt) with
             |tsdf distance| < 0.75 * Vt   (both sides of the surface, since
             voxblox integrates behind the surface up to the truncation distance)
  - output = (#PCL VoxelGrid cells of size Ve that contain one of those points) * Ve^3

This script reproduces that on the ground-truth mesh: it enumerates every voxblox
voxel whose center is within 0.75*Vt of the mesh (exact point-triangle distance),
maps the centers to the Ve grid, counts unique cells and multiplies by Ve^3.
This is the value the metric would read if every surface were observed.

Usage:
  compute_surface_denominator.py mesh.dae [--pose x y z] [--tsdf_voxel 0.2]
                                 [--explored_voxel 0.2]
"""
import argparse
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np


def load_dae_triangles(path):
    tree = ET.parse(path)
    root = tree.getroot()
    ns = {"c": root.tag.split("}")[0].strip("{")}
    tris_all = []
    for geom in root.iterfind(".//c:geometry", ns):
        mesh = geom.find("c:mesh", ns)
        sources = {s.get("id"): s for s in mesh.iterfind("c:source", ns)}
        verts = mesh.find("c:vertices", ns)
        pos_src_id = verts.find("c:input[@semantic='POSITION']", ns).get("source")[1:]
        arr = sources[pos_src_id].find("c:float_array", ns)
        pos = np.array(arr.text.split(), dtype=np.float64).reshape(-1, 3)
        for prim in list(mesh.iterfind("c:triangles", ns)) + list(mesh.iterfind("c:polylist", ns)):
            inputs = prim.findall("c:input", ns)
            stride = max(int(i.get("offset")) for i in inputs) + 1
            voff = int([i for i in inputs if i.get("semantic") == "VERTEX"][0].get("offset"))
            p = np.array(prim.find("c:p", ns).text.split(), dtype=np.int64).reshape(-1, stride)[:, voff]
            if prim.tag.endswith("polylist"):
                vc = np.array(prim.find("c:vcount", ns).text.split(), dtype=np.int64)
                start = 0
                for n in vc:  # fan triangulation
                    idx = p[start:start + n]
                    for k in range(1, n - 1):
                        tris_all.append(pos[[idx[0], idx[k], idx[k + 1]]])
                    start += n
            else:
                tris_all.append(pos[p.reshape(-1, 3)])
    tris = [t if t.ndim == 3 else t[None] for t in tris_all]
    return np.concatenate(tris, axis=0)


def point_triangle_dist2(P, a, b, c):
    """Squared distance from points P (N,3) to triangle abc (Ericson, RTCD 5.1.5)."""
    ab, ac = b - a, c - a
    ap = P - a
    d1, d2 = ap @ ab, ap @ ac
    bp = P - b
    d3, d4 = bp @ ab, bp @ ac
    cp = P - c
    d5, d6 = cp @ ab, cp @ ac
    va = d3 * d6 - d5 * d4
    vb = d5 * d2 - d1 * d6
    vc = d1 * d4 - d3 * d2

    denom = va + vb + vc
    with np.errstate(divide="ignore", invalid="ignore"):
        v = vb / denom
        w = vc / denom
    closest = a + v[:, None] * ab + w[:, None] * ac  # interior case

    def setc(mask, val):
        closest[mask] = val[mask] if val.ndim == 2 else val

    # edge / vertex regions (applied in reverse priority order)
    m = (vb <= 0) & (d2 >= 0) & (d6 <= 0)                      # edge AC
    with np.errstate(divide="ignore", invalid="ignore"):
        t = d2 / (d2 - d6)
    setc(m, a + t[:, None] * ac)
    m = (vc <= 0) & (d1 >= 0) & (d3 <= 0)                      # edge AB
    with np.errstate(divide="ignore", invalid="ignore"):
        t = d1 / (d1 - d3)
    setc(m, a + t[:, None] * ab)
    m = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0)        # edge BC
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (d4 - d3) / ((d4 - d3) + (d5 - d6))
    setc(m, b + t[:, None] * (c - b))
    setc((d6 >= 0) & (d5 <= d6), c)                            # vertex C
    setc((d3 >= 0) & (d4 <= d3), b)                            # vertex B
    setc((d1 <= 0) & (d2 <= 0), a)                             # vertex A
    diff = P - closest
    return np.einsum("ij,ij->i", diff, diff)


def visible_faces_2p5d(tris, start, res=0.05):
    """Visibility filter for extruded (2.5D) worlds such as pittsburgh_mine
    (floor slab + vertical pillars, robot flying at roughly constant height).

    - free space = footprint of up-facing horizontal faces below the robot (floor top)
      minus footprint of up-facing faces above it (pillar tops);
    - reachable  = 4-connected component of free space containing start (x, y);
    - floor faces are kept if they lie in the reachable region;
    - vertical faces are kept if the space in front of either side is reachable;
    - up-facing faces above the robot and down-facing faces below it (pillar
      tops, underside of the slab) can never be seen and are dropped.
    """
    from matplotlib.path import Path
    from scipy import ndimage

    sx, sy, sz = start
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    zc = tris[:, :, 2].mean(1)
    horiz = np.abs(n[:, 2]) > 0.99
    floor = horiz & (n[:, 2] > 0) & (zc < sz)
    block = horiz & (n[:, 2] > 0) & (zc >= sz)
    vert = np.abs(n[:, 2]) < 0.01

    lo = tris.reshape(-1, 3)[:, :2].min(0) - 1.0
    hi = tris.reshape(-1, 3)[:, :2].max(0) + 1.0
    shape = np.ceil((hi - lo) / res).astype(int)

    def raster(sel):
        m = np.zeros(shape, bool)
        for t in tris[sel]:
            a = np.floor((t[:, :2].min(0) - lo) / res).astype(int)
            b = np.ceil((t[:, :2].max(0) - lo) / res).astype(int)
            gi, gj = np.meshgrid(np.arange(a[0], b[0] + 1), np.arange(a[1], b[1] + 1), indexing="ij")
            pts = np.stack([gi.ravel(), gj.ravel()], 1)
            inside = Path(t[:, :2]).contains_points((pts + 0.5) * res + lo, radius=res * 0.5)
            m[pts[inside, 0], pts[inside, 1]] = True
        return m

    free = raster(floor) & ~raster(block)
    lab, _ = ndimage.label(free)
    s = np.floor((np.array([sx, sy]) - lo) / res).astype(int)
    if lab[s[0], s[1]] == 0:
        raise SystemExit(f"start point {start[:2]} is not above the floor of the mesh "
                         "(check --pose: Gazebo applies the <state> pose of the world file)")
    reach = lab == lab[s[0], s[1]]

    def in_reach(xy):
        ij = np.floor((xy - lo) / res).astype(int)
        ok = (ij >= 0).all(1) & (ij < shape).all(1)
        out = np.zeros(len(xy), bool)
        out[ok] = reach[ij[ok, 0], ij[ok, 1]]
        return out

    keep = np.zeros(len(tris), bool)
    # floor: centroid and points pulled from vertices toward centroid
    cen = tris.mean(1)
    for w in (1.0, 0.5):
        for k in range(3):
            p = (w * cen + (1 - w) * tris[:, k])[:, :2]
            keep |= floor & in_reach(p)
    # vertical faces: probe both sides at several points along the face
    nxy = n[:, :2] / np.maximum(np.linalg.norm(n[:, :2], axis=1, keepdims=True), 1e-12)
    for w in (1.0, 0.5):
        for k in range(3):
            p = (w * cen + (1 - w) * tris[:, k])[:, :2]
            for sgn in (1, -1):
                keep |= vert & in_reach(p + sgn * 0.1 * nxy)
    reach_area = reach.sum() * res * res
    return keep, reach_area


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mesh")
    ap.add_argument("--pose", nargs=3, type=float, default=[0.0, 0.0, 0.0],
                    help="model translation in world frame (affects grid alignment only)")
    ap.add_argument("--tsdf_voxel", type=float, default=0.2)
    ap.add_argument("--explored_voxel", type=float, default=0.2)
    ap.add_argument("--surface_factor", type=float, default=0.75,
                    help="voxblox surface threshold = factor * tsdf_voxel")
    ap.add_argument("--reachable_from", nargs=3, type=float, default=None, metavar=("X", "Y", "Z"),
                    help="robot spawn point in world frame: keep only surfaces the robot can see "
                         "(2.5D flood fill, for floor+pillar worlds like pittsburgh_mine)")
    args = ap.parse_args()

    tris = load_dae_triangles(args.mesh) + np.array(args.pose)
    # drop degenerate triangles
    area = 0.5 * np.linalg.norm(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1)
    tris = tris[area > 1e-12]
    area = area[area > 1e-12]
    print(f"mesh surface area (all)   : {area.sum():.1f} m^2")
    if args.reachable_from is not None:
        keep, reach_area = visible_faces_2p5d(tris, args.reachable_from)
        print(f"reachable floor area      : {reach_area:.1f} m^2")
        tris, area = tris[keep], area[keep]

    vt, ve = args.tsdf_voxel, args.explored_voxel
    thr = args.surface_factor * vt
    thr2 = thr * thr

    surface_vox = set()
    for tri in tris:
        lo = np.floor((tri.min(0) - thr) / vt).astype(np.int64)
        hi = np.floor((tri.max(0) + thr) / vt).astype(np.int64)
        ii, jj, kk = [np.arange(l, h + 1) for l, h in zip(lo, hi)]
        g = np.stack(np.meshgrid(ii, jj, kk, indexing="ij"), -1).reshape(-1, 3)
        centers = (g + 0.5) * vt
        d2 = point_triangle_dist2(centers, tri[0], tri[1], tri[2])
        sel = g[d2 < thr2]
        surface_vox.update(map(tuple, sel))

    vox = np.array(list(surface_vox), dtype=np.int64)
    centers = (vox + 0.5) * vt
    # PCL VoxelGrid indexing: floor(p / leaf)
    cells = np.unique(np.floor(centers / ve).astype(np.int64), axis=0)
    denom = cells.shape[0] * ve ** 3

    bbmin, bbmax = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
    print(f"triangles                 : {len(tris)}")
    print(f"mesh bbox min / max [m]   : {np.round(bbmin, 2)} / {np.round(bbmax, 2)}")
    print(f"surface area used [m^2]   : {area.sum():.1f}")
    print(f"voxblox surface voxels    : {len(vox)}  (tsdf voxel {vt} m, |d| < {thr:.3f} m)")
    print(f"explored-volume cells     : {cells.shape[0]}  (leaf {ve} m)")
    print(f"rough estimate area*{ve}   : {area.sum() * ve:.1f} m^3")
    print(f"DENOMINATOR (100% value)  : {denom:.1f} m^3")


if __name__ == "__main__":
    sys.exit(main())
