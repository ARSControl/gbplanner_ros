#!/usr/bin/env python3
"""
Generate the `edgar_mine_sealing` Gazebo model.

Why: the edgar_mine mesh is not watertight. Floor, walls and (partial) ceiling are
separate, unstitched surfaces with open seams (5.5k open edges), and some walls have
holes / tunnel ends are open. LiDAR rays leak through those gaps, hit the outside of
neighbouring drifts and voxblox carves free space OUTSIDE the tunnels, where the
planner then samples vertices.

What: this script adds hidden "backing rock" that does NOT change the tunnel
interior seen by the robot:
  * vertical backing walls that follow the tunnel outline at MARGIN m beyond the
    floor edge (original walls are at most ~0.32 m beyond the floor edge), from
    BACK_Z_MIN to BACK_Z_MAX (below the lowest original wall top, 5.66 m), so they
    are only reachable by rays that already passed through a gap;
  * a thin slab under the whole mine (top at SLAB_TOP, floor is >= 0.14 m) that
    catches rays leaking through the floor / floor-wall seams.
The original edgar_mine model is left untouched.

Usage:  python3 generate_edgar_mine_sealing.py   (needs numpy + opencv)
"""
import os
import struct
import xml.etree.ElementTree as ET

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, '..', 'models')
DAE = os.path.join(MODELS, 'edgar_mine', 'edgar_mine.dae')
OUT_DIR = os.path.join(MODELS, 'edgar_mine_sealing')

# Pose of the edgar_mine model (models/edgar_mine/model.sdf)
MINE_XYZ = np.array([-22.0, -26.0, 0.0])
MINE_RPY = (1.57, 0.0, 1.5)

RES = 0.05          # raster resolution [m]
MARGIN = 0.45       # backing distance beyond the floor edge [m]
SIMPLIFY = 0.03     # contour simplification tolerance [m]
BACK_Z_MIN = -0.30  # backing wall bottom (sinks into the slab)
BACK_Z_MAX = 5.60   # backing wall top (lowest original wall top is ~5.66)
SLAB_TOP = 0.05     # top of the under-floor slab (floor minimum is ~0.14)
SLAB_THICK = 0.50


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def load_dae_triangles(path):
    root = ET.parse(path).getroot()
    ns = {'c': root.tag.split('}')[0].strip('{')}
    srcs = {s.get('id'): np.array(s.find('c:float_array', ns).text.split(), float)
            for s in root.iter('{%s}source' % ns['c']) if s.find('c:float_array', ns) is not None}
    tris = []
    for mesh in root.iter('{%s}mesh' % ns['c']):
        pos = mesh.find('c:vertices', ns).find("c:input[@semantic='POSITION']", ns).get('source')[1:]
        V = srcs[pos].reshape(-1, 3)
        for tag in ('triangles', 'polylist', 'polygons'):
            for prim in mesh.findall('c:' + tag, ns):
                inputs = prim.findall('c:input', ns)
                stride = max(int(i.get('offset')) for i in inputs) + 1
                voff = [int(i.get('offset')) for i in inputs if i.get('semantic') == 'VERTEX'][0]
                p = np.array(prim.find('c:p', ns).text.split(), int).reshape(-1, stride)[:, voff]
                if tag == 'triangles':
                    T = p.reshape(-1, 3)
                else:
                    vc = np.array(prim.find('c:vcount', ns).text.split(), int)
                    T, k = [], 0
                    for n in vc:
                        poly = p[k:k + n]
                        k += n
                        T += [[poly[0], poly[i], poly[i + 1]] for i in range(1, n - 1)]
                    T = np.array(T)
                tris.append(V[T])
    return np.vstack(tris)


def write_binary_stl(path, tris):
    with open(path, 'wb') as f:
        f.write(b'edgar_mine_sealing'.ljust(80, b'\0'))
        f.write(struct.pack('<I', len(tris)))
        for t in tris:
            n = np.cross(t[1] - t[0], t[2] - t[0])
            n = n / (np.linalg.norm(n) + 1e-12)
            f.write(struct.pack('<12fH', *n, *t[0], *t[1], *t[2], 0))


def main():
    tris = load_dae_triangles(DAE) @ rpy_matrix(*MINE_RPY).T + MINE_XYZ   # world frame
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    floor = (n[:, 2] > 0.7) & (tris[:, :, 2].mean(1) < 1.0) & (tris[:, :, 2].min(1) > -0.5)

    lo = tris[:, :, :2].reshape(-1, 2).min(0) - 5.0
    hi = tris[:, :, :2].reshape(-1, 2).max(0) + 5.0
    W, H = np.ceil((hi - lo) / RES).astype(int)
    F = np.zeros((H, W), np.uint8)
    for t in np.round((tris[floor][:, :, :2] - lo) / RES).astype(np.int32):
        cv2.fillPoly(F, [t], 1)

    dist = cv2.distanceTransform((1 - F).astype(np.uint8), cv2.DIST_L2, 5) * RES
    rock = (dist > MARGIN).astype(np.uint8)
    contours, _ = cv2.findContours(rock, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)

    out = []
    for c in contours:
        c = cv2.approxPolyDP(c, SIMPLIFY / RES, True).reshape(-1, 2)
        if len(c) < 2:
            continue
        pts = c * RES + lo
        # skip the artificial rectangle along the raster border
        if np.all((np.isclose(pts[:, 0], lo[0], atol=2 * RES) | np.isclose(pts[:, 0], lo[0] + (W - 1) * RES, atol=2 * RES)) |
                  (np.isclose(pts[:, 1], lo[1], atol=2 * RES) | np.isclose(pts[:, 1], lo[1] + (H - 1) * RES, atol=2 * RES))):
            continue
        for a, b in zip(pts, np.roll(pts, -1, axis=0)):
            a0, a1 = np.r_[a, BACK_Z_MIN], np.r_[a, BACK_Z_MAX]
            b0, b1 = np.r_[b, BACK_Z_MIN], np.r_[b, BACK_Z_MAX]
            # both windings -> double sided for physics rays and rendering
            out += [(a0, b0, b1), (a0, b1, a1), (a0, b1, b0), (a0, a1, b1)]
    out = np.array(out, float)

    os.makedirs(OUT_DIR, exist_ok=True)
    write_binary_stl(os.path.join(OUT_DIR, 'edgar_mine_sealing.stl'), out)

    slab_c = np.r_[(lo + hi) / 2, SLAB_TOP - SLAB_THICK / 2]
    slab_s = np.r_[hi - lo, SLAB_THICK]
    with open(os.path.join(OUT_DIR, 'model.config'), 'w') as f:
        f.write("""<?xml version="1.0"?>
<model>
  <name>edgar_mine_sealing</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>Hidden backing rock + under-floor slab that seal the gaps of the edgar_mine mesh
  (generated by planner_gazebo_sim/scripts/generate_edgar_mine_sealing.py).</description>
</model>
""")
    with open(os.path.join(OUT_DIR, 'model.sdf'), 'w') as f:
        f.write("""<?xml version="1.0"?>
<!-- GENERATED by planner_gazebo_sim/scripts/generate_edgar_mine_sealing.py - do not edit by hand.
     Geometry is in world coordinates and only sits behind the original edgar_mine walls / under its floor. -->
<sdf version="1.6">
  <model name="edgar_mine_sealing">
    <pose>0 0 0 0 0 0</pose>
    <static>true</static>
    <link name="link">
      <collision name="backing_walls">
        <geometry><mesh><uri>model://edgar_mine_sealing/edgar_mine_sealing.stl</uri></mesh></geometry>
      </collision>
      <visual name="backing_walls">
        <geometry><mesh><uri>model://edgar_mine_sealing/edgar_mine_sealing.stl</uri></mesh></geometry>
        <material><ambient>0.25 0.22 0.2 1</ambient><diffuse>0.25 0.22 0.2 1</diffuse></material>
      </visual>
      <collision name="floor_slab">
        <pose>{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} 0 0 0</pose>
        <geometry><box><size>{s[0]:.3f} {s[1]:.3f} {s[2]:.3f}</size></box></geometry>
      </collision>
      <visual name="floor_slab">
        <pose>{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} 0 0 0</pose>
        <geometry><box><size>{s[0]:.3f} {s[1]:.3f} {s[2]:.3f}</size></box></geometry>
        <material><ambient>0.25 0.22 0.2 1</ambient><diffuse>0.25 0.22 0.2 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
""".format(c=slab_c, s=slab_s))
    print('backing walls: %d contours, %d triangles; slab center %s size %s'
          % (len(contours), len(out), slab_c.round(2), slab_s.round(2)))
    print('written to', os.path.abspath(OUT_DIR))


if __name__ == '__main__':
    main()
