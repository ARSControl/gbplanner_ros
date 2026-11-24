#!/usr/bin/env python3
"""Export the collision geometry of the supported Gazebo worlds as world-frame
triangles (float64 binary, N x 3 x 3) for surface_coverage.

Poses are taken from the .world / model.sdf files:
  pittsburgh_mine : model pose from the world <state> block (-22.4884 286.186 0); Gazebo applies <state> on load
  edgar_mine      : model.sdf pose -22 -26 0 rpy(1.57 0 1.5)  + edgar_mine_sealing (STL in world frame + floor_slab box)
  baylands        : <include> pose 205 155 -1 (overrides model.sdf pose); links body..body3 at identity
                    (coast_water is visual-only, it has no collision, so the LiDAR does not see it)
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from world_mesh_loader import apply, box_triangles, load_dae, load_stl, pose_matrix  # noqa: E402

GBP = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
MODELS = os.path.join(GBP, "planner_gazebo_sim", "models")
FUEL = os.path.expanduser("~/.ignition/fuel/fuel.gazebosim.org/openrobotics/models")


def pittsburgh():
    t, up = load_dae(os.path.join(MODELS, "pittsburgh_mine", "pittsburgh_mine.dae"))
    return apply(pose_matrix(-22.4884, 286.186, 0, 0, 0, 0), t)


def edgar():
    t, up = load_dae(os.path.join(MODELS, "edgar_mine", "edgar_mine.dae"))
    mine = apply(pose_matrix(-22.0, -26.0, 0, 1.57, 0, 1.5), t)
    seal = load_stl(os.path.join(MODELS, "edgar_mine_sealing", "edgar_mine_sealing.stl"))
    slab = apply(pose_matrix(239.379, 104.307, -0.200, 0, 0, 0), box_triangles([534.895, 273.522, 0.500]))
    return np.concatenate([mine, seal, slab])


def baylands():
    d = os.path.join(FUEL, "baylands", "3", "media")
    T = pose_matrix(205, 155, -1, 0, 0, 0)
    parts = []
    for f in ("baylands_01.DAE", "baylands_02.DAE", "baylands_03.DAE"):
        t, up = load_dae(os.path.join(d, f))
        parts.append(apply(T, t))
        print(f"  {f}: {len(t)} triangles", flush=True)
    return np.concatenate(parts)


if __name__ == "__main__":
    name, out = sys.argv[1], sys.argv[2]
    tris = {"pittsburgh": pittsburgh, "edgar": edgar, "baylands": baylands}[name]()
    a = 0.5 * np.linalg.norm(np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]), axis=1)
    tris = tris[a > 1e-10]
    tris.astype(np.float64).tofile(out)
    v = tris.reshape(-1, 3)
    print(f"{name}: {len(tris)} triangles, area {a.sum():.1f} m^2, bbox {v.min(0).round(2)} .. {v.max(0).round(2)}")
