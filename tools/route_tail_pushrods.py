#!/usr/bin/env python3
"""Route the bird3 tail pushrod guide tubes through the frame-kit truss.

Input: build/wings_tail/obstacle_mesh.npz, the triangle meshes (layout frame, mm) of every static part between the
servo tray and the tail hub, written from FreeCAD (cad/bird3_airframe.FCStd) by tools/freecad/build_wings_tail.py
(export_obstacles).  The placeholder servo horns are ignored (the servo arms are part of the control system).

The guide tube (3 x 0.5 mm aluminium, bent on a printed template, PTFE liner, 0.8 mm music wire) runs in one
horizontal plane z = Z_ROUTE (a flat bend is easy to make) from the bridge on the servo tray (front end x = 3) to
the tail anchor clip (rear end x = -129.7).  Its centreline is a clamped cubic B-spline with both end tangents
along x (the free wire ends run straight to the servo arm and the elevon horn).  The interior control points are
optimised for the largest smallest clearance (soft minimum over 500 points), a bend radius >= 25 mm, low total
turning (friction: capstan factor exp(mu * turning)) and length.  The right tube is the mirror image.

    python tools/route_tail_pushrods.py      -> results/generative/tail_controls/{route.json, route.png}
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.interpolate import BSpline
from scipy.optimize import minimize
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
Z_ROUTE = 16.5                      # wire height: EZ connector cross hole on the servo arm = elevon horn hole
START = np.array([3.0, 14.3])       # front end of the guide (servo arm hole at y 7.2 + 7.1)
END = np.array([-129.7, 8.3])       # rear end of the guide (wire runs on the outer face of the horn, y 8.3)
X_INNER = [-18.0, -45.0, -75.0, -100.0, -115.0]
SPACING = 0.35                      # surface sample spacing [mm]


def surface_samples(mesh):
    verts, facets, owner = mesh["verts"].astype(float), mesh["facets"], mesh["owner"]
    names = [str(n) for n in mesh["names"]]
    keep = np.array([not names[o].startswith("KitServoHorn") for o in owner])
    tri = verts[facets[keep]]
    tri_owner = owner[keep]
    rng = np.random.default_rng(0)
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    idx = np.repeat(np.arange(len(tri)), np.ceil(area / SPACING**2).astype(int))
    u = rng.random((len(idx), 2))
    flip = u.sum(axis=1) > 1
    u[flip] = 1 - u[flip]
    pts = [tri[idx, 0] + u[:, :1] * (tri[idx, 1] - tri[idx, 0]) + u[:, 1:] * (tri[idx, 2] - tri[idx, 0])]
    own = [tri_owner[idx]]
    for k in range(3):
        a, b = tri[:, k], tri[:, (k + 1) % 3]
        n = np.ceil(np.linalg.norm(b - a, axis=1) / SPACING).astype(int) + 1
        j = np.repeat(np.arange(len(tri)), n)
        t = np.concatenate([np.linspace(0, 1, m) for m in n])
        pts.append(a[j] + t[:, None] * (b[j] - a[j]))
        own.append(tri_owner[j])
    return np.vstack(pts), np.concatenate(own), names


def spline_of(params):
    ys_inner = params[:len(X_INNER)]
    a, b = params[len(X_INNER):]
    ctrl = np.array([START, START + [-a, 0.0]] + [np.array([x, y]) for x, y in zip(X_INNER, ys_inner)]
                    + [END + [b, 0.0], END])
    m = len(ctrl)
    knots = np.concatenate([[0] * 4, np.linspace(0, 1, m - 2)[1:-1], [1] * 4])
    return BSpline(knots, ctrl, 3), ctrl, np.linspace(0, 1, m - 2)[1:-1]


def evaluate(params, tree, n=500):
    spline, _, _ = spline_of(params)
    t = np.linspace(0, 1, n)
    p2 = spline(t)
    pts = np.column_stack([p2, np.full(n, Z_ROUTE)])
    d, idx = tree.query(pts)
    d1, d2 = spline.derivative(1)(t), spline.derivative(2)(t)
    speed = np.linalg.norm(d1, axis=1)
    curvature = np.abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / speed**3
    seg = np.linalg.norm(np.diff(p2, axis=0), axis=1)
    return d, idx, curvature, float(seg.sum()), float(np.sum(curvature[:-1] * seg)), pts


def main() -> int:
    mesh = np.load(ROOT / "build/wings_tail/obstacle_mesh.npz")
    samples, owner, names = surface_samples(mesh)
    # the bridge of the servo tray holds the front end of the guide: it is the start, not an obstacle
    bridge = np.array([names[o].startswith("KitServoTray") for o in owner]) & (samples[:, 0] > -0.3) & (samples[:, 2] > 11.5)
    near = (np.abs(samples[:, 2] - Z_ROUTE) < 12.0) & ~bridge
    tree = cKDTree(samples[near])
    owner = owner[near]

    def objective(params):
        d, _, curvature, length, turning, _ = evaluate(params, tree)
        soft_min = -np.log(np.mean(np.exp(-4.0 * d))) / 4.0
        radius_pen = np.sum(np.maximum(0.0, curvature - 1.0 / 25.0) ** 2) * 1e4
        clear_pen = np.sum(np.maximum(0.0, 3.5 - d) ** 2) * 5.0
        return -soft_min + radius_pen + clear_pen + 0.01 * length + 0.5 * turning

    x0 = np.array([17.0, 21.0, 21.5, 19.0, 12.0, 8.0, 6.0])
    res = minimize(objective, x0, method="Nelder-Mead", options={"maxiter": 6000, "xatol": 1e-3, "fatol": 1e-6})
    res = minimize(objective, res.x, method="Powell", options={"maxiter": 20000})
    d, idx, curvature, length, turning, pts = evaluate(res.x, tree)
    _, ctrl, interior = spline_of(res.x)
    nearest = {}
    for k in np.argsort(d):
        name = names[owner[idx[k]]].split("|")[0]
        nearest.setdefault(name, (round(float(d[k]), 2), round(float(pts[k, 0]), 1)))
    route = {
        "_doc": "Tail pushrod guide tube centreline (left side; the right side is the mirror y -> -y), layout frame mm. "
                "Clamped cubic B-spline in the plane z = z.  Written by tools/route_tail_pushrods.py.",
        "z": Z_ROUTE, "degree": 3,
        "poles_xy": [[round(float(p[0]), 4), round(float(p[1]), 4)] for p in ctrl],
        "knots": [0.0] + [round(float(k), 6) for k in interior] + [1.0],
        "mults": [4] + [1] * len(interior) + [4],
        "min_clearance_centreline_mm": round(float(d.min()), 2),
        "min_bend_radius_mm": round(float(1.0 / curvature.max()), 1),
        "length_mm": round(length, 1),
        "total_turning_deg": round(float(np.degrees(turning)), 1),
        "nearest_obstacles": {k: {"clearance_mm": v[0], "x": v[1]} for k, v in list(nearest.items())[:8]},
    }
    out = ROOT / "results/generative/tail_controls"
    out.mkdir(parents=True, exist_ok=True)
    (out / "route.json").write_text(json.dumps(route, indent=1))
    print(json.dumps({k: v for k, v in route.items() if k not in ("poles_xy", "knots", "mults")}, indent=1))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        sel = np.abs(samples[near][:, 2] - Z_ROUTE) < 3.0
        fig, ax = plt.subplots(figsize=(13, 4.5))
        ax.plot(samples[near][sel, 0], samples[near][sel, 1], ",", color="0.5")
        ax.plot(pts[:, 0], pts[:, 1], "r-", lw=2, label="guide tube centreline (left)")
        ax.plot(pts[:, 0], -pts[:, 1], "r--", lw=1.5, label="right (mirror)")
        ax.set_aspect("equal")
        ax.set_xlabel("x [mm]")
        ax.set_ylabel("y [mm]")
        ax.set_title(f"tail pushrod guides at z = {Z_ROUTE} mm: frame parts within 3 mm of the plane (grey)")
        ax.legend(loc="lower left")
        fig.savefig(out / "route.png", dpi=120, bbox_inches="tight")
    except ImportError:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
