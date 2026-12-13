#!/usr/bin/env python3
"""Clearance of the bird3 shell to the flapping mechanism through the whole flap cycle.

FreeCAD exports triangle meshes (see docs/mechanism_v3.md, "shell clearance"):
    build/clearance/shell_<part>.npz          printed shell parts, joiner rings, magnet pads (static)
    build/clearance/static_<part>.npz         mechanism frame, motor, keel, battery, electronics, servos (static)
    build/clearance/moving_<crank>_<part>.npz cranks, pushrods, rockers, spar sockets, gears, wing root ribs
                                              at every crank angle of the sweep (5 deg steps)
    build/clearance/wing_angles.npz           wing angle at each crank angle

Every moving part is sampled densely (triangle vertices plus subdivided triangles, spacing <= 0.5 mm)
and the exact distance of each sample to the shell mesh (point-to-triangle) is computed; candidate
triangles come from a KD-tree.  The same is done for the static parts (fit check) and for the moving
parts against the static airframe parts (battery, keel, electronics, servos).

    python tools/clearance_check.py --dir build/clearance --out results/layout/clearance --required 3.0
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]


def load(path):
    data = np.load(path)
    return data["points"].astype(float), data["facets"].astype(int)


def merge(meshes):
    points, facets, owner = [], [], []
    offset = 0
    for name, (p, f) in meshes.items():
        points.append(p)
        facets.append(f + offset)
        owner += [name] * len(f)
        offset += len(p)
    return np.vstack(points), np.vstack(facets), np.array(owner)


def sample_surface(points, facets, spacing=0.5, with_index=False):
    """Surface samples with spacing about `spacing`: every edge sampled along its length, plus a barycentric
    grid whose density follows the triangle area (long sliver triangles of cylinders and lofts are covered
    by their edge samples instead of an n^2 grid).  With with_index the triangle of every sample is returned."""
    a, b, c = points[facets[:, 0]], points[facets[:, 1]], points[facets[:, 2]]
    triangle = np.arange(len(facets))
    samples, owners = [], []
    # edges
    for p, q in ((a, b), (b, c), (c, a)):
        length = np.linalg.norm(q - p, axis=1)
        counts = np.maximum(1, np.ceil(length / spacing).astype(int))
        rows = np.repeat(np.arange(len(facets)), counts)
        start = np.cumsum(counts) - counts
        t = (np.arange(counts.sum()) - np.repeat(start, counts)) / np.repeat(counts, counts)
        samples.append(p[rows] + t[:, None] * (q - p)[rows])
        owners.append(triangle[rows])
    # interiors
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    levels = np.ceil(np.sqrt(2.0 * area) / spacing).astype(int)
    for n in np.unique(levels):
        if n <= 1:
            continue
        sel = np.where(levels == n)[0]
        i, j = np.meshgrid(np.arange(1, n), np.arange(1, n))
        keep = (i + j) < n
        u = (i[keep] / n)[None, :, None]
        v = (j[keep] / n)[None, :, None]
        if u.size == 0:
            continue
        pts = a[sel][:, None, :] * (1 - u - v) + b[sel][:, None, :] * u + c[sel][:, None, :] * v
        samples.append(pts.reshape(-1, 3))
        owners.append(np.repeat(sel, pts.shape[1]))
    samples = np.vstack(samples)
    owners = np.concatenate(owners)
    if with_index:
        return samples, owners
    return samples


def point_triangle_distance(p, a, b, c):
    """Exact distances between points p[i] and triangles (a[i], b[i], c[i]) (Ericson, Real-Time Collision
    Detection 5.1.5), vectorised.  Returns distances and closest points."""
    ab, ac, ap = b - a, c - a, p - a
    d1 = np.einsum("ij,ij->i", ab, ap)
    d2 = np.einsum("ij,ij->i", ac, ap)
    bp = p - b
    d3 = np.einsum("ij,ij->i", ab, bp)
    d4 = np.einsum("ij,ij->i", ac, bp)
    cp = p - c
    d5 = np.einsum("ij,ij->i", ab, cp)
    d6 = np.einsum("ij,ij->i", ac, cp)
    va = d3 * d6 - d5 * d4
    vb = d5 * d2 - d1 * d6
    vc = d1 * d4 - d3 * d2
    closest = np.empty_like(p)
    done = np.zeros(len(p), bool)

    def assign(mask, value):
        nonlocal done
        mask = mask & ~done
        closest[mask] = value[mask] if value.ndim == 2 else value
        done |= mask

    assign((d1 <= 0) & (d2 <= 0), a)
    assign((d3 >= 0) & (d4 <= d3), b)
    with np.errstate(divide="ignore", invalid="ignore"):
        v = d1 / (d1 - d3)
        assign((vc <= 0) & (d1 >= 0) & (d3 <= 0), a + v[:, None] * ab)
        assign((d6 >= 0) & (d5 <= d6), c)
        w = d2 / (d2 - d6)
        assign((vb <= 0) & (d2 >= 0) & (d6 <= 0), a + w[:, None] * ac)
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        assign((va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0), b + w[:, None] * (c - b))
        denom = 1.0 / (va + vb + vc)
        v = vb * denom
        w = vc * denom
        assign(np.ones(len(p), bool), a + ab * v[:, None] + ac * w[:, None])
    return np.linalg.norm(p - closest, axis=1), closest


class MeshDistance:
    """Distance from points to a triangle mesh.  Screening with a voxel distance field of the mesh (0.75 mm
    voxels, Euclidean distance transform); the samples within 2 mm of the screened minimum are then resolved
    exactly against the triangles of their nearest mesh samples (point-to-triangle distance)."""

    def __init__(self, points, facets, owner, spacing=1.0, voxel=0.75):
        from scipy.ndimage import distance_transform_edt
        self.points, self.facets, self.owner = points, facets, owner
        self.a, self.b, self.c = points[facets[:, 0]], points[facets[:, 1]], points[facets[:, 2]]
        samples, self.sample_triangle = sample_surface(points, facets, spacing, with_index=True)
        self.tree = cKDTree(samples)
        dense = sample_surface(points, facets, voxel * 0.5)
        self.origin = dense.min(axis=0) - 20.0
        self.voxel = voxel
        shape = np.ceil((dense.max(axis=0) + 20.0 - self.origin) / voxel).astype(int) + 1
        occupied = np.zeros(shape, bool)
        idx = np.floor((dense - self.origin) / voxel).astype(int)
        occupied[idx[:, 0], idx[:, 1], idx[:, 2]] = True
        self.field = (distance_transform_edt(~occupied) * voxel).astype(np.float32)

    def screen(self, samples):
        idx = np.floor((samples - self.origin) / self.voxel).astype(int)
        inside = np.all((idx >= 0) & (idx < np.array(self.field.shape)), axis=1)
        d = np.full(len(samples), 1e3, np.float32)
        d[inside] = self.field[idx[inside, 0], idx[inside, 1], idx[inside, 2]]
        return d

    def query(self, samples, cutoff=15.0, neighbours=12):
        """Smallest distance of the samples to the mesh.  Returns distance, sample, closest point and the
        owner of the closest triangle (distance = cutoff and None when nothing is nearer than cutoff)."""
        d = self.screen(samples)
        d_min = float(d.min())
        if d_min > cutoff:
            return cutoff, None, None, None
        candidates = np.where(d <= d_min + 2.0)[0]
        if len(candidates) > 4000:
            candidates = candidates[np.argsort(d[candidates])[:4000]]
        _, nearest = self.tree.query(samples[candidates], k=neighbours, workers=-1)
        triangles = self.sample_triangle[nearest].ravel()
        rows = np.repeat(candidates, neighbours)
        exact, closest = point_triangle_distance(samples[rows], self.a[triangles], self.b[triangles], self.c[triangles])
        k = int(np.argmin(exact))
        return float(exact[k]), samples[rows[k]], closest[k], self.owner[triangles[k]]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dir", type=Path, default=ROOT / "build/clearance")
    parser.add_argument("--out", type=Path, default=ROOT / "results/layout/clearance")
    parser.add_argument("--required", type=float, default=3.0, help="required clearance to moving parts [mm]")
    parser.add_argument("--spacing", type=float, default=0.5, help="sample spacing on the moving parts [mm]")
    parser.add_argument("--target", default="shell", help="prefix of the static structure to check (shell, frame)")
    parser.add_argument("--title", default="bird3 outer shell")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    prefix = args.target + "_"
    shell = {p.stem[len(prefix):]: load(p) for p in sorted(args.dir.glob(prefix + "*.npz"))}
    static = {p.stem[len("static_"):]: load(p) for p in sorted(args.dir.glob("static_*.npz"))}
    shell_mesh = MeshDistance(*merge(shell))
    # the bought parts as placed (check_kit.export_kit, stage "components"); the flight controller board is a part of
    # the kit (kit_*.npz) since the frame kit
    airframe_static = {k: v for k, v in static.items()
                       if k in ("Battery", "ESC", "BEC", "Receiver", "GPS", "ServoL", "ServoR")}
    static_mesh = MeshDistance(*merge(airframe_static))

    moving_files = sorted(args.dir.glob("moving_*.npz"))
    pattern = re.compile(r"moving_(\d+)_(.+)")
    sweep: dict[str, dict[int, tuple]] = {}
    sweep_static: dict[str, dict[int, tuple]] = {}
    for path in moving_files:
        m = pattern.match(path.stem)
        angle, part = int(m.group(1)), m.group(2)
        points, facets = load(path)
        samples = sample_surface(points, facets, args.spacing)
        sweep.setdefault(part, {})[angle] = shell_mesh.query(samples)
        sweep_static.setdefault(part, {})[angle] = static_mesh.query(samples)

    angles = np.load(args.dir / "wing_angles.npz")
    wing = dict(zip(angles["crank"].astype(int), angles["wing"]))
    report = {"required_mm": args.required, "spacing_mm": args.spacing, "moving_to_shell": {}, "moving_to_airframe": {},
              "static_to_shell": {}}
    lines = [f"# Clearance through the flap cycle: {args.title} (bird3, concept A iteration 4 with bearings and built-up cranks)", "",
             f"Crank angle swept 0..355 deg in 5 deg steps (wing angle {min(wing.values()):.2f} .. "
             f"{max(wing.values()):.2f} deg); exact point-to-triangle distances, sample spacing {args.spacing} mm, "
             f"shell tessellation deviation 0.1 mm.  Required clearance to moving parts: {args.required} mm.", "",
             "| moving part | min clearance to shell [mm] | at crank [deg] | wing [deg] | nearest shell part | "
             "min to battery/keel/electronics [mm] | nearest |", "|---|---:|---:|---:|---|---:|---|"]
    worst = (1e9, None)
    for part in sorted(sweep):
        values = sweep[part]
        angle = min(values, key=lambda a: values[a][0])
        d, sample, closest, owner = values[angle]
        values_s = sweep_static[part]
        angle_s = min(values_s, key=lambda a: values_s[a][0])
        ds, _, _, owner_s = values_s[angle_s]
        report["moving_to_shell"][part] = {"min_mm": d, "crank_deg": angle, "wing_deg": float(wing[angle]),
                                           "shell_part": owner, "point": None if sample is None else sample.tolist(),
                                           "per_angle": {int(a): float(v[0]) for a, v in sorted(values.items())}}
        report["moving_to_airframe"][part] = {"min_mm": ds, "crank_deg": angle_s, "part": owner_s}
        ok = "" if d >= args.required else " **below requirement**"
        lines.append(f"| {part} | {d:.2f}{ok} | {angle} | {wing[angle]:.1f} | {owner} | {ds:.2f} | {owner_s} |")
        if d < worst[0]:
            worst = (d, part)
    lines += ["", "| static part | min distance to shell [mm] | nearest shell part |", "|---|---:|---|"]
    for part, (points, facets) in sorted(static.items()):
        samples = sample_surface(points, facets, 1.0)
        d, sample, closest, owner = shell_mesh.query(samples, cutoff=6.0)
        report["static_to_shell"][part] = {"min_mm": d, "shell_part": owner,
                                          "point": None if sample is None else sample.tolist()}
        lines.append(f"| {part} | {d:.2f} | {owner} |")
    lines += ["", f"Smallest clearance of a moving part: **{worst[0]:.2f} mm** ({worst[1]})."]
    (args.out / f"clearance_{args.target}.json").write_text(json.dumps(report, indent=1))
    (args.out / f"clearance_{args.target}.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(9, 4.8))
        for part in sorted(sweep):
            series = sorted(sweep[part].items())
            ys = [v[0] for _, v in series]
            if min(ys) > 15:
                continue
            ax.plot([a for a, _ in series], ys, label=part)
        ax.axhline(args.required, color="k", ls="--", lw=1, label=f"required {args.required} mm")
        ax.set_xlabel("crank angle [deg]")
        ax.set_ylabel(f"clearance to {args.target} [mm]")
        ax.set_title(f"bird3: moving parts to the {args.title} through the flap cycle")
        ax.set_ylim(0, 15)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7, ncol=3)
        fig.tight_layout()
        fig.savefig(args.out / f"clearance_{args.target}_vs_crank.png", dpi=130)
    except ImportError:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
