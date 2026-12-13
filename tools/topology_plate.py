#!/usr/bin/env python3
"""2-D topology optimisation of a flat plate (generative lightening of the gearbox plates).

Minimum compliance (SIMP, optimality criteria, density filter) of a plate of given outline under
several load cases, with solid rings kept round every hole.  The result is a density field, a
picture, and the outlines of the material that can be removed (lightening pockets) as polygons in
plate coordinates, ready to be cut from the plate in FreeCAD.

The problem description is a JSON file:

{
  "outline": [[y, z], ...],                 plate outline [mm], counter-clockwise
  "holes":   [{"name": .., "y": .., "z": .., "d": .., "ring": ..}],   ring = solid width kept round the hole [mm]
  "supports": ["Spacer..", ...],            holes whose ring is held fixed
  "load_cases": [{"name": .., "weight": 1, "forces": [{"hole": .., "fy": .., "fz": ..}]}],
  "element": 0.5,                           element size [mm]
  "volume_fraction": 0.4, "filter_radius": 1.2, "penalty": 3, "iterations": 80,
  "min_pocket_area": 6, "pocket_offset": 0.6, "corner_radius": 0.8
}

Run:  python tools/topology_plate.py problem.json --out results/generative/front_plate
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy import sparse
from scipy.sparse.linalg import spsolve


def element_stiffness(nu: float = 0.3) -> np.ndarray:
    """Bilinear quadrilateral, plane stress, unit modulus and thickness (Sigmund's 99-line code)."""
    k = np.array([1 / 2 - nu / 6, 1 / 8 + nu / 8, -1 / 4 - nu / 12, -1 / 8 + 3 * nu / 8,
                  -1 / 4 + nu / 12, -1 / 8 - nu / 8, nu / 6, 1 / 8 - 3 * nu / 8])
    return 1 / (1 - nu ** 2) * np.array([
        [k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7]],
        [k[1], k[0], k[7], k[6], k[5], k[4], k[3], k[2]],
        [k[2], k[7], k[0], k[5], k[6], k[3], k[4], k[1]],
        [k[3], k[6], k[5], k[0], k[7], k[2], k[1], k[4]],
        [k[4], k[5], k[6], k[7], k[0], k[1], k[2], k[3]],
        [k[5], k[4], k[3], k[2], k[1], k[0], k[7], k[6]],
        [k[6], k[3], k[4], k[1], k[2], k[7], k[0], k[5]],
        [k[7], k[2], k[1], k[4], k[3], k[6], k[5], k[0]]])


def point_in_polygon(y: np.ndarray, z: np.ndarray, polygon: list[list[float]]) -> np.ndarray:
    inside = np.zeros(y.shape, dtype=bool)
    n = len(polygon)
    for i in range(n):
        y1, z1 = polygon[i]
        y2, z2 = polygon[(i + 1) % n]
        crosses = ((z1 > z) != (z2 > z)) & (y < (y2 - y1) * (z - z1) / (z2 - z1 + 1e-30) + y1)
        inside ^= crosses
    return inside


def optimise(problem: dict, verbose: bool = True) -> dict:
    h = float(problem.get("element", 0.5))
    outline = problem["outline"]
    ys = [p[0] for p in outline]
    zs = [p[1] for p in outline]
    y0, y1 = min(ys), max(ys)
    z0, z1 = min(zs), max(zs)
    nely = int(math.ceil((z1 - z0) / h))   # rows (z)
    nelx = int(math.ceil((y1 - y0) / h))   # columns (y)
    cy = y0 + (np.arange(nelx) + 0.5) * h
    cz = z0 + (np.arange(nely) + 0.5) * h
    gy, gz = np.meshgrid(cy, cz)            # element centres, shape (nely, nelx)
    inside = point_in_polygon(gy, gz, outline)
    holes = problem.get("holes", [])
    void = np.zeros_like(inside)
    solid = np.zeros_like(inside)
    for hole in holes:
        distance = np.hypot(gy - hole["y"], gz - hole["z"])
        void |= distance < hole["d"] / 2
        solid |= (distance >= hole["d"] / 2) & (distance < hole["d"] / 2 + hole.get("ring", 1.5))
    # a solid rim along the outline
    rim = float(problem.get("rim", 1.2))
    if rim > 0:
        near_edge = np.zeros_like(inside)
        for i in range(len(outline)):
            ya, za = outline[i]
            yb, zb = outline[(i + 1) % len(outline)]
            dy, dz = yb - ya, zb - za
            length2 = dy * dy + dz * dz
            t = np.clip(((gy - ya) * dy + (gz - za) * dz) / max(length2, 1e-12), 0, 1)
            near_edge |= np.hypot(gy - (ya + t * dy), gz - (za + t * dz)) < rim
        solid |= near_edge & inside
    active = inside & ~void
    passive_solid = solid & active
    design = active & ~passive_solid

    nodes_y = nelx + 1
    nodes_z = nely + 1

    def node(ix: np.ndarray, iz: np.ndarray) -> np.ndarray:
        return iz * nodes_y + ix

    ex, ez = np.meshgrid(np.arange(nelx), np.arange(nely))
    n1 = node(ex, ez)
    n2 = node(ex + 1, ez)
    n3 = node(ex + 1, ez + 1)
    n4 = node(ex, ez + 1)
    edof = np.stack([2 * n1, 2 * n1 + 1, 2 * n2, 2 * n2 + 1, 2 * n3, 2 * n3 + 1, 2 * n4, 2 * n4 + 1], axis=-1)
    edof = edof.reshape(-1, 8)
    ndof = 2 * nodes_y * nodes_z
    KE = element_stiffness()
    iK = np.kron(edof, np.ones((8, 1), dtype=int)).flatten()
    jK = np.kron(edof, np.ones((1, 8), dtype=int)).flatten()

    # node coordinates
    nyg, nzg = np.meshgrid(y0 + np.arange(nodes_y) * h, z0 + np.arange(nodes_z) * h)
    node_y = nyg.flatten()
    node_z = nzg.flatten()

    def ring_nodes(hole: dict, width: float) -> np.ndarray:
        distance = np.hypot(node_y - hole["y"], node_z - hole["z"])
        return np.where((distance >= hole["d"] / 2 - 0.5 * h) & (distance <= hole["d"] / 2 + width))[0]

    by_name = {hole["name"]: hole for hole in holes}
    fixed = []
    for name in problem.get("supports", []):
        hole = by_name[name]
        for n in ring_nodes(hole, hole.get("ring", 1.5)):
            fixed += [2 * n, 2 * n + 1]
    fixed = np.unique(np.array(fixed, dtype=int))
    # nodes not attached to any active element are fixed too (keeps K regular)
    used = np.zeros(nodes_y * nodes_z, dtype=bool)
    used[edof[active.flatten()].reshape(-1) // 2] = True
    unused = np.where(~used)[0]
    fixed = np.unique(np.concatenate([fixed, 2 * unused, 2 * unused + 1]))
    free = np.setdiff1d(np.arange(ndof), fixed)

    cases = problem["load_cases"]
    F = np.zeros((ndof, len(cases)))
    weights = []
    for c, case in enumerate(cases):
        weights.append(case.get("weight", 1.0))
        for force in case["forces"]:
            hole = by_name[force["hole"]]
            nodes = ring_nodes(hole, min(hole.get("ring", 1.5), 1.0))
            # bearing load: spread over the half of the ring the force pushes into (cosine weighting)
            fy, fz = force.get("fy", 0.0), force.get("fz", 0.0)
            magnitude = math.hypot(fy, fz)
            if magnitude == 0:
                continue
            dy = node_y[nodes] - hole["y"]
            dz = node_z[nodes] - hole["z"]
            share = np.maximum((dy * fy + dz * fz) / (np.hypot(dy, dz) + 1e-9) / magnitude, 0.0)
            if share.sum() == 0:
                share = np.ones_like(share)
            share /= share.sum()
            F[2 * nodes, c] += fy * share
            F[2 * nodes + 1, c] += fz * share

    # density filter
    radius = float(problem.get("filter_radius", 1.2))
    r_cells = int(math.ceil(radius / h))
    rows, cols, vals = [], [], []
    index = np.arange(nelx * nely).reshape(nely, nelx)
    for dz in range(-r_cells, r_cells + 1):
        for dy in range(-r_cells, r_cells + 1):
            weight = radius - h * math.hypot(dy, dz)
            if weight <= 0:
                continue
            a = index[max(0, -dz):nely - max(0, dz), max(0, -dy):nelx - max(0, dy)]
            b = index[max(0, dz):nely + min(0, dz), max(0, dy):nelx + min(0, dy)]
            rows.append(a.flatten())
            cols.append(b.flatten())
            vals.append(np.full(a.size, weight))
    Hf = sparse.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(nelx * nely,) * 2)
    Hs = np.asarray(Hf.sum(axis=1)).flatten()

    volfrac = float(problem.get("volume_fraction", 0.4))
    penal = float(problem.get("penalty", 3.0))
    Emin = 1e-9
    design_f = design.flatten()
    passive_f = passive_solid.flatten()
    active_f = active.flatten()
    x = np.where(design_f, volfrac, 0.0)
    x[passive_f] = 1.0
    # the volume target counts the design region only
    target = volfrac * design_f.sum()
    history = []
    for iteration in range(int(problem.get("iterations", 80))):
        xf = (Hf @ x) / Hs
        xf[passive_f] = 1.0
        xf[~active_f] = 0.0
        stiffness = Emin + xf ** penal * (1.0 - Emin)
        stiffness[~active_f] = Emin
        sK = (KE.flatten()[None, :] * stiffness[:, None]).flatten()
        K = sparse.coo_matrix((sK, (iK, jK)), shape=(ndof, ndof)).tocsc()
        K = K[free, :][:, free]
        compliance = 0.0
        dc = np.zeros(nelx * nely)
        for c in range(len(cases)):
            U = np.zeros(ndof)
            U[free] = spsolve(K, F[free, c])
            ue = U[edof]
            ce = np.einsum("ij,jk,ik->i", ue, KE, ue)
            compliance += weights[c] * float((stiffness * ce).sum())
            dc += weights[c] * (-penal * xf ** (penal - 1) * (1.0 - Emin) * ce)
        dc = (Hf @ (dc / 1.0)) / Hs
        dc[~design_f] = 0.0
        # optimality criteria with bisection on the volume
        l1, l2, move = 1e-9, 1e9, 0.15
        x_design = x.copy()
        while (l2 - l1) / (l1 + l2) > 1e-4:
            mid = 0.5 * (l1 + l2)
            candidate = np.clip(x * np.sqrt(np.maximum(-dc, 0.0) / mid), np.maximum(0.0, x - move), np.minimum(1.0, x + move))
            candidate[~design_f] = x[~design_f]
            if candidate[design_f].sum() > target:
                l1 = mid
            else:
                l2 = mid
            x_design = candidate
        change = float(np.abs(x_design - x).max())
        x = x_design
        history.append(compliance)
        if verbose and (iteration % 10 == 0 or iteration < 3):
            print(f"  iteration {iteration:3d}: compliance {compliance:10.4f}, change {change:.3f}")
        if change < 0.005 and iteration > 20:
            break
    xf = (Hf @ x) / Hs
    xf[passive_f] = 1.0
    xf[~active_f] = 0.0
    return {"density": xf.reshape(nely, nelx), "y0": y0, "z0": z0, "h": h, "inside": inside, "void": void,
            "history": history, "design_area": float(design_f.sum() * h * h), "active_area": float(active_f.sum() * h * h)}


def pockets_from_density(result: dict, problem: dict) -> list[list[list[float]]]:
    """Material to remove as smoothed polygons (plate coordinates)."""
    from shapely.geometry import Polygon, MultiPolygon, box
    from shapely.ops import unary_union
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    density = result["density"]
    h = result["h"]
    nely, nelx = density.shape
    cy = result["y0"] + (np.arange(nelx) + 0.5) * h
    cz = result["z0"] + (np.arange(nely) + 0.5) * h
    removable = (density < 0.5) & result["inside"] & ~result["void"]
    figure = plt.figure()
    contours = plt.contour(cy, cz, removable.astype(float), levels=[0.5])
    plt.close(figure)
    shapes = []
    for path in contours.get_paths():
        for vertices in path.to_polygons():
            if len(vertices) >= 4:
                polygon = Polygon(vertices)
                if polygon.is_valid and polygon.area > 0:
                    shapes.append(polygon)
    if not shapes:
        return []
    merged = unary_union(shapes)
    outline = Polygon(problem["outline"])
    keep = [outline.exterior.buffer(float(problem.get("rim", 1.2)) + 0.2)]
    for hole in problem.get("holes", []):
        from shapely.geometry import Point
        keep.append(Point(hole["y"], hole["z"]).buffer(hole["d"] / 2 + hole.get("ring", 1.5) + 0.2, 32))
    keep_region = unary_union(keep)
    offset = float(problem.get("pocket_offset", 0.6))
    corner = float(problem.get("corner_radius", 0.8))
    pockets = merged.intersection(outline).difference(keep_region)
    pockets = pockets.buffer(-offset - corner).buffer(corner, 16)   # leave webs, round the corners
    pockets = pockets.simplify(0.15, preserve_topology=True)
    polygons = []
    geoms = pockets.geoms if isinstance(pockets, MultiPolygon) else [pockets]
    for polygon in geoms:
        if polygon.is_empty or polygon.area < float(problem.get("min_pocket_area", 6.0)):
            continue
        coords = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in polygon.exterior.coords[:-1]]
        polygons.append(coords)
    return polygons


def material_from_density(result: dict, problem: dict) -> dict:
    """The material itself as a smoothed free-form outline (a 'generative' plate without a rim).

    Used when the problem sets "material_outline": true (normally with "rim": 0).  Returns the exterior
    of the material region as the new plate outline and the closed openings inside it as pockets.
    The functional holes are not part of the result: they stay as separate circles in the CAD sketch,
    each surrounded by its solid ring.
    """
    from shapely.geometry import MultiPolygon, Point, Polygon, box
    from shapely.ops import unary_union

    density = result["density"]
    h = result["h"]
    nely, nelx = density.shape
    solid = (density >= 0.5) & result["inside"] & ~result["void"]
    cells = []
    for iz in range(nely):
        row = solid[iz]
        ix = 0
        while ix < nelx:                      # merge runs of solid cells along a row: a fast union
            if not row[ix]:
                ix += 1
                continue
            start = ix
            while ix < nelx and row[ix]:
                ix += 1
            z_a = result["z0"] + iz * h
            cells.append(box(result["y0"] + start * h, z_a, result["y0"] + ix * h, z_a + h))
    rings = [Point(hole["y"], hole["z"]).buffer(hole["d"] / 2 + hole.get("ring", 1.5), 48)
             for hole in problem.get("holes", [])]
    material = unary_union(cells + rings)
    close = float(problem.get("close_radius", 1.0))
    opening = float(problem.get("open_radius", 0.5))
    material = material.buffer(close, 16).buffer(-close, 16)        # fill pixel steps and notches
    material = material.buffer(-opening, 16).buffer(opening, 16)    # round the corners
    material = unary_union([material] + rings)                     # the rings are never eroded
    material = material.intersection(Polygon(problem["outline"]))
    material = material.simplify(0.15, preserve_topology=True)
    pieces = list(material.geoms) if isinstance(material, MultiPolygon) else [material]
    pieces = [p for p in pieces if not p.is_empty]
    main = max(pieces, key=lambda p: p.area)
    loose = [round(p.area, 1) for p in pieces if p is not main]
    min_area = float(problem.get("min_pocket_area", 6.0))
    pockets = []
    for interior in main.interiors:
        polygon = Polygon(interior)
        if polygon.area >= min_area:
            pockets.append([[round(float(p[0]), 3), round(float(p[1]), 3)] for p in polygon.exterior.coords[:-1]])
    plate = Polygon(main.exterior, [p for p in pockets])
    hole_area = sum(math.pi * hole["d"] ** 2 / 4 for hole in problem.get("holes", []))
    return {
        "material_outline": [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in main.exterior.coords[:-1]],
        "pockets": pockets,
        "material_area_mm2": round(plate.area - hole_area, 1),
        "loose_pieces_mm2": loose,
    }


def plot(result: dict, problem: dict, pockets: list, path: Path, title: str, material: dict | None = None) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as Patch, Circle

    density = np.where(result["inside"] & ~result["void"], result["density"], np.nan)
    nely, nelx = density.shape
    h = result["h"]
    extent = [result["y0"], result["y0"] + nelx * h, result["z0"], result["z0"] + nely * h]
    fig, axes = plt.subplots(1, 2, figsize=(9, 7))
    axes[0].imshow(density, origin="lower", extent=extent, cmap="Greys", vmin=0, vmax=1)
    axes[0].set_title("optimised density")
    if material is not None:
        axes[1].add_patch(Patch(problem["outline"], closed=True, fill=False, ec="0.6", ls="--", lw=0.8))
        outline = Patch(material["material_outline"], closed=True, fill=True, color="#d9c27a", ec="k")
    else:
        outline = Patch(problem["outline"], closed=True, fill=True, color="#d9c27a", ec="k")
    axes[1].add_patch(outline)
    for pocket in pockets:
        axes[1].add_patch(Patch(pocket, closed=True, color="white", ec="k", lw=0.6))
    for hole in problem["holes"]:
        axes[1].add_patch(Circle((hole["y"], hole["z"]), hole["d"] / 2, color="white", ec="k", lw=0.6))
    for ax in axes:
        ax.set_aspect("equal")
        ax.set_xlim(extent[0] - 2, extent[1] + 2)
        ax.set_ylim(extent[2] - 2, extent[3] + 2)
        ax.set_xlabel("y [mm]")
    axes[0].set_ylabel("z [mm]")
    axes[1].set_title("generated plate" if material is not None else "lightening pockets")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("problem", type=Path)
    parser.add_argument("--out", type=Path, required=True, help="output prefix (without extension)")
    args = parser.parse_args()
    problem = json.loads(args.problem.read_text())
    result = optimise(problem)
    from shapely.geometry import Polygon
    args.out.parent.mkdir(parents=True, exist_ok=True)
    if problem.get("material_outline"):
        material = material_from_density(result, problem)
        plot(result, problem, material["pockets"], args.out.with_suffix(".png"), problem.get("title", args.out.name), material)
        summary = dict(material)
        summary["design_domain_mm2"] = round(result["active_area"], 1)
        summary["material_fraction"] = round(material["material_area_mm2"] / max(result["active_area"], 1e-9), 3)
        summary["compliance_history"] = [round(c, 5) for c in result["history"]]
        args.out.with_suffix(".json").write_text(json.dumps(summary, indent=1))
        print(f"generated outline with {len(material['material_outline'])} vertices and {len(material['pockets'])} openings, "
              f"{material['material_area_mm2']:.0f} mm2 of material ({100 * summary['material_fraction']:.0f} % of the domain)"
              + (f"; loose pieces dropped: {material['loose_pieces_mm2']}" if material["loose_pieces_mm2"] else "")
              + f"; written {args.out.with_suffix('.json')}")
        return 0
    pockets = pockets_from_density(result, problem)
    removed = sum(Polygon(p).area for p in pockets)
    plot(result, problem, pockets, args.out.with_suffix(".png"), problem.get("title", args.out.name))
    summary = {"pockets": pockets, "removed_area_mm2": round(removed, 1), "plate_area_mm2": round(result["active_area"], 1),
               "removed_fraction": round(removed / max(result["active_area"], 1e-9), 3),
               "compliance_history": [round(c, 5) for c in result["history"]]}
    args.out.with_suffix(".json").write_text(json.dumps(summary, indent=1))
    print(f"{len(pockets)} pockets, {removed:.0f} of {result['active_area']:.0f} mm2 removed "
          f"({100 * summary['removed_fraction']:.0f} %); written {args.out.with_suffix('.json')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
