#!/usr/bin/env python3
"""Generative wireframe frame for bird3: replaces the keel plate and the outer shell.

Method: truss layout optimisation on a ground structure (Dorn, Gomory & Greenberg 1964; Gilbert & Tyas
2003), the generative-design method behind most "lattice / skeleton" tools.

  envelope   the bird fuselage from cad/bird3_shell_sections.json; surface nodes sit on rings around
             it (inset by the strut radius), so the frame keeps the bird outline ("wireframe shell")
  mounts     nodes at the real interfaces: the M2 holes of the mechanism bulkheads, the torsion-bar
             anchor, a battery tray (battery strapped underneath, removable downwards), flight-controller
             grommets, receiver, GPS pad, tail servos, tail hub
  keep-outs  everything the mechanism sweeps through the flap cycle (72 crank positions exported from
             FreeCAD, dilated by the 3 mm clearance plus the strut radius), the wing spar sweep through
             the shoulder window, the static parts (motor, bulkheads, bars, electronics) and the battery
             removal path
  loads      flight pull-up (+4 g, tail download), lateral 3 g, launch/landing slide 4 g, belly landing
             10 g (battery on the ground), one wing blocked (torsion-bar torque 1.44 N m at the anchor),
             tail roll moment, and three "connectivity" cases (0.05 N on every surface node) that make
             every node of the wireframe shell part of a stable load path
  LP         minimise the strut volume sum(L_i A_i) subject to equilibrium in every load case and
             |q_i| <= sigma_case A_i (plastic multi-load-case formulation, scipy HiGHS)
  sizing     d = max(printable minimum, stress, Euler buckling with safety factor), then an elastic
             truss analysis of the sized frame checks stresses, buckling, deflections and the first
             natural frequencies with the component masses (flapping at ~8-12 Hz)

Material default: PA12 by MJF/SLS (one piece, no supports); FDM PA-CF/PETG in two halves is the
alternative (docs/mechanism_v3.md).

    python tools/wireframe_frame.py                  # results/generative/wireframe/{frame.json,report.md,*.png}
    python tools/wireframe_frame.py --variant skeleton   # real loads only (no wireframe shell)
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
from scipy import sparse
from scipy.ndimage import distance_transform_edt
from scipy.optimize import linprog
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
G = 9.81

MATERIALS = {
    # E [MPa], density [g/mm^3], allowable stresses [MPa] for fatigue-loaded flight cases, rare cases, abnormal cases
    "PA12-MJF": {"E": 1800.0, "rho": 1.01e-3, "flight": 12.0, "rare": 24.0, "abnormal": 32.0, "d_min": 1.4},
    "PA-CF-FDM": {"E": 4500.0, "rho": 1.20e-3, "flight": 15.0, "rare": 30.0, "abnormal": 40.0, "d_min": 1.6},
}

# ----------------------------------------------------------------------------------------- envelope


def load_sections():
    data = json.loads((ROOT / "cad/bird3_shell_sections.json").read_text())
    return np.array(data["sections"], float)


SECTIONS = load_sections()


def section(x):
    x = np.clip(x, SECTIONS[0, 0], SECTIONS[-1, 0])
    return [np.interp(x, SECTIONS[:, 0], SECTIONS[:, k]) for k in range(1, 5)]


def envelope_sd(points):
    """Signed distance (negative inside) of points to the fuselage envelope, measured in the section plane."""
    points = np.atleast_2d(points)
    w, zb, zt, r = section(points[:, 0])
    h2 = (zt - zb) / 2.0
    r = np.minimum(np.minimum(r, w), h2)
    zc = (zt + zb) / 2.0
    qy = np.abs(points[:, 1]) - (w - r)
    qz = np.abs(points[:, 2] - zc) - (h2 - r)
    outside = np.hypot(np.maximum(qy, 0.0), np.maximum(qz, 0.0))
    inside = np.minimum(np.maximum(qy, qz), 0.0)
    sd = outside + inside - r
    beyond = (points[:, 0] < SECTIONS[0, 0]) | (points[:, 0] > SECTIONS[-1, 0])
    sd[beyond] = np.maximum(sd[beyond], 1.0)
    return sd


def ring_points(x, n, inset):
    """n points around the section at x (first one on top, symmetric about y = 0), inset from the surface."""
    w, zb, zt, r = [float(v) for v in section(x)]
    zc = (zt + zb) / 2.0
    pts = []
    for k in range(n):
        phi = 2.0 * math.pi * k / n
        direction = np.array([math.sin(phi), math.cos(phi)])      # (y, z) from the top towards +y
        lo, hi = 0.0, 200.0
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            p = np.array([[x, mid * direction[0], zc + mid * direction[1]]])
            if envelope_sd(p)[0] < -inset:
                lo = mid
            else:
                hi = mid
        pts.append((x, round(lo * direction[0], 4), round(zc + lo * direction[1], 4)))
    return pts


def perimeter(x):
    w, zb, zt, r = [float(v) for v in section(x)]
    h = zt - zb
    r = min(r, w, h / 2)
    return 2 * (2 * (w - r) + (h - 2 * r)) + 2 * math.pi * r


# ----------------------------------------------------------------------------------------- keep-outs

GRID_ORIGIN = np.array([-160.0, -46.0, -56.0])
GRID_SHAPE = (382, 93, 118)
GRID_STEP = 1.0


def to_index(points):
    return np.floor((points - GRID_ORIGIN) / GRID_STEP).astype(int)


def mark(grid, points):
    idx = to_index(points)
    ok = np.all((idx >= 0) & (idx < np.array(GRID_SHAPE)), axis=1)
    idx = idx[ok]
    grid[idx[:, 0], idx[:, 1], idx[:, 2]] = True


def sample_mesh(path, spacing=0.7):
    data = np.load(path)
    p, f = data["points"].astype(float), data["facets"].astype(int)
    a, b, c = p[f[:, 0]], p[f[:, 1]], p[f[:, 2]]
    longest = np.max(np.stack([np.linalg.norm(b - a, axis=1), np.linalg.norm(c - b, axis=1), np.linalg.norm(a - c, axis=1)]), axis=0)
    levels = np.maximum(1, np.ceil(longest / spacing).astype(int))
    out = [p]
    for n in np.unique(levels):
        sel = levels == n
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        keep = (i + j) <= n
        u = (i[keep] / n)[None, :, None]
        v = (j[keep] / n)[None, :, None]
        out.append((a[sel][:, None, :] * (1 - u - v) + b[sel][:, None, :] * u + c[sel][:, None, :] * v).reshape(-1, 3))
    return np.vstack(out)


def box_points(lo, hi, step=0.7):
    axes = [np.arange(l, h + 1e-9, step) for l, h in zip(lo, hi)]
    g = np.meshgrid(*axes, indexing="ij")
    return np.column_stack([a.ravel() for a in g])


def build_keepouts(mesh_dir: Path, layout: dict, clearance: float, strut_radius: float):
    t0 = time.time()
    moving = np.zeros(GRID_SHAPE, bool)
    for path in sorted(mesh_dir.glob("moving_*.npz")):
        mark(moving, sample_mesh(path))
    # Wing spar sweep through the shoulder window (spar 4 mm, from the socket outwards, -16..+24 deg).
    hy, hz = layout["hinge_y"], layout["hinge_z"]
    for side in (1.0, -1.0):
        for theta in np.radians(np.arange(-17.0, 25.5, 1.0)):
            s = np.arange(0.0, 45.0, 0.5)
            for xs in np.arange(layout["spar_x"][0], layout["spar_x"][1] + 0.1, 1.0):
                for dr in (-2.0, 0.0, 2.0):
                    pts = np.column_stack([np.full_like(s, xs), side * (hy + s * math.cos(theta)) - side * dr * math.sin(theta),
                                           hz + s * math.sin(theta) + dr * math.cos(theta)])
                    mark(moving, pts)
    static = np.zeros(GRID_SHAPE, bool)
    for path in sorted(mesh_dir.glob("static_*.npz")):
        name = path.stem[len("static_"):]
        if name in ("Keel",) or name.startswith("Servo"):
            continue
        mark(static, sample_mesh(path))
    # Servos at the frame layout position (moved 3 mm aft of the airframe-sheet position).
    for side in (1.0, -1.0):
        sx, sy, sz = layout["servo_centre"]
        lo = np.array([sx - 11.5, side * sy - 6.0, sz - 11.0])
        hi = np.array([sx + 11.5, side * sy + 6.0, sz + 11.0])
        mark(static, box_points(np.minimum(lo, hi), np.maximum(lo, hi)))
    # Battery and its removal path (straight down out of the frame).
    bx = layout["battery_x"]
    mark(static, box_points([bx - 37.5, -17.0, -60.0], [bx + 37.5, 17.0, -18.0]))
    d_moving = distance_transform_edt(~moving) * GRID_STEP
    d_static = distance_transform_edt(~static) * GRID_STEP
    keep_moving = d_moving <= clearance + strut_radius + 0.5
    keep_static = d_static <= 1.0 + strut_radius + 0.5
    print(f"keep-outs: {time.time() - t0:.1f} s, moving {keep_moving.mean() * 100:.1f} %, static {keep_static.mean() * 100:.1f} % of the grid")
    return keep_moving, keep_static, d_moving


def lookup(grid, points):
    idx = to_index(points)
    ok = np.all((idx >= 0) & (idx < np.array(GRID_SHAPE)), axis=1)
    out = np.ones(len(points), bool)
    out[ok] = grid[idx[ok, 0], idx[ok, 1], idx[ok, 2]]
    return out


# ----------------------------------------------------------------------------------------- nodes and loads


def default_layout(battery_x=99.0):
    return {
        "hinge_y": 22.0, "hinge_z": 37.5, "spar_x": (93.0, 107.0),
        "battery_x": battery_x, "servo_centre": (18.0, 7.2, 3.0),
    }


def mount_nodes(layout):
    bx = layout["battery_x"]
    sx, sy, sz = layout["servo_centre"]
    m = []

    def add(group, xyz, mass_share=None):
        m.append({"group": group, "xyz": [float(v) for v in xyz]})

    # Mechanism interface (M2 holes of the CFRP bulkheads, brackets on their outer faces).
    for y in (15.0, -15.0):
        add("mechanism", (40.3, y, -4.5))
        add("mechanism", (83.0, y, -4.5))
    add("mechanism", (40.3, 0.0, 42.5))
    add("mechanism", (83.0, 0.0, 42.5))
    add("mechanism", (63.5, 0.0, -8.5))
    # Torsion-bar anchor (7075 block x -73..-69, y +-26, z 33.5..41.5), clamped top and bottom near its ends.
    for y in (24.0, -24.0):
        add("anchor", (-71.0, y, 42.6))
        add("anchor", (-71.0, y, 32.4))
    # Battery tray above the battery (battery strapped underneath, removable downwards) and fore/aft stops.
    for dx in (-34.0, 0.0, 34.0):
        for y in (19.5, -19.5):              # just outboard of the 34 mm wide battery: struts can pass beside it
            add("tray", (bx + dx, y, -16.6))
    add("stop", (bx + 39.0, 0.0, -23.0))
    add("stop", (bx - 39.0, 0.0, -23.0))
    # Flight controller grommets (30.5 mm pattern under the board).
    for dx in (-15.25, 15.25):
        for y in (15.25, -15.25):
            add("fc", (128.0 + dx, y, -11.6))
    add("receiver", (154.0, 0.0, -9.6))
    for dx in (-6.0, 6.0):
        for y in (6.0, -6.0):
            add("gps", (140.0 + dx, y, 28.0))
    # Tail servos: mounting tabs fore and aft, lower support.
    for side in (1.0, -1.0):
        add("servo", (sx - 13.5, side * sy, sz + 6.0))
        add("servo", (sx + 13.5, side * sy, sz + 6.0))
        add("servo", (sx, side * sy, sz - 12.0))
    # Tail hub (tail axle block behind the last ring).
    add("tail", (-145.0, 4.5, 19.0))
    add("tail", (-145.0, -4.5, 19.0))
    add("tail", (-145.0, 0.0, 25.6))
    return m


def build_nodes(layout, spacing_x=14.0, spacing_around=15.0, inset=1.25):
    xs = list(np.arange(SECTIONS[0, 0], SECTIONS[-1, 0] - 3.0, spacing_x))
    if SECTIONS[-1, 0] - 4.0 - xs[-1] > 0.4 * spacing_x:
        xs.append(SECTIONS[-1, 0] - 4.0)
    nodes, kinds, ring_of = [], [], []
    bx = layout["battery_x"]
    for ring, x in enumerate(xs):
        n = int(round(perimeter(x) / spacing_around / 2.0)) * 2
        n = max(6, min(14, n))
        for p in ring_points(x, n, inset):
            px, py, pz = p
            # openings: shoulder windows (wing spar) and the battery bay underneath
            if 90.0 <= px <= 110.0 and abs(py) >= 15.0 and 22.0 <= pz <= 66.0:
                continue
            if bx - 39.0 <= px <= bx + 39.0 and abs(py) <= 19.0 and pz <= -16.0:
                continue
            nodes.append(p)
            kinds.append("surface")
            ring_of.append(ring)
    mounts = mount_nodes(layout)
    for m in mounts:
        nodes.append(tuple(m["xyz"]))
        kinds.append(m["group"])
        ring_of.append(-1)
    return np.array(nodes, float), kinds, np.array(ring_of), xs


def node_angles(nodes):
    zc = np.array([(section(x)[1] + section(x)[2]) / 2.0 for x in nodes[:, 0]])
    return np.arctan2(nodes[:, 1], nodes[:, 2] - zc)


def structured_pairs(nodes, kinds, ring_of, mount_neighbours=14, max_mount=75.0):
    """Ground structure of a lattice tube: ring struts between neighbouring nodes of a ring, longerons and both
    diagonals of every quad between neighbouring rings, and from every mount node short struts to its nearest
    nodes.  (An unstructured ground structure gives a 'jungle' that nobody can build or cover.)"""
    surface = np.array([k == "surface" for k in kinds])
    phi = node_angles(nodes)
    out = set()
    rings = sorted(set(ring_of[surface]))
    for r in rings:
        ids = np.where(surface & (ring_of == r))[0]
        order = ids[np.argsort(phi[ids])]
        for a, b in zip(order, np.roll(order, -1)):
            if a != b and (phi[b] - phi[a]) % (2 * math.pi) < 1.2:
                out.add((min(a, b), max(a, b)))
    for r0, r1 in zip(rings[:-1], rings[1:]):
        for ra, rb in ((r0, r1), (r1, r0)):
            ids_a = np.where(surface & (ring_of == ra))[0]
            ids_b = np.where(surface & (ring_of == rb))[0]
            order_b = ids_b[np.argsort(phi[ids_b])]
            for a in ids_a:
                diff = (phi[order_b] - phi[a] + math.pi) % (2 * math.pi) - math.pi
                k = int(np.argmin(np.abs(diff)))
                for step in (-1, 0, 1):
                    b = order_b[(k + step) % len(order_b)]
                    d = abs((phi[b] - phi[a] + math.pi) % (2 * math.pi) - math.pi)
                    if d < 1.6 * 2.0 * math.pi / len(order_b):
                        out.add((min(a, b), max(a, b)))
    tree = cKDTree(nodes)
    for i, kind in enumerate(kinds):
        if kind == "surface":
            continue
        for j in tree.query_ball_point(nodes[i], 45.0):
            if j != i:
                out.add((min(i, j), max(i, j)))
        dist, idx = tree.query(nodes[i], k=mount_neighbours + 1, distance_upper_bound=max_mount)
        for d, j in zip(dist[1:], idx[1:]):
            if np.isfinite(d):
                out.add((min(i, j), max(i, j)))
    return np.array(sorted(out), int)


def candidate_members(nodes, kinds, ring_of, keep_moving, keep_static, strut_radius):
    pairs = structured_pairs(nodes, kinds, ring_of)
    is_mount = np.array([k != "surface" for k in kinds])
    is_mechanism = np.array([k == "mechanism" for k in kinds])
    length = np.linalg.norm(nodes[pairs[:, 0]] - nodes[pairs[:, 1]], axis=1)
    good = np.ones(len(pairs), bool)
    for k, (a, b) in enumerate(pairs):
        pa, pb = nodes[a], nodes[b]
        n = max(3, int(length[k] / 0.8))
        t = np.linspace(0.0, 1.0, n)
        pts = pa[None, :] + t[:, None] * (pb - pa)[None, :]
        # the member must stay inside the envelope ...
        # (0.6 mm tolerance: where the outline is concave - the flaring tail, the neck - a straight chord
        #  between two rings bulges slightly outside the nominal surface)
        if np.any(envelope_sd(pts) > 0.0):
            good[k] = False
            continue
        s = t * length[k]
        # ... clear of everything that moves (a bracket on a bulkhead face may start inside the dilated zone of a
        # gear behind that bulkhead: the first 3 mm at mechanism nodes are exempt; the clearance check of the
        # finished frame measures the real distance) ...
        free_moving = np.ones(n, bool)
        if is_mechanism[a]:
            free_moving &= s > 3.0
        if is_mechanism[b]:
            free_moving &= s < length[k] - 3.0
        if np.any(lookup(keep_moving, pts[free_moving])):
            good[k] = False
            continue
        # ... and of the static parts, except for the first 6 mm at a mount node (the part it holds)
        free = np.ones(n, bool)
        exempt = min(6.0, 0.25 * length[k])          # a strut may never pass through the part it holds
        if is_mount[a]:
            free &= s > exempt
        if is_mount[b]:
            free &= s < length[k] - exempt
        if np.any(lookup(keep_static, pts[free])):
            good[k] = False
            continue
        # surface members must stay near the surface (a lattice skin, not a jungle through the inside)
        if not is_mount[a] and not is_mount[b]:
            if np.min(envelope_sd(pts)) < -9.0:
                good[k] = False
    pairs, length = pairs[good], length[good]
    return pairs, length


def member_span(nodes, pairs, idx):
    """Orthonormal basis (rows) of the directions the candidate struts of a node can carry."""
    sel = pairs[(pairs[:, 0] == idx) | (pairs[:, 1] == idx)]
    if len(sel) == 0:
        return np.zeros((0, 3))
    e = nodes[sel[:, 1]] - nodes[sel[:, 0]]
    e /= np.linalg.norm(e, axis=1)[:, None]
    _, s, vt = np.linalg.svd(e, full_matrices=False)
    return vt[s > 0.08 * s[0]]


def base_members(nodes, kinds, ring_of, pairs):
    """Shape-defining lattice of the wireframe shell, taken from the valid candidates: each ring closed around
    the section (where no opening interrupts it) and longerons from every surface node to the node of the next
    ring with the nearest angle around the section."""
    surface = np.array([k == "surface" for k in kinds])
    zc = np.array([(section(x)[1] + section(x)[2]) / 2.0 for x in nodes[:, 0]])
    phi = np.arctan2(nodes[:, 1], nodes[:, 2] - zc)
    index = {(int(a), int(b)): k for k, (a, b) in enumerate(pairs)}
    index.update({(int(b), int(a)): k for k, (a, b) in enumerate(pairs)})
    chosen = set()
    rings = sorted(set(ring_of[surface]))
    for r in rings:
        ids = np.where(surface & (ring_of == r))[0]
        order = ids[np.argsort(phi[ids])]
        for a, b in zip(order, np.roll(order, -1)):
            gap = (phi[b] - phi[a]) % (2 * math.pi)
            if gap < 1.2 and (a, b) in index:
                chosen.add(index[(a, b)])
    for r0, r1 in zip(rings[:-1], rings[1:]):
        ids0 = np.where(surface & (ring_of == r0))[0]
        ids1 = np.where(surface & (ring_of == r1))[0]
        for a in ids0:
            diff = np.abs((phi[ids1] - phi[a] + math.pi) % (2 * math.pi) - math.pi)
            b = ids1[np.argmin(diff)]
            if diff.min() < 0.6 and (a, b) in index:
                chosen.add(index[(a, b)])
        for b in ids1:
            diff = np.abs((phi[ids0] - phi[b] + math.pi) % (2 * math.pi) - math.pi)
            a = ids0[np.argmin(diff)]
            if diff.min() < 0.6 and (a, b) in index:
                chosen.add(index[(a, b)])
    return np.array(sorted(chosen), int)


def load_cases(nodes, kinds, layout, surface_load=0.05, variant="wireframe", pairs=None):
    """Return a list of dicts: name, allowable class, support node list, nodal force array (N)."""
    groups = {}
    for idx, k in enumerate(kinds):
        groups.setdefault(k, []).append(idx)
    n = len(nodes)
    masses = {   # kg carried by each mount group (frame-carried components)
        "tray": 0.105 + 0.0045 + 0.0055,      # battery, ESC, half of the wiring
        "fc": 0.009 + 0.0055,                  # flight controller, half of the wiring
        "receiver": 0.0015,
        "gps": 0.004,
        "servo": 0.012 + 0.002,                # two servos, pushrod ends
        "tail": 0.006 + 0.00896,               # tail mount, both tail halves
        "anchor": 0.00435 + 0.0056,            # anchor, half of the torsion bars
    }
    mechanism_mass = 0.0675 + 0.0393         # mechanism module without bars/anchor, plus both wings

    def inertial(direction, n_factor, include=None, exclude=()):
        f = np.zeros((n, 3))
        for group, mass in masses.items():
            if group in exclude or (include is not None and group not in include):
                continue
            ids = groups.get(group, [])
            if not ids:
                continue
            f[ids] += -np.asarray(direction) * mass * G * n_factor / len(ids)
        return f

    mech = groups["mechanism"]
    tail = groups["tail"]
    cases = []
    # 1 flight pull-up: +4 g, tail download 3 N
    f = inertial((0, 0, 1), 4.0)
    f[tail, 2] += -3.0 / len(tail)
    cases.append({"name": "flight +4 g, tail download 3 N", "class": "flight", "supports": mech, "f": f})
    # 2 lateral 3 g, tail side force 1.5 N
    f = inertial((0, 1, 0), 3.0)
    f[tail, 1] += 1.5 / len(tail)
    cases.append({"name": "lateral 3 g, tail side force 1.5 N", "class": "flight", "supports": mech, "f": f})
    # 3 longitudinal 4 g (hand launch / landing slide)
    cases.append({"name": "longitudinal 4 g", "class": "rare", "supports": mech, "f": inertial((1, 0, 0), 4.0)})
    # 4 belly landing 10 g: the battery takes the ground contact, everything else pushes down on the frame
    f = inertial((0, 0, 1), 10.0, exclude=("tray",))
    f[groups["tray"], 2] += -(0.0045 + 0.0055) * G * 10.0 / len(groups["tray"])   # ESC + wiring on the tray
    carriers = [i for i in mech if pairs is None or len(member_span(nodes, pairs, i)) == 3]
    f[carriers, 2] += -mechanism_mass * G * 10.0 / len(carriers)
    cases.append({"name": "belly landing 10 g on the battery", "class": "rare", "supports": groups["tray"] + groups["stop"], "f": f,
                  "support_rotations": False})
    # 5 one wing blocked: torsion-bar torque difference 1.44 N m at the anchor (forces +-z at y = +-24)
    f = np.zeros((n, 3))
    torque = 2.0582 * math.radians(40.0)
    lever_sum = sum(abs(nodes[idx, 1]) for idx in groups["anchor"]) / 1000.0     # sum |y| [m]
    for idx in groups["anchor"]:
        f[idx, 2] += torque / lever_sum * (1.0 if nodes[idx, 1] > 0 else -1.0)
    cases.append({"name": f"one wing blocked: {torque:.2f} N m at the bar anchor", "class": "abnormal", "supports": mech, "f": f})
    # 6 tail roll moment 0.12 N m (differential tail) + 1 g
    f = inertial((0, 0, 1), 1.0)
    left = [i for i in tail if nodes[i, 1] > 1.0]
    right = [i for i in tail if nodes[i, 1] < -1.0]
    arm = nodes[left[0], 1] - nodes[right[0], 1]
    f[left, 2] += 0.12 / (arm / 1000.0)
    f[right, 2] -= 0.12 / (arm / 1000.0)
    cases.append({"name": "tail roll moment 0.12 N m", "class": "flight", "supports": mech, "f": f})
    if variant == "wireframe":
        cases.append({"name": "poke 1 N at any surface node in any direction (handling)", "class": "rare",
                      "supports": mech, "f": np.zeros((n, 3)), "poke": 1.0, "in_lp": False})
    if variant == "wireframe-truss":
        # Every surface node has to pass a small load in each direction to the mechanism: this makes the
        # wireframe shell one connected, stable lattice.  In flat regions the struts of a node are coplanar; the
        # load normal to that plane is carried by bending of the rigid printed joints, not by the truss, so the
        # load is projected onto the directions the node's struts can carry (the frame analysis checks bending).
        surface = groups["surface"]
        spans = {i: member_span(nodes, pairs, i) for i in surface}
        for axis, label in ((0, "x"), (1, "y"), (2, "z")):
            f = np.zeros((n, 3))
            full = np.zeros((n, 3))
            for i in surface:
                basis = spans[i]
                load = np.zeros(3)
                load[axis] = surface_load
                f[i] = basis.T @ (basis @ load)
                full[i] = load
            # keep only what the pin-jointed candidate network can carry at all (range of the equilibrium matrix)
            from scipy.sparse.linalg import lsqr
            B, _ = equilibrium_matrix(nodes, pairs)
            fixed = set()
            for s in mech:
                fixed |= {3 * s, 3 * s + 1, 3 * s + 2}
            free = np.array([r for r in range(3 * n) if r not in fixed])
            q = lsqr(B[free], -f.ravel()[free], atol=1e-12, btol=1e-12, iter_lim=50000)[0]
            carried = np.zeros(3 * n)
            carried[free] = -(B[free] @ q)
            f = carried.reshape(n, 3)
            cases.append({"name": f"connectivity {surface_load} N on every surface node along {label}", "class": "flight",
                          "supports": mech, "f": f, "f_frame": full, "connectivity": True,
                          "in_lp": variant == "wireframe-truss"})
    return cases


# ----------------------------------------------------------------------------------------- optimisation


def equilibrium_matrix(nodes, pairs):
    m = len(pairs)
    e = nodes[pairs[:, 1]] - nodes[pairs[:, 0]]
    length = np.linalg.norm(e, axis=1)
    e /= length[:, None]
    rows, cols, vals = [], [], []
    for d in range(3):
        rows += list(3 * pairs[:, 0] + d) + list(3 * pairs[:, 1] + d)
        cols += list(range(m)) + list(range(m))
        vals += list(e[:, d]) + list(-e[:, d])
    return sparse.csr_matrix((vals, (rows, cols)), shape=(3 * len(nodes), m)), length


def solve_layout(nodes, pairs, length, cases, material, reweight_iterations=4, base=None, a_base=0.0):
    """Multi-load-case plastic layout LP, followed by iteratively re-weighted L1 passes: a printable strut costs
    at least L * A_min whatever its force, so struts with small areas are penalised by L * A_min / (A + eps) until
    the layout uses few, well-loaded struts (an LP approximation of the fixed cost of a member)."""
    a_min = math.pi * material["d_min"] ** 2 / 4.0
    weights = np.ones(len(pairs))
    lower = np.zeros(len(pairs))
    if base is not None and len(base):
        lower[base] = a_base
    lp_cases = [c for c in cases if c.get("in_lp", True)]
    area = forces = None
    for iteration in range(reweight_iterations + 1):
        if base is not None and len(base):
            weights[base] = 1.0
        area, forces = _solve_layout_once(nodes, pairs, length * weights, lp_cases, material, lower)
        used = int(np.sum(area > 1e-3 * a_min))
        print(f"  pass {iteration}: struts with A > 0.1 % of the printable minimum: {used}, "
              f"LP volume {np.sum(area * length):.0f} mm^3, printable estimate "
              f"{np.sum(np.maximum(area, a_min) * length * (area > 1e-3 * a_min)) * material['rho']:.1f} g")
        weights = 1.0 + a_min / (area + 0.02 * a_min)
    return area, forces


def prune_members(nodes, pairs, length, cases, material, base=None, start_fraction=0.3, max_solves=80,
                  initial_area=None):
    """Remove the least-used struts in chunks as long as the remaining structure can still carry every load
    case (each kept strut has at least the printable area; the LP may enlarge any of them).  Base (shape)
    struts are never removed.  Returns the indices of the kept struts and their LP areas."""
    a_min = math.pi * material["d_min"] ** 2 / 4.0
    lp_cases = [c for c in cases if c.get("in_lp", True)]
    protected = np.zeros(len(pairs), bool)
    if base is not None and len(base):
        protected[base] = True
    active = np.arange(len(pairs))

    def solve(subset):
        try:
            area, forces = _solve_layout_once(nodes, pairs[subset], length[subset], lp_cases, material,
                                              np.full(len(subset), a_min), quiet=True)
        except RuntimeError:
            return None
        util = np.zeros(len(subset))
        for k, case in enumerate(lp_cases):
            util = np.maximum(util, np.abs(forces[k]) / (material[case["class"]] * a_min))
        return area, util

    result = solve(active)
    if result is None:
        raise RuntimeError("the candidate structure cannot carry the load cases")
    area, util = result
    if initial_area is not None:
        util = util + initial_area / a_min          # struts the re-weighted LP liked are removed last
    essential = np.zeros(len(pairs), bool)
    fraction = start_fraction
    solves = 1
    while solves < max_solves:
        removable = [i for i in np.argsort(util) if not protected[active[i]] and not essential[active[i]]]
        if not removable:
            break
        chunk = max(1, int(fraction * len(removable)))
        drop = set(removable[:chunk])
        trial = np.array([a for i, a in enumerate(active) if i not in drop])
        result = solve(trial)
        solves += 1
        if result is not None:
            active, (area, util) = trial, result
            fraction = min(start_fraction, fraction * 1.5)
        elif chunk == 1:
            essential[active[removable[0]]] = True
        else:
            fraction /= 3.0
    print(f"  pruning: {len(active)} struts kept after {solves} LP solves")
    return active, area


def _solve_layout_once(nodes, pairs, cost, cases, material, lower=None, quiet=False):
    B, _ = equilibrium_matrix(nodes, pairs)
    m = len(pairs)
    K = len(cases)
    nvar = m * (K + 1)
    c = np.concatenate([cost, np.zeros(m * K)])
    eq_blocks, b_eq = [], []
    ub_rows = []
    for k, case in enumerate(cases):
        fixed = set()
        for s in case["supports"]:
            fixed |= {3 * s, 3 * s + 1, 3 * s + 2}
        free = np.array([r for r in range(3 * len(nodes)) if r not in fixed])
        Bk = B[free]
        block = sparse.hstack([sparse.csr_matrix((len(free), m * (k + 1))), Bk,
                               sparse.csr_matrix((len(free), m * (K - k - 1)))])
        eq_blocks.append(block)
        b_eq.append(-case["f"].ravel()[free])
        sigma = material[case["class"]]
        I = sparse.identity(m, format="csr")
        left = sparse.hstack([-sigma * I, sparse.csr_matrix((m, m * k)), I, sparse.csr_matrix((m, m * (K - k - 1)))])
        right = sparse.hstack([-sigma * I, sparse.csr_matrix((m, m * k)), -I, sparse.csr_matrix((m, m * (K - k - 1)))])
        ub_rows += [left, right]
    A_eq = sparse.vstack(eq_blocks).tocsc()
    A_ub = sparse.vstack(ub_rows).tocsc()
    lower = np.zeros(m) if lower is None else lower
    bounds = [(float(l), None) for l in lower] + [(None, None)] * (m * K)
    t0 = time.time()
    rhs = np.concatenate(b_eq)
    rhs[np.abs(rhs) < 1e-9] = 0.0
    res = None
    methods = ("highs-ds", "highs-ipm") if quiet else ("highs-ipm", "highs-ds")
    for method in methods:
        res = linprog(c, A_ub=A_ub, b_ub=np.zeros(A_ub.shape[0]), A_eq=A_eq, b_eq=rhs, bounds=bounds,
                      method=method, options={"presolve": True, "time_limit": 900})
        if not quiet:
            print(f"  {method}: status {res.status} ({time.time() - t0:.1f} s)")
        if res.status in (0, 2):
            break
    if quiet:
        if res.status != 0:
            raise RuntimeError(res.message)
        return res.x[:m], res.x[m:].reshape(K, m)
    print(f"LP: {m} candidate members, {K} load cases, {nvar} variables: {res.status} {res.message} ({time.time() - t0:.1f} s)")
    if res.status != 0:
        # Which load case is the problem?  Solve each one alone (equilibrium only).
        for k, case in enumerate(cases):
            fixed = set()
            for s in case["supports"]:
                fixed |= {3 * s, 3 * s + 1, 3 * s + 2}
            free = np.array([r for r in range(3 * len(nodes)) if r not in fixed])
            single = linprog(np.zeros(m), A_eq=B[free], b_eq=-case["f"].ravel()[free], bounds=[(None, None)] * m, method="highs")
            print(f"  case {k} '{case['name']}': {'feasible' if single.status == 0 else 'INFEASIBLE'}")
        raise RuntimeError(res.message)
    area = res.x[:m]
    forces = res.x[m:].reshape(K, m)
    return area, forces


def frame_element_matrices(nodes, pairs, d, E, nu=0.38):
    """Local stiffness and transformation of rigid-jointed round struts (3-D Euler-Bernoulli frame elements).
    Units: mm, N, MPa.  Returns k_local (m,12,12), T (m,12,12), length."""
    shear_modulus = E / (2.0 * (1.0 + nu))
    a, b = nodes[pairs[:, 0]], nodes[pairs[:, 1]]
    ex = b - a
    L = np.linalg.norm(ex, axis=1)
    ex /= L[:, None]
    ref = np.tile([0.0, 0.0, 1.0], (len(L), 1))
    vertical = np.abs(ex[:, 2]) > 0.9
    ref[vertical] = [0.0, 1.0, 0.0]
    ez = np.cross(ex, ref)
    ez /= np.linalg.norm(ez, axis=1)[:, None]
    ey = np.cross(ez, ex)
    R = np.stack([ex, ey, ez], axis=1)                       # rows: local axes in global coordinates
    A = math.pi * d ** 2 / 4.0
    I = math.pi * d ** 4 / 64.0
    J = 2.0 * I
    k = np.zeros((len(L), 12, 12))

    def put(i, j, value):
        k[:, i, j] += value
        if i != j:
            k[:, j, i] += value

    ea, gj = E * A / L, shear_modulus * J / L
    put(0, 0, ea); put(6, 6, ea); put(0, 6, -ea)
    put(3, 3, gj); put(9, 9, gj); put(3, 9, -gj)
    c12, c6, c4, c2 = 12 * E * I / L ** 3, 6 * E * I / L ** 2, 4 * E * I / L, 2 * E * I / L
    # bending in the local x-y plane: v (1, 7), theta_z (5, 11)
    put(1, 1, c12); put(7, 7, c12); put(1, 7, -c12)
    put(1, 5, c6); put(1, 11, c6); put(5, 7, -c6); put(7, 11, -c6)
    put(5, 5, c4); put(11, 11, c4); put(5, 11, c2)
    # bending in the local x-z plane: w (2, 8), theta_y (4, 10)
    put(2, 2, c12); put(8, 8, c12); put(2, 8, -c12)
    put(2, 4, -c6); put(2, 10, -c6); put(4, 8, c6); put(8, 10, c6)
    put(4, 4, c4); put(10, 10, c4); put(4, 10, c2)
    T = np.zeros((len(L), 12, 12))
    for blk in range(4):
        T[:, 3 * blk:3 * blk + 3, 3 * blk:3 * blk + 3] = R
    return k, T, L


def element_dofs(pairs):
    a, b = pairs[:, 0], pairs[:, 1]
    return np.concatenate([6 * a[:, None] + np.arange(6), 6 * b[:, None] + np.arange(6)], axis=1)


def assemble(nodes, pairs, k_local, T):
    k_global = np.einsum("mji,mjk,mkl->mil", T, k_local, T)
    dofs = element_dofs(pairs)
    rows = np.repeat(dofs, 12, axis=1).ravel()
    cols = np.tile(dofs, (1, 12)).ravel()
    n = 6 * len(nodes)
    return sparse.csr_matrix((k_global.ravel(), (rows, cols)), shape=(n, n))


def support_dofs(case, kinds):
    fixed = set()
    full = case.get("support_rotations", True)
    for s in case["supports"]:
        fixed |= {6 * s + q for q in (range(6) if full else range(3))}
    return fixed


def frame_analysis(nodes, pairs, d, E, cases, kinds):
    """Displacements and strut end forces of the rigid-jointed frame for every load case."""
    from scipy.sparse.linalg import spsolve
    k_local, T, L = frame_element_matrices(nodes, pairs, d, E)
    K = assemble(nodes, pairs, k_local, T)
    used = np.zeros(len(nodes), bool)
    used[pairs.ravel()] = True
    dofs = element_dofs(pairs)
    results = []
    for case in cases:
        fixed = support_dofs(case, kinds)
        free = np.array([r for r in range(6 * len(nodes)) if r not in fixed and used[r // 6]])
        if case.get("poke"):
            from scipy.sparse.linalg import splu
            lu = splu(K[free][:, free].tocsc())
            position = {int(r): k for k, r in enumerate(free)}
            targets = [i for i, kind in enumerate(kinds) if kind == "surface" and used[i]]
            axial_env = np.zeros(len(pairs))
            moment_env = np.zeros(len(pairs))
            torsion_env = np.zeros(len(pairs))
            u_max = np.zeros((len(nodes), 3))
            for start in range(0, len(targets), 40):
                block = targets[start:start + 40]
                rhs = np.zeros((len(free), 3 * len(block)))
                for b, node in enumerate(block):
                    for q in range(3):
                        rhs[position[6 * node + q], 3 * b + q] = case["poke"]
                sol = lu.solve(rhs)
                for col in range(sol.shape[1]):
                    u = np.zeros(6 * len(nodes))
                    u[free] = sol[:, col]
                    u_local = np.einsum("mij,mj->mi", T, u[dofs])
                    end = np.einsum("mij,mj->mi", k_local, u_local)
                    axial_env = np.maximum(axial_env, np.abs(end[:, 6]))
                    moment_env = np.maximum(moment_env, np.maximum(np.hypot(end[:, 4], end[:, 5]),
                                                                   np.hypot(end[:, 10], end[:, 11])))
                    torsion_env = np.maximum(torsion_env, np.abs(end[:, 9]))
                    u_max = np.maximum(u_max, np.abs(u.reshape(-1, 6)[:, :3]))
            # compression envelope = axial envelope (a poke can push either way)
            results.append({"u": u_max, "axial": -axial_env, "moment": moment_env, "torsion": torsion_env})
            continue
        f = np.zeros(6 * len(nodes))
        loads = case.get("f_frame", case["f"])
        for q in range(3):
            f[q::6] = loads[:, q]
        Kff = K[free][:, free]
        u = np.zeros(6 * len(nodes))
        u[free] = spsolve(Kff.tocsc(), f[free])
        u_local = np.einsum("mij,mj->mi", T, u[dofs])
        end = np.einsum("mij,mj->mi", k_local, u_local)
        axial = end[:, 6]                                    # tension positive
        moment = np.maximum(np.hypot(end[:, 4], end[:, 5]), np.hypot(end[:, 10], end[:, 11]))
        torsion = np.abs(end[:, 9])
        results.append({"u": u.reshape(-1, 6)[:, :3], "axial": axial, "moment": moment, "torsion": torsion})
    return results, L


def combined_stress(d, axial, moment, torsion):
    A = math.pi * d ** 2 / 4.0
    W = math.pi * d ** 3 / 32.0
    sigma = np.abs(axial) / A + moment / W
    tau = torsion / (2.0 * W)
    return np.sqrt(sigma ** 2 + 3.0 * tau ** 2)


BUCKLING_SF = {"flight": 2.0, "rare": 1.5, "abnormal": 1.3}


def size_members(nodes, pairs, area_lp, cases, material, kinds, iterations=14):
    """Fully stressed design of the rigid-jointed frame: combined axial + bending stress below the allowable of
    each load case, Euler buckling (pinned length, conservative) with a safety factor, printable minimum."""
    E = material["E"]
    d_min = material["d_min"]
    d = np.maximum(d_min, np.ceil(np.sqrt(4.0 * area_lp / math.pi) * 10.0) / 10.0)
    for _ in range(iterations):
        results, L = frame_analysis(nodes, pairs, d, E, cases, kinds)
        need = np.full(len(pairs), d_min)
        for case, res in zip(cases, results):
            sigma = material[case["class"]]
            lo, hi = np.full(len(pairs), 0.3), np.full(len(pairs), 20.0)
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                over = combined_stress(mid, res["axial"], res["moment"], res["torsion"]) > sigma
                lo = np.where(over, mid, lo)
                hi = np.where(over, hi, mid)
            compression = np.maximum(-res["axial"], 0.0)
            d_buckle = (64.0 * BUCKLING_SF[case["class"]] * compression * L ** 2 / (math.pi ** 3 * E)) ** 0.25
            need = np.maximum(need, np.maximum(hi, d_buckle))
        d_next = np.maximum(d, np.ceil(need * 10.0) / 10.0)
        if np.allclose(d_next, d):
            break
        d = d_next
    results, L = frame_analysis(nodes, pairs, d, E, cases, kinds)
    return d, results, L


def stiffen_for_frequency(nodes, pairs, d, material, lumped, supports, target_hz, max_iterations=25, report=print):
    """Raise the first natural frequency to target_hz: thicken the struts that store the most strain energy in
    the first mode (15 % steps), repeatedly."""
    d = d.copy()
    for iteration in range(max_iterations):
        freqs, vectors, free = natural_frequencies(nodes, pairs, d, material, lumped, supports, count=1, vectors=True)
        if freqs[0] >= target_hz:
            break
        u = np.zeros(6 * len(nodes))
        u[free] = vectors[:, 0]
        k_local, T, L = frame_element_matrices(nodes, pairs, d, material["E"])
        u_local = np.einsum("mij,mj->mi", T, u[element_dofs(pairs)])
        energy = 0.5 * np.einsum("mi,mij,mj->m", u_local, k_local, u_local)
        hot = energy >= np.percentile(energy, 85)
        d[hot] = np.ceil(d[hot] * 1.15 * 10.0) / 10.0
        report(f"  frequency step {iteration}: f1 {freqs[0]:.1f} Hz -> thickening {hot.sum()} struts")
    return d


def natural_frequencies(nodes, pairs, d, material, lumped, supports, count=5, vectors=False):
    """Lowest natural frequencies of the frame with the component masses lumped at their mounts (mechanism
    interface fixed).  Units mm, N, tonnes -> rad/s."""
    from scipy.sparse.linalg import eigsh
    k_local, T, L = frame_element_matrices(nodes, pairs, d, material["E"])
    K = assemble(nodes, pairs, k_local, T)
    mass_kg = np.zeros(len(nodes))
    strut_kg = material["rho"] * math.pi * d ** 2 / 4.0 * L / 1000.0
    np.add.at(mass_kg, pairs[:, 0], strut_kg / 2)
    np.add.at(mass_kg, pairs[:, 1], strut_kg / 2)
    for idx, m in lumped.items():
        mass_kg[idx] += m
    used = np.zeros(len(nodes), bool)
    used[pairs.ravel()] = True
    fixed = set()
    for s in supports:
        fixed |= {6 * s + q for q in range(6)}
    free = np.array([r for r in range(6 * len(nodes)) if r not in fixed and used[r // 6]])
    m_t = mass_kg / 1000.0
    diag = np.zeros(6 * len(nodes))
    for q in range(3):
        diag[q::6] = m_t
        diag[3 + q::6] = m_t * 4.0 + 1e-12                # small rotary inertia (t mm^2)
    Kff = K[free][:, free].tocsc()
    Mff = sparse.diags(diag[free]).tocsc()
    if vectors:
        vals, vecs = eigsh(Kff, k=count, M=Mff, sigma=0.0, which="LM")
        order = np.argsort(vals)
        return np.sqrt(np.maximum(vals[order], 0.0)) / (2.0 * math.pi), vecs[:, order], free
    vals = eigsh(Kff, k=count, M=Mff, sigma=0.0, which="LM", return_eigenvectors=False)
    return np.sort(np.sqrt(np.maximum(vals, 0.0))) / (2.0 * math.pi)


def mirror_index(nodes, tol=0.6):
    """Index of the mirror image (y -> -y) of every node, -1 when there is none."""
    tree = cKDTree(nodes)
    mirrored = nodes * np.array([1.0, -1.0, 1.0])
    dist, idx = tree.query(mirrored)
    return np.where(dist < tol, idx, -1)


def symmetrise(pairs_all, pairs_u, area_u, nodes):
    """Add the mirror image of every kept strut when it is a valid candidate (the frame is printed as one
    symmetric part; the asymmetric gear train only changes which mirror twin the LP preferred)."""
    mirror = mirror_index(nodes)
    lookup = {(int(min(a, b)), int(max(a, b))): k for k, (a, b) in enumerate(pairs_all)}
    kept = {(int(min(a, b)), int(max(a, b))): float(A) for (a, b), A in zip(pairs_u, area_u)}
    for (a, b), A in list(kept.items()):
        ma, mb = mirror[a], mirror[b]
        if ma < 0 or mb < 0:
            continue
        key = (int(min(ma, mb)), int(max(ma, mb)))
        if key in lookup:
            kept[key] = max(kept.get(key, 0.0), A)
    keys = sorted(kept)
    return np.array(keys, int), np.array([kept[k] for k in keys])


def drop_dangling(pairs, kinds, keep_mask):
    """Remove struts whose surface-node end has no other strut (shape stubs cut by keep-outs), repeatedly."""
    keep = keep_mask.copy()
    surface = np.array([k == "surface" for k in kinds])
    while True:
        degree = np.bincount(pairs[keep].ravel(), minlength=len(kinds))
        loose = surface & (degree == 1)
        bad = keep & (loose[pairs[:, 0]] | loose[pairs[:, 1]])
        if not bad.any():
            return keep
        keep &= ~bad


def node_compliance(nodes, pairs, d, material, supports, targets):
    """Largest deflection per newton of a point load at each target node (any direction), frame model."""
    from scipy.sparse.linalg import splu
    k_local, T, L = frame_element_matrices(nodes, pairs, d, material["E"])
    K = assemble(nodes, pairs, k_local, T)
    used = np.zeros(len(nodes), bool)
    used[pairs.ravel()] = True
    fixed = set()
    for s in supports:
        fixed |= {6 * s + q for q in range(6)}
    free = np.array([r for r in range(6 * len(nodes)) if r not in fixed and used[r // 6]])
    lu = splu(K[free][:, free].tocsc())
    pos = {int(r): k for k, r in enumerate(free)}
    out = {}
    for i in targets:
        if not used[i] or 6 * i not in pos:
            continue
        rhs = np.zeros((len(free), 3))
        for q in range(3):
            rhs[pos[6 * i + q], q] = 1.0
        sol = lu.solve(rhs)
        out[i] = max(sol[pos[6 * i + q], q] for q in range(3))
    return out


# ----------------------------------------------------------------------------------------- plots


def plot_frame(path, nodes, pairs, d, util, kinds, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    fig, axes = plt.subplots(3, 1, figsize=(12, 11))
    views = [((0, 2), "side (x-z)"), ((0, 1), "top (x-y)"), ((1, 2), "front (y-z)")]
    cmap = plt.get_cmap("viridis")
    sec = SECTIONS
    for ax, ((a, b), name) in zip(axes, views):
        segs = [[nodes[i][[a, b]], nodes[j][[a, b]]] for i, j in pairs]
        lc = LineCollection(segs, linewidths=0.4 + 0.9 * (d - d.min()) / max(d.max() - d.min(), 1e-6) * 2.5,
                            colors=cmap(np.clip(util, 0, 1)))
        ax.add_collection(lc)
        if (a, b) == (0, 2):
            ax.plot(sec[:, 0], sec[:, 3], "k:", lw=0.6)
            ax.plot(sec[:, 0], sec[:, 2], "k:", lw=0.6)
        elif (a, b) == (0, 1):
            ax.plot(sec[:, 0], sec[:, 1], "k:", lw=0.6)
            ax.plot(sec[:, 0], -sec[:, 1], "k:", lw=0.6)
        mounts = np.array([k != "surface" for k in kinds])
        ax.scatter(nodes[mounts, a], nodes[mounts, b], s=6, c="r", zorder=3)
        ax.set_aspect("equal")
        ax.autoscale()
        ax.set_title(name, fontsize=9)
        ax.grid(alpha=0.2)
    fig.suptitle(title, fontsize=11)
    sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(0, 1))
    fig.colorbar(sm, ax=axes, shrink=0.6, label="stress / allowable (worst load case)")
    fig.savefig(path, dpi=130)
    plt.close(fig)


# ----------------------------------------------------------------------------------------- main


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mesh-dir", type=Path, default=ROOT / "build/clearance")
    parser.add_argument("--out", type=Path, default=ROOT / "results/generative/wireframe")
    parser.add_argument("--variant", choices=["wireframe", "wireframe-truss", "skeleton"], default="wireframe",
                        help="wireframe: shape lattice + LP struts for the real loads (rigid joints carry the handling "
                             "loads); wireframe-truss: every node truss-stable (heavier); skeleton: real loads only")
    parser.add_argument("--shape-diameter", type=float, default=1.4, help="diameter of the ring/longeron lattice [mm]")
    parser.add_argument("--material", choices=sorted(MATERIALS), default="PA12-MJF")
    parser.add_argument("--battery-x", type=float, default=99.0)
    parser.add_argument("--clearance", type=float, default=3.0)
    parser.add_argument("--spacing-x", type=float, default=26.0)
    parser.add_argument("--spacing-around", type=float, default=26.0)
    parser.add_argument("--reweight", type=int, default=4, help="re-weighted L1 passes after the first LP")
    parser.add_argument("--prune", action="store_true", help="greedy pruning after the LP (slow, rarely better)")
    parser.add_argument("--max-compliance", type=float, default=3.0, help="softest allowed surface node [mm/N]")
    parser.add_argument("--min-frequency", type=float, default=35.0,
                        help="first natural frequency target [Hz] (3 x the highest flapping frequency)")
    parser.add_argument("--surface-load", type=float, default=0.05)
    args = parser.parse_args()
    out = args.out / args.variant
    out.mkdir(parents=True, exist_ok=True)
    material = MATERIALS[args.material]
    layout = default_layout(args.battery_x)
    strut_radius = 1.25

    sx, sy, sz = layout["servo_centre"]
    cache = args.mesh_dir / f"keepouts_bx{args.battery_x:.1f}_c{args.clearance:.1f}_s{sx:.0f}.npz"
    newest_mesh = max(p.stat().st_mtime for p in args.mesh_dir.glob("*_*.npz") if not p.name.startswith("keepouts"))
    if cache.exists() and cache.stat().st_mtime > newest_mesh and cache.stat().st_mtime > Path(__file__).stat().st_mtime - 1e9:
        data = np.load(cache)
        keep_moving, keep_static, d_moving = data["moving"], data["static"], data["d_moving"]
        print(f"keep-outs from {cache.name}")
    else:
        keep_moving, keep_static, d_moving = build_keepouts(args.mesh_dir, layout, args.clearance, strut_radius)
        np.savez_compressed(cache, moving=keep_moving, static=keep_static, d_moving=d_moving.astype(np.float32))
    nodes, kinds, ring_of, xs = build_nodes(layout, args.spacing_x, args.spacing_around, inset=strut_radius)
    # surface nodes inside a keep-out cannot be used
    bad = np.array([k == "surface" for k in kinds]) & (lookup(keep_moving, nodes) | lookup(keep_static, nodes))
    keep_idx = np.where(~bad)[0]
    remap = -np.ones(len(nodes), int)
    remap[keep_idx] = np.arange(len(keep_idx))
    nodes, kinds, ring_of = nodes[keep_idx], [kinds[i] for i in keep_idx], ring_of[keep_idx]
    print(f"nodes: {len(nodes)} ({sum(k == 'surface' for k in kinds)} surface, {sum(k != 'surface' for k in kinds)} mount) on {len(xs)} rings")
    t0 = time.time()
    pairs, length = candidate_members(nodes, kinds, ring_of, keep_moving, keep_static, strut_radius)
    print(f"candidates: {len(pairs)} ({time.time() - t0:.1f} s)")
    cases = load_cases(nodes, kinds, layout, args.surface_load, args.variant, pairs)
    base = None
    a_base = math.pi * args.shape_diameter ** 2 / 4.0
    if args.variant == "wireframe":
        base = base_members(nodes, kinds, ring_of, pairs)
        print(f"shape lattice: {len(base)} ring and longeron struts")
    area_lp, forces_lp = solve_layout(nodes, pairs, length, cases, material, args.reweight, base, a_base)
    if base is not None:
        area_lp[base] = np.maximum(area_lp[base], a_base)
    a_min = math.pi * material["d_min"] ** 2 / 4.0
    used_idx = np.arange(len(pairs))          # prune from the whole ground structure, ordered by LP use
    base_local = None
    if base is not None:
        lookup_index = {int(g): k for k, g in enumerate(used_idx)}
        base_local = np.array([lookup_index[int(b)] for b in base if int(b) in lookup_index], int)
    if args.prune:
        kept, area_kept = prune_members(nodes, pairs[used_idx], length[used_idx], cases, material, base_local,
                                        initial_area=area_lp[used_idx])
    else:
        kept = np.where(area_lp > 1e-3 * a_min)[0]
        area_kept = area_lp[kept]
    used = np.zeros(len(pairs), bool)
    used[used_idx[kept]] = True
    area_lp = area_lp.copy()
    area_lp[used_idx[kept]] = area_kept
    # drop members carrying (almost) nothing
    pairs_u, area_u = pairs[used], area_lp[used]
    print(f"LP volume {np.sum(area_lp * length):.0f} mm^3, members used {used.sum()}")
    # Clean-up: no dangling stubs; surface nodes softer than max_compliance (mm per N) are dropped - typically the
    # ring segments over the gearbox, which cannot be braced past the swinging levers (the gearbox top stays open,
    # which also gives tool-free access and cooling).
    pairs_u, area_u = symmetrise(pairs, pairs_u, area_u, nodes)
    keep = drop_dangling(pairs_u, kinds, np.ones(len(pairs_u), bool))
    pairs_u, area_u = pairs_u[keep], area_u[keep]
    groups0 = {}
    for idx, k in enumerate(kinds):
        groups0.setdefault(k, []).append(idx)
    for _ in range(4):
        d, results, length_u = size_members(nodes, pairs_u, area_u, cases, material, kinds)
        surface_used = [i for i in np.unique(pairs_u.ravel()) if kinds[i] == "surface"]
        compliance = node_compliance(nodes, pairs_u, d, material, groups0["mechanism"], surface_used)
        soft = [i for i, c in compliance.items() if c > args.max_compliance]
        if not soft:
            break
        print(f"  dropping {len(soft)} soft surface nodes (> {args.max_compliance} mm/N): "
              + ", ".join(f"({nodes[i][0]:.0f},{nodes[i][1]:.0f},{nodes[i][2]:.0f})" for i in soft[:12]))
        soft_mask = np.zeros(len(nodes), bool)
        soft_mask[soft] = True
        twins = mirror_index(nodes)[soft]
        soft_mask[twins[twins >= 0]] = True
        keep = ~(soft_mask[pairs_u[:, 0]] | soft_mask[pairs_u[:, 1]])
        keep = drop_dangling(pairs_u, kinds, keep)
        pairs_u, area_u = pairs_u[keep], area_u[keep]
    d, results, length_u = size_members(nodes, pairs_u, area_u, cases, material, kinds)
    surface_used = [i for i in np.unique(pairs_u.ravel()) if kinds[i] == "surface"]
    compliance = node_compliance(nodes, pairs_u, d, material, groups0["mechanism"], surface_used)
    area = math.pi * d ** 2 / 4.0
    util = np.zeros(len(pairs_u))
    buckle_util = np.zeros(len(pairs_u))
    p_cr = math.pi ** 3 * material["E"] * d ** 4 / (64.0 * length_u ** 2)
    for case, res in zip(cases, results):
        sigma = material[case["class"]]
        util = np.maximum(util, combined_stress(d, res["axial"], res["moment"], res["torsion"]) / sigma)
        buckle_util = np.maximum(buckle_util, np.maximum(-res["axial"], 0.0) * BUCKLING_SF[case["class"]] / p_cr)
    used_nodes = np.unique(pairs_u.ravel())
    node_d = np.zeros(len(nodes))
    for k, (i, j) in enumerate(pairs_u):
        node_d[i] = max(node_d[i], d[k])
        node_d[j] = max(node_d[j], d[k])
    node_d = 1.25 * node_d
    strut_volume = float(np.sum(area * length_u))
    node_volume = float(np.sum(math.pi / 6.0 * node_d[used_nodes] ** 3))
    mass = (strut_volume + 0.6 * node_volume) * material["rho"]   # spheres overlap the struts by ~40 %
    mount_pads_g = 4.0
    groups = {}
    for idx, k in enumerate(kinds):
        groups.setdefault(k, []).append(idx)
    lumped = {}
    for group, kg in {"tray": 0.115, "fc": 0.0145, "receiver": 0.0015, "gps": 0.004, "servo": 0.014, "tail": 0.015,
                      "anchor": 0.010}.items():
        for idx in groups.get(group, []):
            lumped[idx] = lumped.get(idx, 0.0) + kg / len(groups[group])
    if args.min_frequency > 0:
        d = stiffen_for_frequency(nodes, pairs_u, d, material, lumped, groups["mechanism"], args.min_frequency)
        area = math.pi * d ** 2 / 4.0
        results, length_u = frame_analysis(nodes, pairs_u, d, material["E"], cases, kinds)
        util = np.zeros(len(pairs_u))
        buckle_util = np.zeros(len(pairs_u))
        p_cr = math.pi ** 3 * material["E"] * d ** 4 / (64.0 * length_u ** 2)
        for case, res in zip(cases, results):
            util = np.maximum(util, combined_stress(d, res["axial"], res["moment"], res["torsion"]) / material[case["class"]])
            buckle_util = np.maximum(buckle_util, np.maximum(-res["axial"], 0.0) * BUCKLING_SF[case["class"]] / p_cr)
        node_d = np.zeros(len(nodes))
        for k, (i, j) in enumerate(pairs_u):
            node_d[i] = max(node_d[i], d[k])
            node_d[j] = max(node_d[j], d[k])
        node_d = 1.25 * node_d
        strut_volume = float(np.sum(area * length_u))
        node_volume = float(np.sum(math.pi / 6.0 * node_d[used_nodes] ** 3))
        mass = (strut_volume + 0.6 * node_volume) * material["rho"]
        compliance = node_compliance(nodes, pairs_u, d, material, groups["mechanism"], surface_used)
        worst_u = {case["name"]: float(np.max(np.linalg.norm(res["u"], axis=1))) for case, res in zip(cases, results)}
        tray_sag_1g = float(np.max(np.abs(results[0]["u"][groups["tray"], 2]))) / 4.0
        tail_sag_1g = float(np.max(np.abs(results[0]["u"][groups["tail"], 2]))) / 4.0
    freqs = natural_frequencies(nodes, pairs_u, d, material, lumped, groups["mechanism"])
    worst_u = {case["name"]: float(np.max(np.linalg.norm(res["u"], axis=1))) for case, res in zip(cases, results)}
    tray_sag_1g = float(np.max(np.abs(results[0]["u"][groups["tray"], 2]))) / 4.0
    tail_sag_1g = float(np.max(np.abs(results[0]["u"][groups["tail"], 2]))) / 4.0

    frame = {
        "_doc": "Generated by tools/wireframe_frame.py; centred airframe frame in mm (x forward, y left, z up).",
        "variant": args.variant, "material": args.material, "material_data": material,
        "battery_x": args.battery_x, "clearance_mm": args.clearance,
        "nodes": [[round(float(v), 4) for v in p] for p in nodes], "node_kind": kinds,
        "node_diameter": [round(float(v), 2) for v in node_d],
        "members": [[int(i), int(j), float(dd)] for (i, j), dd in zip(pairs_u, d)],
        "member_utilisation": [round(float(u), 3) for u in util],
        "member_buckling_utilisation": [round(float(u), 3) for u in buckle_util],
        "load_cases": [{"name": c["name"], "class": c["class"]} for c in cases],
        "mass_struts_nodes_g": round(mass, 2), "mass_mount_pads_g": mount_pads_g,
        "natural_frequencies_hz": [round(float(f), 1) for f in freqs],
        "deflection_max_mm": worst_u, "battery_tray_sag_per_g_mm": tray_sag_1g, "tail_sag_per_g_mm": tail_sag_1g,
        "candidates": int(len(pairs)), "lp_volume_mm3": float(np.sum(area_lp * length)),
        "surface_compliance_mm_per_N": {str(k): round(float(v), 3) for k, v in compliance.items()},
    }
    (out / "frame.json").write_text(json.dumps(frame, indent=1))
    title = (f"bird3 generative {args.variant} frame ({args.material}): {len(pairs_u)} struts, "
             f"{mass + mount_pads_g:.1f} g incl. mount pads")
    plot_frame(out / "frame_views.png", nodes, pairs_u, d, util, kinds, title)
    lines = [f"# {title}", "",
             f"- ground structure: {len(nodes)} nodes, {len(pairs)} candidate struts (after the envelope and keep-out tests)",
             f"- LP optimum volume {np.sum(area_lp * length):.0f} mm^3; struts kept {len(pairs_u)}; sized volume "
             f"{strut_volume:.0f} mm^3 + nodes",
             f"- diameters {d.min():.1f} .. {d.max():.1f} mm (minimum printable {material['d_min']} mm); "
             f"{np.sum(d > material['d_min'] + 1e-9)} struts above the minimum",
             f"- mass: struts and nodes {mass:.1f} g + mount pads ~{mount_pads_g:.0f} g = **{mass + mount_pads_g:.1f} g**",
             f"- worst stress utilisation {util.max():.2f}, worst buckling utilisation {buckle_util.max():.2f} "
             f"(safety factors included in the allowables)",
             f"- battery tray sag {tray_sag_1g:.3f} mm per g, tail sag {tail_sag_1g:.3f} mm per g",
             f"- handling: softest surface node {max(compliance.values()):.2f} mm per N, median "
             f"{float(np.median(list(compliance.values()))):.2f} mm per N",
             f"- first natural frequencies with the component masses (mechanism fixed): "
             + ", ".join(f"{f:.0f}" for f in freqs) + " Hz (flapping 7-12 Hz)", "",
             "| load case | class | allowable [MPa] | max deflection [mm] |", "|---|---|---:|---:|"]
    for case in cases:
        lines.append(f"| {case['name']} | {case['class']} | {material[case['class']]:.0f} | {worst_u[case['name']]:.2f} |")
    (out / "report.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
