#!/usr/bin/env python3
"""bird3 frame kit: the generative wireframe reduced to a few stock carbon rods and printed connectors.

The printed one-piece wireframe (tools/wireframe_frame.py: 437 struts joined at ball nodes) is replaced by a
kit that can be bought, cut and glued together:

  front   a 1.5 mm CFRP avionics tray hung under the gearbox by three printed brackets (bolted to the M2
          holes of the front and mid bulkheads); battery strapped underneath, ESC, flight controller (on
          grommets) and receiver on top; the GPS on a two-rod mast at the nose.  A flat plate is stiff
          enough here: its cantilever is short (hand check in the report).
  rear    the tail boom: pultruded carbon rods between printed connectors (glued sockets, M2 bolts at the
          interfaces) from the rear bulkhead and the servo tray, past the torsion-bar anchor, to the tail
          hub that carries the tail hinge.  Its layout is chosen by the same multi-load-case layout LP as
          the wireframe (re-weighted L1: every rod costs at least a stock rod), on a coarse ground structure
          of connector nodes, then sized from the stock rod diameters by a rigid-jointed frame analysis:
          rod stress, Euler buckling, glued socket (bond shear) and the printed sleeve in bending, first
          natural frequency >= 35 Hz and handling stiffness (1 N at any connector).

Keep-outs (the swept mechanism + 3 mm, the torsion bars, the anchor, the servos, the battery) come from the
wireframe tool's cache (build/clearance/keepouts_*.npz); the finished kit is checked again in FreeCAD.

    python tools/frame_kit.py      # -> results/generative/frame_kit/{frame_kit.json, report.md, kit_views.png}
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import wireframe_frame as wf  # noqa: E402

G = 9.81
ROD_DIAMETERS = [1.5, 2.0, 3.0, 4.0]          # pultruded carbon rod stock [mm]
CFRP = {"E": 110000.0, "rho": 1.55e-3,          # pultruded UD carbon rod: E [MPa], density [g/mm^3]
        "flight": 300.0, "rare": 500.0, "abnormal": 700.0,          # rod stress allowables [MPa]
        "d_min": 1.5}
BOND = {"flight": 2.5, "rare": 4.0, "abnormal": 6.0}               # epoxy in a PA12 socket, shear [MPa]
SLEEVE = {"flight": 12.0, "rare": 24.0, "abnormal": 32.0}          # PA12 sleeve bending [MPa]
PA12_RHO = 1.01e-3
SLEEVE_WALL = 1.5
GLUE_GAP = 0.1                                                      # radial [mm]


def socket_depth(d):
    return max(6.0, 3.0 * d)


# ------------------------------------------------------------------------------------------ the rear boom


def boom_nodes():
    """Connector nodes of the tail boom (layout frame, mm).  kind: support (bolted to the gearbox or to the
    servo tray, which is bolted to the rear bulkhead), anchor, tail, free."""
    n = []

    def add(name, xyz, kind, mount=None):
        n.append({"name": name, "xyz": [float(v) for v in xyz], "kind": kind, "mount": mount or {}})

    # rear bulkhead, rear face x 41.3: M2 holes at (+-15, -4.5) and (0, 42.5); the connector flange (2 mm) behind it
    add("RB_L", (40.3, 15.0, -4.5), "support", {"type": "bulkhead", "face_x": 41.3, "side": -1})
    add("RB_R", (40.3, -15.0, -4.5), "support", {"type": "bulkhead", "face_x": 41.3, "side": -1})
    # RB_T: M2 hole at (0, 42.5) of the rear bulkhead; the connector's 4 mm flange reaches above the bulkhead (top
    # z 47.5) so that its hub, which also carries the cage spine, sits over it
    add("RB_T", (38.0, 0.0, 52.0), "support", {"type": "bulkhead", "face_x": 41.3, "side": -1, "bolt_z": 42.5})
    # servo tray (printed, bolted to RB_L/RB_R; its plate at the servo-tab height z 0.5..2.5): its rear corners
    # carry the boom sockets
    add("ST_L", (2.0, 16.0, 1.5), "support", {"type": "servo_tray"})
    add("ST_R", (2.0, -16.0, 1.5), "support", {"type": "servo_tray"})
    # torsion-bar anchor (7075 block x -73..-69, y +-26, z 33.5..41.5): connectors on its bottom face
    add("AN_L", (-71.0, 13.0, 29.0), "anchor", {"type": "anchor", "face_z": 33.5})
    add("AN_R", (-71.0, -13.0, 29.0), "anchor", {"type": "anchor", "face_z": 33.5})
    # free connector stations
    for x, yz in ((-20.0, ((17.0, -8.0), (12.0, 40.0))), (-71.0, ((15.0, -4.0),)), (-110.0, ((9.0, 4.0), (7.0, 33.0)))):
        for y, z in yz:
            add(f"F{int(-x)}_{'B' if z < 10 else 'T'}L", (x, y, z), "free")
            add(f"F{int(-x)}_{'B' if z < 10 else 'T'}R", (x, -y, z), "free")
    # centre-line connectors: rods never cross the plane of symmetry (a rod from left to right always hits its
    # mirror twin there), so left-right bracing runs through these
    add("C20_B", (-20.0, 0.0, -12.0), "free")
    add("C20_T", (-20.0, 0.0, 44.0), "free")
    add("C71_B", (-71.0, 0.0, -7.0), "free")
    add("C110_B", (-110.0, 0.0, 1.0), "free")
    # tail hub: tail axle along y at x -149.7, z 26.5 (bird2 tail); the hub's sockets converge at its centre
    add("TAIL", (-144.0, 0.0, 22.0), "tail", {"type": "tail_hub", "axle": [-149.7, 0.0, 26.5]})
    return n


# The cage over the gearbox and the nose (replaces the gearbox enclosure): a designed set of rods, not an LP
# result - it carries no flight load (the gearbox is self-supporting); it guards the mechanism, gives a covering
# its shape and ties the boom to the nose.  Nodes in the layout frame [mm].
CAGE_NODES = [
    ("CF_T", (88.5, 0.0, 52.0), "support", {"type": "bulkhead_front", "face_x": 82.0, "bolt_z": 42.5}),
    ("CR_L", (20.0, 33.0, -3.0), "free", {}),
    ("CR_R", (20.0, -33.0, -3.0), "free", {}),
    ("CF_L", (88.5, 33.0, -3.0), "free", {}),
    ("CF_R", (88.5, -33.0, -3.0), "free", {}),
    ("TE_L", (151.0, 20.0, -14.0), "support", {"type": "tray_edge"}),
    ("TE_R", (151.0, -20.0, -14.0), "support", {"type": "tray_edge"}),
    ("GPS", (128.0, 0.0, 27.5), "support", {"type": "gps_cradle"}),
]
CAGE_RODS = [("RB_T", "CF_T"), ("CF_T", "GPS"),                       # spine over the gearbox and the motor
             ("RB_T", "CR_L"), ("RB_T", "CR_R"), ("CF_T", "CF_L"), ("CF_T", "CF_R"),     # rear and front hoops
             ("CR_L", "CF_L"), ("CR_R", "CF_R"),                       # side rails outside the bulkheads
             ("CR_L", "ST_L"), ("CR_R", "ST_R"),                       # to the servo tray
             ("CF_L", "TE_L"), ("CF_R", "TE_R")]                       # to the tray at the nose


def add_cage(nodes, xyz, rods, d, is_rod, keep_moving, keep_static, report=print):
    """Append the cage nodes and rods and report any keep-out samples (checked again in FreeCAD)."""
    nodes = list(nodes)
    for name, p, kind, mount in CAGE_NODES:
        nodes.append({"name": name, "xyz": [float(v) for v in p], "kind": kind, "mount": mount})
    xyz = np.array([n["xyz"] for n in nodes])
    index = {n["name"]: k for k, n in enumerate(nodes)}
    new = np.array([(index[a], index[b]) for a, b in CAGE_RODS], int)
    for a, b in new:
        pa, pb = xyz[a], xyz[b]
        length = float(np.linalg.norm(pb - pa))
        t = np.linspace(0.0, 1.0, max(3, int(length / 0.8)))
        s = t * length
        pts = pa[None, :] + t[:, None] * (pb - pa)[None, :]
        inner = (s > 7.0) & (s < length - 7.0)
        moving = int(np.sum(wf.lookup(keep_moving, pts[inner])))
        static = int(np.sum(wf.lookup(keep_static, pts[inner])))
        if moving or static:
            report(f"  cage rod {nodes[a]['name']}-{nodes[b]['name']}: {moving} samples in the moving keep-out, "
                   f"{static} in the static keep-out (checked again in FreeCAD)")
    rods = np.vstack([rods, new])
    d = np.concatenate([d, np.full(len(new), 2.0)])
    is_rod = np.concatenate([is_rod, np.ones(len(new), bool)])
    return nodes, xyz, rods, d, is_rod


def segment_distance(p1, q1, p2, q2):
    """Smallest distance between the segments p1-q1 and p2-q2."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = float(d1 @ d1), float(d2 @ d2), float(d2 @ r)
    c, b = float(d1 @ r), float(d1 @ d2)
    denom = a * e - b * b
    s = np.clip((b * f - c * e) / denom, 0.0, 1.0) if denom > 1e-12 else 0.0
    t = (b * s + f) / e
    if t < 0.0:
        t, s = 0.0, np.clip(-c / a, 0.0, 1.0)
    elif t > 1.0:
        t, s = 1.0, np.clip((b - c) / a, 0.0, 1.0)
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))


def crossings(xyz, rods, d, gap=2.0, node_clearance=4.1):
    """Pairs of rods (not sharing a connector) that pass closer than their radii + gap (the gap covers the
    printed sleeves near the connectors), and rods that pass a connector they do not end at closer than
    node_clearance (core radius + rod radius + margin); those come back as (i, i, distance)."""
    out = []
    for i, j in itertools.combinations(range(len(rods)), 2):
        if set(rods[i]) & set(rods[j]):
            continue
        dist = segment_distance(xyz[rods[i][0]], xyz[rods[i][1]], xyz[rods[j][0]], xyz[rods[j][1]])
        if dist < d[i] / 2.0 + d[j] / 2.0 + gap:
            out.append((i, j, dist))
    used = set(np.asarray(rods).ravel().tolist())
    for i, (a, b) in enumerate(rods):
        for k in used - {int(a), int(b)}:
            ab = xyz[b] - xyz[a]
            t = float(np.clip(np.dot(xyz[k] - xyz[a], ab) / np.dot(ab, ab), 0.0, 1.0))
            dist = float(np.linalg.norm(xyz[a] + t * ab - xyz[k]))
            if dist < node_clearance:
                out.append((i, i, dist))
    return out


def candidate_rods(nodes, keep_moving, keep_static, max_length=135.0, min_length=30.0):
    xyz = np.array([n["xyz"] for n in nodes])
    kinds = [n["kind"] for n in nodes]
    out = []
    for a, b in itertools.combinations(range(len(nodes)), 2):
        if kinds[a] == "support" and kinds[b] == "support":
            continue
        if xyz[a, 1] * xyz[b, 1] < -1e-6:                 # left to right: would cross its mirror twin
            continue
        pa, pb = xyz[a], xyz[b]
        length = float(np.linalg.norm(pb - pa))
        if length > max_length or length < min_length:    # two sockets + a free length to glue and handle
            continue
        t = np.linspace(0.0, 1.0, max(3, int(length / 0.8)))
        pts = pa[None, :] + t[:, None] * (pb - pa)[None, :]
        s = t * length
        inner = (s > 7.0) & (s < length - 7.0)          # the connectors themselves are checked in FreeCAD
        if np.any(wf.envelope_sd(pts[inner]) > 2.0):
            continue
        if np.any(wf.lookup(keep_moving, pts[inner])) or np.any(wf.lookup(keep_static, pts[inner])):
            continue
        out.append((a, b))
    return np.array(out, int)


def boom_cases(nodes):
    xyz = np.array([n["xyz"] for n in nodes])
    idx = {n["name"]: k for k, n in enumerate(nodes)}
    supports = [k for k, n in enumerate(nodes) if n["kind"] == "support"]
    tail, anchors = idx["TAIL"], [idx["AN_L"], idx["AN_R"]]
    m_tail, m_anchor = 0.006 + 0.00896, 0.00435 + 0.0056      # tail hub + both tail halves; anchor + half of the bars
    count = len(nodes)

    def inertial(direction, n_factor):
        f = np.zeros((count, 3))
        f[tail] += -np.asarray(direction) * m_tail * G * n_factor
        for a in anchors:
            f[a] += -np.asarray(direction) * m_anchor * G * n_factor / 2.0
        return f

    cases = []
    f = inertial((0, 0, 1), 4.0)
    f[tail, 2] += -3.0
    cases.append({"name": "flight +4 g, tail download 3 N", "class": "flight", "supports": supports, "f": f})
    f = inertial((0, 1, 0), 3.0)
    f[tail, 1] += 1.5
    cases.append({"name": "lateral 3 g, tail side force 1.5 N", "class": "flight", "supports": supports, "f": f})
    cases.append({"name": "longitudinal 4 g", "class": "rare", "supports": supports, "f": inertial((1, 0, 0), 4.0)})
    cases.append({"name": "belly landing 10 g", "class": "rare", "supports": supports, "f": inertial((0, 0, 1), 10.0)})
    f = np.zeros((count, 3))
    torque = 2.0582 * math.radians(40.0)                      # one wing blocked: torsion-bar torque difference
    arm = sum(abs(xyz[a, 1]) for a in anchors) / 1000.0
    for a in anchors:
        f[a, 2] += torque / arm * (1.0 if xyz[a, 1] > 0 else -1.0)
    cases.append({"name": f"one wing blocked: {torque:.2f} N m at the bar anchor", "class": "abnormal",
                  "supports": supports, "f": f})
    f = inertial((0, 0, 1), 1.0)
    f[tail, 2] += 0.0
    cases.append({"name": "tail roll moment 0.12 N m (as a couple at the hub)", "class": "flight", "supports": supports,
                  "f": f, "moment": (tail, np.array([120.0, 0.0, 0.0]))})
    cases.append({"name": "poke 1 N at any connector in any direction (handling)", "class": "rare", "supports": supports,
                  "f": np.zeros((count, 3)), "poke": 1.0, "in_lp": False})
    return cases


def frame_solve(xyz, pairs, d, case, poke_targets=()):
    """Rigid-jointed frame: end forces of every rod (axial, bending moment, torsion) and node displacements."""
    from scipy.sparse.linalg import spsolve
    k_local, T, L = wf.frame_element_matrices(xyz, pairs, d, CFRP["E"])
    K = wf.assemble(xyz, pairs, k_local, T)
    used = np.zeros(len(xyz), bool)
    used[pairs.ravel()] = True
    fixed = set()
    for s in case["supports"]:
        fixed |= {6 * s + q for q in range(6)}
    free = np.array([r for r in range(6 * len(xyz)) if r not in fixed and used[r // 6]])
    dofs = wf.element_dofs(pairs)
    loads = []
    if case.get("poke"):
        for node in poke_targets:
            for q in range(3):
                f = np.zeros(6 * len(xyz))
                f[6 * node + q] = case["poke"]
                loads.append(f)
    else:
        f = np.zeros(6 * len(xyz))
        for q in range(3):
            f[q::6] = case["f"][:, q]
        if "moment" in case:
            node, moment = case["moment"]
            f[6 * node + 3:6 * node + 6] += moment
        loads.append(f)
    Kff = K[free][:, free].tocsc()
    axial = np.zeros(len(pairs))
    moment = np.zeros(len(pairs))
    torsion = np.zeros(len(pairs))
    u_max = np.zeros((len(xyz), 3))
    compression = np.zeros(len(pairs))
    for f in loads:
        u = np.zeros(6 * len(xyz))
        u[free] = spsolve(Kff, f[free])
        u_local = np.einsum("mij,mj->mi", T, u[dofs])
        end = np.einsum("mij,mj->mi", k_local, u_local)
        ax = end[:, 6]
        axial = np.where(np.abs(ax) > np.abs(axial), ax, axial)
        compression = np.maximum(compression, -ax if not case.get("poke") else np.abs(ax))
        moment = np.maximum(moment, np.maximum(np.hypot(end[:, 4], end[:, 5]), np.hypot(end[:, 10], end[:, 11])))
        torsion = np.maximum(torsion, np.abs(end[:, 9]))
        u_max = np.maximum(u_max, np.abs(u.reshape(-1, 6)[:, :3]))
    return {"axial": axial, "compression": compression, "moment": moment, "torsion": torsion, "u": u_max, "L": L}


def checks(d, res, case_class):
    """Utilisation of rod stress, buckling, glued socket and printed sleeve for one load case."""
    A = math.pi * d ** 2 / 4.0
    W = math.pi * d ** 3 / 32.0
    sigma = np.sqrt((np.abs(res["axial"]) / A + res["moment"] / W) ** 2 + 3.0 * (res["torsion"] / (2.0 * W)) ** 2)
    rod = sigma / CFRP[case_class]
    I = math.pi * d ** 4 / 64.0
    buckle = res["compression"] * wf.BUCKLING_SF[case_class] / (math.pi ** 2 * CFRP["E"] * I / res["L"] ** 2)
    depth = np.array([socket_depth(v) for v in d])
    bond = np.abs(res["axial"]) / (BOND[case_class] * math.pi * d * depth)
    outer = d + 2.0 * GLUE_GAP + 2.0 * SLEEVE_WALL
    inner = d + 2.0 * GLUE_GAP
    w_sleeve = math.pi * (outer ** 4 - inner ** 4) / (32.0 * outer)
    sleeve = (res["moment"] / w_sleeve + np.abs(res["axial"]) / (math.pi / 4 * (outer ** 2 - inner ** 2))) / SLEEVE[case_class]
    return {"rod": rod, "buckling": buckle, "bond": bond, "sleeve": sleeve}


def lumped_masses(nodes, pairs, d):
    mass = np.zeros(len(nodes))
    idx = {n["name"]: k for k, n in enumerate(nodes)}
    mass[idx["TAIL"]] += 0.006 + 0.00896
    mass[idx["AN_L"]] += (0.00435 + 0.0056) / 2
    mass[idx["AN_R"]] += (0.00435 + 0.0056) / 2
    return {k: m for k, m in enumerate(mass) if m > 0}


def frequencies(xyz, pairs, d, nodes, count=4):
    supports = [k for k, n in enumerate(nodes) if n["kind"] == "support"]
    material = {"E": CFRP["E"], "rho": CFRP["rho"]}
    # connector masses (~1 g each) lumped at the free nodes
    lumped = lumped_masses(nodes, pairs, d)
    for k, n in enumerate(nodes):
        if n["kind"] != "support" and k in set(pairs.ravel()):
            lumped[k] = lumped.get(k, 0.0) + 0.001
    return wf.natural_frequencies(xyz, pairs, d, material, lumped, supports, count=count)


def design_boom(keep_moving, keep_static, reweight=6, report=print):
    nodes = boom_nodes()
    xyz = np.array([n["xyz"] for n in nodes])
    idx = {n["name"]: k for k, n in enumerate(nodes)}
    all_pairs = candidate_rods(nodes, keep_moving, keep_static)
    # the 7075 torsion-bar anchor block is a cross member at x = -71 that exists anyway
    anchor_pair = (min(idx["AN_L"], idx["AN_R"]), max(idx["AN_L"], idx["AN_R"]))
    all_pairs = np.vstack([all_pairs, np.array([anchor_pair])])
    report(f"boom ground structure: {len(nodes)} connector nodes, {len(all_pairs) - 1} candidate rods + the anchor block")
    cases = boom_cases(nodes)
    lp_cases = [case for case in cases if case.get("in_lp", True)]
    a_min = math.pi * 2.0 ** 2 / 4.0
    material = {"flight": BOND["flight"] * math.pi * 2.0 * 8.0 / a_min,   # LP: force capacity of a 2 mm glued rod
                "rare": BOND["rare"] * math.pi * 2.0 * 8.0 / a_min,
                "abnormal": BOND["abnormal"] * math.pi * 2.0 * 8.0 / a_min, "d_min": 2.0}
    mirror = wf.mirror_index(xyz)
    banned = set()
    for attempt in range(12):
        keep = np.array([tuple(p) not in banned for p in all_pairs.tolist()])
        pairs = all_pairs[keep]
        length = np.linalg.norm(xyz[pairs[:, 1]] - xyz[pairs[:, 0]], axis=1)
        fixed_member = np.array([tuple(p) == anchor_pair for p in pairs.tolist()])
        weights = np.ones(len(pairs))
        area = None
        for iteration in range(reweight + 1):
            cost = (length + 25.0) * weights
            cost[fixed_member] = 0.0
            area, _ = wf._solve_layout_once(xyz, pairs, cost, lp_cases, material, np.zeros(len(pairs)), quiet=True)
            weights = 1.0 + a_min / (area + 0.02 * a_min)
        used = (area > 1e-3 * a_min) | fixed_member
        report(f"  LP (attempt {attempt}): {int(used.sum()) - 1} rods")
        # mirror symmetry (the boom is symmetric; the LP may prefer one twin)
        keyset = {(int(min(a, b)), int(max(a, b))) for (a, b) in pairs[used]}
        for a, b in list(keyset):
            ma, mb = mirror[a], mirror[b]
            if ma >= 0 and mb >= 0:
                keyset.add((int(min(ma, mb)), int(max(ma, mb))))
        rods = np.array(sorted(keyset), int)
        lp_area = {tuple(p): a for p, a in zip(pairs.tolist(), area)}
        hits = crossings(xyz, rods, np.full(len(rods), 2.0))
        if not hits:
            break
        for i, j, dist in hits:
            if tuple(rods[i]) == anchor_pair and tuple(rods[j]) == anchor_pair:
                continue                                   # the anchor block is not a rod
            weaker = rods[i] if lp_area.get(tuple(rods[i]), 0.0) < lp_area.get(tuple(rods[j]), 0.0) else rods[j]
            if tuple(weaker) == anchor_pair:
                weaker = rods[j] if tuple(rods[i]) == anchor_pair else rods[i]
            a, b = int(weaker[0]), int(weaker[1])
            banned.add((min(a, b), max(a, b)))
            ma, mb = mirror[a], mirror[b]
            if ma >= 0 and mb >= 0:
                banned.add((int(min(ma, mb)), int(max(ma, mb))))
        report(f"    {len(hits)} crossing rod pairs -> banned {len(banned)} candidates, solving again")
    pairs = all_pairs
    # every free connector needs at least three rods in independent directions (stable without the bending
    # of the joints); otherwise add its shortest valid candidates that cross no other rod
    for k, n in enumerate(nodes):
        if n["kind"] == "support":
            continue
        sel = rods[(rods[:, 0] == k) | (rods[:, 1] == k)]
        if len(sel) == 0:
            continue
        rank = np.linalg.matrix_rank(np.array([(xyz[b] - xyz[a]) / np.linalg.norm(xyz[b] - xyz[a]) for a, b in sel]), tol=0.15) if len(sel) else 0
        if rank < 3:
            options = pairs[(pairs[:, 0] == k) | (pairs[:, 1] == k)]
            options = sorted(options.tolist(), key=lambda p: np.linalg.norm(xyz[p[1]] - xyz[p[0]]))
            for p in options:
                if tuple(p) in keyset or tuple(p) in banned:
                    continue
                trial = np.array(sorted(keyset | {tuple(p)}), int)
                if crossings(xyz, trial, np.full(len(trial), 2.0)):
                    continue
                keyset.add(tuple(p))
                rods = trial
                sel = rods[(rods[:, 0] == k) | (rods[:, 1] == k)]
                dirs = np.array([(xyz[b] - xyz[a]) / np.linalg.norm(xyz[b] - xyz[a]) for a, b in sel])
                if np.linalg.matrix_rank(dirs, tol=0.15) >= 3:
                    break
            report(f"    connector {n['name']}: added rods for stability")
    anchor_index = [k for k, p in enumerate(rods.tolist()) if tuple(p) == anchor_pair]
    is_rod = np.ones(len(rods), bool)
    is_rod[anchor_index] = False
    # sizing from stock: start at 2 mm, upsize until every check passes
    d = np.full(len(rods), 2.0)
    d[~is_rod] = 6.0                                         # 4 x 8 mm 7075 block, as an equivalent round bar
    poke_targets = [k for k, n in enumerate(nodes) if n["kind"] != "support" and k in set(rods.ravel())]
    for _ in range(12):
        worst = np.zeros(len(rods))
        for case in cases:
            res = frame_solve(xyz, rods, d, case, poke_targets)
            util = checks(d, res, case["class"])
            worst = np.maximum(worst, np.max(np.vstack(list(util.values())), axis=0))
        bump = (worst > 1.0) & is_rod
        if not bump.any():
            break
        for i in np.where(bump)[0]:
            bigger = [v for v in ROD_DIAMETERS if v > d[i]]
            if bigger:
                d[i] = bigger[0]
    # frequency and handling
    for _ in range(10):
        f1 = frequencies(xyz, rods, d, nodes)[0]
        poke = frame_solve(xyz, rods, d, cases[-1], poke_targets)
        handling = float(poke["u"].max())
        if f1 >= 35.0 and handling <= 3.0:
            break
        # thicken the longest rods
        order = np.argsort(-np.linalg.norm(xyz[rods[:, 1]] - xyz[rods[:, 0]], axis=1))
        for i in [i for i in order if is_rod[i]][: max(2, len(order) // 5)]:
            bigger = [v for v in ROD_DIAMETERS if v > d[i]]
            if bigger:
                d[i] = bigger[0]
    return nodes, xyz, rods, d, cases, poke_targets, is_rod


# ------------------------------------------------------------------------------------------ connectors


def connector_geometry(nodes, xyz, rods, d, is_rod):
    """Per node: the rods it holds, their directions, the socket start s0 (bores must not intersect) and depth."""
    out = []
    for k, n in enumerate(nodes):
        sel = [i for i, (a, b) in enumerate(rods) if (a == k or b == k) and is_rod[i]]
        if not sel:
            continue
        dirs, radii = [], []
        for i in sel:
            a, b = rods[i]
            other = b if a == k else a
            e = xyz[other] - xyz[k]
            dirs.append(e / np.linalg.norm(e))
            radii.append(d[i] / 2.0 + GLUE_GAP + SLEEVE_WALL)
        s0 = []
        for p, (e, r) in enumerate(zip(dirs, radii)):
            need = r + 0.5
            for q, (f, rq) in enumerate(zip(dirs, radii)):
                if q == p:
                    continue
                angle = math.acos(float(np.clip(np.dot(e, f), -1.0, 1.0)))
                if angle < math.radians(170):
                    # the bores (rod + glue gap) must stay apart by a 0.8 mm web where the sockets begin
                    bores = d[sel[p]] / 2.0 + GLUE_GAP + d[sel[q]] / 2.0 + GLUE_GAP + 0.8
                    need = max(need, bores / (2.0 * math.sin(max(angle, 0.2) / 2.0)))
            s0.append(round(need, 2))
        out.append({"node": k, "name": n["name"], "kind": n["kind"], "mount": n["mount"], "xyz": n["xyz"],
                    "rods": sel, "directions": [[round(float(v), 5) for v in e] for e in dirs],
                    "socket_start": s0, "socket_depth": [socket_depth(d[i]) for i in sel],
                    "rod_diameter": [float(d[i]) for i in sel]})
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, default=ROOT / "results/generative/frame_kit")
    parser.add_argument("--keepouts", type=Path, default=ROOT / "build/clearance/keepouts_bx99.0_c3.0_s18.npz")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    data = np.load(args.keepouts)
    keep_moving, keep_static = data["moving"], data["static"]
    lines = []

    def report(text):
        print(text)
        lines.append(text)

    nodes, xyz, rods, d, cases, poke_targets, is_rod = design_boom(keep_moving, keep_static, report=report)
    nodes, xyz, rods, d, is_rod = add_cage(nodes, xyz, rods, d, is_rod, keep_moving, keep_static, report=report)
    cases = boom_cases(nodes)
    poke_targets = [k for k, n in enumerate(nodes) if n["kind"] != "support" and k in set(rods.ravel())]
    report(f"cage: {len(CAGE_RODS)} rods, {len(CAGE_NODES)} connectors; rod crossings with it: "
           f"{len(crossings(xyz, rods[is_rod], d[is_rod]))}")
    connectors = connector_geometry(nodes, xyz, rods, d, is_rod)
    start = {(c["node"], r): s for c in connectors for r, s in zip(c["rods"], c["socket_start"])}
    members = []
    for i, (a, b) in enumerate(rods):
        if not is_rod[i]:
            continue
        dist = float(np.linalg.norm(xyz[b] - xyz[a]))
        cut = dist - start[(a, i)] - start[(b, i)]
        members.append({"index": i, "a": int(a), "b": int(b), "d": float(d[i]), "node_distance": round(dist, 2),
                        "cut_length": round(cut, 1)})
    # results per load case
    rows = []
    worst = {"rod": 0.0, "buckling": 0.0, "bond": 0.0, "sleeve": 0.0}
    for case in cases:
        res = frame_solve(xyz, rods, d, case, poke_targets)
        util = checks(d, res, case["class"])
        for k in worst:
            worst[k] = max(worst[k], float(util[k][is_rod].max()))
        rows.append((case["name"], case["class"], float(res["u"].max()), {k: float(v[is_rod].max()) for k, v in util.items()}))
    f = frequencies(xyz, rods, d, nodes)
    rod_mass = sum(CFRP["rho"] * math.pi * m["d"] ** 2 / 4.0 * (m["cut_length"] + 2 * socket_depth(m["d"])) for m in members)
    connector_mass = 0.0
    for c in connectors:
        for dd, s0, depth in zip(c["rod_diameter"], c["socket_start"], c["socket_depth"]):
            outer = dd + 2 * GLUE_GAP + 2 * SLEEVE_WALL
            connector_mass += PA12_RHO * math.pi / 4 * (outer ** 2 - (dd + 2 * GLUE_GAP) ** 2) * depth
            connector_mass += PA12_RHO * math.pi / 4 * outer ** 2 * max(s0 - 2.0, 0.0)
        connector_mass += PA12_RHO * 4.0 / 3.0 * math.pi * 4.0 ** 3 * 0.6 + (0.4 if c["mount"] else 0.0)
    kit = {"_doc": "bird3 frame kit (tools/frame_kit.py). Layout frame, mm. Rods: pultruded carbon; connectors: PA12 "
                   "(MJF) with glued sockets (gap 0.1 mm radial, wall 1.5 mm); M2 bolts at the interfaces.  The 7075 "
                   "torsion-bar anchor block is a structural cross member between AN_L and AN_R (not a rod).",
           "nodes": nodes, "members": members, "connectors": connectors,
           "rod_crossings": [[int(i), int(j), round(dist, 2)] for i, j, dist in crossings(xyz, rods[is_rod], d[is_rod])],
           "socket": {"glue_gap": GLUE_GAP, "wall": SLEEVE_WALL, "depth_rule": "max(6, 3 d) mm"},
           "masses_g": {"rods": round(rod_mass, 2), "connectors_estimate": round(connector_mass, 2)}}
    (args.out / "frame_kit.json").write_text(json.dumps(kit, indent=1))
    stock = {}
    for m in members:
        stock.setdefault(m["d"], []).append(m["cut_length"])
    md = [f"# bird3 frame kit: tail boom of {len(members)} carbon rods and {len(connectors)} printed connectors", "",
          f"Generated by `tools/frame_kit.py` (layout LP on {len(nodes)} connector nodes, then stock-size frame sizing).", "",
          f"- rods: {len(members)} (the printed wireframe had 437 struts: {100 * (1 - len(members) / 437):.0f} % fewer), "
          f"{rod_mass:.1f} g; connectors {len(connectors)}, ~{connector_mass:.1f} g (estimate before CAD)",
          f"- first natural frequencies (tail and anchor masses, gearbox fixed): {', '.join(f'{v:.0f}' for v in f)} Hz (target >= 35)",
          f"- worst utilisations: rod {worst['rod']:.2f}, buckling {worst['buckling']:.2f}, glued socket {worst['bond']:.2f}, "
          f"printed sleeve {worst['sleeve']:.2f} (<= 1 with the safety factors in the allowables)", "",
          "| load case | class | max deflection [mm] | rod | buckling | socket bond | sleeve |", "|---|---|---:|---:|---:|---:|---:|"]
    for name, cls, u, util in rows:
        md.append(f"| {name} | {cls} | {u:.2f} | {util['rod']:.2f} | {util['buckling']:.2f} | {util['bond']:.2f} | {util['sleeve']:.2f} |")
    md += ["", "## Cut list (pultruded carbon rod)", "", "| rod | count | cut lengths [mm] |", "|---|---:|---|"]
    for dia in sorted(stock):
        md.append(f"| {dia:.1f} mm | {len(stock[dia])} | {', '.join(f'{v:.1f}' for v in sorted(stock[dia]))} |")
    md += ["", "## Allowables (assumed)", "",
           f"- rod: pultruded carbon, E {CFRP['E']:.0f} MPa; combined stress {CFRP['flight']:.0f} / {CFRP['rare']:.0f} / "
           f"{CFRP['abnormal']:.0f} MPa (flight / rare / abnormal); Euler buckling with factors {wf.BUCKLING_SF}",
           f"- glued socket: depth max(6, 3 d) mm, epoxy shear {BOND['flight']} / {BOND['rare']} / {BOND['abnormal']} MPa "
           "(sanded rod, PA12 socket primed; to be confirmed by a pull test of one joint)",
           f"- printed sleeve (PA12, wall {SLEEVE_WALL} mm): bending + axial {SLEEVE['flight']} / {SLEEVE['rare']} / {SLEEVE['abnormal']} MPa", "",
           "## Log", ""] + [f"    {line}" for line in lines]
    (args.out / "report.md").write_text("\n".join(md) + "\n")
    plot(args.out / "kit_views.png", xyz, rods[is_rod], d[is_rod], nodes)
    print("\n".join(md[:8]))
    return 0


def plot(path, xyz, rods, d, nodes):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.6))
    for ax, (i, j, title) in zip(axes, ((0, 2, "side"), (0, 1, "top"), (1, 2, "rear"))):
        x = np.linspace(wf.SECTIONS[0, 0], wf.SECTIONS[-1, 0], 200)
        if title != "rear":
            w, zb, zt, _ = wf.section(x)
            if j == 2:
                ax.plot(x, zt, color="0.8")
                ax.plot(x, zb, color="0.8")
            else:
                ax.plot(x, w, color="0.8")
                ax.plot(x, -w, color="0.8")
        for (a, b), dd in zip(rods, d):
            ax.plot([xyz[a, i], xyz[b, i]], [xyz[a, j], xyz[b, j]], color="#333333", lw=dd)
        for k, n in enumerate(nodes):
            if k in set(rods.ravel()):
                colour = {"support": "#1f77b4", "anchor": "#d62728", "tail": "#2ca02c"}.get(n["kind"], "#ff7f0e")
                ax.plot(xyz[k, i], xyz[k, j], "o", color=colour, ms=6)
        ax.set_aspect("equal")
        ax.set_title(title)
        ax.grid(alpha=0.3)
        if i == 0:
            ax.invert_xaxis()
    fig.suptitle("bird3 frame kit - tail boom (blue: bolted to the gearbox / servo tray, red: anchor, green: tail hub)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    raise SystemExit(main())
