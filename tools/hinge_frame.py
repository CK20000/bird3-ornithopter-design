#!/usr/bin/env python3
"""bird3 frame, revision 2: the "hinge-line" frame (owner's layout, 2026-12-12).

The two wing hinge lines (y = +-22 mm, z = 37.5 mm) carry the frame:

  rear box   a hollow pultruded carbon tube (6 x 4 mm) on each hinge line from the rear yoke (bolted to the rear
             face of the gearbox, it also retains the rocker bearings) to the torsion-bar anchor.  The titanium
             torsion bar (3 mm, the flapping spring) runs free inside it (0.5 mm radial clearance) and keeps
             twisting; the tube does not touch it.  The two tubes are X-braced to each other in the top plane
             (two bays, each X through a printed centre hub) and tied by side webs to the lower boom (servo tray,
             C20_B).  The wing's rear hinge knuckle rides on the tube (PTFE-lined bush), so the wing root is held
             on the flapping axis at two points: the spar socket on the rocker in front and the knuckle behind.
  front arch two top chords from the front yoke (bolted to the front face of the gearbox, also retaining the
             front rocker bearings) to two knee nodes over the nose, pillars down to the tray edge, a nose bar, an
             X between the chords whose centre hub is the GPS cradle (highest point, open sky), and side diagonals.
  kept       the lower boom (servo tray - C20_B - C71_B - anchor), the tail boom to the tail hub, the cage hoops
             and side rails around the gearbox, the tray, the brackets and clips.
  head       (owner, 2026-12-13: "the front cage has low impact resistance") a head in front of the arch on four
             rods from the two knees and the two tray-edge feet: a printed frame that holds the four sockets, and
             pushed over it a hollow TPU head in the shape of a bird's head (a wedge with one round eye, no separate
             beak) - the part that takes a crash.  The four rod axes meet at one point inside the head (node HD): a
             hit on the nose goes into the rods as compression, not as bending of their sockets.  The camera is not
             in the head: its mount are two ears on the knees (tools/freecad/build_frame_kit.py).  The side
             diagonals knee - cage corner (CF-NA) and the tray-edge struts (CF-TE) are always kept.  Crash load
             cases: IMPACT_N head-on, IMPACT_OBLIQUE_N at 30 degrees from either side, from above and from below,
             each with the tray as a rigid base of its feet and with the tray as a membrane (it holds the feet in
             its plane only: a 1 mm plate does not hold them up or down, nor against tilting).

Every member is stock: pultruded carbon rods (1.5 / 2 / 3 / 4 mm) and the 6 x 4 mm tubes.  Sizing and checks as in
tools/frame_kit.py (rigid-jointed frame, several load cases: rod/tube stress, Euler buckling, glued socket and
printed sleeve, first natural frequency >= 35 Hz, handling 1 N), extended to tubes and to the loads of the wing
rear knuckles (the root torque of the spar, reacted as a couple between the spar socket and the knuckle).

    python tools/hinge_frame.py     # -> results/generative/frame_kit/{frame_kit.json, report.md, kit_views.png}
"""
from __future__ import annotations

import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy import sparse

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import frame_kit as fk  # noqa: E402
import wireframe_frame as wf  # noqa: E402

HINGE_Y, HINGE_Z = 22.0, 37.5
TUBE = (6.0, 4.0)                    # longeron: pultruded carbon tube OD x ID [mm]
ROD_DIAMETERS = fk.ROD_DIAMETERS
ROD_DATA = json.loads((ROOT / "tools/rod_properties.json").read_text(encoding="utf-8"))
E = {"cfrp": ROD_DATA["E_MPa"], "pa12": 1700.0, "al7075": 71000.0}
RHO = {"cfrp": ROD_DATA["density_g_per_mm3"], "pa12": 1.01e-3, "al7075": 2.81e-3}
X_S1, X_S2, X_KNUCKLE, X_CUP = 20.0, -24.0, -44.0, -66.0
X_YOKE_CUP = 36.8                    # centre of the longeron cup in the rear yoke (tube front end x 39.8)
KNUCKLE_FORCE = {"flight": 4.0, "rare": 17.0}   # radial force on each longeron at the wing knuckle [N] (see report)
# Rods of the kept lower boom / cage that the pruning may remove (in symmetric pairs, or every rod of a node for a
# 1-tuple) when the frame still passes every check with margin: utilisation <= PRUNE_UTIL (the allowables already
# hold the safety factors), f1 >= PRUNE_F1 (~10 x the wingbeat frequency), handling <= PRUNE_POKE.
PRUNABLE = [("ST", "AN"), ("ST", "C20_B"), ("ST", "C71_B"), ("AN", "C20_B"), ("AN", "C71_B"), ("S1", "ST"),
            ("S2", "C20_B"), ("C20_B",)]
# Head (layout frame, mm).  HEAD_AIM: where the four rod axes meet, inside the head; the rods end in sockets on the
# rear wall of the head frame, whose rear face (HEAD_REAR_X) is the floor of their bores; the TPU head is pushed
# over the plug of the frame, which ends at HEAD_PLUG_X.  HEAD_LOAD: where the crash loads are applied - the middle
# of the TPU head, 19 mm in front of the node: a side load further forward folds the head before it reaches the
# frame (its walls buckle at a bending moment of about 1.4 N m, docs/structure_fea.md).  Masses: frame and TPU head
# from the CAD; CAMERA_KG is the allowance for a camera on the two ears of the knees (not installed).
HEAD_AIM = (186.0, 0.0, 16.0)
HEAD_REAR_X = HEAD_AIM[0] - 13.0
HEAD_PLUG_X = HEAD_AIM[0] - 3.0
HEAD_LOAD = (205.0, 0.0, 13.0)
HEAD_MASS_KG = 0.0085
CAMERA_KG = 0.008
# Wall of the four sleeves on the head frame.  With the 1.5 mm of every other socket the finite-element test of
# the head frame gave 34 MPa at a sleeve root in the governing crash case (allowable 32; nominal 0.91 of it).
HEAD_SLEEVE_WALL = 2.0
# Crash loads on the head (class "abnormal": nothing may break, the beak is replaced).  The TPU beak is meant to
# buckle at 100 ... 160 N (docs/structure_fea.md: to be confirmed by a drop test); the frame is sized for more.
IMPACT_N, IMPACT_OBLIQUE_N, IMPACT_ANGLE = 200.0, 140.0, math.radians(30.0)
AUW_KG = 0.421627     # v4 A3 nominal, no camera. Camera load cases are separate.
PRUNE_UTIL, PRUNE_F1, PRUNE_POKE = 0.65, 60.0, 1.5
# The absolute limits alone let the pruning take the tray-edge struts CF-TE out (owner's remark, 2026-12-13): every
# load case still passed, but the front corners of the cage were left as dead ends (handling 0.03 -> 0.37 mm/N,
# first mode 250 -> 209 Hz).  A removal must therefore also keep the frame about as stiff as it was: one step may not
# lower the first natural frequency by more than 10 %, and the softest connector may not become more than twice as
# soft as in the unpruned frame.
PRUNE_STEP_F1, PRUNE_SOFTEN = 0.90, 2.0


def nodes_and_members():
    n, m = [], []

    def node(name, xyz, kind, mount=None):
        n.append({"name": name, "xyz": [float(v) for v in xyz], "kind": kind, "mount": mount or {}})

    def member(a, b, kind="rod", d=2.0, d_in=0.0, material="cfrp"):
        m.append({"a": a, "b": b, "kind": kind, "d": d, "d_in": d_in, "material": material})

    hy, hz = HINGE_Y, HINGE_Z
    # supports (bolted to the gearbox / servo tray / tray)
    node("RB_T", (38.0, 0.0, 52.0), "support", {"type": "yoke_rear", "face_x": 41.3, "bolt_z": 42.5})
    for s, side in ((1, "L"), (-1, "R")):
        node(f"LR_{side}", (X_YOKE_CUP, s * hy, hz), "support", {"type": "yoke_rear_cup"})
        node(f"ST_{side}", (2.0, s * 16.0, 1.5), "support", {"type": "servo_tray"})
    node("CF_T", (88.5, 0.0, 52.0), "support", {"type": "yoke_front", "face_x": 82.0, "bolt_z": 42.5})
    for s, side in ((1, "L"), (-1, "R")):
        node(f"FY_{side}", (89.0, s * 14.0, 47.0), "support", {"type": "yoke_front_lobe"})
        node(f"TE_{side}", (151.0, s * 20.0, -14.0), "support", {"type": "tray_edge"})
    # rear box
    for s, side in ((1, "L"), (-1, "R")):
        node(f"S1_{side}", (X_S1, s * hy, hz), "collar", {"type": "collar"})
        node(f"S2_{side}", (X_S2, s * hy, hz), "collar", {"type": "collar"})
        node(f"K_{side}", (X_KNUCKLE, s * hy, hz), "knuckle", {"type": "wing_knuckle"})
        node(f"LE_{side}", (X_CUP, s * hy, hz), "cup", {"type": "anchor_cup"})
        node(f"AN_{side}", (-71.0, s * 13.0, 29.0), "anchor", {"type": "anchor", "face_z": 33.5})
    node("H1", (0.5 * (X_S1 + X_S2), 0.0, hz), "free", {"type": "hub"})
    node("H2", (0.5 * (X_S2 + X_CUP), 0.0, hz), "free", {"type": "hub"})
    node("C20_B", (-20.0, 0.0, -12.0), "free")
    node("C71_B", (-71.0, 0.0, -7.0), "free")
    node("TAIL", (-144.0, 0.0, 22.0), "tail", {"type": "tail_hub", "axle": [-149.7, 0.0, 26.5]})
    # front arch and cage
    for s, side in ((1, "L"), (-1, "R")):
        node(f"CR_{side}", (20.0, s * 33.0, -3.0), "free")
        node(f"CF_{side}", (88.5, s * 33.0, -3.0), "free")
        node(f"NA_{side}", (150.0, s * 14.0, 30.0), "free", {"type": "arch_knee"})
    node("HG", (119.5, 0.0, 38.5), "free", {"type": "gps_hub"})
    node("HD", HEAD_AIM, "free", {"type": "head", "rear_x": HEAD_REAR_X, "plug_x": HEAD_PLUG_X, "load": list(HEAD_LOAD),
                                  "sleeve_wall": HEAD_SLEEVE_WALL})
    node("BK", HEAD_LOAD, "free", {"type": "head_front"})      # no part of its own: where a crash load acts on the head

    for side in "LR":
        member(f"LR_{side}", f"S1_{side}", "tube", TUBE[0], TUBE[1])
        member(f"S1_{side}", f"S2_{side}", "tube", TUBE[0], TUBE[1])
        member(f"S2_{side}", f"K_{side}", "tube", TUBE[0], TUBE[1])
        member(f"K_{side}", f"LE_{side}", "tube", TUBE[0], TUBE[1])
        member(f"LE_{side}", f"AN_{side}", "web", 6.0, 0.0, "pa12")     # cup and anchor connector: one print
        member(f"S1_{side}", "H1")
        member(f"S2_{side}", "H1")
        member(f"S2_{side}", "H2")
        member(f"LE_{side}", "H2")
        member(f"S1_{side}", f"ST_{side}")
        member(f"S2_{side}", "C20_B")
        member(f"ST_{side}", f"AN_{side}")
        member(f"ST_{side}", "C20_B")
        member(f"ST_{side}", "C71_B")
        member(f"AN_{side}", "C20_B")
        member(f"AN_{side}", "C71_B")
        member(f"AN_{side}", "TAIL")
        # cage around the gearbox (kept)
        member("RB_T", f"CR_{side}")
        member("CF_T", f"CF_{side}")
        member(f"CR_{side}", f"CF_{side}")
        member(f"CR_{side}", f"ST_{side}")
        member(f"CF_{side}", f"TE_{side}")
        # front arch
        member(f"FY_{side}", f"NA_{side}")
        member(f"FY_{side}", "HG")
        member(f"NA_{side}", "HG")
        member(f"NA_{side}", f"TE_{side}")
        member(f"CF_{side}", f"NA_{side}")
        member(f"NA_{side}", "HD", d=3.0)            # the head rods: 3 mm at least, whatever the load cases ask for
        member(f"TE_{side}", "HD", d=3.0)
    member("C71_B", "TAIL")
    member("RB_T", "CF_T")
    member("NA_L", "NA_R")
    member("AN_L", "AN_R", "block", 6.0, 0.0, "al7075")                   # the torsion-bar anchor block
    member("HD", "BK", "web", 16.0, 0.0, "pa12")                          # the head between its node and the load point
    index = {v["name"]: k for k, v in enumerate(n)}
    for v in m:
        v["a"], v["b"] = index[v["a"]], index[v["b"]]
        # the wall of the printed sleeve at each end of the member (the head frame: thicker)
        v["wall"] = [n[v[key]]["mount"].get("sleeve_wall", fk.SLEEVE_WALL) for key in ("a", "b")]
    return n, m


def sections(members):
    d = np.array([v["d"] for v in members])
    d_in = np.array([v["d_in"] for v in members])
    A = math.pi / 4.0 * (d ** 2 - d_in ** 2)
    I = math.pi / 64.0 * (d ** 4 - d_in ** 4)
    W = I / (d / 2.0)
    e = np.array([E[v["material"]] for v in members])
    rho = np.array([RHO[v["material"]] for v in members])
    return d, d_in, A, I, W, e, rho


def element_matrices(xyz, pairs, A, I, e, nu=0.3):
    # Members come from the sections() material table. The pultrusion is
    # orthotropic: axial E does not determine its torsional shear modulus.
    G = np.where(e == E["cfrp"], ROD_DATA["G_MPa"], e/(2.0*(1.0+nu)))
    G = np.where(e == E["pa12"],600.0,np.where(e == E["al7075"],26900.0,G))
    a, b = xyz[pairs[:, 0]], xyz[pairs[:, 1]]
    ex = b - a
    L = np.linalg.norm(ex, axis=1)
    ex /= L[:, None]
    ref = np.tile([0.0, 0.0, 1.0], (len(L), 1))
    ref[np.abs(ex[:, 2]) > 0.9] = [0.0, 1.0, 0.0]
    ez = np.cross(ex, ref)
    ez /= np.linalg.norm(ez, axis=1)[:, None]
    ey = np.cross(ez, ex)
    R = np.stack([ex, ey, ez], axis=1)
    J = 2.0 * I
    k = np.zeros((len(L), 12, 12))

    def put(i, j, value):
        k[:, i, j] += value
        if i != j:
            k[:, j, i] += value

    ea, gj = e * A / L, G * J / L
    put(0, 0, ea); put(6, 6, ea); put(0, 6, -ea)
    put(3, 3, gj); put(9, 9, gj); put(3, 9, -gj)
    c12, c6, c4, c2 = 12 * e * I / L ** 3, 6 * e * I / L ** 2, 4 * e * I / L, 2 * e * I / L
    put(1, 1, c12); put(7, 7, c12); put(1, 7, -c12)
    put(1, 5, c6); put(1, 11, c6); put(5, 7, -c6); put(7, 11, -c6)
    put(5, 5, c4); put(11, 11, c4); put(5, 11, c2)
    put(2, 2, c12); put(8, 8, c12); put(2, 8, -c12)
    put(2, 4, -c6); put(2, 10, -c6); put(4, 8, c6); put(8, 10, c6)
    put(4, 4, c4); put(10, 10, c4); put(4, 10, c2)
    T = np.zeros((len(L), 12, 12))
    for blk in range(4):
        T[:, 3 * blk:3 * blk + 3, 3 * blk:3 * blk + 3] = R
    return k, T, L


def load_cases(nodes, xyz):
    idx = {v["name"]: k for k, v in enumerate(nodes)}
    supports = [k for k, v in enumerate(nodes) if v["kind"] == "support"]
    count = len(nodes)
    m_tail, m_anchor, m_gps = 0.006 + 0.00896, 0.00435 + 0.0056, 0.005

    def inertial(direction, n_factor):
        f = np.zeros((count, 3))
        f[idx["TAIL"]] += -np.asarray(direction) * m_tail * fk.G * n_factor
        for a in ("AN_L", "AN_R"):
            f[idx[a]] += -np.asarray(direction) * m_anchor * fk.G * n_factor / 2.0
        f[idx["HG"]] += -np.asarray(direction) * m_gps * fk.G * n_factor
        f[idx["HD"]] += -np.asarray(direction) * HEAD_MASS_KG * fk.G * n_factor
        for a in ("NA_L", "NA_R"):
            f[idx[a]] += -np.asarray(direction) * CAMERA_KG * fk.G * n_factor / 2.0
        return f

    cases = []
    f = inertial((0, 0, 1), 4.0)
    f[idx["TAIL"], 2] += -3.0
    cases.append({"name": "flight +4 g, tail download 3 N", "class": "flight", "f": f})
    f = inertial((0, 1, 0), 3.0)
    f[idx["TAIL"], 1] += 1.5
    cases.append({"name": "lateral 3 g, tail side force 1.5 N", "class": "flight", "f": f})
    cases.append({"name": "longitudinal 4 g", "class": "rare", "f": inertial((1, 0, 0), 4.0)})
    cases.append({"name": "belly landing 10 g", "class": "rare", "f": inertial((0, 0, 1), 10.0)})
    f = np.zeros((count, 3))
    torque = 2.0582 * math.radians(40.0)
    arm = (abs(xyz[idx["AN_L"], 1]) + abs(xyz[idx["AN_R"], 1])) / 1000.0
    f[idx["AN_L"], 2] += torque / arm
    f[idx["AN_R"], 2] -= torque / arm
    cases.append({"name": f"one wing blocked: {torque:.2f} N m at the bar anchor", "class": "abnormal", "f": f})
    for cls in ("flight", "rare"):
        for sign, label in ((1.0, "up"), (-1.0, "down")):
            f = np.zeros((count, 3))
            for k in ("K_L", "K_R"):
                f[idx[k], 2] += sign * KNUCKLE_FORCE[cls]
            cases.append({"name": f"wing rear knuckles {label} {KNUCKLE_FORCE[cls]:.0f} N each ({cls})", "class": cls, "f": f})
    f = np.zeros((count, 3))
    f[idx["K_L"], 2] += KNUCKLE_FORCE["rare"]
    f[idx["K_R"], 2] -= KNUCKLE_FORCE["rare"]
    cases.append({"name": f"wing rear knuckles opposite {KNUCKLE_FORCE['rare']:.0f} N (roll)", "class": "rare", "f": f})
    f = inertial((0, 0, 1), 10.0)
    f[idx["NA_L"], 0] -= 5.0
    f[idx["NA_R"], 0] -= 5.0
    cases.append({"name": "nose bump 2 x 5 N backwards on the arch knees + 10 g", "class": "rare", "f": f})
    # crash on the nose: the force on the front edge of the head cradle, the masses of the frame pushing on;
    # once with the tray as a rigid base of its feet, once with the feet hanging in the truss alone
    cos_a, sin_a = math.cos(IMPACT_ANGLE), math.sin(IMPACT_ANGLE)
    feet = {k for k, v in enumerate(nodes) if v["mount"].get("type") == "tray_edge"}
    for label, force, direction in (("head-on", IMPACT_N, (-1.0, 0.0, 0.0)),
                                    ("30 deg from the left", IMPACT_OBLIQUE_N, (-cos_a, -sin_a, 0.0)),
                                    ("30 deg from the right", IMPACT_OBLIQUE_N, (-cos_a, sin_a, 0.0)),
                                    ("30 deg from below", IMPACT_OBLIQUE_N, (-cos_a, 0.0, sin_a)),
                                    ("30 deg from above", IMPACT_OBLIQUE_N, (-cos_a, 0.0, -sin_a))):
        for tray, held, pinned in (("tray rigid", supports, {}),
                                   ("tray as a membrane", [s for s in supports if s not in feet], {k: (0, 1) for k in feet})):
            f = inertial(direction, force / (AUW_KG * fk.G))
            f[idx["BK"]] += force * np.asarray(direction)
            cases.append({"name": f"nose impact {force:.0f} N {label}, {tray}", "class": "abnormal", "f": f,
                          "supports": held, "pinned": pinned})
    cases.append({"name": "poke 1 N at any connector in any direction (handling)", "class": "rare",
                  "f": np.zeros((count, 3)), "poke": 1.0})
    for case in cases:
        case.setdefault("supports", supports)
    return cases


def fixed_dofs(case):
    """Degrees of freedom held in a load case: all six of its supports, and the listed ones of its pinned nodes
    ("pinned": {node: (0, 1)} = held in x and y only)."""
    fixed = set()
    for s in case["supports"]:
        fixed |= {6 * s + q for q in range(6)}
    for s, held in case.get("pinned", {}).items():
        fixed |= {6 * s + q for q in held}
    return fixed


def solve(xyz, pairs, A, I, e, case, poke_targets=()):
    from scipy.sparse.linalg import spsolve
    k_local, T, L = element_matrices(xyz, pairs, A, I, e)
    K = wf.assemble(xyz, pairs, k_local, T)
    used = np.zeros(len(xyz), bool)
    used[pairs.ravel()] = True
    fixed = fixed_dofs(case)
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
        loads.append(f)
    Kff = K[free][:, free].tocsc()
    out = {"axial": np.zeros(len(pairs)), "compression": np.zeros(len(pairs)), "moment": np.zeros(len(pairs)),
           "moment_ends": np.zeros((len(pairs), 2)), "torsion": np.zeros(len(pairs)), "u": np.zeros((len(xyz), 3)), "L": L}
    for f in loads:
        u = np.zeros(6 * len(xyz))
        u[free] = spsolve(Kff, f[free])
        u_local = np.einsum("mij,mj->mi", T, u[dofs])
        end = np.einsum("mij,mj->mi", k_local, u_local)
        ax = end[:, 6]
        out["axial"] = np.where(np.abs(ax) > np.abs(out["axial"]), ax, out["axial"])
        out["compression"] = np.maximum(out["compression"], -ax if not case.get("poke") else np.abs(ax))
        ends = np.stack([np.hypot(end[:, 4], end[:, 5]), np.hypot(end[:, 10], end[:, 11])], axis=1)
        out["moment_ends"] = np.maximum(out["moment_ends"], ends)
        out["moment"] = np.maximum(out["moment"], ends.max(axis=1))
        out["torsion"] = np.maximum(out["torsion"], np.abs(end[:, 9]))
        out["u"] = np.maximum(out["u"], np.abs(u.reshape(-1, 6)[:, :3]))
    return out


def utilisation(members, d, d_in, A, I, W, res, case_class):
    sigma = np.sqrt((np.abs(res["axial"]) / A + res["moment"] / W) ** 2 + 3.0 * (res["torsion"] / (2.0 * W)) ** 2)
    rod = sigma / fk.CFRP[case_class]
    buckle = res["compression"] * wf.BUCKLING_SF[case_class] / (math.pi ** 2 * fk.CFRP["E"] * I / res["L"] ** 2)
    depth = np.array([fk.socket_depth(v) for v in d])
    bond = np.abs(res["axial"]) / (fk.BOND[case_class] * math.pi * d * depth)
    # the printed sleeve at each end of the member, with the wall its connector gives it (member["wall"])
    inner = d + 2.0 * fk.GLUE_GAP
    sleeve = np.zeros(len(members))
    for end in range(2):
        wall = np.array([v.get("wall", (fk.SLEEVE_WALL, fk.SLEEVE_WALL))[end] for v in members])
        outer = inner + 2.0 * wall
        w_sleeve = math.pi * (outer ** 4 - inner ** 4) / (32.0 * outer)
        sleeve = np.maximum(sleeve, (res["moment_ends"][:, end] / w_sleeve
                                     + np.abs(res["axial"]) / (math.pi / 4 * (outer ** 2 - inner ** 2))) / fk.SLEEVE[case_class])
    carbon = np.array([v["material"] == "cfrp" for v in members])
    zero = np.zeros(len(members))
    return {"rod": np.where(carbon, rod, zero), "buckling": np.where(carbon, buckle, zero),
            "bond": np.where(carbon, bond, zero), "sleeve": np.where(carbon, sleeve, zero)}


def natural_frequencies(xyz, pairs, A, I, e, rho, nodes, count=4):
    from scipy.sparse.linalg import eigsh
    k_local, T, L = element_matrices(xyz, pairs, A, I, e)
    K = wf.assemble(xyz, pairs, k_local, T)
    mass = np.zeros(len(xyz))
    member_kg = rho * A * L / 1000.0
    np.add.at(mass, pairs[:, 0], member_kg / 2)
    np.add.at(mass, pairs[:, 1], member_kg / 2)
    idx = {v["name"]: k for k, v in enumerate(nodes)}
    mass[idx["TAIL"]] += 0.006 + 0.00896
    for a in ("AN_L", "AN_R"):
        mass[idx[a]] += (0.00435 + 0.0056) / 2
    mass[idx["HG"]] += 0.005
    mass[idx["HD"]] += HEAD_MASS_KG
    for a in ("NA_L", "NA_R"):
        mass[idx[a]] += CAMERA_KG / 2.0
    for k, v in enumerate(nodes):
        if v["kind"] not in ("support",) and v["mount"].get("type") != "head_front":
            mass[k] += 0.0008                       # printed connector
    supports = [k for k, v in enumerate(nodes) if v["kind"] == "support"]
    used = np.zeros(len(xyz), bool)
    used[pairs.ravel()] = True
    fixed = set()
    for s in supports:
        fixed |= {6 * s + q for q in range(6)}
    free = np.array([r for r in range(6 * len(xyz)) if r not in fixed and used[r // 6]])
    diag = np.zeros(6 * len(xyz))
    for q in range(3):
        diag[q::6] = mass / 1000.0
        diag[3 + q::6] = mass / 1000.0 * 4.0 + 1e-12
    vals = eigsh(K[free][:, free].tocsc(), k=count, M=sparse.diags(diag[free]).tocsc(), sigma=0.0, which="LM",
                 return_eigenvectors=False)
    return np.sort(np.sqrt(np.maximum(vals, 0.0))) / (2.0 * math.pi)


def evaluate(nodes, members, xyz, cases):
    """Worst utilisation, first frequency and handling deflection of a member set (inf when unstable)."""
    used = set()
    for v in members:
        used |= {v["a"], v["b"]}
    pairs = np.array([(v["a"], v["b"]) for v in members], int)
    d, d_in, A, I, W, e, rho = sections(members)
    poke_targets = [k for k, v in enumerate(nodes) if v["kind"] != "support" and k in used]
    try:
        f1 = natural_frequencies(xyz, pairs, A, I, e, rho, nodes)[0]
    except Exception:
        return math.inf, 0.0, math.inf
    if not np.isfinite(f1) or f1 < 1.0:
        return math.inf, float(f1), math.inf
    worst = 0.0
    poke = 0.0
    for case in cases:
        res = solve(xyz, pairs, A, I, e, case, poke_targets)
        if not np.all(np.isfinite(res["u"])):
            return math.inf, float(f1), math.inf
        util = utilisation(members, d, d_in, A, I, W, res, case["class"])
        worst = max(worst, float(np.max(np.vstack(list(util.values())))))
        if case.get("poke"):
            poke = float(res["u"].max())
    return worst, float(f1), poke


def prune(nodes, members, xyz, cases, report=print):
    """Greedy removal of redundant symmetric rod pairs from PRUNABLE."""
    names = [v["name"] for v in nodes]

    def base(name):
        return name[:-2] if name.endswith(("_L", "_R")) else name

    def key(v):
        a, b = base(names[v["a"]]), base(names[v["b"]])
        return (a, b) if (a, b) in PRUNABLE else (b, a) if (b, a) in PRUNABLE else None

    _, f1_now, poke_full = evaluate(nodes, members, xyz, cases)
    kept = {}
    while True:
        groups = {}
        for i, v in enumerate(members):
            k = key(v)
            if k is not None and v["kind"] == "rod":
                groups.setdefault(k, []).append(i)
            for node_key in [p for p in PRUNABLE if len(p) == 1]:
                if v["kind"] == "rod" and node_key[0] in (base(names[v["a"]]), base(names[v["b"]])):
                    groups.setdefault(node_key, []).append(i)
        best = None
        for k, idx in groups.items():
            trial = [v for i, v in enumerate(members) if i not in idx]
            worst, f1, poke = evaluate(nodes, trial, xyz, cases)
            if worst <= PRUNE_UTIL and f1 >= PRUNE_F1 and poke <= PRUNE_POKE:
                if f1 < PRUNE_STEP_F1 * f1_now or poke > PRUNE_SOFTEN * poke_full:
                    kept[k] = (len(idx), f1, poke)       # passes the load cases, but the frame would go soft
                    continue
                score = poke + worst - 0.02 * len(idx)
                if best is None or score < best[0]:
                    best = (score, k, idx, worst, f1, poke)
        if best is None:
            for k, (count, f1, poke) in kept.items():
                report(f"  kept {'-'.join(k)} ({count} rods): without them f1 {f1_now:.0f} -> {f1:.0f} Hz, "
                       f"handling {poke:.2f} mm/N (unpruned frame {poke_full:.3f} mm/N)")
            return members
        _, k, idx, worst, f1, poke = best
        report(f"  pruned {'-'.join(k)} ({len(idx)} rods): worst utilisation {worst:.2f}, f1 {f1:.0f} Hz, handling {poke:.2f} mm/N")
        members = [v for i, v in enumerate(members) if i not in idx]
        f1_now = f1
        kept = {}


def design(report=print):
    nodes, members = nodes_and_members()
    xyz = np.array([v["xyz"] for v in nodes])
    pairs = np.array([(v["a"], v["b"]) for v in members], int)
    cases = load_cases(nodes, xyz)
    # the rods the pruning may take out are in the rear boom: it is judged without the crash cases of the head,
    # which the head rods only pass after the sizing below
    members = prune(nodes, members, xyz, [c for c in cases if not c["name"].startswith("nose impact")], report)
    pairs = np.array([(v["a"], v["b"]) for v in members], int)
    poke_targets = [k for k, v in enumerate(nodes) if v["kind"] != "support"]
    sizable = np.array([v["kind"] == "rod" for v in members])
    for _ in range(12):
        d, d_in, A, I, W, e, rho = sections(members)
        worst = np.zeros(len(members))
        for case in cases:
            res = solve(xyz, pairs, A, I, e, case, poke_targets)
            util = utilisation(members, d, d_in, A, I, W, res, case["class"])
            worst = np.maximum(worst, np.max(np.vstack(list(util.values())), axis=0))
        bump = (worst > 1.0) & sizable
        if not bump.any():
            break
        for i in np.where(bump)[0]:
            bigger = [v for v in ROD_DIAMETERS if v > members[i]["d"]]
            if bigger:
                members[i]["d"] = bigger[0]
                report(f"  upsized {nodes[members[i]['a']]['name']}-{nodes[members[i]['b']]['name']} to {bigger[0]} mm")
    for _ in range(10):
        d, d_in, A, I, W, e, rho = sections(members)
        f1 = natural_frequencies(xyz, pairs, A, I, e, rho, nodes)[0]
        poke = solve(xyz, pairs, A, I, e, cases[-1], poke_targets)
        if f1 >= 35.0 and poke["u"].max() <= 3.0:
            break
        worst_node = int(np.argmax(poke["u"].max(axis=1)))
        for i, v in enumerate(members):
            if v["kind"] == "rod" and worst_node in (v["a"], v["b"]):
                bigger = [q for q in ROD_DIAMETERS if q > v["d"]]
                if bigger:
                    v["d"] = bigger[0]
        report(f"  stiffened the rods at {nodes[worst_node]['name']} (f1 {f1:.0f} Hz, poke {poke['u'].max():.2f} mm)")
    return nodes, members, xyz, pairs, cases, poke_targets


def connectors(nodes, members, xyz):
    """Socket geometry of every printed node for the rods (not the tubes, which pass through collars and sit in
    cups), in the format of tools/frame_kit.py."""
    rods = np.array([(v["a"], v["b"]) for v in members], int)
    d = np.array([v["d"] for v in members])
    is_rod = np.array([v["kind"] == "rod" for v in members])
    out = fk.connector_geometry(nodes, xyz, rods, d, is_rod)
    present = {c["node"] for c in out}
    for k, v in enumerate(nodes):                 # collars / cups without rods still need an entry
        if k not in present and v["mount"].get("type") in ("collar", "wing_knuckle", "anchor_cup", "yoke_rear_cup"):
            out.append({"node": k, "name": v["name"], "kind": v["kind"], "mount": v["mount"], "xyz": v["xyz"],
                        "rods": [], "directions": [], "socket_start": [], "socket_depth": [], "rod_diameter": []})
    for c in out:
        tube_dirs = []
        for v in members:
            if v["kind"] == "tube" and c["node"] in (v["a"], v["b"]):
                other = v["b"] if v["a"] == c["node"] else v["a"]
                e = xyz[other] - xyz[c["node"]]
                tube_dirs.append([round(float(q), 5) for q in e / np.linalg.norm(e)])
        c["tube"] = {"od": TUBE[0], "id": TUBE[1], "directions": tube_dirs} if tube_dirs else None
    # the collar and cup nodes sit on the tube: sockets must start outside the tube collar (radius 3 + 2 mm)
    for c in out:
        if c["tube"] is not None:
            c["socket_start"] = [max(s, TUBE[0] / 2.0 + 2.6) for s in c["socket_start"]]
        if c["mount"].get("type") == "head":       # the rod axes meet in the camera bay: sockets behind the cradle
            reach = c["xyz"][0] - c["mount"]["rear_x"]
            c["socket_start"] = [round(max(s, reach / abs(e[0])), 2) for s, e in zip(c["socket_start"], c["directions"])]
    return sorted(out, key=lambda c: c["node"])


def main() -> int:
    out_dir = ROOT / "results/generative/frame_kit"
    out_dir.mkdir(parents=True, exist_ok=True)
    lines = []

    def report(text):
        print(text)
        lines.append(text)

    nodes, members, xyz, pairs, cases, poke_targets = design(report)
    d, d_in, A, I, W, e, rho = sections(members)
    rows = []
    worst = {"rod": 0.0, "buckling": 0.0, "bond": 0.0, "sleeve": 0.0}
    for case in cases:
        res = solve(xyz, pairs, A, I, e, case, poke_targets)
        util = utilisation(members, d, d_in, A, I, W, res, case["class"])
        for k in worst:
            worst[k] = max(worst[k], float(util[k].max()))
        rows.append((case["name"], case["class"], float(res["u"].max()), {k: float(v.max()) for k, v in util.items()}))
    freqs = natural_frequencies(xyz, pairs, A, I, e, rho, nodes)
    rods_xyz = [(xyz[v["a"]], xyz[v["b"]]) for v in members if v["kind"] == "rod"]
    crossing = fk.crossings(xyz, pairs[[v["kind"] == "rod" for v in members]], d[[v["kind"] == "rod" for v in members]])
    conn = connectors(nodes, members, xyz)
    start = {(c["node"], r): s for c in conn for r, s in zip(c["rods"], c["socket_start"])}
    out_members = []
    for i, v in enumerate(members):
        dist = float(np.linalg.norm(xyz[v["b"]] - xyz[v["a"]]))
        row = {"index": i, "a": v["a"], "b": v["b"], "kind": v["kind"], "d": v["d"], "d_in": v["d_in"],
               "material": v["material"], "node_distance": round(dist, 2)}
        if v["kind"] == "rod":
            row["cut_length"] = round(dist - start[(v["a"], i)] - start[(v["b"], i)], 1)
        out_members.append(row)
    kit = {"_doc": "bird3 frame kit, revision 2 'hinge-line frame' (tools/hinge_frame.py).  Layout frame, mm.  "
                   "Members: kind rod (pultruded carbon rod, glued in printed sockets), tube (6 x 4 pultruded carbon "
                   "longeron on a hinge line, the titanium torsion bar runs free inside), web (printed, part of a "
                   "connector), block (the 7075 torsion-bar anchor).",
           "layout": "hinge_line", "tube": {"od": TUBE[0], "id": TUBE[1]},
           "nodes": nodes, "members": out_members, "connectors": conn,
           "rod_crossings": [[int(i), int(j), round(dist, 2)] for i, j, dist in crossing],
           "socket": {"glue_gap": fk.GLUE_GAP, "wall": fk.SLEEVE_WALL, "depth_rule": "max(6, 3 d) mm"}}
    (out_dir / "frame_kit.json").write_text(json.dumps(kit, indent=1))
    rod_members = [v for v in out_members if v["kind"] == "rod"]
    tube_len = sum(v["node_distance"] for v in out_members if v["kind"] == "tube")
    md = [f"# bird3 frame kit, revision 2: hinge-line frame ({len(rod_members)} carbon rods, 2 carbon tube longerons, "
          f"{len(conn)} printed nodes)", "",
          "Generated by `tools/hinge_frame.py` (layout by the owner: carbon longerons on the wing hinge lines, X-braced; "
          "front arch with X bracing).  Rigid-jointed frame analysis of every member; stock sizes.", "",
          f"- rods: {len(rod_members)}, node span only (NOT tube stock), longerons 2 x {tube_len / 2:.0f} mm ({TUBE[0]:g} x {TUBE[1]:g} mm)",
          f"- first natural frequencies (gearbox, servo tray and tray fixed): {', '.join(f'{v:.0f}' for v in freqs)} Hz (target >= 35)",
          f"- worst utilisations: rod/tube {worst['rod']:.2f}, buckling {worst['buckling']:.2f}, glued socket {worst['bond']:.2f}, "
          f"printed sleeve {worst['sleeve']:.2f} (<= 1 with the safety factors in the allowables)",
          f"- rod pairs closer than radii + 2 mm / rods passing other nodes: {len(crossing)}", "",
          "Wing rear knuckle load: the spar's root torque (chordwise offset of the wing's inertial and aerodynamic "
          f"load) is reacted as a couple between the spar socket and the knuckle 144 mm behind it: {KNUCKLE_FORCE['flight']:.0f} N "
          f"in cruise, {KNUCKLE_FORCE['rare']:.0f} N at the climb peak (20 g wing, CoM 55 mm behind the spar, 10400 rad/s^2).", "",
          "| load case | class | max deflection [mm] | rod/tube | buckling | socket bond | sleeve |", "|---|---|---:|---:|---:|---:|---:|"]
    for name, cls, u, util in rows:
        md.append(f"| {name} | {cls} | {u:.2f} | {util['rod']:.2f} | {util['buckling']:.2f} | {util['bond']:.2f} | {util['sleeve']:.2f} |")
    stock = {}
    for v in rod_members:
        stock.setdefault(v["d"], []).append(v["cut_length"])
    md += ["", "## Cut list", "", "| stock | count | cut lengths [mm] |", "|---|---:|---|",
           f"| carbon tube {TUBE[0]:g} x {TUBE[1]:g} mm | 2 | nominal 107.8 mm between seats (verify both ends; 1.0 mm to rocker,  "
           "rear end in the anchor cup) |"]
    for dia in sorted(stock):
        md.append(f"| carbon rod {dia:.1f} mm | {len(stock[dia])} | {', '.join(f'{v:.1f}' for v in sorted(stock[dia]))} |")
    md += ["", "## Log", ""] + [f"    {line}" for line in lines]
    (out_dir / "report.md").write_text("\n".join(md) + "\n")
    plot(out_dir / "kit_views.png", xyz, members, nodes)
    print("\n".join(md[:9]))
    return 0


def plot(path, xyz, members, nodes):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.8))
    colours = {"rod": "#333333", "tube": "#1f5fa8", "web": "#999999", "block": "#c03030"}
    for ax, (i, j, title) in zip(axes, ((0, 2, "side"), (0, 1, "top"), (1, 2, "front"))):
        for v in members:
            a, b = xyz[v["a"]], xyz[v["b"]]
            ax.plot([a[i], b[i]], [a[j], b[j]], color=colours[v["kind"]], lw=max(v["d"], 1.0) * (1.4 if v["kind"] == "tube" else 1.0))
        for k, n in enumerate(nodes):
            colour = {"support": "#1f77b4", "anchor": "#d62728", "tail": "#2ca02c", "collar": "#9467bd",
                      "knuckle": "#e377c2", "cup": "#8c564b"}.get(n["kind"], "#ff7f0e")
            ax.plot(xyz[k, i], xyz[k, j], "o", color=colour, ms=5)
        ax.set_aspect("equal")
        ax.set_title(title)
        ax.grid(alpha=0.3)
        if i == 0:
            ax.invert_xaxis()
    fig.suptitle("bird3 frame, revision 2 (hinge-line frame): blue tubes = longerons on the wing hinge lines, "
                 "black = carbon rods, red = anchor block; pink = wing rear knuckles")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    raise SystemExit(main())
