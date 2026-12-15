#!/usr/bin/env python3
"""Vibration modes of the complete bird3 airframe (beam and mass model), against the working frequency range.

    python tools/airframe_modes.py                 # the design as built -> results/fea/airframe_modes.json,
                                                   #   docs/images/bird3_modes.png, bird3_campbell.png
    python tools/airframe_modes.py --before        # the design before the stiffening of 13 Dec (no struts CF-TE, no
                                                   #   head, rod spine and rod leading edge of the elevons, no fin
                                                   #   keel) -> ..._before.json / .png
    python tools/airframe_modes.py --self-test     # the beam element against textbook frequencies
    python tools/airframe_modes.py --spar 6 4      # a variant: wing spar tube 6 x 4 mm instead of 5 x 3
    python tools/airframe_modes.py --servo-stiffness 1500   # elevon hinge stiffness of servo + linkage [N mm/rad]
    python tools/airframe_modes.py --frame results/generative/frame_kit/rev2b_struts_no_head/frame_kit.json --tag no_head

What is in the model (layout frame of cad/bird3_airframe.FCStd, mm; free-free, i.e. the aircraft in flight):

  frame        every rod, longeron tube, printed web and the anchor block of results/generative/frame_kit/
               frame_kit.json as a beam, the printed connectors as masses on their nodes
  gearbox      ONE rigid body: bulkheads, standoffs, shafts, gears, motor, cranks, pushrods, rockers and spar sockets
               (cad/bird3_mechanism_masses.json), the two yokes, the servo tray with both servos, the tray brackets.
               The crank is locked: the wing roots are clamped to this body (the flapping motion itself is driven,
               not a vibration mode; the drive train's own torsional oscillation is in tools/linkage_loads.py)
  torsion bars titanium, 3 mm, from the rockers to the anchor block, as beams
  tray         1 mm carbon plate as a beam strip on three printed brackets and the two tray-edge feet; the battery is
               a rigid body strapped to it at the two straps; ESC, BEC, flight controller, receiver, clips, wiring
               as masses
  GPS          mass on the hub of the front arch
  tail         hub, axle; the dorsal fin (0.5 mm carbon plate) as a grillage of strips; each elevon as its rod frame
               (spine, leading edge, batten) with the sail as masses, hinged on the axle and held in rotation by
               the stiffness of servo, wire and horn (ASSUMED: 4000 N mm/rad, see --servo-stiffness)
  wings        leading-edge spar (carbon tube, tip tube), root rib rod, diagonal, rear knuckle on the longeron
               (a plain bearing: it carries radial load only), the printed ribs as beams, sail, tapes and patches
               as masses.  The membranes have no stiffness in the model.

Not in the model: the membranes' tension, joint play, the compliance of the bearings and of the gear train, air
(added mass and - large for the wings and the tail - aerodynamic damping).  The result is an estimate of where the
modes are, good to perhaps +-15 %; it is not a substitute for a tap test of the finished airframe.

Excitation (docs/structure_fea.md): the wing beat f = 4 ... 10.5 Hz (cruise 5.5 ... 7.5 Hz) and its harmonics 2 f,
3 f; the intermediate shaft 3.4 f; the motor 20.12 f; the second gear mesh 34 f.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

G_TO_T = 1.0e-6                                  # gram -> tonne (N s^2 / mm)
ROD_DATA = json.loads((ROOT / "tools/rod_properties.json").read_text(encoding="utf-8"))
MATERIAL = {                                     # E, G [MPa], density [t/mm^3]
    "cfrp_rod": (ROD_DATA["E_MPa"], ROD_DATA["G_MPa"], ROD_DATA["density_g_per_mm3"]*1e-6),     # pultruded carbon rod / tube (unidirectional: low shear modulus)
    "cfrp_plate": (55000.0, 4000.0, 1.55e-9),    # woven carbon plate, quasi-isotropic in its plane
    "pa12": (1700.0, 600.0, 1.01e-9),
    "al7075": (71000.0, 26900.0, 2.81e-9),
    "ti6al4v": (114000.0, 43000.0, 4.43e-9),
    "steel": (210000.0, 80000.0, 7.85e-9),
    "rigid": (2.1e6, 8.0e5, 0.0),                # 10 x steel on a 30 mm section, no mass: links of rigid bodies
    "sail": (1500.0, 500.0, 0.0),                # ripstop polyester, in its plane only (bars); mass is on the nodes
    "pa12_massless": (1700.0, 600.0, 0.0),       # printed parts whose mass is put on the nodes from the parts list
    "al7075_massless": (71000.0, 26900.0, 0.0),
}
LAYOUT_OFFSET = np.array([60.0, 0.0, 11.5])     # mechanism frame -> layout frame
HINGE_Y, HINGE_Z, SPAR_X = 22.0, 37.5, 100.0
DIHEDRAL = math.radians(12.1)                    # the spar at crank angle 0 (the pose of the CAD)
FLAP_RANGE, CRUISE_RANGE = (4.0, 10.5), (5.5, 7.5)
ORDERS = {"1 x wing beat": 1.0, "2 x": 2.0, "3 x": 3.0, "intermediate shaft 3.4 x": 3.4, "motor 20.12 x": 20.117,
          "gear mesh 34 x": 34.0}
COMPONENT_MASS_G = {"Battery": 108.0, "ESC": 7.0, "BEC": 1.0, "Receiver": 2.2, "GPS": 7.8, "ServoL": 8.0, "ServoR": 8.0,
                    "KitFlightControllerBoard": 9.0}


def round_section(d, d_in=0.0):
    area = math.pi / 4.0 * (d ** 2 - d_in ** 2)
    inertia = math.pi / 64.0 * (d ** 4 - d_in ** 4)
    return {"A": area, "Iy": inertia, "Iz": inertia, "J": 2.0 * inertia}


def sail_bar(width, thickness=0.06):
    """A strip of the membrane as a bar: it pulls and pushes along its length (the sail is under tension, small
    motions add to or take from it) and has no bending or twisting stiffness to speak of."""
    return {"A": width * thickness, "Iy": 1.0e-7, "Iz": 1.0e-7, "J": 1.0e-7}


def strip_section(width, thickness):
    """Plate strip: local z = the thin direction."""
    return {"A": width * thickness, "Iy": width * thickness ** 3 / 12.0, "Iz": thickness * width ** 3 / 12.0,
            "J": width * thickness ** 3 / 3.0}


class Model:
    def __init__(self):
        self.xyz, self.names, self.group = [], {}, []
        self.beams, self.masses, self.springs = [], [], []

    def node(self, name, xyz, group):
        if name in self.names:
            return self.names[name]
        self.names[name] = len(self.xyz)
        self.xyz.append(np.asarray(xyz, float))
        self.group.append(group)
        return self.names[name]

    def beam(self, a, b, section, material, group, up=(0.0, 0.0, 1.0)):
        a = self.names[a] if isinstance(a, str) else a
        b = self.names[b] if isinstance(b, str) else b
        if a == b or np.linalg.norm(self.xyz[a] - self.xyz[b]) < 1.0e-6:
            raise ValueError(f"beam of zero length between nodes {a} and {b}")
        self.beams.append((a, b, section, material, group, np.asarray(up, float)))

    def rigid(self, a, b, group="rigid link"):
        self.beam(a, b, round_section(30.0), "rigid", group)

    def mass(self, node, grams, inertia_g_mm2=None):
        node = self.names[node] if isinstance(node, str) else node
        self.masses.append((node, grams * G_TO_T, None if inertia_g_mm2 is None else np.asarray(inertia_g_mm2, float) * G_TO_T))

    def spring(self, a, b, stiffness):
        """Six springs along / about the global axes between two nodes at the same place."""
        a = self.names[a] if isinstance(a, str) else a
        b = self.names[b] if isinstance(b, str) else b
        self.springs.append((a, b, np.asarray(stiffness, float)))

    def index(self, node):
        return self.names[node] if isinstance(node, str) else int(node)

    def nearest(self, point, groups=None):
        best, best_distance = None, 1.0e30
        for index, xyz in enumerate(self.xyz):
            if groups is not None and self.group[index] not in groups:
                continue
            distance = float(np.linalg.norm(xyz - np.asarray(point, float)))
            if distance < best_distance:
                best, best_distance = index, distance
        return best

    # ------------------------------------------------------------------ matrices
    @staticmethod
    def element(xa, xb, section, material, up):
        e_mod, g_mod, rho = MATERIAL[material]
        ex = xb - xa
        length = float(np.linalg.norm(ex))
        ex = ex / length
        ez = up - np.dot(up, ex) * ex
        if np.linalg.norm(ez) < 1.0e-6:
            ez = np.array([1.0, 0.0, 0.0]) - ex[0] * ex
        ez = ez / np.linalg.norm(ez)
        ey = np.cross(ez, ex)
        rotation = np.vstack([ex, ey, ez])
        ea, gj = e_mod * section["A"] / length, g_mod * section["J"] / length
        k = np.zeros((12, 12))

        def put(i, j, value):
            k[i, j] += value
            if i != j:
                k[j, i] += value

        put(0, 0, ea); put(6, 6, ea); put(0, 6, -ea)
        put(3, 3, gj); put(9, 9, gj); put(3, 9, -gj)
        for inertia, (v, r, sign) in ((section["Iz"], (1, 5, 1.0)), (section["Iy"], (2, 4, -1.0))):
            c12, c6 = 12.0 * e_mod * inertia / length ** 3, 6.0 * e_mod * inertia / length ** 2
            c4, c2 = 4.0 * e_mod * inertia / length, 2.0 * e_mod * inertia / length
            put(v, v, c12); put(v + 6, v + 6, c12); put(v, v + 6, -c12)
            put(v, r, sign * c6); put(v, r + 6, sign * c6); put(r, v + 6, -sign * c6); put(v + 6, r + 6, -sign * c6)
            put(r, r, c4); put(r + 6, r + 6, c4); put(r, r + 6, c2)
        transform = np.zeros((12, 12))
        for block in range(4):
            transform[3 * block:3 * block + 3, 3 * block:3 * block + 3] = rotation
        return transform.T @ k @ transform, rho * section["A"] * length, length

    def assemble(self):
        count = 6 * len(self.xyz)
        stiffness = np.zeros((count, count))
        mass = np.zeros((count, count))
        for a, b, section, material, group, up in self.beams:
            k, element_mass, length = self.element(self.xyz[a], self.xyz[b], section, material, up)
            dofs = np.r_[6 * a:6 * a + 6, 6 * b:6 * b + 6]
            stiffness[np.ix_(dofs, dofs)] += k
            for node in (a, b):
                for q in range(3):
                    mass[6 * node + q, 6 * node + q] += element_mass / 2.0
                    mass[6 * node + 3 + q, 6 * node + 3 + q] += element_mass * length ** 2 / 24.0
        for node, value, inertia in self.masses:
            for q in range(3):
                mass[6 * node + q, 6 * node + q] += value
            if inertia is not None:
                mass[6 * node + 3:6 * node + 6, 6 * node + 3:6 * node + 6] += inertia
        for a, b, values in self.springs:
            for q, value in enumerate(values):
                if value > 0.0:
                    i, j = 6 * a + q, 6 * b + q
                    stiffness[i, i] += value
                    stiffness[j, j] += value
                    stiffness[i, j] -= value
                    stiffness[j, i] -= value
        floor_t, floor_r = 1.0e-12, 1.0e-9          # keeps the mass matrix positive definite at massless nodes
        for node in range(len(self.xyz)):
            for q in range(3):
                mass[6 * node + q, 6 * node + q] += floor_t
                mass[6 * node + 3 + q, 6 * node + 3 + q] += floor_r
        return stiffness, mass

    def modes(self, count=40, fixed=()):
        stiffness, mass = self.assemble()
        connected = {n for a, b, *_ in self.beams for n in (a, b)} | {n for a, b, _ in self.springs for n in (a, b)}
        keep = np.array([i for i in range(stiffness.shape[0]) if i // 6 not in fixed and i // 6 in connected])
        # Shift and invert about a small negative value: only the lowest modes are wanted, the matrix stays
        # positive definite with the six rigid-body modes of the free aircraft, and the huge eigenvalues of the
        # rigid links and of the nearly massless rotations do not swamp the small ones (a full decomposition did:
        # FAILURES.md 38).
        from scipy.sparse import csc_matrix
        from scipy.sparse.linalg import eigsh
        shift = -(2.0 * math.pi * 0.5) ** 2
        values, vectors = eigsh(csc_matrix(stiffness[np.ix_(keep, keep)]), k=min(count, len(keep) - 2),
                                M=csc_matrix(mass[np.ix_(keep, keep)]), sigma=shift, which="LM")
        order = np.argsort(values)
        values, vectors = values[order], vectors[:, order]
        full = np.zeros((stiffness.shape[0], vectors.shape[1]))
        full[keep] = vectors
        return np.sqrt(np.maximum(values, 0.0)) / (2.0 * math.pi), full, mass

    def total_mass_g(self):
        _, mass = self.assemble()
        return float(sum(mass[6 * n, 6 * n] for n in range(len(self.xyz)))) / G_TO_T


# ---------------------------------------------------------------------------------------------- the airframe
def rigid_body(model, name, group, points_g, attach, inertia_extra=None):
    """A rigid body from point masses [(grams, xyz)]: one node at its centre of mass with the inertia tensor of the
    points (+ inertia_extra, g mm^2), rigid links to the nodes `attach`.  Returns the node name."""
    total = sum(m for m, _ in points_g)
    centre = sum(m * np.asarray(p, float) for m, p in points_g) / total
    inertia = np.zeros((3, 3))
    for m, p in points_g:
        r = np.asarray(p, float) - centre
        inertia += m * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    if inertia_extra is not None:
        inertia += inertia_extra
    model.node(name, centre, group)
    model.mass(name, total, inertia)
    for other in attach:
        model.rigid(name, other, group)
    return name


def polygon_contains(polygon, x, z):
    inside = False
    for (x0, z0), (x1, z1) in zip(polygon, polygon[1:] + polygon[:1]):
        if (z0 > z) != (z1 > z) and x < (x1 - x0) * (z - z0) / (z1 - z0) + x0:
            inside = not inside
    return inside


FRAME = ROOT / "results/generative/frame_kit/frame_kit.json"
FRAME_BEFORE = ROOT / "results/generative/frame_kit/rev2a_without_cf_te/frame_kit.json"
# The tail as built (tools/freecad/build_wings_tail.py ELEVON_SPINE_D / _ID, ELEVON_LE_ROOT; build_frame_kit.py
# FIN_KEEL_D) and as it was before the modal analysis asked for more stiffness
AS_BUILT = {"fin_keel": 2.0, "elevon_tube": (3.0, 2.0), "elevon_spine": (3.0, 2.0), "elevon_le_root": 1.5}
BEFORE = {"fin_keel": 0.0, "elevon_tube": None, "elevon_spine": (2.0, 0.0), "elevon_le_root": 1.5}


def build(spar=(5.0, 3.0), tip=(3.0, 2.0), servo_stiffness=4000.0, report=print, sail=True, fin_keel=AS_BUILT["fin_keel"],
          elevon_te=0.0, elevon_le_root=AS_BUILT["elevon_le_root"], elevon_tube=AS_BUILT["elevon_tube"],
          elevon_spine=AS_BUILT["elevon_spine"], elevon_le_outer=1.5, frame=FRAME):
    """sail: the membranes' in-plane stiffness as bars between the ribs / rods (out of plane they stay free).
    fin_keel: diameter of a carbon rod along the root edge of the fin, from the tail hub aft (0 = none).
    elevon_te: diameter of a trailing-edge rod spine end - batten end - tip that closes the elevon frame (0 = none).
    elevon_le_root: diameter of the leading-edge root rod; elevon_tube: (OD, ID) of a tube used instead for the
    leading-edge root part (its torsion carries the outer frame); elevon_spine: (OD, ID) of the spine;
    elevon_le_outer: diameter of the outer leading-edge rod.
    frame: the frame kit to analyse.  The parts list is the one of the design as built; parts of it that an older
    frame does not have (head, head frame, fin keel) are left out with it."""
    kit = json.loads(Path(frame).read_text())
    parts = json.loads((ROOT / "results/generative/frame_kit/kit_parts.json").read_text())
    mechanism = json.loads((ROOT / "cad/bird3_mechanism_masses.json").read_text())
    components = json.loads((ROOT / "results/generative/frame_kit/components.json").read_text())["components"]
    model = Model()
    used = set()                                    # names of kit_parts rows already in the model

    def row_named(name):
        return next((r for r in parts if r["name"] == name), None)

    def take(name):
        row = row_named(name)
        if row is None:
            return 0.0, None
        used.add(name)
        return row["mass_g"], row["centroid"]

    # ---- frame
    node_names = [n["name"] for n in kit["nodes"]]
    for n in kit["nodes"]:
        model.node(n["name"], n["xyz"], "frame")
    for m in kit["members"]:
        a, b = node_names[m["a"]], node_names[m["b"]]
        # webs (part of a printed connector) and the anchor block: stiffness here, mass from the parts lists
        material = {"cfrp": "cfrp_rod", "pa12": "pa12_massless", "al7075": "al7075_massless"}[m["material"]]
        model.beam(a, b, round_section(m["d"], m["d_in"]), material, "frame")
    for row in parts:
        if row["name"].startswith("KitRod_") or row["name"].startswith("KitLongeron"):
            used.add(row["name"])                   # their mass is the mass of the beams
    used.add("KitFinKeel")                          # a beam with its own mass when the design has it
    yokes = {"RB_T", "CF_T"}
    for row in parts:
        if row["name"].startswith("KitConnector_"):
            node = row["name"][len("KitConnector_"):]
            if node in model.names and node not in yokes:
                model.mass(node, row["mass_g"])
                used.add(row["name"])
            elif node not in yokes:
                used.add(row["name"])               # a connector of a node this frame does not have
    grams, _ = take("KitHead")                      # the TPU head is pushed on the head frame, node HD
    if "HD" in model.names:
        model.mass("HD", grams)

    # ---- gearbox: one rigid body
    gearbox, behind = [], []
    for part in mechanism["parts"]:
        if "TorsionBar" in part["part"]:
            continue                                # beams of their own, below
        position = np.asarray(part["com_mm"]) + LAYOUT_OFFSET
        if position[0] < 30.0:
            behind.append((part["mass_g"], position))   # the bar anchor and its pins: on the frame, not in the gearbox
        else:
            gearbox.append((part["mass_g"], position))
    for name in ("KitConnector_RB_T", "KitConnector_CF_T", "KitServoTray", "KitBracketFrontL", "KitBracketFrontR", "KitBracketMid"):
        grams, centroid = take(name)
        if centroid is not None:
            gearbox.append((grams, centroid))
    for name in ("ServoL", "ServoR"):
        gearbox.append((COMPONENT_MASS_G[name], components[name]["centre"]))
    for row in parts:                               # servo screws, arms, steering connectors: everything at the servo tray
        if row["name"] not in used and (row["name"].startswith(("KitServo", "SteerL_Connector", "SteerR_Connector"))
                                        or ("servo" in row["label"].lower() and row["group"].startswith("Kit"))):
            gearbox.append((row["mass_g"], row["centroid"]))
            used.add(row["name"])
    wing_roots = []
    for side, s in (("L", 1.0), ("R", -1.0)):
        r0 = 25.0
        wing_roots.append(model.node(f"W{side}_S25", (SPAR_X, s * (HINGE_Y + r0 * math.cos(DIHEDRAL)), HINGE_Z + r0 * math.sin(DIHEDRAL)),
                                     f"wing {side}"))
        model.node(f"BAR{side}_front", (SPAR_X, s * HINGE_Y, HINGE_Z), "gearbox")
    for name, xyz in (("BT_MID", (61.8, 0.0, -9.0)), ("BT_FL", (82.0, 15.0, -6.5)), ("BT_FR", (82.0, -15.0, -6.5))):
        model.node(name, xyz, "gearbox")
    attach = ["RB_T", "LR_L", "LR_R", "CF_T", "FY_L", "FY_R", "ST_L", "ST_R", "BT_MID", "BT_FL", "BT_FR", "BARL_front", "BARR_front"]
    rigid_body(model, "GEARBOX", "gearbox", gearbox, attach + [model_name for model_name in ("WL_S25", "WR_S25")])
    for name in ("RB_T", "LR_L", "LR_R", "CF_T", "FY_L", "FY_R", "ST_L", "ST_R"):
        model.group[model.names[name]] = "gearbox"

    # ---- torsion bars: rocker -> anchor block (their own mass as beams)
    for side, s in (("L", 1.0), ("R", -1.0)):
        rear = model.node(f"BAR{side}_rear", (-71.0, s * HINGE_Y, HINGE_Z), "frame")
        middle = model.node(f"BAR{side}_mid", (14.5, s * HINGE_Y, HINGE_Z + 0.01), "torsion bar")
        model.beam(f"BAR{side}_front", middle, round_section(3.0), "ti6al4v", "torsion bar")
        model.beam(middle, rear, round_section(3.0), "ti6al4v", "torsion bar")
        model.rigid(rear, f"AN_{side}", "frame")

    # ---- tray, battery, avionics
    tray_x = [52.0, 63.5, 75.0, 88.0, 97.75, 112.75, 124.5, 143.25, 151.0, 165.0]
    tray_nodes = [model.node(f"TRAY_{x:g}", (x, 0.0, -18.5), "tray") for x in tray_x]
    for a, b in zip(tray_nodes, tray_nodes[1:]):
        model.beam(a, b, strip_section(42.0, 1.0), "cfrp_plate", "tray")
    take("KitTray")
    for name, tray_node, y in (("BF_L", "TRAY_88", 15.0), ("BF_R", "TRAY_88", -15.0)):
        model.node(name, (88.0, y, -18.5), "tray")
        model.rigid(name, tray_node, "tray")
    bracket = strip_section(6.0, 6.0)
    model.beam("TRAY_63.5", "BT_MID", bracket, "pa12_massless", "tray")
    model.beam("BF_L", "BT_FL", bracket, "pa12_massless", "tray")
    model.beam("BF_R", "BT_FR", bracket, "pa12_massless", "tray")
    for side in "LR":
        model.rigid(f"TE_{side}", "TRAY_151", "tray")
        model.group[model.names[f"TE_{side}"]] = "tray"
    battery = [(COMPONENT_MASS_G["Battery"], components["Battery"]["centre"])]
    for name in ("KitPad", "KitStrap1", "KitStrap2"):
        grams, centroid = take(name)
        if centroid is not None:
            battery.append((grams, centroid))
    box = np.array([72.0, 35.0, 24.0])
    box_inertia = COMPONENT_MASS_G["Battery"] / 12.0 * np.diag([box[1] ** 2 + box[2] ** 2, box[0] ** 2 + box[2] ** 2, box[0] ** 2 + box[1] ** 2])
    rigid_body(model, "BATTERY", "battery", battery, ["TRAY_75", "TRAY_124.5"], box_inertia)
    for name in ("ESC", "BEC", "Receiver", "KitFlightControllerBoard"):
        centre = components.get(name, {}).get("centre") or row_named(name)["centroid"]
        anchor = min(tray_nodes, key=lambda index: float(np.linalg.norm(model.xyz[index] - np.asarray(centre, float))))
        node = model.node("C_" + name, centre, "tray")
        model.mass(node, COMPONENT_MASS_G[name])
        model.rigid(node, anchor if name != "KitFlightControllerBoard" else "TRAY_112.75", "tray")
        if name == "KitFlightControllerBoard":
            model.rigid(node, "TRAY_143.25", "tray")
        used.add(name)
    gps_centre = components["GPS"]["centre"]
    model.node("C_GPS", gps_centre, "GPS mast")
    model.mass("C_GPS", COMPONENT_MASS_G["GPS"])
    model.rigid("C_GPS", "HG", "GPS mast")
    for name in ("Battery", "GPS", "ServoL", "ServoR"):
        used.add(name)

    # ---- tail: hub, axle, fin, elevons
    grams, centroid = take("KitConnector_TAIL")
    model.node("AXLE", (-149.7, 0.0, 26.5), "tail hub")
    model.rigid("AXLE", "TAIL", "tail hub")
    model.group[model.names["TAIL"]] = "tail hub"
    for row in parts:
        if row["group"].startswith("Tail axle"):
            model.mass("AXLE", row["mass_g"])
            used.add(row["name"])
    source = (ROOT / "tools/freecad/build_frame_kit.py").read_text(encoding="utf-8")
    outline = eval(re.search(r"FIN_OUTLINE = (\(\(.*?\)\))", source, re.S).group(1))          # noqa: S307 (own source file)
    fin_t = float(re.search(r"FIN_T = ([0-9.]+)", source).group(1))
    polygon = [tuple(p) for p in outline]
    xs = np.arange(-262.0, -133.9, 16.0)
    zs = np.arange(37.0, 102.1, 13.0)
    fin = {}
    for i, x in enumerate(xs):
        for j, z in enumerate(zs):
            if polygon_contains(polygon, x + 1.0e-3, z + 1.0e-3) or polygon_contains(polygon, x + 1.0e-3, z - 1.0e-3):
                fin[(i, j)] = model.node(f"FIN_{i}_{j}", (x, 0.0, z), "fin")
    strips = []
    for (i, j), node in fin.items():
        if (i + 1, j) in fin:
            strips.append((node, fin[(i + 1, j)], strip_section(13.0, fin_t)))
        if (i, j + 1) in fin:
            strips.append((node, fin[(i, j + 1)], strip_section(16.0, fin_t)))
    fin_row = row_named("KitFin")
    grillage_mm3 = sum(section["A"] * np.linalg.norm(model.xyz[a] - model.xyz[b]) for a, b, section in strips)
    e_plate, g_plate, rho_plate = MATERIAL["cfrp_plate"]
    # the strips of a grillage overlap: their density is set so that together they weigh what the plate weighs
    MATERIAL["fin_strip"] = (e_plate, g_plate, (fin_row["mass_g"] * G_TO_T / grillage_mm3) if fin_row else rho_plate / 2.0)
    for a, b, section in strips:
        model.beam(a, b, section, "fin_strip", "fin", up=(0.0, 1.0, 0.0))
    for (i, j), node in fin.items():                # the slot of the hub holds the front 20 mm of the root edge
        if j == 0 and xs[i] >= -153.5:
            model.rigid(node, "TAIL", "tail hub")
    take("KitFin")
    if fin_keel > 0.0:                              # a rod along the root edge, glued into the hub and to the plate
        root_edge = sorted((xs[i], node) for (i, j), node in fin.items() if j == 0)
        chain = [model.names["TAIL"]] + [node for x, node in reversed(root_edge) if x < -153.5]
        for a, b in zip(chain, chain[1:]):
            if a == model.names["TAIL"]:
                model.rigid(a, [node for x, node in root_edge if x >= -153.5][0], "tail hub")
                a = [node for x, node in root_edge if x >= -153.5][0]
            model.beam(a, b, round_section(fin_keel), "cfrp_rod", "fin")

    for side, s in (("L", 1.0), ("R", -1.0)):
        group = f"elevon {side}"
        z = 26.5
        points = {"H": (-149.7, 9.3), "F": (-160.0, 9.3), "A": (-220.0, 9.3), "S1": (-280.0, 9.3), "S2": (-340.0, 9.3),
                  "SE": (-400.0, 9.3), "B": (-223.0, 54.2), "LM": (-288.4, 83.65), "C": (-353.8, 113.1),
                  "BM": (-305.0, 54.2), "BT": (-386.0, 54.2)}
        for key, (x, y) in points.items():
            model.node(f"E{side}_{key}", (x, s * y, z), group)
        model.rigid(f"E{side}_H", f"E{side}_F", group)
        for a, b in (("F", "A"), ("A", "S1"), ("S1", "S2"), ("S2", "SE")):
            model.beam(f"E{side}_{a}", f"E{side}_{b}", round_section(*elevon_spine), "cfrp_rod", group)
        le_root = round_section(*elevon_tube) if elevon_tube else round_section(elevon_le_root)
        model.beam(f"E{side}_A", f"E{side}_B", le_root, "cfrp_rod", group)
        for a, b in (("B", "LM"), ("LM", "C")):
            model.beam(f"E{side}_{a}", f"E{side}_{b}", round_section(elevon_le_outer), "cfrp_rod", group)
        if elevon_te > 0.0:
            for a, b in (("SE", "BT"), ("BT", "C")):
                model.beam(f"E{side}_{a}", f"E{side}_{b}", round_section(elevon_te), "cfrp_rod", group)
        if sail:
            for a, b in (("S1", "B"), ("S1", "BM"), ("S2", "BM"), ("S2", "BT"), ("SE", "BT"), ("BM", "LM"), ("BT", "LM"),
                         ("BT", "C"), ("A", "BM"), ("B", "S1")):
                if not (elevon_te > 0.0 and (a, b) in (("SE", "BT"), ("BT", "C"))) and (a, b) != ("B", "S1"):
                    model.beam(f"E{side}_{a}", f"E{side}_{b}", sail_bar(30.0), "sail", group)
        for a, b in (("B", "BM"), ("BM", "BT")):
            model.beam(f"E{side}_{a}", f"E{side}_{b}", round_section(1.0), "cfrp_rod", group)
        elevon_nodes = [model.names[f"E{side}_{key}"] for key in points if key != "H"]
        for row in parts:
            if row["group"] != f"Elevon {side}":
                continue
            used.add(row["name"])
            if "carbon" in row["material"]:
                continue
            if "membrane" in row["material"]:
                for node in elevon_nodes:
                    model.mass(node, row["mass_g"] / len(elevon_nodes))
            else:
                model.mass(model.nearest(row["centroid"], {group}), row["mass_g"])
        hinge = model.node(f"AXLE_{side}", (-149.7, s * 9.3, z), "tail hub")
        model.rigid(hinge, "AXLE", "tail hub")
        model.spring(hinge, f"E{side}_H", [1.0e5, 1.0e5, 1.0e5, 1.0e7, servo_stiffness, 1.0e7])

    # ---- wings
    cos_d, sin_d = math.cos(DIHEDRAL), math.sin(DIHEDRAL)
    for side, s in (("L", 1.0), ("R", -1.0)):
        group = f"wing {side}"
        normal = np.array([0.0, -s * sin_d, cos_d])                   # normal of the wing plane

        def at(r, x=SPAR_X):
            return (x, s * (HINGE_Y + r * cos_d), HINGE_Z + r * sin_d)

        spar_r = [25.0, 30.5, 82.0, 135.0, 187.0, 240.0, 290.0, 340.0, 375.0, 400.0, 445.0, 497.0, 550.0]
        spar_nodes = [model.node(f"W{side}_S{r:g}", at(r), group) for r in spar_r]
        tube, tip_tube = round_section(*spar), round_section(*tip)
        both = {key: tube[key] + tip_tube[key] for key in tube}
        for (ra, a), (rb, b) in zip(zip(spar_r, spar_nodes), zip(spar_r[1:], spar_nodes[1:])):
            section = tube if rb <= 375.0 else both if rb <= 400.0 else tip_tube
            model.beam(a, b, section, "cfrp_rod", group)
        rod_x = [95.5, 60.0, 20.0, -20.0, -44.0, -67.0]              # root rib rod, 3 mm, at r = 30.5
        rod_nodes = [model.node(f"W{side}_R{x:g}", at(30.5, x), group) for x in rod_x]
        model.rigid(f"W{side}_S30.5", rod_nodes[0], group)             # the root fitting
        for a, b in zip(rod_nodes, rod_nodes[1:]):
            model.beam(a, b, round_section(3.0), "cfrp_rod", group)
        knuckle = model.node(f"W{side}_KA", (-44.0, s * HINGE_Y, HINGE_Z), group)
        model.beam(knuckle, f"W{side}_R-44", strip_section(6.0, 6.0), "pa12_massless", group)
        model.spring(knuckle, f"K_{side}", [0.0, 2.0e4, 2.0e4, 0.0, 0.0, 0.0])    # plain bearing on the longeron
        start, end = np.array(at(30.5, -44.0)), np.array(at(340.0))
        diagonal = [f"W{side}_R-44"]
        for r in (135.0, 240.0):
            t = (r - 30.5) / (340.0 - 30.5)
            diagonal.append(model.node(f"W{side}_D{r:g}", start + t * (end - start), group))
        diagonal.append(f"W{side}_S340")
        for a, b in zip(diagonal, diagonal[1:]):
            model.beam(a, b, round_section(2.0), "cfrp_rod", group)
        ribs = {1: (135.0, -62.8, f"W{side}_D135"), 2: (240.0, -50.7, f"W{side}_D240"), 3: (340.0, -29.9, None), 4: (445.0, 4.7, None)}
        rib_nodes = {}
        for index, (r, x_te, boss) in ribs.items():
            chain = [f"W{side}_S{r:g}"]
            x_boss = model.xyz[model.index(boss)][0] if boss else None
            stations = sorted({round(SPAR_X - (SPAR_X - x_te) * f, 1) for f in (0.33, 0.66, 1.0)} | ({round(x_boss, 1)} if boss else set()),
                              reverse=True)
            for x in stations:
                if boss and abs(x - x_boss) < 0.06:
                    chain.append(boss)
                else:
                    chain.append(model.node(f"W{side}_RIB{index}_{x:g}", at(r, x), group))
            for a, b in zip(chain, chain[1:]):
                xa, xb = model.xyz[model.index(a)][0], model.xyz[model.index(b)][0]
                fraction = (SPAR_X - 0.5 * (xa + xb)) / (SPAR_X - x_te)
                depth = 12.0 - (12.0 - 2.6) * fraction
                section = {"A": 0.5 * depth + 2.4, "Iy": 0.07 * depth ** 3, "Iz": 2.0, "J": 1.0}
                model.beam(a, b, section, "pa12_massless", group, up=normal)
            rib_nodes[index] = [model.index(n) for n in chain]
        if sail:
            chains = [rod_nodes] + [rib_nodes[i] for i in (1, 2, 3, 4)] + [[model.names[f"W{side}_S550"], model.names[f"W{side}_S497"]]]
            for inner, outer in zip(chains, chains[1:]):
                for node in inner:
                    ranked = sorted(outer, key=lambda other: abs(model.xyz[other][0] - model.xyz[node][0]))
                    for other in ranked[:2]:
                        model.beam(node, other, sail_bar(40.0), "sail", group)
        wing_nodes = [i for i, g in enumerate(model.group) if g == group]
        for row in parts:
            if row["group"] != f"Wing {side}":
                continue
            used.add(row["name"])
            name, grams = row["name"], row["mass_g"]
            if "carbon" in row["material"]:
                continue                                              # spar, tip tube, root rib rod, diagonal: beams
            if "membrane" in row["material"]:
                for node in wing_nodes:
                    model.mass(node, grams / len(wing_nodes))
            elif re.search(r"Rib([1-4])$", name):
                nodes = rib_nodes[int(name[-1])]
                for node in nodes:
                    model.mass(node, grams / len(nodes))
            elif name.endswith("Junction"):
                for node in rib_nodes[3]:
                    model.mass(node, grams / len(rib_nodes[3]))
            elif name.endswith("Rib0"):
                for node in rod_nodes:
                    model.mass(node, grams / len(rod_nodes))
            else:
                model.mass(model.nearest(row["centroid"], {group}), grams)

    # ---- everything else of the kit: at the nearest structural node
    structural = {"frame", "gearbox", "tray", "tail hub", "GPS mast"}
    leftover = 0.0
    for grams, position in behind:
        model.mass(model.nearest(position, {"frame"}), grams)
    for row in parts:
        if row["name"] in used or row["mass_g"] <= 0.0:
            continue
        model.mass(model.nearest(row["centroid"], structural), row["mass_g"])
        leftover += row["mass_g"]
    expected = (sum(r["mass_g"] for r in parts) + sum(COMPONENT_MASS_G.values()) + mechanism["total_g"])
    report(f"model: {len(model.xyz)} nodes, {len(model.beams)} beams; mass {model.total_mass_g():.1f} g "
           f"(parts lists: {expected:.1f} g; {leftover:.1f} g lumped at the nearest node)")
    return model


# ---------------------------------------------------------------------------------------------- evaluation
def describe(model, vector, mass):
    energy = {}
    diagonal = np.diag(mass)
    total = float(vector @ (mass @ vector))
    for node, group in enumerate(model.group):
        dofs = slice(6 * node, 6 * node + 6)
        energy[group] = energy.get(group, 0.0) + float(vector[dofs] @ (mass[dofs, dofs] @ vector[dofs])) / total
    ranked = sorted(energy.items(), key=lambda item: -item[1])
    translations = vector.reshape(-1, 6)[:, :3]
    weights = diagonal.reshape(-1, 6)[:, :3]
    direction = (weights * translations ** 2).sum(axis=0)
    axis = "xyz"[int(np.argmax(direction))]
    left = sum(v for g, v in energy.items() if g.endswith(" L"))
    right = sum(v for g, v in energy.items() if g.endswith(" R"))
    text = ", ".join(f"{group} {share * 100:.0f} %" for group, share in ranked[:3] if share > 0.04)
    amplitude = np.linalg.norm(translations, axis=1)
    peak = int(np.argmax(amplitude))
    peak_name = next(name for name, index in model.names.items() if index == peak)
    way = translations[peak] / max(amplitude[peak], 1.0e-30)
    where = f"{peak_name} ({'xyz'[int(np.argmax(np.abs(way)))]})"
    return text, axis, {group: round(share, 3) for group, share in ranked if share > 0.005}, left, right, where


def crossings(frequency):
    rows = []
    for name, order in ORDERS.items():
        beat = frequency / order
        if FLAP_RANGE[0] <= beat <= FLAP_RANGE[1]:
            rows.append({"order": name, "wing_beat_hz": round(beat, 2), "in_cruise_range": CRUISE_RANGE[0] <= beat <= CRUISE_RANGE[1]})
    return rows


def plot_modes(model, frequencies, vectors, indices, path, title, labels=None):
    """Mode shapes: the undeformed model in grey, the deformed one in colour (red wings, blue tail, green body),
    each scaled so that its largest displacement is 70 mm; under the frequency what moves (kinetic energy)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    xyz = np.array(model.xyz)
    columns = 3
    rows = int(math.ceil(len(indices) / columns))
    fig = plt.figure(figsize=(6.4 * columns, 4.5 * rows), dpi=110)
    for plot_index, mode in enumerate(indices):
        ax = fig.add_subplot(rows, columns, plot_index + 1, projection="3d")
        shape = vectors[:, mode].reshape(-1, 6)[:, :3]
        scale = 70.0 / max(np.abs(shape).max(), 1.0e-12)
        moved = xyz + scale * shape
        for a, b, section, material, group, up in model.beams:
            if material in ("rigid", "sail"):
                continue
            ax.plot(*zip(xyz[a], xyz[b]), color="0.78", lw=0.6)
            colour = "#c0392b" if "wing" in group else "#1f77b4" if "elevon" in group or "fin" in group else "#2e7d32"
            ax.plot(*zip(moved[a], moved[b]), color=colour, lw=1.3)
        label = f"\n{labels[plot_index]}" if labels else ""
        ax.set_title(f"mode {plot_index + 1}: {frequencies[mode]:.1f} Hz{label}", fontsize=10, pad=-6)
        ax.set_xlim(xyz[:, 0].min(), xyz[:, 0].max())
        ax.set_ylim(xyz[:, 1].min(), xyz[:, 1].max())
        ax.set_zlim(xyz[:, 2].min() - 60.0, xyz[:, 2].max() + 60.0)
        ax.set_box_aspect((np.ptp(xyz[:, 0]), np.ptp(xyz[:, 1]), np.ptp(xyz[:, 2]) + 120.0), zoom=1.35)
        ax.view_init(elev=24, azim=-58)
        ax.set_axis_off()
    fig.suptitle(title, fontsize=12)
    fig.subplots_adjust(left=0.0, right=1.0, bottom=0.0, top=0.93, wspace=0.0, hspace=0.06)
    fig.savefig(path)
    plt.close(fig)


def plot_campbell(rows, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(10.5, 6.5), dpi=120)
    beat = np.linspace(0.0, 12.0, 50)
    for name, order in ORDERS.items():
        ax.plot(beat, beat * order, lw=1.2, label=name)
    for row in rows:
        colour = "#c0392b" if "wing" in row["what"].split(",")[0] else "#1f77b4" if ("elevon" in row["what"] or "fin" in row["what"]) else "#2e7d32"
        ax.axhline(row["frequency_hz"], color=colour, lw=0.8, alpha=0.8)
    ax.axvspan(*FLAP_RANGE, color="0.9", zorder=0)
    ax.axvspan(*CRUISE_RANGE, color="0.8", zorder=0)
    ax.set_xlim(0.0, 12.0)
    ax.set_ylim(0.0, 260.0)
    ax.set_xlabel("wing-beat frequency [Hz]   (grey: 4 - 10.5 Hz available, dark grey: cruise 5.5 - 7.5 Hz)")
    ax.set_ylabel("frequency [Hz]")
    ax.set_title("bird3: natural frequencies (horizontal; red = wing modes, blue = tail surfaces, green = body)\n"
                 "and excitation orders (sloping)")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def self_test():
    """The beam element against textbook values: cantilever bending, clamped-free torsion with its own inertia."""
    section, material = round_section(5.0, 3.0), "cfrp_rod"
    e_mod, g_mod, rho = MATERIAL[material]
    length, count = 400.0, 40
    model = Model()
    nodes = [model.node(f"n{i}", (0.0, length * i / count, 0.0), "beam") for i in range(count + 1)]
    for a, b in zip(nodes, nodes[1:]):
        model.beam(a, b, section, material, "beam")
    frequencies, _, _ = model.modes(8, fixed={0})
    exact = 3.5160 / (2.0 * math.pi * length ** 2) * math.sqrt(e_mod * section["Iy"] / (rho * section["A"]))
    print(f"cantilever tube 5 x 3 x {length:g} mm: first bending {frequencies[0]:.2f} Hz (two planes: {frequencies[1]:.2f}), "
          f"exact {exact:.2f} Hz, error {100 * (frequencies[0] / exact - 1):+.2f} %")
    exact2 = 22.0345 / (2.0 * math.pi * length ** 2) * math.sqrt(e_mod * section["Iy"] / (rho * section["A"]))
    print(f"   second bending {frequencies[2]:.2f} Hz, exact {exact2:.2f} Hz, error {100 * (frequencies[2] / exact2 - 1):+.2f} %")
    model = Model()
    nodes = [model.node(f"n{i}", (0.0, length * i / 4, 0.0), "shaft") for i in range(5)]
    for a, b in zip(nodes, nodes[1:]):
        model.beam(a, b, section, material, "shaft")
    disc = 2.0e5                                           # g mm^2 at the free end, much more than the shaft's own
    model.mass(nodes[-1], 1.0e-9, np.diag([disc, disc, disc]))
    frequencies, vectors, _ = model.modes(12, fixed={0})
    exact = math.sqrt(g_mod * section["J"] / length / (disc * G_TO_T)) / (2.0 * math.pi)
    torsion = min(frequencies, key=lambda f: abs(f - exact))
    print(f"shaft with a disc: torsion {torsion:.2f} Hz, exact {exact:.2f} Hz, error {100 * (torsion / exact - 1):+.2f} %")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--before", action="store_true",
                        help="the design before the stiffening of 13 Dec: frame without the struts CF-TE and without the "
                             "head, rod spine and rod leading edge of the elevons, no fin keel (tag 'before')")
    parser.add_argument("--frame", type=Path, default=None, help="frame kit to analyse (default: the one as built)")
    parser.add_argument("--spar", nargs=2, type=float, default=(5.0, 3.0), metavar=("OD", "ID"))
    parser.add_argument("--tip", nargs=2, type=float, default=(3.0, 2.0), metavar=("OD", "ID"))
    parser.add_argument("--servo-stiffness", type=float, default=4000.0)
    parser.add_argument("--no-sail", action="store_true", help="leave out the in-plane stiffness of the membranes")
    parser.add_argument("--fin-keel", type=float, default=None, metavar="D", help="fin keel rod diameter, 0 = none")
    parser.add_argument("--elevon-te", type=float, default=0.0, metavar="D")
    parser.add_argument("--elevon-le-root", type=float, default=None, metavar="D", help="rod instead of the tube")
    parser.add_argument("--elevon-tube", nargs=2, type=float, default=None, metavar=("OD", "ID"))
    parser.add_argument("--elevon-spine", nargs=2, type=float, default=None, metavar=("OD", "ID"))
    parser.add_argument("--tag", default="")
    parser.add_argument("--modes", type=int, default=110)
    parser.add_argument("--show", type=int, default=30)
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    design = dict(BEFORE if args.before else AS_BUILT)
    if args.fin_keel is not None:
        design["fin_keel"] = args.fin_keel
    if args.elevon_spine is not None:
        design["elevon_spine"] = tuple(args.elevon_spine)
    if args.elevon_tube is not None:
        design["elevon_tube"] = tuple(args.elevon_tube)
    if args.elevon_le_root is not None:
        design["elevon_le_root"], design["elevon_tube"] = args.elevon_le_root, None
    frame = args.frame if args.frame is not None else (FRAME_BEFORE if args.before else FRAME)
    frame = frame if frame.is_absolute() else ROOT / frame
    tag = args.tag or ("before" if args.before else "")
    model = build(tuple(args.spar), tuple(args.tip), args.servo_stiffness, sail=not args.no_sail, elevon_te=args.elevon_te,
                  frame=frame, **design)
    frequencies, vectors, mass = model.modes(args.modes + 6)
    rigid = int(np.sum(frequencies < 0.5))
    print(f"rigid-body modes: {rigid} (largest {frequencies[rigid - 1]:.3f} Hz)")
    rows = []
    for mode in range(rigid, len(frequencies)):
        what, axis, energy, left, right, where = describe(model, vectors[:, mode], mass)
        rows.append({"mode": mode - rigid + 1, "frequency_hz": round(float(frequencies[mode]), 2), "what": what, "main_axis": axis,
                     "largest_motion_at": where, "kinetic_energy": energy, "crossings": crossings(float(frequencies[mode]))})
    print(f"{'mode':>4s} {'Hz':>8s}  {'what moves (share of the kinetic energy)':46s} {'largest motion at':18s} crossings inside 4 - 10.5 Hz (wing beat)")
    for row in rows[:args.show]:
        cross = "; ".join(f"{c['order']} at {c['wing_beat_hz']} Hz{' (cruise)' if c['in_cruise_range'] else ''}" for c in row["crossings"])
        print(f"{row['mode']:4d} {row['frequency_hz']:8.2f}  {row['what'][:46]:46s} {row['largest_motion_at'][:18]:18s} {cross}")
    body = [row for row in rows if sum(v for g, v in row["kinetic_energy"].items()
                                       if not g.startswith(("wing", "elevon", "fin"))) > 0.5]
    print("first modes of the body (frame, gearbox, tray, battery, GPS, tail hub hold more than half of the energy):")
    for row in body[:8]:
        print(f"   {row['frequency_hz']:8.2f} Hz  {row['what']}")
    in_range = [row for row in rows if FLAP_RANGE[0] <= row["frequency_hz"] <= FLAP_RANGE[1]]
    print(f"modes inside the wing-beat range {FLAP_RANGE[0]:g} - {FLAP_RANGE[1]:g} Hz: "
          + ("none" if not in_range else "; ".join(f"{row['frequency_hz']} Hz ({row['what']})" for row in in_range)))
    suffix = ("_" + tag) if tag else ""
    target = ROOT / "results/fea"
    target.mkdir(parents=True, exist_ok=True)
    (target / f"airframe_modes{suffix}.json").write_text(json.dumps({
        "_doc": "Natural frequencies of the complete bird3 airframe, free-free, crank locked (tools/airframe_modes.py).",
        "frame": frame.relative_to(ROOT).as_posix() if frame.is_relative_to(ROOT) else str(frame),
        "design": {key: (list(value) if isinstance(value, tuple) else value) for key, value in design.items()},
        "spar_tube": list(args.spar), "tip_tube": list(args.tip), "servo_stiffness_N_mm_per_rad": args.servo_stiffness,
        "mass_g": round(model.total_mass_g(), 1), "wing_beat_range_hz": FLAP_RANGE, "cruise_range_hz": CRUISE_RANGE,
        "orders": ORDERS, "modes_inside_the_wing_beat_range": [row["frequency_hz"] for row in in_range],
        "first_body_modes_hz": [row["frequency_hz"] for row in body[:6]], "modes": rows}, indent=1))
    images = ROOT / "docs/images"
    images.mkdir(parents=True, exist_ok=True)
    state = "before the stiffening of 13 Dec" if args.before else "as built"
    plot_modes(model, frequencies, vectors, list(range(rigid, rigid + 12)), images / f"bird3_modes{suffix}.png",
               f"bird3 {state}: the first twelve elastic modes (free-free, crank locked; wing beat 4 - 10.5 Hz)",
               labels=[row["what"][:52] for row in rows[:12]])
    plot_campbell([row for row in rows if row["frequency_hz"] < 260.0], images / f"bird3_campbell{suffix}.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
