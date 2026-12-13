#!/usr/bin/env python3
"""Loads on every printed connector of the bird3 frame kit, for the finite-element tests of the connectors.

The rigid-jointed frame model of tools/hinge_frame.py is solved for each of its load cases; for every member end
the force and the moment that the member puts ON the connector are written in the layout frame, reduced to the
node point of the connector (where the axes of its sockets meet).  The finite-element test of a connector
(tools/freecad/connector_fea.py) applies them to the bore of the socket through a rigid body whose reference
point is that node point.

    python tools/connector_loads.py     # -> results/fea/connector_loads.json

Per connector: the sockets (member, diameter, direction), and per load case and socket F [N], M [N mm] and the
nominal stress in the printed sleeve from the beam formula (bending + axial over the ring section, as in the
sizing).  The "governing" entry is the case and socket with the highest ratio of that nominal stress to the
allowable of the case class (flight: fatigue; rare; abnormal).

The two longeron tubes end in printed cups: in the rear yoke (nodes LR_L / LR_R, part RB_T) and in the anchor
connectors (nodes LE_L / LE_R, parts AN_L / AN_R).  Their end loads are written as sockets of kind "tube" with the
position of the seat along the tube ("seat": start and depth from the node point); the collars S1 / S2 have no such
entry - the tube runs through them, and what its two halves put on a collar balances the rods of that collar.

Handling: the load cases of the frame put nothing on the cage round the gearbox (its nodes carry no mass and its ends
are bolted down), but a hand does.  A force of HANDLING_N on one connector, along one axis, is solved for every free
connector and axis; the sub-cases that are the worst one for some connector are written as load cases of class "rare"
("handling 10 N at CF_L -z").
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.sparse.linalg import spsolve

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import frame_kit as fk  # noqa: E402
import hinge_frame as hf  # noqa: E402
import wireframe_frame as wf  # noqa: E402


# Tube seats of the printed cups (tools/freecad/build_frame_kit.py: TUBE_FRONT_X 39.3, seat 12 mm deep in the rear
# yoke - YOKE_CUP_END_X 27.3; TUBE_REAR_X -68.5, cup front end x -63 on the anchor connector; CUP_R 4.6): start and
# depth of the seat along the tube, measured from the node point of the cup.
CUP_OUTER = 9.2
HANDLING_N = 10.0            # a finger on one connector [N]
TUBE_SEATS = {"yoke_rear_cup": (hf.X_YOKE_CUP - 39.3, 12.0), "anchor_cup": (-68.5 - hf.X_CUP, 5.5)}


def end_forces(xyz, pairs, A, I, e, case):
    """Per member: forces and moments ON its two nodes, global axes: arrays (members, 2, 3) for F and M."""
    k_local, T, _ = hf.element_matrices(xyz, pairs, A, I, e)
    K = wf.assemble(xyz, pairs, k_local, T)
    used = np.zeros(len(xyz), bool)
    used[pairs.ravel()] = True
    fixed = hf.fixed_dofs(case)
    free = np.array([r for r in range(6 * len(xyz)) if r not in fixed and used[r // 6]])
    load = np.zeros(6 * len(xyz))
    for q in range(3):
        load[q::6] = case["f"][:, q]
    u = np.zeros(6 * len(xyz))
    u[free] = spsolve(K[free][:, free].tocsc(), load[free])
    dofs = wf.element_dofs(pairs)
    u_local = np.einsum("mij,mj->mi", T, u[dofs])
    end = np.einsum("mij,mj->mi", k_local, u_local)          # what the nodes do to the member, local axes
    R = T[:, 0:3, 0:3]                                       # rows: local axes in global coordinates
    force = np.zeros((len(pairs), 2, 3))
    moment = np.zeros((len(pairs), 2, 3))
    for side in range(2):
        force[:, side] = -np.einsum("mji,mj->mi", R, end[:, 6 * side:6 * side + 3])
        moment[:, side] = -np.einsum("mji,mj->mi", R, end[:, 6 * side + 3:6 * side + 6])
    return force, moment


def sleeve_stress(d, force, moment, direction, outer=None, wall=None):
    """Nominal stress of the printed sleeve round a rod of diameter d [MPa]: bending + axial over the ring.
    `outer`: outer diameter of the ring when it is not a rod sleeve (the cup of a longeron tube); `wall`: wall of
    the sleeve where the connector does not have the usual one (the head frame)."""
    inner = d + 2.0 * fk.GLUE_GAP if outer is None else d
    outer = d + 2.0 * fk.GLUE_GAP + 2.0 * (fk.SLEEVE_WALL if wall is None else wall) if outer is None else outer
    section = math.pi * (outer ** 4 - inner ** 4) / (32.0 * outer)
    area = math.pi / 4.0 * (outer ** 2 - inner ** 2)
    axial = abs(float(np.dot(force, direction)))
    bending = float(np.linalg.norm(moment - np.dot(moment, direction) * direction))
    return bending / section + axial / area


def record(out, nodes, members, xyz, names, case_name, case_class, force, moment):
    """Add the member end loads of one solved load case to the table of the connectors."""
    for m, member in enumerate(members):
        if member["kind"] not in ("rod", "tube"):
            continue
        for side, here in enumerate((member["a"], member["b"])):
            other = member["b"] if side == 0 else member["a"]
            mount = nodes[here]["mount"].get("type", "")
            tube = member["kind"] == "tube"
            if tube and mount not in TUBE_SEATS:
                continue                      # collar or wing knuckle: the tube runs through
            direction = xyz[other] - xyz[here]
            direction /= np.linalg.norm(direction)
            nominal = sleeve_stress(member["d"], force[m, side], moment[m, side], direction, CUP_OUTER if tube else None,
                                    nodes[here]["mount"].get("sleeve_wall"))
            entry = out.setdefault(names[here], {"xyz": [float(v) for v in xyz[here]], "kind": nodes[here]["kind"],
                                                 "mount": mount, "sockets": {}, "cases": {}})
            entry["sockets"][names[other]] = {"d": member["d"], "direction": [round(float(v), 5) for v in direction]}
            if tube:
                start, depth = TUBE_SEATS[mount]
                entry["sockets"][names[other]].update(kind="tube", seat=[round(start, 3), depth])
            entry["cases"].setdefault(case_name, {"class": case_class, "sockets": {}})["sockets"][names[other]] = {
                "F": [round(float(v), 4) for v in force[m, side]],
                "M": [round(float(v), 3) for v in moment[m, side]],
                "sleeve_nominal_MPa": round(nominal, 3),
                "ratio": round(nominal / fk.SLEEVE[case_class], 4)}


def handling_cases(nodes, members, xyz, pairs, A, I, e, cases, names):
    """The handling sub-cases (HANDLING_N on one free connector along one axis) that are the worst one for some
    connector: [(case name, forces, moments)]."""
    used = {m[key] for m in members for key in ("a", "b")}
    solved = {}
    worst = {}                                   # connector -> (ratio, sub-case)
    for k, node in enumerate(nodes):
        if node["kind"] == "support" or k not in used:
            continue
        for axis, label in enumerate("xyz"):
            for sign in (1.0, -1.0):
                load = np.zeros((len(nodes), 3))
                load[k, axis] = sign * HANDLING_N
                name = f"handling {HANDLING_N:g} N at {names[k]} {'+' if sign > 0 else '-'}{label}"
                force, moment = end_forces(xyz, pairs, A, I, e, {"supports": cases[0]["supports"], "f": load})
                solved[name] = (force, moment)
                trial = {}
                record(trial, nodes, members, xyz, names, name, "rare", force, moment)
                for connector, entry in trial.items():
                    ratio = max(data["ratio"] for data in entry["cases"][name]["sockets"].values())
                    if ratio > worst.get(connector, (0.0, ""))[0]:
                        worst[connector] = (ratio, name)
    keep = sorted({name for _, name in worst.values()})
    return [(name,) + solved[name] for name in keep]


def connector_table(keep_stiffness=True):
    """Loads of every connector: {name: {xyz, kind, mount, sockets, cases, governing}}.  keep_stiffness=False: the
    frame as the pruning left it before its stiffness rule (without the tray-edge struts CF-TE), for comparison."""
    saved = hf.PRUNE_STEP_F1, hf.PRUNE_SOFTEN
    if not keep_stiffness:
        hf.PRUNE_STEP_F1, hf.PRUNE_SOFTEN = 0.0, math.inf
    try:
        nodes, members, xyz, pairs, cases, _ = hf.design(report=lambda *args: None)
    finally:
        hf.PRUNE_STEP_F1, hf.PRUNE_SOFTEN = saved
    d, d_in, A, I, W, e, rho = hf.sections(members)
    names = [v["name"] for v in nodes]
    out = {}
    for case in cases:
        if case.get("poke"):
            continue
        force, moment = end_forces(xyz, pairs, A, I, e, case)
        record(out, nodes, members, xyz, names, case["name"], case["class"], force, moment)
    for name, force, moment in handling_cases(nodes, members, xyz, pairs, A, I, e, cases, names):
        record(out, nodes, members, xyz, names, name, "rare", force, moment)
    for name, entry in out.items():
        best = max(((data["ratio"], case, socket) for case, block in entry["cases"].items()
                    for socket, data in block["sockets"].items()), default=(0.0, "", ""))
        entry["governing"] = {"case": best[1], "socket": best[2], "ratio": best[0],
                              "class": entry["cases"][best[1]]["class"] if best[1] else ""}
        flight = max(((data["ratio"], case, socket) for case, block in entry["cases"].items()
                      for socket, data in block["sockets"].items() if not case.startswith("handling")),
                     default=(0.0, "", ""))
        entry["governing_without_handling"] = {"case": flight[1], "socket": flight[2], "ratio": flight[0],
                                               "class": entry["cases"][flight[1]]["class"] if flight[1] else ""}
    return out


def main() -> int:
    if "--without-struts" in sys.argv:           # comparison only, nothing is written
        before, after = connector_table(keep_stiffness=False), connector_table()
        print(f"worst nominal sleeve stress / allowable under {HANDLING_N:g} N handling, without -> with the struts CF-TE")
        for name in sorted(after):
            def handling(table):
                entry = table.get(name)
                return max((data["ratio"] for case, block in (entry or {"cases": {}})["cases"].items()
                            if case.startswith("handling") for data in block["sockets"].values()), default=0.0)
            print(f"  {name:8s} {handling(before):6.3f} -> {handling(after):6.3f}")
        return 0
    out = connector_table()
    target = ROOT / "results/fea"
    target.mkdir(parents=True, exist_ok=True)
    document = {"_doc": "Loads on the printed connectors of the bird3 frame kit (tools/connector_loads.py): per load "
                        "case and socket the force [N] and moment [N mm] that the rod puts on the connector, layout "
                        "axes, reduced to the node point.  Allowables of the printed sleeve [MPa]: "
                        f"{fk.SLEEVE}.",
                "allowable_MPa": fk.SLEEVE, "connectors": out}
    (target / "connector_loads.json").write_text(json.dumps(document, indent=1))
    print(f"{'connector':8s} {'governing case':52s} {'socket':8s} {'class':9s} nominal/allowable")
    for name, entry in sorted(out.items(), key=lambda item: -item[1]["governing"]["ratio"]):
        g = entry["governing"]
        print(f"{name:8s} {g['case'][:52]:52s} {g['socket']:8s} {g['class']:9s} {g['ratio']:.3f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
