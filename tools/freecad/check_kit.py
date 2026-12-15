# FreeCAD macro: assembly checks and manufacturing exports of the bird3 frame kit (cad/bird3_airframe.FCStd)
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/check_kit.py").read())
#     report = check_assembly(App.getDocument("bird3_airframe"))     # interference + "nothing floats"
#     export_kit(App.getDocument("bird3_airframe"))                   # masses, STL, STEP, DXF, clearance meshes
#
# check_assembly: every pair of solids (kit parts, wings and tail, components, mechanism links) is intersected;
# overlaps above 0.1 mm^3 are listed, except the intended thread engagements (screws in tapped holes, standoffs
# and self-tapping pilots) and the pairs passed in ignore_pairs (e.g. a membrane glued around its frame rods).
# Then a contact graph (distance < 0.05 mm) is searched from the mechanism (its own assembly is checked in
# cad/bird3_flapping_mechanism.FCStd: links held by their bearings): every part must be reachable, i.e. held by
# something that is held by the mechanism.
import itertools
import json
import os

import FreeCAD as App

ROOT = "D:/vector/ornithopter-v4/ornithopter-v3"
EXPECTED = ("self-tapping", "into standoff", "tapped M2", "thread")
NO_MASS = ("part of the servo", "PCB", "part of the wing", "bought part")     # counted with the bought component
DENSITY = {"PA12": 1.01e-3, "pultruded carbon rod": 1.55e-3, "CFRP plate 1.0 mm": 1.55e-3, "CFRP rod": 1.55e-3,
           "CFRP plate 0.5 mm": 1.55e-3,
           "EVA foam": 0.05e-3, "velcro": 0.5e-3, "stainless A2": 7.9e-3, "steel": 7.9e-3, "nylon": 1.15e-3,
           "silicone": 1.1e-3, "PTFE": 2.2e-3, "ripstop nylon": 0.4e-3, "aluminium": 2.7e-3,
           "pultruded carbon tube": 1.55e-3, "brass": 8.5e-3,
           "ripstop membrane 50 g/m2 (0.1 mm model)": 0.5e-3, "polymer bearing": 1.46e-3,
           "adhesive ripstop tape 65 g/m2 (0.08 mm model)": 0.8125e-3, "Dacron 170 g/m2 (0.2 mm model)": 0.85e-3,
           "TPU 95A": 1.21e-3, "double-sided foam tape": 0.2e-3}
MOVING_GROUPS = {"WT_WingL": "wing_L", "WT_WingR": "wing_R", "WT_ElevonL": "elevon_L", "WT_ElevonR": "elevon_R"}
# The membranes lie on top of their rods and are cut out at the fittings (tools/freecad/build_wings_tail.py): no
# overlap of a membrane with anything is part of the design any more.
WINGS_TAIL_IGNORE = ()


def _layout_shape(obj, parent):
    shape = obj.Shape.copy()
    if obj.TypeId == "App::Link":
        shape.Placement = parent.Placement.multiply(shape.Placement)
    return shape


BOUGHT = ("Battery", "ESC", "BEC", "Receiver", "GPS", "ServoL", "ServoR")


def bought_parts(doc):
    """The bought components that exist in the document (the BEC only since the wiring revision)."""
    return [name for name in BOUGHT if doc.getObject(name) is not None]


def assembly_items(doc, groups=("FrameKit", "WingsAndTail", "Wiring")):
    parent = doc.getObject("MechanismA3")
    items = []
    for root_name in groups:
        root = doc.getObject(root_name)
        if root is None:
            continue
        stack = list(root.Group)
        while stack:
            obj = stack.pop()
            if obj.TypeId == "App::DocumentObjectGroup":
                stack += list(obj.Group)
            elif hasattr(obj, "Shape") and not obj.Shape.isNull() and obj.Shape.Solids:
                items.append((obj.Label, "kit", _layout_shape(obj, parent), obj))
    for name in bought_parts(doc):
        items.append((name, "component", doc.getObject(name).Shape.copy(), doc.getObject(name)))
    for obj in parent.Group:
        if obj.TypeId == "App::Link":
            items.append((obj.Name, "mechanism", _layout_shape(obj, parent), obj))
    return items


def moving_group(obj):
    """'wing_L', 'wing_R', 'elevon_L', 'elevon_R' for parts that move with a wing or an elevon, else ''."""
    for parent in obj.InList:
        if parent.Name in MOVING_GROUPS:
            return MOVING_GROUPS[parent.Name]
    return ""


def _bb_gap(a, b):
    gx = max(a.XMin - b.XMax, b.XMin - a.XMax, 0.0)
    gy = max(a.YMin - b.YMax, b.YMin - a.YMax, 0.0)
    gz = max(a.ZMin - b.ZMax, b.ZMin - a.ZMax, 0.0)
    return (gx * gx + gy * gy + gz * gz) ** 0.5


def centroid(shape):
    """Volume centroid; compounds (results of booleans) have no CenterOfMass of their own."""
    solids = shape.Solids
    volume = sum(s.Volume for s in solids)
    c = App.Vector(0, 0, 0)
    for s in solids:
        c += s.CenterOfMass * (s.Volume / volume)
    return c


def check_assembly(doc, ignore_pairs=()):
    items = assembly_items(doc)
    overlaps, intended = [], 0
    for (la, ka, sa, _), (lb, kb, sb, _) in itertools.combinations(items, 2):
        if ka == "mechanism" and kb == "mechanism":
            continue
        if not sa.BoundBox.intersect(sb.BoundBox):
            continue
        volume = sa.common(sb).Volume
        if volume > 0.1:
            if any(e in la or e in lb for e in EXPECTED) or any((p in la and q in lb) or (p in lb and q in la) for p, q in ignore_pairs):
                intended += 1
            else:
                overlaps.append((la[:50], lb[:40], round(volume, 2)))
    edges = {i: set() for i in range(len(items))}
    for (i, (la, ka, sa, _)), (j, (lb, kb, sb, _)) in itertools.combinations(enumerate(items), 2):
        if (ka == "mechanism" and kb == "mechanism") or _bb_gap(sa.BoundBox, sb.BoundBox) > 0.1:
            continue
        if sa.distToShape(sb)[0] < 0.05:
            edges[i].add(j)
            edges[j].add(i)
    ground = {i for i, it in enumerate(items) if it[1] == "mechanism"}
    reached, frontier = set(ground), list(ground)
    while frontier:
        i = frontier.pop()
        for j in edges[i] - reached:
            reached.add(j)
            frontier.append(j)
    floating = [items[i][0] for i in range(len(items)) if i not in reached and items[i][1] != "mechanism"]
    return {"parts": sum(1 for it in items if it[1] != "mechanism"), "unexpected_overlaps": overlaps,
            "intended_thread_engagements": intended, "floating": floating}


def wiring_clashes(doc, least=0.02, near=1.0, names=None):
    """Every part of the group "Wiring" against every other solid (kit, wings and tail, components, mechanism)
    and against the other parts of the harness: [(wire, other, overlap mm3)] and, for the static parts that come
    within `near` mm without touching, [(wire, other, gap mm)].  Wires that end on a pad or in a cup touch it:
    contact is no clash.
    names: test these parts of the harness only (object names).  The whole harness takes more than a minute
    (distances to the gears): in the GUI it is tested in pieces of a few parts each (FAILURES.md 1, 55)."""
    wiring = [it for it in assembly_items(doc, groups=("Wiring",)) if it[1] == "kit"]
    others = assembly_items(doc, groups=("FrameKit", "WingsAndTail"))
    clashes, close = [], []
    for index, (label, _, shape, obj) in enumerate(wiring):
        if names is not None and obj.Name not in names:
            continue
        box = shape.BoundBox
        if names is None:
            rest = wiring[index + 1:]                      # every pair of two wires once
        else:                                              # a chosen wire: also against the wires before it
            rest = [item for k, item in enumerate(wiring) if k != index and (k > index or item[3].Name not in names)]
        for other_label, _, other_shape, other in others + rest:
            if _bb_gap(box, other_shape.BoundBox) > near:
                continue
            try:
                volume = shape.common(other_shape).Volume
            except Exception:
                volume = -1.0
            if volume > least or volume < 0:
                clashes.append((obj.Name, other.Name, round(volume, 3)))
            elif volume <= 1.0e-6:
                gap = shape.distToShape(other_shape)[0]
                if 1.0e-3 < gap < near:
                    close.append((obj.Name, other.Name, round(gap, 2)))
    return clashes, close


def component_clashes(doc, least=0.02, near=0.5, extra=("KitFlightControllerBoard", "KitBecTape")):
    """Every bought part (battery, ESC, BEC, receiver, GPS, servos), the flight controller and the tape of the BEC
    against every other solid of the assembly: [(part, other, overlap mm3)] and, for what comes within `near` mm
    without touching, [(part, other, gap mm)].  A part in its seat touches it (overlap 0): that is no clash.
    Takes seconds: run it with wiring_clashes after EVERY rebuild of the kit or of the wiring (FAILURES.md 56 - the
    BEC stood in the foot of a tray bracket and only the complete check_assembly would have seen it)."""
    items = assembly_items(doc)
    chosen = [item for item in items if item[1] == "component" or item[3].Name in extra]
    chosen_names = [item[3].Name for item in chosen]
    clashes, close = [], []
    for label, _, shape, obj in chosen:
        box = shape.BoundBox
        for other_label, _, other_shape, other in items:
            if other.Name == obj.Name or _bb_gap(box, other_shape.BoundBox) > near:
                continue
            if other.Name in chosen_names and chosen_names.index(other.Name) < chosen_names.index(obj.Name):
                continue                                   # two chosen parts: the pair once
            try:
                volume = shape.common(other_shape).Volume
            except Exception:
                volume = -1.0
            if volume > least or volume < 0:
                clashes.append((obj.Name, other.Name, round(volume, 3)))
            elif volume <= 1.0e-6:
                gap = shape.distToShape(other_shape)[0]
                if 1.0e-3 < gap < near:
                    close.append((obj.Name, other.Name, round(gap, 2)))
    return clashes, close


EXPORT_STAGES = ("meshes", "step", "cnc", "components")


def export_kit(doc, clearance=True, stages=EXPORT_STAGES, budget=None, resume=False, only=None):
    """Masses (kit_parts.json), print files (STL of every PA12 part), clearance meshes, STEP of the kit, CNC files
    of the tray and the fin, and the bought parts as placed (components.json).
    stages: what to write besides kit_parts.json, which is always written.  All of it takes two minutes: in the
    GUI call it once per stage, and the stage "meshes" (90 s) in slices - budget = seconds per call, repeated
    with resume=True until "meshes_done" is true (FAILURES.md 1, 55).
    only: object names - the stage "meshes" writes the files of these parts again and leaves all others as they are
    (after a small change: one cable rerouted, one part reshaped)."""
    import time
    import Import
    import Mesh
    import importDXF
    import numpy as np
    started = time.time()
    items = [it for it in assembly_items(doc) if it[1] == "kit"]
    print_dir = ROOT + "/cad/print/kit"
    os.makedirs(print_dir, exist_ok=True)
    clear_dir = ROOT + "/build/clearance"
    state_path = clear_dir + "/export_meshes_state.json"
    meshed = 0
    if "meshes" in stages and only is None:
        if resume:
            meshed = json.load(open(state_path))["next"]
        else:
            for old in os.listdir(print_dir):
                os.remove(os.path.join(print_dir, old))
            if clearance:
                for old in os.listdir(clear_dir):
                    if old.startswith("kit_") and old.endswith(".npz"):
                        os.remove(os.path.join(clear_dir, old))
    rows, objects = [], []
    for index, (label, _, shape, obj) in enumerate(items):
        material = getattr(obj, "Material", "")
        if hasattr(obj, "Mass_g"):                   # wires, connectors, ties: mass from length and catalogue values
            mass = float(obj.Mass_g)
        else:
            mass = 0.0 if material in NO_MASS else shape.Volume * DENSITY.get(material, 1.0e-3)
        group = obj.InList[0].Label if obj.InList else ""
        moving = moving_group(obj)
        rows.append({"group": group, "name": obj.Name, "label": label, "material": material,
                     "process": getattr(obj, "Process", ""), "stock": getattr(obj, "Supplier_or_stock", ""),
                     "notes": getattr(obj, "Notes", ""), "volume_mm3": round(shape.Volume, 1), "mass_g": round(mass, 3),
                     "centroid": [round(v, 2) for v in centroid(shape)], "moving": moving})
        objects.append(obj)
        if "meshes" not in stages:
            continue
        if only is not None:
            if obj.Name not in only:
                continue
        elif index != meshed or (budget is not None and time.time() - started > budget):
            continue
        safe = "".join(ch if ch.isalnum() else "_" for ch in label).strip("_")
        if material == "PA12":
            # print file: 0.02 mm, unless the trial at 0.1 mm says that makes one long native call (FAILURES_cad 1)
            print_points, print_facets, _ = _mate_mesh(shape, 0.02, most=250000, long_parts=0.02)
            Mesh.Mesh((print_points, print_facets)).write(f"{print_dir}/{safe}.stl")
        if clearance and group != "" and not moving:
            points, facets, _ = _mate_mesh(shape, 0.05, most=150000)
            np.savez_compressed(f"{clear_dir}/kit_{safe[:60]}_{obj.Name}.npz",
                                points=np.array([[p.x, p.y, p.z] for p in points], np.float32), facets=np.array(facets, np.int32))
        meshed = index + 1
    if "meshes" in stages and only is None:
        with open(state_path, "w") as handle:
            json.dump({"next": meshed, "parts": len(items)}, handle)
    with open(ROOT + "/results/generative/frame_kit/kit_parts.json", "w") as handle:
        json.dump(rows, handle, indent=1)
    if "step" in stages:
        Import.export(objects, ROOT + "/cad/bird3_frame_kit.step")
    if "cnc" in stages:
        tray = doc.getObject("KitTray")
        os.makedirs(ROOT + "/cad/cnc", exist_ok=True)
        Import.export([tray], ROOT + "/cad/cnc/bird3_kit_tray_cfrp_1.0mm.step")
        top_face = max(tray.Shape.Faces, key=lambda f: f.Area if abs(f.normalAt(0, 0).z) > 0.99 else 0.0)
        outline = doc.addObject("Part::Feature", "TmpTrayOutline")
        outline.Shape = top_face
        importDXF.export([outline], ROOT + "/cad/cnc/bird3_kit_tray_cfrp_1.0mm.dxf")
        doc.removeObject("TmpTrayOutline")
        fin = doc.getObject("KitFin")
        if fin is not None:                          # dorsal fin plate: side face as the CNC outline
            Import.export([fin], ROOT + "/cad/cnc/bird3_kit_fin_cfrp_0.5mm.step")
            side = max(fin.Shape.Faces, key=lambda f: f.Area if abs(f.normalAt(0, 0).y) > 0.99 else 0.0)
            outline = doc.addObject("Part::Feature", "TmpFinOutline")
            outline.Shape = side
            importDXF.export([outline], ROOT + "/cad/cnc/bird3_kit_fin_cfrp_0.5mm.dxf")
            doc.removeObject("TmpFinOutline")
    if "components" in stages:
        components = {}
        for name in bought_parts(doc):
            shape = doc.getObject(name).Shape
            points, facets = shape.copy().tessellate(0.05)
            np.savez_compressed(f"{clear_dir}/static_{name}.npz", points=np.array([[p.x, p.y, p.z] for p in points], np.float32),
                                facets=np.array(facets, np.int32))
            box, centre = shape.BoundBox, centroid(shape)
            components[name] = {"centre": [round(v, 2) for v in centre],
                                "box": [round(v, 2) for v in (box.XMin, box.YMin, box.ZMin, box.XMax, box.YMax, box.ZMax)],
                                "label": doc.getObject(name).Label}
        board = doc.getObject("KitFlightControllerBoard")
        if board is not None:
            box, centre = board.Shape.BoundBox, centroid(board.Shape)
            components["FlightController"] = {"centre": [round(v, 2) for v in centre], "label": board.Label,
                                              "box": [round(v, 2) for v in (box.XMin, box.YMin, box.ZMin, box.XMax, box.YMax, box.ZMax)]}
        with open(ROOT + "/results/generative/frame_kit/components.json", "w") as handle:
            json.dump({"_doc": "Bought components as placed in cad/bird3_airframe.FCStd (layout frame, mm): centre of "
                               "volume and bounding box.  Written by tools/freecad/check_kit.py (export_kit), read by "
                               "tools/make_bird3_airframes.py.", "components": components}, handle, indent=1)
    return {"parts": len(rows), "mass_g": round(sum(r["mass_g"] for r in rows), 1),
            "printed": len(os.listdir(print_dir)), "stages": list(stages),
            "meshes_done": "meshes" not in stages or only is not None or meshed >= len(items), "meshed": meshed}


# Inboard wing parts that pass the frame while the wing flaps (the outer wing cannot reach anything)
WING_NEAR_BODY = ("RootFitting", "RootRib", "Rib0", "Knuckle", "KnuckleBush", "Diagonal", "SparTube", "Membrane",
                  "PatchTack", "PatchClew", "Tape0", "EyeletTack", "EyeletClew")


def export_wing_poses(doc, reach=110.0, tolerance=0.05):
    """Meshes of the inboard wing parts at every crank angle of build/clearance/wing_angles.npz for
    tools/clearance_check.py: moving_<crank>_Wing<side>_<part>.npz.  The wings turn rigidly about their hinge lines
    (Layout.hinge_y, Layout.hinge_z); the CAD shows them at the wing angle of crank angle 0.  Only the facets
    within `reach` of the hinge line are written.  Run after tools/freecad/export_mechanism_meshes.py."""
    import numpy as np
    out = ROOT + "/build/clearance"
    with np.load(out + "/wing_angles.npz") as data:
        cranks, wings = data["crank"].astype(int), data["wing"].astype(float)
    layout = doc.getObject("Layout")
    hinge_y, hinge_z = (float(getattr(layout.get(k), "Value", layout.get(k))) for k in ("hinge_y", "hinge_z"))
    wing_now = float(wings[list(cranks).index(0)])
    written = 0
    for side, sign in (("L", 1.0), ("R", -1.0)):
        for part in WING_NEAR_BODY:
            obj = doc.getObject(f"Wing{side}_{part}")
            if obj is None:
                continue
            points, facets = obj.Shape.copy().tessellate(tolerance)
            points = np.array([[p.x, p.y, p.z] for p in points], np.float64)
            facets = np.array(facets, np.int64)
            distance = np.hypot(points[:, 1] - sign * hinge_y, points[:, 2] - hinge_z)
            keep = np.all(distance[facets] < reach, axis=1)
            if not keep.any():
                continue
            used = np.unique(facets[keep])
            remap = np.full(len(points), -1)
            remap[used] = np.arange(len(used))
            points, facets = points[used], remap[facets[keep]]
            dy, dz = points[:, 1] - sign * hinge_y, points[:, 2] - hinge_z
            for crank, wing in zip(cranks, wings):
                turn = np.radians(sign * (wing - wing_now))
                moved = points.copy()
                moved[:, 1] = sign * hinge_y + np.cos(turn) * dy - np.sin(turn) * dz
                moved[:, 2] = hinge_z + np.sin(turn) * dy + np.cos(turn) * dz
                np.savez_compressed(f"{out}/moving_{crank}_Wing{side}_{part}.npz", points=moved.astype(np.float32),
                                    facets=facets.astype(np.int32))
                written += 1
    return {"files": written, "poses": len(cranks), "wing_now_deg": round(wing_now, 2),
            "wing_range_deg": [round(float(wings.min()), 2), round(float(wings.max()), 2)]}


# ---------------------------------------------------------------------------------------------------------------
# Mate check, part 1 (FreeCAD side): every solid of the assembly as a triangle mesh in the layout frame, and the
# overlap volume of every pair.  Part 2 is tools/mate_check.py (plain Python): contact areas, what holds every
# part, what it could still slide along.
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/check_kit.py").read())
#     export_mates(App.getDocument("bird3_airframe"))            # -> build/mates/*.npz, parts.json, overlaps.json
#         (in the GUI, in slices below a minute:  export_mates(doc, budget=35), then export_mates(doc, budget=35,
#          resume=True) until "done", then mate_overlaps(doc, budget=35) until "done")
#     python tools/mate_check.py                                  # -> results/mates/mate_report.md
#
# Unlike check_assembly, the mechanism is not taken as one rigid "ground": its links and hardware are parts like
# all others, so a shaft that sits beside its bearing instead of in it shows up.
COMPONENTS = BOUGHT


def mate_items(doc):
    """[(key, label, kind, group, shape in the layout frame, source object)], one entry per solid."""
    parent = doc.getObject("MechanismA3")
    found = []
    for obj in parent.Group:
        if obj.TypeId == "App::Link":
            linked = obj.LinkedObject
            found.append((obj.Name[2:], linked.Label, "mechanism", "Mechanism", _layout_shape(obj, parent), linked))
    for root_name in ("FrameKit", "WingsAndTail", "Wiring"):
        root = doc.getObject(root_name)
        stack = [(child, root.Label) for child in root.Group] if root is not None else []
        while stack:
            obj, group = stack.pop()
            if obj.TypeId == "App::DocumentObjectGroup":
                stack += [(child, obj.Label) for child in obj.Group]
            elif hasattr(obj, "Shape") and not obj.Shape.isNull() and obj.Shape.Solids:
                found.append((obj.Name, obj.Label, "kit", group, obj.Shape.copy(), obj))
    for name in bought_parts(doc):
        obj = doc.getObject(name)
        found.append((name, obj.Label, "component", "Components", obj.Shape.copy(), obj))
    items = []
    for key, label, kind, group, shape, obj in found:
        solids = shape.Solids
        for index, solid in enumerate(solids):
            suffix = f"#{index + 1}" if len(solids) > 1 else ""
            items.append((key + suffix, label + (f" (solid {index + 1} of {len(solids)})" if suffix else ""), kind, group,
                          solid, obj))
    return items


def _mate_mesh(shape, deflection, most=60000, long_parts=0.05):
    """Triangles of one solid for the mate check: (points, facets, deflection used).  Wanted: `deflection` for
    small parts, 0.05 mm for long ones (sails, spars).  A swept liner or wire makes hundreds of thousands of
    facets at that, in ONE native call of half a minute - and the script bridge of the GUI gives up on a single
    long native call, whatever the time budget of the script (FAILURES.md 58).  So a trial at 0.1 mm comes first
    (fast), and the facets it has tell what the wanted deflection would make (they grow with the root of 1 / d on
    surfaces curved in one direction); a solid that would pass `most` gets the deflection that stays below it."""
    wanted = deflection if shape.BoundBox.DiagonalLength < 150.0 else long_parts
    trial = 0.1
    points, facets = shape.copy().tessellate(trial)          # (a copy: a shape keeps its finest tessellation)
    if len(facets) >= most:
        return points, facets, trial
    fine = max(wanted, trial * (len(facets) / float(most)) ** 2)
    if fine < trial:
        points, facets = shape.copy().tessellate(fine)
    else:
        fine = trial
    return points, facets, fine


_MATE_CACHE = {}


def _cached_mate_items(doc, fresh=False):
    """mate_items(doc), kept between the slices of export_mates / mate_overlaps (the copies take seconds)."""
    key = (doc.Name, len(doc.Objects))
    if fresh or _MATE_CACHE.get("key") != key:
        _MATE_CACHE.update(key=key, items=mate_items(doc))
    return _MATE_CACHE["items"]


def export_mates(doc, out_dir=ROOT + "/build/mates", deflection=0.01, overlaps=True, budget=None, resume=False):
    """Every solid as a triangle mesh (part_NNN.npz), parts.json and - with `overlaps` - overlaps.json.

    Without `budget` everything is done in one call: use that headless only.  In the GUI one call must stay below a
    minute (FAILURES.md 1, 55): give `budget` seconds; the call returns {"done": False, ...} when the time is up and
    is repeated with resume=True until "done" is true; then mate_overlaps(doc, budget=...) is called the same way.
    One line per 25 solids goes to out_dir/meshes_progress.log."""
    import time
    import numpy as np
    os.makedirs(out_dir, exist_ok=True)
    state_path = os.path.join(out_dir, "meshes_state.json")
    started = time.time()
    if not resume:
        for old in os.listdir(out_dir):
            if old.endswith(".npz") or old.endswith("_state.json") or old.endswith("_progress.log") \
                    or old in ("parts.json", "overlaps.json"):
                os.remove(os.path.join(out_dir, old))
        state = {"next": 0, "rows": [], "seconds": 0.0}
    else:
        state = json.load(open(state_path))
    items = _cached_mate_items(doc, fresh=not resume)
    rows, index = state["rows"], state["next"]
    while index < len(items) and (budget is None or time.time() - started < budget):
        key, label, kind, group, shape, obj = items[index]
        solid_started = time.time()
        points, facets, fine = _mate_mesh(shape, deflection)
        if time.time() - solid_started > 5.0:
            with open(os.path.join(out_dir, "meshes_progress.log"), "a") as handle:
                handle.write(f"{time.strftime('%H:%M:%S')} solid {index} ({key}): {time.time() - solid_started:.0f} s, "
                             f"{len(facets)} facets at {fine:.3f} mm\n")
        file_name = f"part_{index:03d}.npz"
        np.savez_compressed(os.path.join(out_dir, file_name),
                            points=np.array([[p.x, p.y, p.z] for p in points], np.float64),
                            facets=np.array(facets, np.int32))
        box = shape.BoundBox
        rows.append({"index": index, "key": key, "label": label, "kind": kind, "group": group, "file": file_name,
                     "material": getattr(obj, "Material", ""), "process": getattr(obj, "Process", ""),
                     "stock": getattr(obj, "Supplier_or_stock", ""), "notes": getattr(obj, "Notes", ""),
                     "moving": moving_group(obj) if kind == "kit" else "",
                     "volume_mm3": round(shape.Volume, 3),
                     "bbox": [round(v, 4) for v in (box.XMin, box.YMin, box.ZMin, box.XMax, box.YMax, box.ZMax)]})
        index += 1
        if index % 25 == 0:
            with open(os.path.join(out_dir, "meshes_progress.log"), "a") as handle:
                handle.write(f"{time.strftime('%H:%M:%S')} solid {index} of {len(items)}\n")
    state.update(next=index, rows=rows, seconds=round(state["seconds"] + time.time() - started, 1))
    with open(state_path, "w") as handle:
        json.dump(state, handle)
    report = {"done": index >= len(items), "parts": len(rows), "solids": len(items), "mesh_seconds": state["seconds"],
              "overlapping_pairs": 0, "overlap_seconds": 0.0, "out": out_dir}
    if not report["done"]:
        return report
    with open(os.path.join(out_dir, "parts.json"), "w") as handle:
        json.dump(rows, handle, indent=1)
    with open(os.path.join(out_dir, "overlaps_state.json"), "w") as handle:      # a new export: overlaps start again
        json.dump({"next": 0, "pairs": [], "seconds": 0.0, "parts": len(rows)}, handle)
    if overlaps and budget is None:
        state = mate_overlaps(doc, out_dir, budget=None)
        report.update(overlapping_pairs=state["overlapping_pairs"], overlap_seconds=state["seconds"])
    return report


def mate_overlaps(doc, out_dir=ROOT + "/build/mates", budget=35.0):
    """Overlap volume of every pair of solids of export_mates -> out_dir/overlaps.json.

    The pairs take minutes.  The work is done in pieces: it stops after `budget` seconds (None: run to the end),
    keeps what it has in out_dir/overlaps_state.json and goes on from there at the next call, so a caller with a
    time limit (the script bridge of the FreeCAD GUI) calls it until "done" is true.  Every 200 candidate pairs a
    line goes to out_dir/overlaps_progress.log.  The document must not change between the calls (the state holds
    the number of solids and is refused when it differs)."""
    import time
    started = time.time()
    items = _cached_mate_items(doc)
    state_path = os.path.join(out_dir, "overlaps_state.json")
    state = json.load(open(state_path))
    if state["parts"] != len(items):
        raise RuntimeError(f"{state['parts']} solids were exported, the document has {len(items)} now: export_mates again")
    if "candidates" not in _MATE_CACHE or _MATE_CACHE.get("candidates_key") != _MATE_CACHE["key"]:
        boxes = [item[4].BoundBox for item in items]
        _MATE_CACHE["candidates"] = [(i, j) for i, j in itertools.combinations(range(len(items)), 2)
                                     if boxes[i].intersect(boxes[j])]
        _MATE_CACHE["candidates_key"] = _MATE_CACHE["key"]
    candidates = _MATE_CACHE["candidates"]
    pairs, index = state["pairs"], state["next"]
    while index < len(candidates) and (budget is None or time.time() - started < budget):
        i, j = candidates[index]
        try:
            volume = items[i][4].common(items[j][4]).Volume
        except Exception as error:                         # a boolean that fails is reported, not hidden
            pairs.append({"a": i, "b": j, "volume_mm3": None, "error": str(error)[:80]})
        else:
            if volume > 1.0e-3:
                pairs.append({"a": i, "b": j, "volume_mm3": round(volume, 4)})
        index += 1
        if index % 200 == 0:
            with open(os.path.join(out_dir, "overlaps_progress.log"), "a") as handle:
                handle.write(f"{time.strftime('%H:%M:%S')} pair {index} of {len(candidates)}, {len(pairs)} overlapping\n")
    state.update(next=index, pairs=pairs, seconds=round(state["seconds"] + time.time() - started, 1))
    with open(state_path, "w") as handle:
        json.dump(state, handle)
    done = index >= len(candidates)
    if done:
        with open(os.path.join(out_dir, "overlaps.json"), "w") as handle:
            json.dump(pairs, handle, indent=1)
    return {"done": done, "pairs_checked": index, "candidate_pairs": len(candidates), "overlapping_pairs": len(pairs),
            "seconds": state["seconds"]}


# ----------------------------------------------------------------------------------------------- FEA input
# Parts for the finite-element tests of the connectors (tools/freecad/connector_fea.py, run headless): every printed
# connector as a B-rep file, and for a few free nodes the same node as plain sleeves on a ball - the design before
# the blends - to compare the stress concentration.
FEA_PLAIN = ("C71_B", "CF_L", "NA_L", "H2", "CR_L")


def plain_node(connector, gap=0.1, wall=1.5):
    """A node as it was before the blends: a ball with one plain sleeve and bore per rod."""
    import Part
    point = App.Vector(*connector["xyz"])
    radius = max(d / 2.0 + gap + wall for d in connector["rod_diameter"])
    shape = Part.makeSphere(radius, point)
    bores = []
    for direction, d, start, depth in zip(connector["directions"], connector["rod_diameter"], connector["socket_start"],
                                          connector["socket_depth"]):
        e = App.Vector(*direction)
        shape = shape.fuse(Part.makeCylinder(d / 2.0 + gap + wall, start + depth, point, e))
        bores.append(Part.makeCylinder(d / 2.0 + gap, depth + 0.05, point + e * start, e))
    for bore in bores:
        shape = shape.cut(bore)
    return shape.removeSplitter()


def export_fea_parts(doc, out_dir=ROOT + "/build/fea/connectors", plain=FEA_PLAIN):
    """Write the connectors of the kit (and the plain variants) for the FEA; returns the manifest."""
    import json
    import os
    os.makedirs(out_dir, exist_ok=True)
    kit = json.load(open(ROOT + "/results/generative/frame_kit/frame_kit.json"))
    manifest = {"gap": 0.1, "wall": 1.5, "parts": {}}
    for obj in doc.getObject("Kit_connectors").Group:
        shape = obj.Shape
        shape.exportBrep(f"{out_dir}/{obj.Name}.brep")
        manifest["parts"][obj.Name] = {"label": obj.Label, "volume_mm3": round(shape.Volume, 1), "solids": len(shape.Solids),
                                       "valid": shape.isValid(), "faces": len(shape.Faces)}
    by_name = {c["name"]: c for c in kit["connectors"]}
    for name in plain:
        shape = plain_node(by_name[name], manifest["gap"], manifest["wall"])
        shape.exportBrep(f"{out_dir}/plain_{name}.brep")
        manifest["parts"]["plain_" + name] = {"label": "plain sleeves, node " + name, "volume_mm3": round(shape.Volume, 1),
                                              "solids": len(shape.Solids), "valid": shape.isValid(), "faces": len(shape.Faces)}
    with open(out_dir + "/manifest.json", "w") as handle:
        json.dump(manifest, handle, indent=1)
    return manifest
