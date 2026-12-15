# FreeCAD macro: build the generative wireframe frame of bird3 from results/generative/wireframe/<variant>/frame.json
#
# Run inside FreeCAD (Macro > Macros..., or from the Python console):
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/build_wireframe_frame.py").read())
#     build_frame(doc=App.getDocument("bird3_airframe"))
#
# The frame is a generated result: its source is tools/wireframe_frame.py (truss layout optimisation) and the
# JSON it writes.  This macro turns the struts into round PA12 rods, puts a sphere on every node and adds the
# mount pads (bolt holes M2, grommet bosses, servo tabs, GPS plate, battery tray pads and stops, tail-axle
# block).  Re-run it after re-running the optimiser; it replaces the objects it made before.
import json
import math
import time

import FreeCAD as App
import Part

ROOT = "D:/vector/ornithopter-v4/ornithopter-v3"


def _strut(a, b, d):
    va, vb = App.Vector(*a), App.Vector(*b)
    axis = vb - va
    return Part.makeCylinder(d / 2.0, axis.Length, va, axis)


def _box(lo, hi):
    return Part.makeBox(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], App.Vector(*lo))


def _hole(centre, axis, d, length):
    c = App.Vector(*centre)
    a = App.Vector(*axis)
    a.normalize()
    return Part.makeCylinder(d / 2.0, length, c - a * (length / 2.0), a)


def mount_features(frame):
    """Pads (solids) and holes (to subtract) for every mount node, by kind."""
    pads, holes = [], []
    battery_x = frame["battery_x"]
    used = {m[0] for m in frame["members"]} | {m[1] for m in frame["members"]}
    for index, ((x, y, z), kind) in enumerate(zip(frame["nodes"], frame["node_kind"])):
        if index not in used:
            continue                           # a mount the optimiser did not need gets no pad
        if kind == "mechanism":
            if x < 50.0:                       # rear bulkhead, rear face at x 41.3
                lo, hi = (39.3, y - 4, z - 4), (41.3, y + 4, z + 4)
            elif x < 70.0:                     # mid bulkhead, front face at x 62.5
                lo, hi = (62.5, y - 4, z - 4), (64.5, y + 4, z + 4)
            else:                              # front bulkhead, front face at x 82.0
                lo, hi = (82.0, y - 4, z - 4), (84.0, y + 4, z + 4)
            pads.append(_box(lo, hi))
            holes.append(_hole((x, y, z), (1, 0, 0), 2.2, 10))
        elif kind == "anchor":
            top = z > 37.5
            zl, zh = (41.5, 43.5) if top else (31.5, 33.5)
            pads.append(_box((x - 4, y - 4, zl), (x + 4, y + 4, zh)))
            holes.append(_hole((x, y, z), (0, 0, 1), 2.2, 10))
        elif kind == "tray":                   # pad from 2.5 mm outboard of the node to 1.5 mm over the battery edge
            y_in, y_out = (15.5, y + 2.5) if y > 0 else (y - 2.5, -15.5)
            pads.append(_box((x - 5, y_in, -17.4), (x + 5, y_out, -15.8)))
        elif kind == "stop":
            pads.append(_box((x - 0.8, -5, -27.0), (x + 0.8, 5, -18.5)))
        elif kind == "fc":
            pads.append(Part.makeCylinder(3.0, 3.0, App.Vector(x, y, z - 1.5)))
            holes.append(_hole((x, y, z), (0, 0, 1), 3.0, 8))
        elif kind == "receiver":
            pads.append(_box((x - 7, -5.5, z - 0.6), (x + 7, 5.5, z + 0.6)))
        elif kind == "servo":
            if z > 0:                          # mounting tab
                pads.append(_box((x - 2, y - 5, z - 1), (x + 2, y + 5, z + 1)))
                holes.append(_hole((x, y, z), (0, 0, 1), 1.6, 6))
            else:                              # lower cradle
                pads.append(_box((x - 6, y - 5, z - 0.8), (x + 6, y + 5, z + 0.8)))
    # GPS plate over the four GPS nodes
    gps = [p for p, k in zip(frame["nodes"], frame["node_kind"]) if k == "gps"]
    if gps:
        xs = [p[0] for p in gps]
        zc = gps[0][2]
        pads.append(_box((min(xs) - 2, -8, zc - 0.6), (max(xs) + 2, 8, zc + 0.6)))
    # Tail-axle block (axle along y at x -149.7, z 26.5, bore 2.1 mm)
    if any(k == "tail" for k in frame["node_kind"]):
        pads.append(_box((-152.5, -5.5, 16.5), (-143.0, 5.5, 29.8)))
        holes.append(_hole((-149.7, 0.0, 26.5), (0, 1, 0), 2.1, 14))
    return pads, holes


def fuse_tree(shapes, report=None):
    """Fuse many solids in a balanced tree (much faster than one long chain)."""
    level = list(shapes)
    while len(level) > 1:
        nxt = []
        for k in range(0, len(level), 8):
            group = level[k:k + 8]
            if len(group) == 1:
                nxt.append(group[0])
            else:
                nxt.append(group[0].multiFuse(group[1:]))
        level = nxt
        if report:
            report(f"fuse level -> {len(level)} parts")
    return level[0]


def build_frame(doc, variant="wireframe", fuse=True, report=print):
    t0 = time.time()
    frame = json.load(open(f"{ROOT}/results/generative/wireframe/{variant}/frame.json"))
    nodes = frame["nodes"]
    struts = [_strut(nodes[i], nodes[j], d) for i, j, d in frame["members"]]
    used = sorted({m[0] for m in frame["members"]} | {m[1] for m in frame["members"]})
    spheres = [Part.makeSphere(frame["node_diameter"][i] / 2.0, App.Vector(*nodes[i])) for i in used
               if frame["node_kind"][i] == "surface"]
    pads, holes = mount_features(frame)
    report(f"{len(struts)} struts, {len(spheres)} node spheres, {len(pads)} pads ({time.time() - t0:.1f} s)")
    for name in ("FrameLattice", "FramePads", "WireframeFrame"):
        old = doc.getObject(name)
        if old is not None:
            doc.removeObject(name)
    lattice_shape = fuse_tree(struts + spheres, report) if fuse else Part.makeCompound(struts + spheres)
    report(f"lattice fused ({time.time() - t0:.1f} s)")
    pad_shape = Part.makeCompound(pads)
    frame_shape = lattice_shape.multiFuse(pads) if fuse else Part.makeCompound([lattice_shape, pad_shape])
    if holes:
        frame_shape = frame_shape.cut(Part.makeCompound(holes))
    if fuse and not frame_shape.isValid():
        fixed = frame_shape.copy()
        fixed.fix(1e-3, 1e-3, 1e-3)
        if fixed.isValid():
            frame_shape = fixed
            report("shape repaired with ShapeFix")
    report(f"pads and holes ({time.time() - t0:.1f} s)")
    obj = doc.addObject("Part::Feature", "WireframeFrame")
    obj.Label = f"WireframeFrame ({variant}, generated by tools/wireframe_frame.py)"
    obj.Shape = frame_shape
    if App.GuiUp:
        obj.ViewObject.ShapeColor = (0.93, 0.93, 0.90)
    doc.recompute()
    volume = frame_shape.Volume
    report(f"WireframeFrame: volume {volume:.0f} mm^3, mass {volume * frame['material_data']['rho']:.1f} g "
           f"({frame['material']}), valid {frame_shape.isValid()}, solids {len(frame_shape.Solids)}")
    return obj
