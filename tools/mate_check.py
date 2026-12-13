#!/usr/bin/env python3
"""Mate check of the bird3 airframe: what holds every part, and along what it could still slide.

Part 1 runs in FreeCAD (tools/freecad/check_kit.py: export_mates) and writes every solid of
cad/bird3_airframe.FCStd - frame kit, wings and tail, components, and every link and piece of hardware of the
flapping mechanism - as a triangle mesh in the layout frame to build/mates/.  This script is part 2:

    python tools/mate_check.py                  # -> results/mates/mate_report.md, mates.json
    python tools/mate_check.py --part HwLeverPinL   # the mates of one part, in detail

For every pair of parts whose boxes come within 0.2 mm, the surface of each is sampled (0.3 mm) and the distance
of every sample to the other part's surface is measured:

    contact      within 0.03 mm           faces that touch (seats, shoulders, bonded faces, fits modelled size on size)
    clearance    0.03 .. 0.15 mm          running and sliding fits (a pin in its bush, a rod in its socket)
                 (both only where the two surfaces face each other: normals more than 120 deg apart)
    interference more than 0.03 mm inside the other part: threads in their pilot holes, press fits, a membrane
                 sewn around its spar - joints that lock by themselves

From these the script reports
  * parts that touch nothing (floating) or only along a line or at a point,
  * groups of parts that hold on to each other but not to the gearbox bulkheads (a floating sub-assembly),
  * for every part the directions in which nothing blocks it (it could slide out or fall off), together with what
    is declared to hold it there (JOINTS below: adhesive, thread, press fit, strap ...) - or "NOT RETAINED".

Six degrees of freedom.  Sliding is checked part by part (above).  Turning is checked for RIGID GROUPS: the parts
that a declared joint locks to each other (bond, press fit, thread, melted insert ...) move as one body, and what
has to stop that body is its contact with everything else.  For every group that is not locked to the gearbox
the script tries to slide it and to turn it about axes through its contact patches: a motion is blocked where a
contact faces it (contact area x lever arm for a rotation).  A group that can still turn is listed with its axis -
a clip on one screw, a foot without a locating pin - unless it is a body of revolution turning about itself (a
screw, a washer, a rod in its socket) or one of the sub-assemblies that are meant to turn (TURNING below).

Cables.  The leads, jumpers and the antenna coax of the harness (group "Wiring") are not rigid bodies: a cable is
"held" when it is terminated or tied at two places or more (a pad, a cup, a plug, a cable tie, a strap), and it
neither locks nor blocks a rigid part.  The plugs, ties and the antenna mount of the harness are rigid parts like
any other; the XT60 pair and the tie on the two battery leads are carried by the leads (CARRIED below).

A mesh check cannot tell whether a bond is strong enough or a fit is tight enough; it tells whether there is a
face to bond to, a shoulder to sit against and a part that closes the direction.  The torque joints of the gear
train (D-flats, cross pins) are listed in docs/mechanism_v3.md.
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONTACT = 0.03        # mm: faces closer than this touch
CLEARANCE = 0.15      # mm: faces closer than this guide each other (running / sliding fit)
MARGIN = 0.2          # mm: boxes further apart than this are not compared
SAMPLE = 0.3          # mm: spacing of the surface samples
HOLD_AREA = 0.5       # mm2: less contact than this is a line or a point, not a seat
BLOCK_AREA = 0.3      # mm2 of contact facing a direction that it takes to call the direction blocked
BLOCK_COSINE = 0.2    # a contact blocks a direction when its normal is within ~78 deg of it
FACING_COSINE = -0.5  # two surfaces face each other when their normals are more than 120 deg apart
MAX_SAMPLES = 40000   # surface samples of one part against one mate
PIECE = 0.8           # mm: size of the pieces the mate's surface is searched by
GROUND = ("BulkheadFront", "BulkheadMid", "BulkheadRear")
ROTATION_BLOCK = 1.0  # mm3: contact area x lever arm facing a rotation that it takes to call it blocked
REVOLUTION = 0.06     # a surface is one of revolution about an axis when its normals have less than this
#                       (area-weighted mean) along the direction of turning
# Joints that guide but do not lock: the two parts are NOT one rigid body
RUNNING_JOINTS = ("rotor in the two ball bearings",)
# Sub-assemblies that are meant to turn: (text in the key of a member, what it is).  A group with a free rotation
# is reported as "turns by design" when one of its members matches.
TURNING = (
    ("Wing", "wing: flaps about its hinge line (rocker bearings and rear knuckle)"),
    ("Elevon", "elevon: turns on the tail axle, held by its pushrod"),
    ("Rocker", "rocker with the wing root: turns in its two bearings"),
    ("SparSocket", "rocker with the wing root: turns in its two bearings"),
    ("TorsionBar", "torsion bar: twists between the rocker and the anchor"),
    ("Crank", "crank with its shafts: turns in the crank bearings"),
    ("OutputGear", "output gear on its shaft"),
    ("HwShaft", "crank shaft"),
    ("PinionShaft", "pinion shaft with the stage-1 gear"),
    ("Stage1Gear", "pinion shaft with the stage-1 gear"),
    ("MotorRotor", "rotor of the motor with its pinion"),
    ("MotorPinion", "rotor of the motor with its pinion"),
    ("Pushrod", "pushrod: swings on the crank pin and the lever pin"),
    ("Steer", "tail pushrod wire: slides in its guide"),
    ("ServoHorn", "servo arm: turns with the output shaft of the servo"),
    ("Bearing", "ball bearing (the inner ring turns)"),
)

# Cables of the harness: flexible, held by their terminations and ties (keys as written by build_wiring.py)
FLEXIBLE_KEYS = ("Wire_Lead", "Wire_Jumper", "Wire_AntennaCoax")
# Rigid parts of the harness that only cables carry: (text in the key of a member, what it is)
CARRIED = (
    ("Wire_PlugBattery", "XT60 pair behind the pack: carried by the two 14 AWG battery leads, which run under both straps "
                         "(tie the leads together behind the pack; heat shrink over the solder cups)"),
    ("Wire_PlugEsc", "XT60 pair behind the pack: carried by the two 14 AWG battery leads, which run under both straps "
                     "(tie the leads together behind the pack; heat shrink over the solder cups)"),
    ("Wire_TieBatteryLeads", "cable tie that keeps the two battery leads together behind the pack: it rides on the leads"),
    ("Wire_TieServoRail", "cable tie round a side rail of the cage and the three runs of the servo lead on it: the tie "
                          "encloses the rod, the lead lies between the tie and the rod (the tie touches the lead only)"),
)

# How a joint is held where the shapes alone do not close it.  A rule is
#     (text in one part, text in the other, (measure, minimum area in mm2), how it is held).
# The texts are searched in key + label + notes + material + process, lower case; the first rule that fits wins.
# A joint is only declared where the parts actually meet: `minimum` is the measured area that has to be there -
# "interference" for threads in their pilot holes, "contact" or "clearance" for bonds, fits, clips and seams.
JOINTS = (
    # ---- gearbox
    ("a10-9l, rotor", "a10-9l, stator", ("clearance", 10.0), "rotor in the two ball bearings of the stator (one bought motor)"),
    ("motorpinion", "a10-9l, rotor", ("contact", 10.0), "pinion bonded on the motor shaft (Loctite 648, bore reamed to 2.0 H7)"),
    ("hwmotorscrew", "a10-9l, stator", ("interference", 2.0), "M2 thread in the base of the motor"),
    ("hwpinionbearingmid", "bulkheadmid", ("contact", 10.0), "pressed into the mid bulkhead with retaining compound, flange on the rear face"),
    ("crankl#", "hwshaft", ("contact", 10.0), "web pressed on the D-flat of its shaft (H7/p6) with retaining compound"),
    ("crankr#", "hwshaft", ("contact", 10.0), "web pressed on the D-flat of its shaft (H7/p6) with retaining compound"),
    ("hwcrankpin", "crankl#", ("contact", 10.0), "dowel pin pressed through both webs (H7/m6)"),
    ("hwcrankpin", "crankr#", ("contact", 10.0), "dowel pin pressed through both webs (H7/m6)"),
    ("hwleverpin", "rockerl rockerl", ("contact", 10.0), "dowel pin pressed through both rocker cheeks (H7/m6)"),
    ("hwleverpin", "rockerr rockerr", ("contact", 10.0), "dowel pin pressed through both rocker cheeks (H7/m6)"),
    ("torsion bar pin", "dog-bone", ("contact", 5.0), "cross pin pressed through the bar end, secured with retaining compound"),
    ("crank bearing mid", "bulkheadmid", ("contact", 20.0), "pressed into the mid bulkhead with retaining compound; no axial load (spur gears)"),
    ("standoff stud", "standoff", ("interference", 2.0), "M2 stud threaded into both standoffs"),
    ("into standoff", "standoff", ("interference", 2.0), "M2 thread in the gearbox standoff"),
    # ---- frame kit fasteners
    ("screw m2", "heat-set insert m2 x 3", ("contact", 5.0), "M2 thread in the heat-set insert"),
    ("heat-set insert m2 x 3", "pa12", ("contact", 10.0), "insert melted into its 3.2 mm hole"),
    ("tapped m2 in the anchor", "baranchor", ("interference", 2.0), "M2 thread tapped in the anchor block"),
    ("self-tapping", "servo tray", ("interference", 2.0), "self-tapping screw in its 1.6 mm pilot hole"),
    ("fc screw", "fc standoff", ("clearance", 10.0), "M3 nylon thread in the standoff"),
    # ---- bought components
    ("servol servol", "servo l mounting tabs", ("contact", 5.0), "one piece: the mounting lugs are part of the servo case"),
    ("servor servor", "servo r mounting tabs", ("contact", 5.0), "one piece: the mounting lugs are part of the servo case"),
    ("servol servol", "servo l arm", ("contact", 5.0), "arm on the output spline, held by the servo's arm screw"),
    ("servor servor", "servo r arm", ("contact", 5.0), "arm on the output spline, held by the servo's arm screw"),
    ("gps gps", "kitconnector_hg", ("contact", 50.0), "module in the cradle rim on double-sided foam tape, cable tie through the two slots"),
    ("esc esc", "esc clip", ("contact", 50.0), "snapped under the lips of its clip, on double-sided foam tape"),
    ("receiver receiver", "receiver clip", ("contact", 50.0), "snapped under the lips of its clip, on double-sided foam tape"),
    # ---- tail
    ("wheel collar", "tail_tailaxle", ("contact", 5.0), "wheel collar clamped on the axle by its M2 grub screw"),
    ("tail_tailaxle", "kitconnector_tail", ("contact", 20.0), "axle pressed into the tail hub with retaining compound"),
    ("knuckle plain bearing", "wing rear knuckle", ("contact", 50.0), "bush pressed into the knuckle"),
    ("battery battery", "battery strap", ("contact", 50.0), "velcro strap round the battery and the tray"),
    ("battery strap", "avionics tray", ("contact", 10.0), "velcro strap threaded through the tray slots and closed on itself"),
    ("battery pad", "avionics tray", ("contact", 100.0), "pad bonded under the tray (double-sided tape)"),
    # ---- sails (docs/wing_design.md, "the sail and how it is held")
    ("finishing tape", "membrane", ("contact", 20.0), "self-adhesive tape pressed on over the lacing"),
    ("corner patch", "membrane", ("contact", 20.0), "patch bonded with seam tape and zigzag-stitched all round"),
    ("sail eyelet", "corner patch", ("clearance", 1.0), "eyelet set through patch and sail; lashed to its nock or tab"),
    ("membrane", "aerofoil rib", ("contact", 20.0), "sail bonded to the rib flange (seam tape) and laced round the rib's top chord"),
    ("membrane", "junction rib", ("contact", 20.0), "sail bonded to the rib flange (seam tape) and laced round the rib's top chord"),
    ("membrane", "spar t", ("contact", 50.0), "leading-edge sleeve sewn round the spar; head lashed to the tip nock, tack to the root-fitting tab"),
    ("elevon sail", "pultruded carbon rod", ("contact", 10.0), "rod in its sewn pocket (seam tape + stitch); leech line and corner eyelets lashed to the nocks"),
    # ---- head and fin keel
    ("kithead", "kitconnector_hd", ("contact", 50.0), "TPU head pushed over the plug of the head frame up to its shoulder; "
                                                    "four bumps snapped into the holes of the plug"),
    ("kitfinkeel", "kitfin", ("contact", 5.0), "keel rod bonded to the fin along its whole length (thin CA, epoxy fillet on both sides)"),
    ("bec foam tape", "avionics tray", ("contact", 50.0), "double-sided foam tape pressed on the tray"),
    ("bec bec", "bec foam tape", ("contact", 50.0), "BEC pressed on the double-sided foam tape"),
    # ---- harness: solder joints of the BEC (a wire on a pad or on another wire touches it along a strip only: the
    #      joint is declared, and a declared joint whose area is there holds like a seat - see `holds` in analyse)
    ("bec input", "esc lead", ("contact", 0.3), "BEC input wire soldered onto the joint of the ESC lead on the battery pad of the ESC"),
    ("bec input", "bec bec", ("contact", 0.3), "BEC input wire soldered on its pad of the BEC (6-30V IN / GND)"),
    ("bec output", "bec bec", ("contact", 1.0), "output pair soldered on the pads 5V OUT and GND of the BEC"),
    ("bec output", "flight controller", ("contact", 1.0), "output pair soldered on the pads GND and 5V_SERVO of the flight controller"),
    # ---- harness: plugs, ties, antenna (the cables themselves are flexible, see FLEXIBLE_KEYS)
    ("xt60 of the battery", "xt60 on the esc", ("contact", 5.0), "XT60 pair plugged together (spring contacts)"),
    ("xt60", "lead", ("contact", 2.0), "lead soldered into the cup of the plug, heat shrink over the joint"),
    ("balance plug", "battery battery", ("contact", 20.0), "balance plug taped to the front face of the pack"),
    ("plug (3-pin) on its header", "flight controller", ("contact", 2.0), "servo plug on its pin header (friction of the contacts)"),
    ("receiver plug", "flight controller", ("contact", 2.0), "plug in its connector on the flight controller (latch)"),
    ("gps plug", "flight controller", ("contact", 2.0), "plug in its connector on the flight controller (latch)"),
    ("gps plug", "gps gps", ("contact", 2.0), "plug in the connector of the GPS module (latch)"),
    ("u.fl plug", "receiver receiver", ("contact", 0.5), "U.FL plug snapped on the socket of the receiver"),
    ("t element", "antenna mount", ("contact", 0.5), "antenna element tied to the pad of its mount (cable tie)"),
    ("cable tie: t element", "antenna mount", ("clearance", 2.0), "cable tie pulled tight round the pad and the element"),
    ("cable tie: t element", "antenna mount", ("contact", 2.0), "cable tie pulled tight round the pad and the element"),
    ("cable tie", "avionics tray", ("contact", 1.0), "cable tie through the slot(s) of the tray, pulled tight"),
    ("cable tie", "pultruded carbon rod", ("clearance", 1.0), "cable tie pulled tight round the rod and the cables on it"),
    ("cable tie", "pultruded carbon rod", ("contact", 1.0), "cable tie pulled tight round the rod and the cables on it"),
    ("cable tie", "lead", ("clearance", 1.0), "cable tie pulled tight round the leads"),
    ("cable tie", "lead", ("contact", 1.0), "cable tie pulled tight round the leads"),
    ("lead", "motor", ("contact", 0.5), "lead of the motor (it leaves the cable sleeve of the motor)"),
    # ---- bonded sockets: printed parts on carbon rods and tubes, plates in their slots
    ("kitfin", "kitconnector_tail", ("clearance", 20.0), "fin tab bonded in the slot of the tail hub (epoxy)"),
    ("pa12", "pultruded carbon", ("clearance", 8.0), "bonded socket (epoxy), bore = rod + 0.2 mm"),
    ("pa12", "pultruded carbon", ("contact", 8.0), "bonded socket (epoxy)"),
    ("spar tip tube", "spar tube 5", ("contact", 50.0), "tip tube bonded 25 mm into the bore of the spar tube (epoxy)"),
)


# Corners of the sails: every corner eyelet is lashed (0.5 mm braided cord, three turns) to a nock groove or a tab
# of the frame.  A cord is not a solid in the CAD; what can be checked is that the eyelet sits within reach of the
# feature it is lashed to.  (ending of the eyelet's key, ending of the anchor's key), the same wing or elevon.
LASHINGS = (("EyeletTack", "RootFitting"), ("EyeletClew", "Rib0"), ("EyeletHead", "TipCap"),
            ("EyeletTip", "TipCap"), ("EyeletInner", "SpineCap"))
LASHING_REACH = 15.0    # mm


def lashings(folder, parts):
    """[{eyelet, anchor, gap_mm, ok}] for every corner eyelet of the sails."""
    by_key = {part["key"]: part for part in parts}
    found = []
    for part in parts:
        for eyelet_end, anchor_end in LASHINGS:
            if not part["key"].endswith("_" + eyelet_end):
                continue
            anchor = by_key.get(part["key"][:-len(eyelet_end)] + anchor_end)
            if anchor is None:
                found.append({"eyelet": part["key"], "anchor": "", "gap_mm": None, "ok": False})
                continue
            with np.load(os.path.join(folder, part["file"])) as data:
                eyelet_points = data["points"].astype(np.float64)
            with np.load(os.path.join(folder, anchor["file"])) as data:
                anchor_points = data["points"].astype(np.float64)
            gap = float(cKDTree(anchor_points).query(eyelet_points)[0].min())
            found.append({"eyelet": part["key"], "anchor": anchor["key"], "gap_mm": round(gap, 2), "ok": gap <= LASHING_REACH})
    return found


def load_parts(folder):
    with open(os.path.join(folder, "parts.json")) as handle:
        parts = json.load(handle)
    for part in parts:
        with np.load(os.path.join(folder, part["file"])) as data:
            points, facets = data["points"].astype(np.float64), data["facets"].astype(np.int64)
        tri = points[facets]                                   # (M, 3, 3)
        cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        area = 0.5 * np.linalg.norm(cross, axis=1)
        keep = area > 1.0e-10
        tri, cross, area = tri[keep], cross[keep], area[keep]
        normal = cross / (2.0 * area[:, None])
        signed_volume = float(np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6.0)
        if signed_volume < 0.0:                                # inward facing mesh: turn it round
            tri, normal = tri[:, ::-1].copy(), -normal
        part["tri"], part["normal"], part["area"] = tri, normal, area
        part["tri_min"], part["tri_max"] = tri.min(axis=1), tri.max(axis=1)
        part["box_min"], part["box_max"] = np.array(part["bbox"][:3]), np.array(part["bbox"][3:])
        part["mesh_volume"] = abs(signed_volume)
    return parts


def _strips(tri, counts):
    """Needle triangles cut across their length: apex first, `counts` strips each.  Returns (pieces, parent rows)."""
    pieces, parents = [], []
    for n in np.unique(counts):
        rows = np.nonzero(counts == n)[0]
        apex, first, second = tri[rows, 0], tri[rows, 1], tri[rows, 2]
        steps = np.arange(n + 1) / n
        along_first = apex[:, None, :] + steps[None, :, None] * (first - apex)[:, None, :]      # (K, n + 1, 3)
        along_second = apex[:, None, :] + steps[None, :, None] * (second - apex)[:, None, :]
        outer = np.stack([along_first[:, :-1], along_first[:, 1:], along_second[:, 1:]], axis=2)   # (K, n, 3, 3)
        pieces.append(outer.reshape(-1, 3, 3))
        parents.append(np.repeat(rows, n))
        if n > 1:
            inner = np.stack([along_first[:, 1:-1], along_second[:, 2:], along_second[:, 1:-1]], axis=2)
            pieces.append(inner.reshape(-1, 3, 3))
            parents.append(np.repeat(rows, n - 1))
    return np.concatenate(pieces), np.concatenate(parents)


def bisect(tri, spacing, low, high):
    """Pieces of the triangles about `spacing` in size that reach into the box low..high: (pieces, parents).

    Compact triangles are halved at their longest edge until no edge is longer than `spacing`.  Needles - the
    facets of a rod are hundreds of millimetres long and a few hundredths wide - are cut across their length
    into strips instead (halving them would make thousands of slivers); a strip is up to 2 x spacing long.
    Pieces that leave the box are dropped on the way.
    """
    parents = np.arange(len(tri))
    finished, finished_parents = [], []
    while len(tri):
        inside = np.all(tri.max(axis=1) >= low, axis=1) & np.all(tri.min(axis=1) <= high, axis=1)
        tri, parents = tri[inside], parents[inside]
        if not len(tri):
            break
        edges = np.stack([np.linalg.norm(tri[:, 1] - tri[:, 0], axis=1), np.linalg.norm(tri[:, 2] - tri[:, 1], axis=1),
                          np.linalg.norm(tri[:, 0] - tri[:, 2], axis=1)], axis=1)
        longest_length = edges.max(axis=1)
        small = longest_length <= spacing
        finished.append(tri[small])
        finished_parents.append(parents[small])
        needle = ~small & (edges.min(axis=1) <= spacing)
        if needle.any():
            rows = np.nonzero(needle)[0]
            # apex = the corner opposite the shortest edge; edge k joins corners k and k + 1, so it is corner k + 2
            apex = (edges[rows].argmin(axis=1) + 2) % 3
            turn = (apex[:, None] + np.arange(3)[None, :]) % 3
            turned = np.take_along_axis(tri[rows], turn[:, :, None], axis=1)
            counts = np.ceil(longest_length[rows] / spacing).astype(int)
            strips, strip_rows = _strips(turned, counts)
            keep = np.all(strips.max(axis=1) >= low, axis=1) & np.all(strips.min(axis=1) <= high, axis=1)
            finished.append(strips[keep])
            finished_parents.append(parents[rows][strip_rows[keep]])
        rest = ~small & ~needle
        tri, parents, edges = tri[rest], parents[rest], edges[rest]
        if not len(tri):
            break
        turn = (edges.argmax(axis=1)[:, None] + np.arange(3)[None, :]) % 3   # longest edge first: (v0, v1), v2 opposite
        turned = np.take_along_axis(tri, turn[:, :, None], axis=1)
        middle = 0.5 * (turned[:, 0] + turned[:, 1])
        tri = np.concatenate([np.stack([turned[:, 0], middle, turned[:, 2]], axis=1),
                              np.stack([middle, turned[:, 1], turned[:, 2]], axis=1)])
        parents = np.concatenate([parents, parents])
    if not finished or not sum(len(block) for block in finished):
        return np.zeros((0, 3, 3)), np.zeros(0, int)
    return np.concatenate(finished), np.concatenate(finished_parents)


def sample_surface(tri, normal, low, high, sample_area, limit):
    """Points spread evenly over the triangles, inside the box: (points, normals, area that each point stands for)."""
    coarse = max(4.0 * (2.0 * sample_area) ** 0.5, float(np.max(high - low)) / 8.0)
    pieces, parents = bisect(tri, coarse, low, high)
    if not len(pieces):
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0)
    area = 0.5 * np.linalg.norm(np.cross(pieces[:, 1] - pieces[:, 0], pieces[:, 2] - pieces[:, 0]), axis=1)
    sample_area = max(sample_area, area.sum() / (12.0 * limit))          # never draw more than 12 x limit points
    count = np.maximum(1, np.ceil(area / sample_area)).astype(int)
    index = np.repeat(np.arange(len(pieces)), count)
    rng = np.random.default_rng(len(pieces))                           # the same samples on every run
    root = np.sqrt(rng.random(len(index)))
    second = rng.random(len(index))
    points = ((1.0 - root)[:, None] * pieces[index, 0] + (root * (1.0 - second))[:, None] * pieces[index, 1]
              + (root * second)[:, None] * pieces[index, 2])
    weights = (area / count)[index]
    keep = np.all(points >= low, axis=1) & np.all(points <= high, axis=1)
    points, normals, weights = points[keep], normal[parents[index[keep]]], weights[keep]
    if len(points) > limit:
        chosen = rng.choice(len(points), limit, replace=False)
        weights = weights[chosen] * (len(points) / limit)
        points, normals = points[chosen], normals[chosen]
    return points, normals, weights


def closest_points(p, a, b, c):
    """Closest point of triangle (a, b, c) to p, row by row (Ericson, Real-Time Collision Detection)."""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
    bp = p - b
    d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
    cp = p - c
    d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
    vc, vb, va = d1 * d4 - d3 * d2, d5 * d2 - d1 * d6, d3 * d6 - d5 * d4
    out = np.empty_like(p)
    done = np.zeros(len(p), bool)
    with np.errstate(divide="ignore", invalid="ignore"):
        m = (d1 <= 0) & (d2 <= 0)
        out[m], done = a[m], done | m
        m = ~done & (d3 >= 0) & (d4 <= d3)
        out[m], done = b[m], done | m
        m = ~done & (vc <= 0) & (d1 >= 0) & (d3 <= 0)
        out[m] = a[m] + (d1[m] / (d1[m] - d3[m]))[:, None] * ab[m]
        done |= m
        m = ~done & (d6 >= 0) & (d5 <= d6)
        out[m], done = c[m], done | m
        m = ~done & (vb <= 0) & (d2 >= 0) & (d6 <= 0)
        out[m] = a[m] + (d2[m] / (d2[m] - d6[m]))[:, None] * ac[m]
        done |= m
        m = ~done & (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0)
        out[m] = b[m] + ((d4[m] - d3[m]) / ((d4[m] - d3[m]) + (d5[m] - d6[m])))[:, None] * (c[m] - b[m])
        done |= m
        m = ~done
        denominator = va[m] + vb[m] + vc[m]
        out[m] = a[m] + ab[m] * (vb[m] / denominator)[:, None] + ac[m] * (vc[m] / denominator)[:, None]
    return out


def region(part, low, high):
    """Triangles of a part that reach into the box low..high."""
    inside = np.all(part["tri_max"] >= low, axis=1) & np.all(part["tri_min"] <= high, axis=1)
    return part["tri"][inside], part["normal"][inside], part["area"][inside]


def samples_against(a, b, spacing=SAMPLE, neighbours=24):
    """Surface samples of part a near part b: (points, normals of a, areas, signed distance to b's surface,
    facing).  facing is True where the nearest facet of b looks back at the sample (the normals oppose each
    other): only there does b stand in the way of a.  The side of a flange that ends on a membrane, or the wall
    of a part beside the face it sits on, is near the mate too, but nothing blocks a move along its normal."""
    low = np.maximum(a["box_min"], b["box_min"]) - CLEARANCE - 0.05
    high = np.minimum(a["box_max"], b["box_max"]) + CLEARANCE + 0.05
    if np.any(high < low):
        return None
    tri_a, normal_a, _ = region(a, low, high)
    tri_b, normal_b, _ = region(b, low - 1.0, high + 1.0)
    if len(tri_a) == 0 or len(tri_b) == 0:
        return None
    points, normals, areas = sample_surface(tri_a, normal_a, low, high, 0.5 * spacing * spacing, MAX_SAMPLES)
    if len(points) == 0:
        return None
    # the other part: pieces small enough that every point within CLEARANCE of a piece is near its centroid
    piece = max(PIECE, float(np.max(high - low)) / 400.0)
    pieces_b, parent_b = bisect(tri_b, piece, low - 1.0, high + 1.0)
    if len(pieces_b) == 0:
        return None
    tree = cKDTree(pieces_b.mean(axis=1))
    k = min(neighbours, len(pieces_b))
    nearest_distance, nearest = tree.query(points, k=k, distance_upper_bound=CLEARANCE + 1.5 * piece + 0.05)
    if k == 1:
        nearest_distance, nearest = nearest_distance[:, None], nearest[:, None]
    best = np.full(len(points), np.inf)
    signed = np.full(len(points), np.inf)
    facing = np.zeros(len(points), bool)
    for column in range(k):
        valid = np.isfinite(nearest_distance[:, column])
        if not valid.any():
            continue
        triangles = parent_b[nearest[valid, column]]
        closest = closest_points(points[valid], tri_b[triangles, 0], tri_b[triangles, 1], tri_b[triangles, 2])
        offset = points[valid] - closest
        distance = np.linalg.norm(offset, axis=1)
        side = np.einsum("ij,ij->i", offset, normal_b[triangles])
        # "inside the mate" only where the closest point lies within a facet, i.e. the offset is along its normal:
        # at an edge or a corner (a pin standing out of its hole) the sign of the normal says nothing
        within = (side < 0.0) & (np.abs(side) > 0.98 * distance)
        index = np.nonzero(valid)[0]
        better = distance < best[index]
        best[index[better]] = distance[better]
        signed[index[better]] = np.where(within[better], -distance[better], distance[better])
        opposed = np.einsum("ij,ij->i", normals[valid], normal_b[triangles]) < FACING_COSINE
        facing[index[better]] = opposed[better]
    return points, normals, areas, signed, facing


def pair_contacts(parts, progress=False):
    """All pairs that come close: per direction (a on b) the areas of contact, clearance and interference."""
    order = np.argsort([p["box_min"][0] for p in parts])
    pairs = {}
    contacts = {i: [] for i in range(len(parts))}
    for position, i in enumerate(order):
        a = parts[i]
        if progress and position % 20 == 0:
            print(f"  {position}/{len(order)} parts, {len(pairs)} mating directions", file=sys.stderr, flush=True)
        for j in order[position + 1:]:
            b = parts[j]
            if b["box_min"][0] > a["box_max"][0] + MARGIN:
                break
            if np.any(a["box_min"] > b["box_max"] + MARGIN) or np.any(b["box_min"] > a["box_max"] + MARGIN):
                continue
            for first, second in ((i, j), (j, i)):
                result = samples_against(parts[first], parts[second])
                if result is None:
                    continue
                points, normals, areas, signed, facing = result
                touching = (np.abs(signed) <= CONTACT) & facing
                guiding = (signed > CONTACT) & (signed <= CLEARANCE) & facing
                inside = (signed < -CONTACT) & np.isfinite(signed)
                if not (touching.any() or guiding.any() or inside.any()):
                    continue
                pairs[(first, second)] = {"contact": float(areas[touching].sum()), "clearance": float(areas[guiding].sum()),
                                          "interference": float(areas[inside].sum()),
                                          "depth": float(-signed[inside].min()) if inside.any() else 0.0}
                used = touching | guiding | inside
                contacts[first].append({"mate": second, "points": points[used], "normals": normals[used],
                                        "areas": areas[used],
                                        "kind": np.where(inside[used], 2, np.where(touching[used], 0, 1))})
    return pairs, contacts


def directions_for(part):
    base = []
    for x in (-1, 0, 1):
        for y in (-1, 0, 1):
            for z in (-1, 0, 1):
                if (x, y, z) != (0, 0, 0):
                    base.append((x, y, z))
    out = [np.array(v, float) / np.linalg.norm(v) for v in base]
    centres = part["tri"].mean(axis=1)
    weights = part["area"] / part["area"].sum()
    mean = (centres * weights[:, None]).sum(axis=0)
    covariance = ((centres - mean) * weights[:, None]).T @ (centres - mean)
    _, vectors = np.linalg.eigh(covariance)
    for column in range(3):
        out += [vectors[:, column], -vectors[:, column]]
    return out


def describe(direction):
    names = (("+x (forward)", "-x (aft)"), ("+y (left)", "-y (right)"), ("+z (up)", "-z (down)"))
    major = int(np.argmax(np.abs(direction)))
    if abs(direction[major]) > 0.985:
        return names[major][0 if direction[major] > 0 else 1]
    return "(" + ", ".join(f"{v:+.2f}" for v in direction) + ")"


def free_directions(part, contact_list):
    """Directions in which no mate blocks the part."""
    if not contact_list:
        return []
    normals = np.concatenate([c["normals"] for c in contact_list])
    areas = np.concatenate([c["areas"] for c in contact_list])
    free = []
    for direction in directions_for(part):
        blocking = areas[(normals @ direction) > BLOCK_COSINE].sum()
        if blocking < BLOCK_AREA:
            free.append(direction)
    merged = []
    for direction in free:                                     # one representative per bundle of close directions
        if not any(float(direction @ other) > 0.9 for other in merged):
            merged.append(direction)
    return merged


def save_contacts(folder, contacts):
    """The contact samples of every part against every mate (for the rigid-group test): contacts.npz."""
    index, points, normals, areas, kinds = [], [], [], [], []
    start = 0
    for part_index, entries in contacts.items():
        for entry in entries:
            count = len(entry["points"])
            if not count:
                continue
            index.append((part_index, entry["mate"], start, start + count))
            points.append(entry["points"])
            normals.append(entry["normals"])
            areas.append(entry["areas"])
            kinds.append(entry["kind"])
            start += count
    if not index:
        return
    np.savez_compressed(os.path.join(folder, "contacts.npz"), index=np.array(index, np.int64),
                        points=np.concatenate(points).astype(np.float32), normals=np.concatenate(normals).astype(np.float32),
                        areas=np.concatenate(areas).astype(np.float32), kind=np.concatenate(kinds).astype(np.uint8))


def measure(folder, progress=False):
    """Geometry only: per pair the contact, clearance and interference areas, per part its open directions."""
    parts = load_parts(folder)
    pairs, contacts = pair_contacts(parts, progress=progress)
    save_contacts(folder, contacts)
    measured = {"parts": [], "pairs": []}
    for i, part in enumerate(parts):
        free = free_directions(part, contacts[i])
        measured["parts"].append({"key": part["key"], "free": [[round(float(v), 4) for v in d] for d in free]})
    done = set()
    for (first, second) in pairs:
        if (second, first) in done:
            continue
        done.add((first, second))
        forward, backward = pairs.get((first, second), {}), pairs.get((second, first), {})
        measured["pairs"].append({
            "a": parts[min(first, second)]["key"], "b": parts[max(first, second)]["key"],
            "contact": round(max(forward.get("contact", 0.0), backward.get("contact", 0.0)), 3),
            "clearance": round(max(forward.get("clearance", 0.0), backward.get("clearance", 0.0)), 3),
            "interference": round(max(forward.get("interference", 0.0), backward.get("interference", 0.0)), 3),
            "depth": round(max(forward.get("depth", 0.0), backward.get("depth", 0.0)), 3)})
    with open(os.path.join(folder, "measured.json"), "w") as handle:
        json.dump(measured, handle, indent=1)
    return measured


def joint_of(part, mate, pair):
    """How the joint of two parts is held where the shapes alone do not close it ('' = nothing declared)."""
    text_a = " ".join(part.get(field, "") for field in ("key", "label", "notes", "material", "process")).lower()
    text_b = " ".join(mate.get(field, "") for field in ("key", "label", "notes", "material", "process")).lower()
    for needle_a, needle_b, minimum, how in JOINTS:
        for one, other in ((text_a, text_b), (text_b, text_a)):
            if needle_a in one and needle_b in other and pair[minimum[0]] >= minimum[1]:
                return how
    return ""


def twist_blocked(points, normals, areas, kinds, origin, axis):
    """Contact area x lever arm [mm3] that stands in the way of turning about `axis` through `origin`, in the
    positive sense.  A sample blocks when the part's surface there moves into the mate (the part's outward normal
    is within ~78 deg of its velocity); samples that already lie inside the mate (threads, press fits) block both
    ways."""
    arm = points - origin
    velocity = np.cross(axis, arm)
    speed = np.linalg.norm(velocity, axis=1)
    moving = speed > 1.0e-6
    cosine = np.zeros(len(points))
    cosine[moving] = np.einsum("ij,ij->i", velocity[moving], normals[moving]) / speed[moving]
    blocking = (cosine > BLOCK_COSINE) | ((kinds == 2) & (np.abs(cosine) > BLOCK_COSINE))
    return float((areas[blocking] * speed[blocking]).sum())


def patch_axes(points, normals, areas):
    """Candidate axes of one contact patch: its middle, and the directions of its normal distribution (the axis
    of a cylindrical fit is the direction no normal points along; a flat seat can spin about its normal)."""
    weight = areas / areas.sum()
    middle = (points * weight[:, None]).sum(axis=0)
    spread = (normals * weight[:, None]).T @ normals
    _, vectors = np.linalg.eigh(spread)
    return middle, [vectors[:, 0], vectors[:, 2]]


def revolution_about(tri, normal, area, origin, axis):
    """Area-weighted mean of |normal . direction of turning|: ~0 for a body of revolution about that axis."""
    arm = tri.mean(axis=1) - origin
    turning = np.cross(axis, arm)
    length = np.linalg.norm(turning, axis=1)
    use = length > 1.0e-3
    if not use.any():
        return 0.0
    along = np.abs(np.einsum("ij,ij->i", turning[use] / length[use][:, None], normal[use]))
    return float((along * area[use]).sum() / area[use].sum())


def is_flexible(part):
    """A cable of the harness: held by its terminations and ties, no rigid body."""
    return part.get("group", "").lower().startswith("wiring") and part["key"].startswith(FLEXIBLE_KEYS)


def rigid_groups(parts, mates):
    """Parts locked to each other by a declared joint form one body: list of sorted index lists.  A cable locks
    nothing: it stays a group of its own."""
    parent = list(range(len(parts)))
    flexible = {i for i, part in enumerate(parts) if is_flexible(part)}

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i, entries in mates.items():
        for j, entry in entries.items():
            if i in flexible or j in flexible:
                continue
            if entry["joint"] and not any(text in entry["joint"] for text in RUNNING_JOINTS):
                parent[find(i)] = find(j)
    groups = {}
    for i in range(len(parts)):
        groups.setdefault(find(i), []).append(i)
    return [sorted(members) for members in groups.values()]


def group_freedoms(folder, parts, mates, progress=False):
    """For every rigid group that is not locked to the gearbox: the rotations and translations that none of its
    contacts with the rest of the assembly blocks."""
    path = os.path.join(folder, "contacts.npz")
    if not os.path.exists(path):
        return None
    with np.load(path) as data:
        index, points, normals, areas, kinds = (data[k] for k in ("index", "points", "normals", "areas", "kind"))
    points, normals, areas = points.astype(np.float64), normals.astype(np.float64), areas.astype(np.float64)
    rows_of = {}
    for part_index, mate, start, end in index:
        rows_of.setdefault(int(part_index), []).append((int(mate), int(start), int(end)))
    ground = {i for i, part in enumerate(parts) if part["key"] in GROUND}
    meshes = {}

    def mesh(i):
        if i not in meshes:
            with np.load(os.path.join(folder, parts[i]["file"])) as data:
                tri = data["points"].astype(np.float64)[data["facets"].astype(np.int64)]
            cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            area = 0.5 * np.linalg.norm(cross, axis=1)
            keep = area > 1.0e-10
            meshes[i] = (tri[keep], cross[keep] / (2.0 * area[keep][:, None]), area[keep])
        return meshes[i]

    found = []
    groups = rigid_groups(parts, mates)
    flexible = {i for i, part in enumerate(parts) if is_flexible(part)}
    for number, members in enumerate(groups):
        member_set = set(members)
        if member_set & ground or member_set <= flexible:
            continue
        patches = []                                        # (mate, rows) of the group's contacts with the rest
        on_cables = False
        for i in members:
            for mate, start, end in rows_of.get(i, []):
                if mate in flexible:
                    on_cables = True                        # a cable carries, it does not block
                elif mate not in member_set:
                    patches.append((mate, slice(start, end)))
        if not patches:
            found.append({"members": members, "rotations": [], "translations": [], "external": 0.0, "isolated": True,
                          "on_cables": on_cables})
            continue
        selection = np.concatenate([np.arange(s.start, s.stop) for _, s in patches])
        p, n, a, k = points[selection], normals[selection], areas[selection], kinds[selection]
        translations = []
        for direction in directions_for_points(p, a):
            blocking = a[((n @ direction) > BLOCK_COSINE) | ((k == 2) & (np.abs(n @ direction) > BLOCK_COSINE))].sum()
            if blocking < BLOCK_AREA and not any(float(direction @ other) > 0.9 for other in translations):
                translations.append(direction)
        origins = [(p * (a / a.sum())[:, None]).sum(axis=0)]
        axes = [np.array(v, float) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
        by_mate = {}
        for mate, rows in patches:
            by_mate.setdefault(mate, []).append(np.arange(rows.start, rows.stop))
        for mate, row_lists in by_mate.items():
            rows = np.concatenate(row_lists)
            if areas[rows].sum() < HOLD_AREA:
                continue
            middle, directions = patch_axes(points[rows], normals[rows], areas[rows])
            origins.append(middle)
            axes += directions
        rotations = []
        for origin in origins:
            for axis in axes:
                for sense in (1.0, -1.0):
                    if twist_blocked(p, n, a, k, origin, sense * axis) >= ROTATION_BLOCK:
                        continue
                    # a body of revolution turning about itself is no freedom worth reporting
                    spin = max(revolution_about(*mesh(i), origin, axis) for i in members)
                    if spin < REVOLUTION:
                        continue
                    if any(abs(float(axis @ r["axis"])) > 0.95 and
                           np.linalg.norm(np.cross(axis, origin - r["origin"])) < 1.0 for r in rotations):
                        continue
                    rotations.append({"origin": origin, "axis": axis, "sense": sense})
        found.append({"members": members, "rotations": rotations, "translations": translations,
                      "external": float(a.sum()), "isolated": False})
        if progress and number % 40 == 0:
            print(f"  rigid groups: {number}/{len(groups)}", file=sys.stderr, flush=True)
    return found


def directions_for_points(points, areas):
    """The 26 lattice directions plus the principal directions of a set of contact points."""
    out = []
    for x in (-1, 0, 1):
        for y in (-1, 0, 1):
            for z in (-1, 0, 1):
                if (x, y, z) != (0, 0, 0):
                    out.append(np.array((x, y, z), float) / np.linalg.norm((x, y, z)))
    weight = areas / areas.sum()
    mean = (points * weight[:, None]).sum(axis=0)
    _, vectors = np.linalg.eigh(((points - mean) * weight[:, None]).T @ (points - mean))
    for column in range(3):
        out += [vectors[:, column], -vectors[:, column]]
    return out


def describe_groups(parts, freedoms):
    """Rows for the report: every rigid group with a freedom, classified."""
    rows = []
    for group in freedoms or []:
        if not group["rotations"] and not group["translations"] and not group["isolated"]:
            continue
        keys = [parts[i]["key"] for i in group["members"]]
        design = next((text for needle, text in TURNING if any(needle in key for key in keys)), "")
        turns = "; ".join(
            f"about ({r['axis'][0]:+.2f}, {r['axis'][1]:+.2f}, {r['axis'][2]:+.2f}) through "
            f"({r['origin'][0]:.1f}, {r['origin'][1]:.1f}, {r['origin'][2]:.1f})" for r in group["rotations"][:4])
        if len(group["rotations"]) > 4:
            turns += f"; ... ({len(group['rotations'])} axes)"
        slides = "; ".join(describe(d) for d in group["translations"][:4])
        carried = next((text for needle, text in CARRIED if any(needle in key for key in keys)), "")
        if group["isolated"] and group.get("on_cables") and carried:
            status, design = "carried by its leads", carried
        elif group["isolated"] and group.get("on_cables"):
            status = "ISOLATED: only cables hold the group"
        elif group["isolated"]:
            status = "ISOLATED: the group touches nothing outside itself"
        elif design:
            status = "turns by design"
        else:
            status = "LOOSE: can " + " and ".join(text for text in ("turn" if turns else "", "slide" if slides else "") if text)
        rows.append({"members": keys, "status": status, "design": design, "turns": turns, "slides": slides})
    return rows


def analyse(folder, progress=False, reuse=False):
    with open(os.path.join(folder, "parts.json")) as handle:
        parts = json.load(handle)
    cache = os.path.join(folder, "measured.json")
    if reuse and os.path.exists(cache) and os.path.getmtime(cache) >= os.path.getmtime(os.path.join(folder, "parts.json")):
        with open(cache) as handle:
            measured = json.load(handle)
    else:
        measured = measure(folder, progress=progress)
    index = {part["key"]: i for i, part in enumerate(parts)}
    free = {entry["key"]: entry["free"] for entry in measured["parts"]}
    mates = {i: {} for i in range(len(parts))}
    for pair in measured["pairs"]:
        i, j = index[pair["a"]], index[pair["b"]]
        joint = joint_of(parts[i], parts[j], pair)
        # a seat (area), or a declared joint: joint_of only returns one where the area its rule asks for is there
        holds = (pair["contact"] >= HOLD_AREA or pair["interference"] >= HOLD_AREA or pair["clearance"] >= 4.0 * HOLD_AREA
                 or bool(joint))
        entry = dict(pair, joint=joint, holds=holds)
        mates[i][j] = entry
        mates[j][i] = entry
    ground = {i for i, p in enumerate(parts) if p["key"] in GROUND}
    reached, frontier = set(ground), list(ground)
    while frontier:
        i = frontier.pop()
        for j, entry in mates[i].items():
            if entry["holds"] and j not in reached:
                reached.add(j)
                frontier.append(j)
    rows, overlaps = [], []
    for i, part in enumerate(parts):
        mate_rows = []
        for j, entry in sorted(mates[i].items()):
            mate_rows.append({"mate": parts[j]["key"], "contact_mm2": round(entry["contact"], 2),
                              "clearance_mm2": round(entry["clearance"], 2), "interference_mm2": round(entry["interference"], 2),
                              "depth_mm": entry["depth"], "joint": entry["joint"]})
            if i < j and entry["interference"] >= HOLD_AREA and entry["depth"] > 0.06 and not entry["joint"]:
                overlaps.append({"a": part["key"], "b": parts[j]["key"], "interference_mm2": round(entry["interference"], 2),
                                 "depth_mm": entry["depth"]})
        joints = sorted({m["joint"] + " (" + m["mate"] + ")" for m in mate_rows if m["joint"]})
        total_contact = sum(m["contact_mm2"] + m["interference_mm2"] for m in mate_rows)
        total_guided = sum(m["clearance_mm2"] for m in mate_rows)
        open_text = "; ".join(describe(np.array(d)) for d in free[part["key"]])
        if is_flexible(part):
            places = sorted(parts[j]["key"] for j, entry in mates[i].items() if entry["holds"])
            free[part["key"]] = []
            if len(places) >= 2:
                status = f"flexible: cable held at {len(places)} places ({', '.join(places[:6])}{' ...' if len(places) > 6 else ''})"
            else:
                status = "LOOSE END: cable held at fewer than two places" + (f" ({places[0]})" if places else "")
        elif not mate_rows:
            status = "FLOATING: touches nothing"
        elif total_contact < HOLD_AREA and total_guided < 4.0 * HOLD_AREA:
            status = "WEAK: line or point contact only"
        elif i not in reached:
            status = "ISLAND: held only by parts that are not held by the gearbox"
        elif not free[part["key"]]:
            status = "held: closed by its mates in every direction"
        elif joints:
            status = "held: open " + open_text + " - closed by the joint"
        else:
            status = "OPEN: " + open_text + " - nothing declared holds it"
        rows.append({"index": i, "key": part["key"], "label": part["label"], "kind": part["kind"], "group": part["group"],
                     "material": part["material"], "moving": part.get("moving", ""), "status": status,
                     "free": free[part["key"]], "joints": joints, "mates": mate_rows})
    groups = describe_groups(parts, group_freedoms(folder, parts, mates, progress=progress))
    return parts, rows, overlaps, groups


def write_report(rows, overlaps, lashed, out_dir, rigid=()):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "mates.json"), "w") as handle:
        json.dump({"parts": rows, "undeclared_overlaps": overlaps, "lashings": lashed, "rigid_groups": list(rigid)},
                  handle, indent=1)
    lines = ["# Mate check of the bird3 airframe", "",
             f"{len(rows)} solids (frame kit, wings and tail, components, mechanism with its hardware); "
             "written by `tools/mate_check.py` from `build/mates/` (FreeCAD: `tools/freecad/check_kit.py`, `export_mates`).", "",
             f"Contact: faces within {CONTACT} mm.  Clearance: {CONTACT}-{CLEARANCE} mm (running and sliding fits).  "
             "Interference: one part inside the other (threads in their pilot holes, press fits, sewn or bonded sleeves).  "
             "Areas in mm2.", ""]
    groups = {}
    for row in rows:
        groups.setdefault(row["status"].split(":")[0], []).append(row)
    lines += ["| result | parts |", "|---|---|"]
    closed = sum(1 for row in groups.get("held", []) if not row["free"])
    lines.append(f"| held, closed by the shapes of its mates in every direction | {closed} |")
    lines.append(f"| held, one direction closed by a declared joint (bond, thread, press fit, clip ...) | {len(groups.get('held', [])) - closed} |")
    lines.append(f"| cables held at two places or more (terminations, ties, straps) | {len(groups.get('flexible', []))} |")
    for name, title in (("OPEN", "open direction, nothing declared"), ("WEAK", "line or point contact only"),
                        ("ISLAND", "held only by parts that are not held"), ("FLOATING", "touches nothing"),
                        ("LOOSE END", "cable held at fewer than two places")):
        lines.append(f"| **{title}** | {len(groups.get(name, []))} |")
    lines.append(f"| undeclared overlaps (pairs) | {len(overlaps)} |")
    lines.append(f"| sail corners lashed within reach of their nock or tab | {sum(1 for l in lashed if l['ok'])} of {len(lashed)} |")
    loose = [group for group in rigid if group["status"].startswith(("LOOSE", "ISOLATED"))]
    designed = [group for group in rigid if group["status"] == "turns by design"]
    carried = [group for group in rigid if group["status"] == "carried by its leads"]
    lines.append(f"| **rigid groups that can still turn or slide (six degrees of freedom)** | {len(loose)} |")
    lines.append(f"| sub-assemblies that turn by design | {len(designed)} |")
    lines.append(f"| parts of the harness carried by their leads | {len(carried)} |")
    lines.append("")
    if rigid:
        lines += ["## Six degrees of freedom: rigid groups", "",
                  "Parts locked to each other by a declared joint move as one body; the body must be stopped by its "
                  f"contacts with the rest.  A rotation counts as blocked when contact area x lever arm facing it reaches "
                  f"{ROTATION_BLOCK:g} mm3.  Bodies of revolution turning about themselves are not listed.", ""]
        if loose:
            lines += ["| group | result | can turn | can slide |", "|---|---|---|---|"]
            for group in loose:
                members = ", ".join(f"`{key}`" for key in group["members"][:8]) + (" ..." if len(group["members"]) > 8 else "")
                lines.append(f"| {members} | **{group['status']}** | {group['turns']} | {group['slides']} |")
            lines.append("")
        else:
            lines += ["No group outside the list below can turn or slide.", ""]
        if designed:
            lines += ["Sub-assemblies that are meant to turn (check that each has exactly the freedom named):", "",
                      "| group | what | free rotation |", "|---|---|---|"]
            for group in designed:
                members = ", ".join(f"`{key}`" for key in group["members"][:5]) + (
                    f" ... ({len(group['members'])} parts)" if len(group["members"]) > 5 else "")
                lines.append(f"| {members} | {group['design']} | {group['turns']} |")
            lines.append("")
        if carried:
            lines += ["Parts of the harness that only their leads carry:", "", "| group | what |", "|---|---|"]
            for group in carried:
                lines.append(f"| {', '.join(f'`{key}`' for key in group['members'])} | {group['design']} |")
            lines.append("")
    if lashed:
        lines += ["## Corners of the sails", "",
                  "Every corner carries a Dacron patch and a 2 mm brass eyelet and is lashed with 0.5 mm braided cord "
                  f"(three turns, knot secured with CA).  Gap = eyelet to the part it is lashed to; reach {LASHING_REACH:g} mm.", "",
                  "| eyelet | lashed to | gap mm | |", "|---|---|---|---|"]
        for entry in lashed:
            gap = "-" if entry["gap_mm"] is None else f"{entry['gap_mm']:g}"
            lines.append(f"| `{entry['eyelet']}` | `{entry['anchor']}` | {gap} | {'ok' if entry['ok'] else '**NOT WITHIN REACH**'} |")
        lines.append("")
    for name, title in (("FLOATING", "Parts that touch nothing"), ("WEAK", "Parts with line or point contact only"),
                        ("LOOSE END", "Cables held at fewer than two places"),
                        ("ISLAND", "Parts held only by parts that are not held themselves"),
                        ("OPEN", "Parts with a direction that neither a mate nor a declared joint closes")):
        if groups.get(name):
            lines += [f"## {title}", "", "| part | what | result | mates (contact / clearance / interference) |", "|---|---|---|---|"]
            for row in groups[name]:
                mates = ", ".join(f"{m['mate']} ({m['contact_mm2']:g} / {m['clearance_mm2']:g} / {m['interference_mm2']:g})"
                                  for m in row["mates"])
                lines.append(f"| `{row['key']}` | {row['label'][:60]} | {row['status']} | {mates} |")
            lines.append("")
    if overlaps:
        lines += ["## Overlaps that no joint explains", "", "| part | part | area inside | depth mm |", "|---|---|---|---|"]
        for overlap in overlaps:
            lines.append(f"| `{overlap['a']}` | `{overlap['b']}` | {overlap['interference_mm2']:g} | {overlap['depth_mm']:g} |")
        lines.append("")
    lines += ["## Every part and what holds it", "",
              "| part | what | result | joints | mates (contact / clearance / interference) |", "|---|---|---|---|---|"]
    for row in rows:
        mates = "; ".join(f"{m['mate']} {m['contact_mm2']:g}/{m['clearance_mm2']:g}/{m['interference_mm2']:g}" for m in row["mates"])
        lines.append(f"| `{row['key']}` | {row['label'][:60]} | {row['status']} | {'; '.join(row['joints'])} | {mates} |")
    with open(os.path.join(out_dir, "mate_report.md"), "w", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--meshes", default=os.path.join(ROOT, "build", "mates"))
    parser.add_argument("--out", default=os.path.join(ROOT, "results", "mates"))
    parser.add_argument("--reuse", action="store_true", help="use the measured contacts of the last run (new joint rules only)")
    parser.add_argument("--part", default="", help="print the mates of the parts whose key contains this text")
    args = parser.parse_args()
    parts, rows, overlaps, rigid = analyse(args.meshes, progress=True, reuse=args.reuse)
    lashed = lashings(args.meshes, parts)
    write_report(rows, overlaps, lashed, args.out, rigid)
    summary = {}
    for row in rows:
        name = row["status"].split(":")[0] if row["status"].split(":")[0] != "held" else ("closed" if not row["free"] else "joint")
        name = "cables_held" if name == "flexible" else name
        summary[name] = summary.get(name, 0) + 1
    summary["undeclared_overlaps"] = len(overlaps)
    summary["corners_lashed"] = f"{sum(1 for l in lashed if l['ok'])}/{len(lashed)}"
    summary["loose_groups"] = sum(1 for group in rigid if group["status"].startswith(("LOOSE", "ISOLATED")))
    summary["turning_by_design"] = sum(1 for group in rigid if group["status"] == "turns by design")
    print(json.dumps(summary))
    for group in rigid:
        if group["status"].startswith(("LOOSE", "ISOLATED")):
            print(f"{group['status']}: {', '.join(group['members'][:6])}{' ...' if len(group['members']) > 6 else ''}"
                  f"\n      turns: {group['turns']}\n      slides: {group['slides']}")
    for entry in lashed:
        if not entry["ok"]:
            print(f"corner not lashed within reach: {entry['eyelet']} -> {entry['anchor']} ({entry['gap_mm']} mm)")
    for row in rows:
        if (args.part and args.part.lower() in row["key"].lower()) or (
                not args.part and not row["status"].startswith(("held", "flexible"))):
            print(f"{row['key']:30s} {row['status']}")
            for mate in row["mates"]:
                print(f"      {mate['mate']:30s} contact {mate['contact_mm2']:8.2f}  clearance {mate['clearance_mm2']:8.2f}  "
                      f"interference {mate['interference_mm2']:8.2f} (depth {mate['depth_mm']:.3f})  {mate['joint']}")
    for overlap in overlaps:
        print(f"overlap  {overlap['a']:28s} {overlap['b']:28s} {overlap['interference_mm2']:8.2f} mm2, depth {overlap['depth_mm']:.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
