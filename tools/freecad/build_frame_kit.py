# FreeCAD macro: build the bird3 frame kit in cad/bird3_airframe.FCStd from results/generative/frame_kit/frame_kit.json
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/build_frame_kit.py").read())
#     build_kit(App.getDocument("bird3_airframe"))
#
# Every part is a separate, manufacturable object in the group "FrameKit" (layout frame, mm), with the properties
# Material, Process, Supplier_or_stock and Notes (property group "Manufacturing") that the BOM export reads:
#
#   boom rods          pultruded carbon rod, cut to length (cut list in results/generative/frame_kit/report.md)
#   boom connectors    PA12 (MJF/SLS) nodes with glued sockets (bore = rod + 0.2 mm, wall 1.5 mm, depth max(6, 3 d)):
#                      RB_T bolted to the rear bulkhead, AN_L/AN_R bolted under the torsion-bar anchor (tapped M2),
#                      the tail hub with the tail axle bore, and free nodes.  The sockets of a node are one blended
#                      body (tools/freecad/node_blend.py): rods closer than 45 degrees share a twin / triple socket
#                      (their convex hull, no slit between the sleeves), every other re-entrant crease carries a
#                      rolling-ball fillet (1.2 mm where it fits), and so do the creases where the sockets leave a
#                      flange (0.8 mm).  Every bore has a 1 mm bleed hole at its floor: air and surplus adhesive
#                      leave there when the rod is pushed in, and the powder comes out of the blind hole
#   servo tray         PA12: 4 mm flange on the rear bulkhead (2 x M2 x 10 into the gearbox standoffs), plate with the
#                      pockets of two Hitec HS-55 (tools/freecad/hitec_hs55.py: lugs on the plate, 28.6 mm hole
#                      pitch), screw bosses under the pilots, side rails with cable-tie windows, boom sockets at
#                      its rear corners (ST_L / ST_R)
#   avionics tray      1.0 mm CFRP plate (CNC): battery strapped underneath on a 3 mm EVA pad, ESC and receiver in
#                      snap clips, BEC on foam tape, flight controller on M3 nylon standoffs with grommets
#   tray brackets      PA12: two on the front bulkhead, one on the mid bulkhead.  Nothing sits on a plane with one
#                      screw only: every flange has a 1 mm rim that nests the lobe of the bulkhead it is screwed
#                      to ("ear nest"), every foot and clip with a single screw has a printed 2 mm pin in a
#                      routed hole of the tray (TRAY_PINS)
#   GPS cradle         on the X hub of the front arch (connector HG): plate with a rim round the board of the
#                      module, a notch for its connector and two slots for a cable tie
#   components         Battery, ESC, BEC, Receiver, GPS, ServoL, ServoR and the flight controller are the bought
#                      parts as shapes (tools/freecad/avionics.py, hitec_hs55.py), placed from the sheet "Layout";
#                      build_kit writes their sizes and positions into the sheet, sizes the pad, the straps, the
#                      clips, the cradle and the servo pockets from them, and writes the points where their wires
#                      leave (results/generative/frame_kit/ports.json) for tools/freecad/build_wiring.py
#   fasteners          M2 button-head screws into M2 x 3 heat-set inserts (3.2 mm holes; every insert is a part,
#                      "KitInsert...") or tapped holes; M3 nylon screws and standoffs; velcro straps
#   tail pushrods      the servo tray carries the bridge that holds the front ends of the two pushrod guide tubes
#                      (3 x 0.5 mm aluminium, routed by tools/route_tail_pushrods.py); the servo arms are single
#                      arms with the hole 7.1 mm from the output axis (ratio to the 10 mm elevon horns: +-45 deg servo
#                      = +-30 deg elevon); the tail hub holds the 2 mm steel elevon axle (press fit, bore 2.0 mm).
#                      The rest of the control system is in tools/freecad/build_wings_tail.py.
#
# Re-run after re-running tools/frame_kit.py; it replaces the objects it made before (group FrameKit).
import hashlib
import json
import math
import os
import sys

import FreeCAD as App
import Part

ROOT = "D:/vector/ornithopter-v4/ornithopter-v3"
if ROOT + "/tools/freecad" not in sys.path:
    sys.path.insert(0, ROOT + "/tools/freecad")
import avionics  # noqa: E402
import hitec_hs55 as hs55  # noqa: E402
import node_blend  # noqa: E402

V = App.Vector

GAP = 0.1                 # glue gap (radial)
WALL = 1.5                # printed sleeve wall
INSERT_HOLE = 3.2         # M2 x 3 heat-set insert
INSERT_DEPTH = 3.4
INSERT_LEN = 3.0
INSERTS = []              # (owner, point on the face, axis into the part) of every insert, filled while the parts are built
CLEAR_M2 = 2.2
TAP_M2 = 1.6

TRAY_Z0, TRAY_T = -19.0, 1.0
TRAY_TOP = TRAY_Z0 + TRAY_T          # -18.0
PAD_T = 3.0
BATTERY_TOP = TRAY_Z0 - PAD_T        # -22
# Bought components, length x width x height [mm] (x, y, z in the layout frame) of the product named: shapes in
# tools/freecad/avionics.py and hitec_hs55.py, masses in tools/make_bird3_airframes.py (COMPONENTS).
COMPONENT_BOXES = {
    "bat": avionics.BATTERY_SIZE,    # Gens ace 3S 1300 mAh 25C soft case (108 g)
    "esc": avionics.ESC_SIZE,        # Hobbywing XRotor Micro 20A BLHeli, 20 A / 30 A, no BEC (7 g with leads)
    "bec": avionics.BEC_SIZE,        # Matek Micro BEC 6-30 V to 5 V, 1.5 A (1 g): the servo supply
    "rx": avionics.RX_SIZE,          # RadioMaster RP1 V2 ExpressLRS nano receiver (2.2 g with antenna)
    "gps": avionics.GPS_SIZE,        # generic M10 GPS + compass, size of the GEPRC GEP-M10 (7.8 g)
    "servo": (hs55.CASE_L, hs55.CASE_W, hs55.TOWER_H),      # Hitec HS-55 (8 g)
}
BATTERY_L, BATTERY_W, BATTERY_H = COMPONENT_BOXES["bat"]
# 10 mm velcro straps.  The front one lies between the two pairs of standoffs of the flight controller (x 112.75
# and 143.25), as far aft as they allow: with the head on the nose the pack sits further aft, and a camera on the
# ears of the knees moves it aft again, 0.91 mm per gram (no camera: x 93.2; 5.7 g: x 88, the rear end of the
# slide; docs/head_camera.md).
STRAPS = ((70.0, 80.0), (116.0, 126.0))
STRAP_ON_PACK = 8.0      # of the 10 mm of the front strap at least this much lies on the pack
# The pack slides on the pad to trim the centre of gravity.  Forward it stays under the whole rear strap; aft its
# front end may lie 2 mm inside the front strap (the strap still holds it, and in a hard landing the pack is
# pushed forward, further under the strap).  Checked at both ends and in between: build_wiring.slide_check.
BATTERY_SLIDE = (STRAPS[1][0] + STRAP_ON_PACK - BATTERY_L / 2.0, STRAPS[0][0] + BATTERY_L / 2.0)        # 88.0 .. 106.0
STRAP_T = 1.2
# The discharge leads of the pack (14 AWG, about 120 mm) leave its front face, turn back and run aft along its
# left side, one above the other, under both straps: they move with the pack when it slides, and only the thin
# leads of the ESC have to follow.  On that side the straps go round the edge of the tray instead of a slot.
LEAD_D = avionics.WIRE[avionics.BATTERY_LEAD_AWG][0]
LEAD_SIDE = 1.0                                  # +1: the leads lie on the left (+y) side of the pack
FC_X = 128.0
FC_HOLES = [(FC_X + dx, dy) for dx in (-15.25, 15.25) for dy in (-15.25, 15.25)]
FC_STANDOFF = 8.0                    # 8 mm: the servo plugs on the rear headers clear the motor leads on the ESC
FC_BOARD_Z = TRAY_TOP + FC_STANDOFF + 1.0   # board bottom (on the lower grommet)
CLIP_FLOOR = TRAY_TOP + 1.2                 # ESC and receiver lie on the 1.2 mm base of their clips
ESC_CLIP_X = (81.0, 114.5)                  # base of the ESC clip
ESC_X = 97.75                               # ESC centre: between the two screw bosses of its clip
# BEC on foam tape on the free rear left of the tray, its row of four pads forward: 1.5 mm behind the rear strap,
# 3 mm from the foot of the mid bracket and from the edge of the tray, 2.4 mm under the lower edge of the mid
# bulkhead.  The input pair goes forward over the strap to the battery pads at the rear of the ESC (25 mm), the
# output pair along the left edge of the tray to the servo-rail pads of the flight controller.  (Beside the ESC,
# where it was, it overlapped the foot of the front-left tray bracket: FAILURES.md 56.)
BEC_XY = (60.5, 13.0)
BEC_TAPE = 1.0
RX_CLIP_X = (145.0, 163.5)
RX_X = 152.5
RX_COAX_GAP = (156.4, 159.6, -1.0)   # the right wall of the receiver clip is left out here: the coax of the antenna
ANCHOR_BOLT_Y = 8.0
PUSHROD_Z = 16.5                     # wire height: servo arm connector cross hole = elevon horn hole
SERVO_ARM_R = 7.1                    # servo arm hole radius (elevon horn 10 mm: +-45 deg servo -> +-30 deg elevon)
SERVO_AXIS_X = 25.5                  # output axes of the servos at (25.5, +-7.2); the lead end of the case faces forward
SERVO_Y = 7.2
SERVO_PLATE_TOP = 2.5                # the lugs rest on the servo tray here; the crank journal ends and their
#                                      bearings (z >= 5.9 at x >= 38.5) stay clear of the lugs and the screw heads
TRAY_SCREWS = {                      # M2 from below the tray into inserts of the parts on top
    "bracket_front_L": (88.0, 15.0), "bracket_front_R": (88.0, -15.0), "bracket_mid": (63.5, 0.0),
    "esc_clip_rear": (83.0, 0.0), "esc_clip_front": (112.5, 0.0), "rx_clip": (161.75, 0.0),
    "tray_edge_L": (151.0, 18.8), "tray_edge_R": (151.0, -18.8),
}
# A foot or clip held by ONE screw also has a printed pin (2.0 x 1.0 mm, the thickness of the tray) in a routed
# 2.1 mm hole: the pin locates the part and takes the shear, the screw only clamps.  (The ESC clip has two screws.)
TRAY_PINS = {
    "bracket_front_L": (85.5, 11.5), "bracket_front_R": (85.5, -11.5), "bracket_mid": (60.0, 3.0),
    "rx_clip": (147.0, 0.0), "tray_edge_L": (155.5, 18.8), "tray_edge_R": (155.5, -18.8),
}
PIN_D, PIN_HOLE = 2.0, 2.1
FOOT_OUT = 17.5                      # outer edge of the front bracket feet (the tray edge is at 21)
EAR_NEST = 1.0                       # depth of the rim that nests a bulkhead lobe in a bracket flange
EAR_CLEAR = 0.15
# Cable-tie points of the harness on the tray (tools/freecad/build_wiring.py): a pair of 3.0 x 1.4 mm slots, the
# tie goes through both and over the wires.  Only where the underside of the tray is free (behind the battery
# pad, or within 3.5 mm of the edge): (x, y of the middle, "x" or "y" = direction the wires run in).
TIE_SLOT = (3.0, 1.4)
TRAY_TIES = {
    "power_leads": (54.6, -13.0, "x"),          # the two ESC leads where they come up over the edge of the tray
    "loom_1": (86.0, -18.2, "edge"),            # the lead flight controller - ESC along the right edge
    "loom_2": (104.0, -18.2, "edge"),
    "loom_3": (86.0, 18.2, "edge"),             # the output pair of the BEC along the left edge (mirror images)
    "loom_4": (104.0, 18.2, "edge"),
}
MOUNT_REPORT = {}                    # what build_kit found while fitting the ear nests


# ----------------------------------------------------------------------------------------------- helpers


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(p, axis, r, length):
    a = V(*axis)
    a.normalize()
    return Part.makeCylinder(r, length, V(*p), a)


def tube(p, axis, r_out, r_in, length):
    return cyl(p, axis, r_out, length).cut(cyl(p, axis, r_in, length))


def insert_hole(owner, p, axis, extra=0.1):
    """Hole for an M2 x 3 heat-set insert; p lies 0.1 mm outside the face it is melted in from.  The insert is
    remembered in INSERTS so that build_kit adds it as a part: a screw must end in something."""
    a = V(*axis)
    a.normalize()
    INSERTS.append((owner, V(*p) + a * 0.1, a))
    return cyl(p, axis, INSERT_HOLE / 2.0, INSERT_DEPTH + extra)


def insert_shape(face_point, axis):
    """Knurled brass insert as a plain sleeve: 3.2 mm outside (the hole), M2 inside, flush with the face."""
    return Part.makeCylinder(INSERT_HOLE / 2.0, INSERT_LEN, face_point, axis).cut(
        Part.makeCylinder(1.0, INSERT_LEN, face_point, axis))


def fuse_all(shapes):
    result = shapes[0]
    if len(shapes) > 1:
        result = result.multiFuse(shapes[1:])
    return result.removeSplitter()


def screw(p, axis, length, head_d=3.5, head_h=1.3, d=2.0):
    """Button-head screw: the head bears at p, the shank runs along axis (into the parts)."""
    a = V(*axis)
    a.normalize()
    head = Part.makeCylinder(head_d / 2.0, head_h, V(*p) - a * head_h, a)
    return head.fuse(Part.makeCylinder(d / 2.0, length, V(*p), a))


BLEED_D = 1.0             # bleed hole at the floor of every socket (air, surplus adhesive, powder)
JUNCTION_RADII = (0.8, 0.6, 0.4)      # fillets where the sockets leave a flange or a block
JUNCTION_MOST = 14                    # ... tried on parts with no more junction creases than this
SOCKET_REPORT = {}        # connector name -> report of node_blend.blended_node (+ "junction", "bleed")


NODE_CACHE = ROOT + "/build/kit_cache"
BALL_EXTRAS = (0.0, 0.6, 0.9, 0.3, 1.2)   # the ball on a node, grown until its fillets come out clean


def sockets(c, ball_extras=BALL_EXTRAS):
    """Blended socket body (to fuse), bores (to cut), largest sleeve radius and the bleed-hole data
    [(point on the bore axis, rod direction, sleeve radius)] of one connector's rods.  A node on the right-hand
    side is the mirror image of its left-hand twin (built once, kept in build/kit_cache)."""
    p = V(*c["xyz"])
    if not c["directions"]:
        return [], [], 0.0, []
    sleeves = [(V(*e), d / 2.0 + GAP + WALL, s0 + depth)
               for e, d, s0, depth in zip(c["directions"], c["rod_diameter"], c["socket_start"], c["socket_depth"])]
    if p.y < -1.0e-6:
        twin = [(V(e.x, -e.y, e.z), r, length) for e, r, length in sleeves]
        body, report = node_blend.cached_node(V(p.x, -p.y, p.z), twin, NODE_CACHE, ball_extras)
        body = body.mirror(V(0, 0, 0), V(0, 1, 0))
    else:
        body, report = node_blend.cached_node(p, sleeves, NODE_CACHE, ball_extras)
    SOCKET_REPORT[c["name"]] = report
    bores, bleeds = [], []
    for (e, r_out, _), d, s0, length in zip(sleeves, c["rod_diameter"], c["socket_start"], report["lengths"]):
        bores.append(Part.makeCylinder(d / 2.0 + GAP, length - s0 + 0.05, p + e * s0, e))
        bleeds.append((p + e * (s0 + BLEED_D / 2.0), e, r_out, p, length))
    return [body], bores, max(s[1] for s in sleeves), bleeds


def sound(shape, least_volume=0.0):
    return shape is not None and shape.isValid() and len(shape.Solids) == 1 and shape.Volume > least_volume


def cut_checked(shape, cutter):
    """shape minus cutter, or None when the kernel returns something that is not the difference (an empty or
    invalid result, or a volume that does not fit)."""
    try:
        result = shape.cut(cutter)
        removed = shape.common(cutter).Volume
    except Exception:
        return None
    if sound(result) and abs((shape.Volume - result.Volume) - removed) <= 0.02 * max(removed, 0.5):
        return result
    return None


def cut_all(shape, holes, name):
    """Cut the holes one by one (a fused set of coaxial bores can fail silently); a cut that fails is tried again
    with the cutter moved by a hundredth of a millimetre, and reported if it still fails."""
    failed = 0
    for hole in holes:
        result = cut_checked(shape, hole)
        if result is None:
            for nudge in (V(0.01, 0.007, 0.004), V(-0.008, 0.01, -0.006)):
                result = cut_checked(shape, hole.translated(nudge))
                if result is not None:
                    break
        if result is None:
            failed += 1
        else:
            shape = result
    if failed:
        SOCKET_REPORT.setdefault(name, {})["holes_failed"] = failed
    return shape


def junction_fillets(shape, bodies, mount, name, budget=12.0):
    """Round the creases where the socket bodies leave the rest of the part (flange, block, plate): the edges
    that lie on the surface of a socket body AND on the surface of the mount.  The inner corners of the mounting
    features themselves stay sharp (they mate with other parts).  The result is kept only if it is a sound solid."""
    if not bodies or mount is None:
        return shape
    body_shells = [shell for body in bodies for shell in body.Shells]
    mount_shells = list(mount.Shells)

    def on_both(edge):
        vertex = Part.Vertex(edge.valueAt(0.5 * (edge.FirstParameter + edge.LastParameter)))
        if min(shell.distToShape(vertex)[0] for shell in body_shells) > 2.0e-3:
            return False
        return min(shell.distToShape(vertex)[0] for shell in mount_shells) <= 2.0e-3

    count = sum(1 for edge, _ in node_blend.concave_edges(shape) if on_both(edge))
    if count == 0:
        return shape
    if count > JUNCTION_MOST:                    # a yoke or the servo tray: too many for the kernel, see the FEA
        SOCKET_REPORT.setdefault(name, {})["junction"] = {"creases": count, "kept": False, "left": [], "why": "too many"}
        return shape
    result, report = node_blend.fillet_creases(shape, radii=JUNCTION_RADII, keep=on_both, budget_seconds=budget)
    if report["left"] or not sound(result, 0.9 * shape.Volume) or not node_blend.clean(result):
        # all or nothing: a part with some of these creases rounded is neither better nor sure to be cut cleanly
        result, report = shape, dict(report, kept=False)
    SOCKET_REPORT.setdefault(name, {})["junction"] = report
    return result


BLEED_TILTS = (35.0, 55.0)      # where no radial bleed hole comes out in the open: holes tilted towards the mouth [deg]
BLEED_LIFTS = (0.0, 0.15)       # the hole touches the floor of its bore; lifted off it where that cut leaves a dangling face


def bleed_holes(shape, bleeds, name, lift=0.0):
    """Cut the bleed hole of every socket: radial, at the floor of the bore, towards the side where it comes out
    in the open and furthest from the other rods (the stressed side of a socket faces its neighbours).  Where no
    radial hole comes out in the open (the nose-bar socket of a knee, in the middle of five others) the hole is
    tilted towards the mouth of the socket."""
    done = []
    steps = (0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6)                   # 30 degree steps round the bore
    for index, (floor, e, r_out, p, _) in enumerate(bleeds):
        floor = floor + e * lift
        away = V(0, 0, 0)
        for other, (_, e2, _, _, _) in enumerate(bleeds):
            if other != index:
                away -= e2
        away = away - e * away.dot(e)
        if away.Length < 1e-3:
            away = e.cross(V(0, 0, 1)) if abs(e.z) < 0.9 else e.cross(V(1, 0, 0))
        away.normalize()
        side = e.cross(away)
        chosen = None
        for tilt in (0.0,) + BLEED_TILTS:
            stretch = 1.0 / math.cos(math.radians(tilt))
            for step in steps:
                angle = math.radians(30.0 * step)
                u = away * math.cos(angle) + side * math.sin(angle)
                if tilt:
                    u = u * math.cos(math.radians(tilt)) + e * math.sin(math.radians(tilt))
                if any(shape.isInside(floor + u * (r_out * stretch + reach), 1e-6, True) for reach in (0.25, 1.0, 2.5, 5.0)):
                    continue                                            # it would come out inside the part
                result = cut_checked(shape, Part.makeCylinder(BLEED_D / 2.0, (r_out + 0.5) * stretch, floor, u))
                if result is not None:
                    shape, chosen = result, u
                    break
            if chosen is not None:
                break
        done.append(None if chosen is None else [round(v, 3) for v in chosen])
    SOCKET_REPORT.setdefault(name, {})["bleed"] = done
    return shape


def dangling_faces(shape, step=0.06, least_area=1.0e-3):
    """Faces of a solid that have the solid on both sides or on neither: [(face number, area)].  The kernel can
    leave one behind - the end cap of a bleed-hole cutter stayed in the bore of the cage corner as a disc with air
    on both sides; the part passes isValid() and check(), prints, and cannot be meshed (FAILURES.md 54).
    step: how far off the face the two test points lie (at 0.02 mm the kernel still called one of them inside)."""
    found = []
    for index, face in enumerate(shape.Faces):
        if face.Area < least_area:
            continue
        points, facets = face.tessellate(0.05)
        if not facets:
            continue
        largest = max(facets, key=lambda f: (points[f[1]] - points[f[0]]).cross(points[f[2]] - points[f[0]]).Length)
        centre = (points[largest[0]] + points[largest[1]] + points[largest[2]]) * (1.0 / 3.0)
        u, v = face.Surface.parameter(centre)
        on_face, normal = face.valueAt(u, v), face.normalAt(u, v)
        if shape.isInside(on_face + normal * step, 1.0e-7, False) == shape.isInside(on_face - normal * step, 1.0e-7, False):
            found.append((index + 1, round(face.Area, 3)))
    return found


def internal_edges(shape):
    return sum(1 for edge in shape.Edges if edge.Orientation == "Internal")


def without_imprints(shape, name):
    """The part without the hair-thin inner wires that near-tangent cuts leave on its faces (a closed lens of
    0.65 x 0.003 mm on the triple socket of C71_B, FAILURES.md 31): they do not show in a print, but a mesher
    stumbles over them.  Kept only when the part is the same solid afterwards."""
    before = internal_edges(shape)
    trial = shape.copy()
    try:
        trial.removeInternalWires(0.02)
    except Exception:
        return shape
    same = abs(trial.Volume - shape.Volume) <= 1.0e-4 * shape.Volume and len(trial.Faces) == len(shape.Faces)
    if sound(trial) and same and node_blend.clean(trial):
        if before:
            SOCKET_REPORT.setdefault(name, {})["imprints"] = {"internal_edges": before, "left": internal_edges(trial)}
        return trial
    return shape


def finished(blank, bodies, mount, holes, bleeds, name, budget=12.0):
    """Fused blank -> junction fillets -> holes -> bleed holes -> merged faces; without the junction fillets when
    the kernel cannot finish the part with them, and with the bleed holes lifted off the floor of their bores when
    their cut leaves a dangling face behind."""
    shape = blank
    for with_fillets in (True, False):
        drilled = cut_all(junction_fillets(blank, bodies, mount, name, budget) if with_fillets else blank, holes, name)
        for lift in BLEED_LIFTS:
            shape = bleed_holes(drilled, bleeds, name, lift)
            try:
                refined = shape.removeSplitter()
            except Exception:
                refined = None
            candidate = next((s for s in (refined, shape) if sound(s, 0.5 * blank.Volume) and node_blend.clean(s)), None)
            if candidate is None:
                break                                 # not a matter of the bleed holes: try without the junction fillets
            result = without_imprints(candidate, name)
            dangling = dangling_faces(result)
            if not dangling:
                if lift:
                    SOCKET_REPORT.setdefault(name, {})["bleed_lift"] = lift
                return result
            SOCKET_REPORT.setdefault(name, {})["dangling_faces"] = {"lift": lift, "faces": dangling}
            if not bleeds:
                break
        SOCKET_REPORT.setdefault(name, {})["junction"] = {"kept": False, "why": "the part could not be finished with them"}
    SOCKET_REPORT.setdefault(name, {})["final"] = "NOT CLEAN"
    return shape


# ----------------------------------------------------------------------------------------------- boom

# Revision 2 (hinge-line frame, tools/hinge_frame.py): longeron tubes on the wing hinge lines, held by the rear
# yoke (bolted to the rear face of the gearbox) and the anchor cups; collars and hubs for the X bracing.
HINGE_Y, HINGE_Z = 22.0, 37.5
TUBE_OD, TUBE_ID = 6.0, 4.0
TUBE_FRONT_X = 39.3             # longeron front end on the yoke shoulder (rocker end at x 40.3, bearing recess to 39.8)
TUBE_REAR_X = -68.5             # rear end on the floor of the anchor cup (anchor front face x -69)
CUP_R = 4.6                     # printed cup / collar outer radius around the 6 mm tube
# Rear yoke, after the finite-element test with the loads of the longeron tubes (26.8 MPa at the sharp root of a
# 4.5 mm cup stub in the rare case, allowable 24; docs/structure_fea.md): the cups are 10 mm long behind the plate
# (the tube sits 12 mm deep, two diameters), their roots are cones, and the plate has a round lobe under each cone.
YOKE_CUP_END_X = 27.3           # rear end of the cups (the collar S1 on the tube begins at x 24)
YOKE_CUP_ROOT = (7.2, 5.0)      # radius of the cone at the plate, its length
# Front yoke, after two finite-element tests with the crash loads of the head (allowable 32 MPa).  In a crash at
# 30 deg from one side the arch pushes one lobe aft with 141 N and pulls the other forward with 94 N; the three
# screws are 15 mm from the lobes, and the lobes stand above the upper edge of the bulkhead, so the plate bends.
#   lobes as posts on the upper edge of a 4 mm plate              57.8 MPa at the foot of a post
#   plate raised beside the middle flange, necks 8 x 7 mm         41.2 MPa at the root of a neck (corner in the plate)
#   plate 5 mm; from z 40 up a band as thick as the lobes stand in front of the bulkhead (7 mm), full width, with a
#   chamfer under it - no necks, the lobes sit on the face of the band      (this revision; docs/structure_fea.md)
YOKE_FRONT_T = 5.0              # thickness of the plate (the rods CF_T - CF_L/R pass 0.5 mm in front of it)
YOKE_BAND = (40.0, 1.0)         # lower edge of the band; slope of the chamfer under it (1 = 45 deg)
YOKE_BAND_CHAMFER_HALF = 15.5   # the chamfer ends here: beyond it the rocker shafts turn in front of the plate
YOKE_FRONT_TOP = 4.0            # upper edge of the band above the lobe nodes
YOKE_ROD_CHANNEL = 0.4          # radial clearance of the channels in the band for the two rods to the cage corners
BEARING_RECESS_R = 5.3          # (rev 2 before the hardware) clearance of the rocker shaft end and the bearing
FLANGE_RECESS_R = 5.7           # counterbore for the MF106ZZ flange (11.2 x 0.6): the yokes clamp the flanges
FLANGE_RECESS_DEPTH = 0.6
INNER_RING_CLEAR_R = 4.1        # clears the turning inner ring and the 6 mm rocker tube behind / in front of the flange
CLAMP_LOBE_R = 7.0              # front yoke lobe around each front rocker bearing
YOKE_BOLTS = ((16.0, 32.0), (-16.0, 32.0))    # countersunk M2 from inside the gearbox into inserts in the yokes
GPS_PEDESTAL = 6.5                            # GPS cradle plate above the front-arch hub [mm]
GPS_BOARD_TOP = 3.4                           # top of the module's board above its seat (shield 2.2 + board 1.2)
# Dorsal fin (weathercock stability of the uncovered kit, see docs/mechanism_v3.md "tail"): 0.5 mm CFRP plate in
# the plane of symmetry, between the two elevon spines (y +-9.3, they turn in their own planes), glued into a slot
# in a block on top of the tail hub.  Outline in the x-z plane [mm]: the tab in the slot, then a trapezoid
# (root 128 mm at z 37, tip 40 mm at z 102, vertical trailing edge at x -262): 54.6 cm^2.
FIN_T = 0.5
FIN_SLOT = 0.6
FIN_SOCKET = (-153.0, -133.0, 32.0, 37.0)     # block x0, x1; slot floor z0, block top z1
FIN_OUTLINE = ((-152.0, 32.0), (-134.0, 32.0), (-134.0, 37.0), (-222.0, 102.0), (-262.0, 102.0), (-262.0, 37.0),
               (-152.0, 37.0))
# Keel rod of the fin.  The plate alone, held by its 18 mm tab, bends sideways at 13.8 Hz - between 1 x and 2 x the
# wing-beat frequency (tools/airframe_modes.py, docs/structure_fea.md).  A 2 mm carbon rod bonded along the foot of
# the plate on its left face, with its front end glued in a boss on the fin socket of the tail hub, lifts that mode
# to about 28 Hz for 0.8 g.
FIN_KEEL_D = 2.0
FIN_KEEL_Z = 38.0                           # rod axis: 1 mm above the foot of the plate (z 37)
FIN_KEEL_Y = FIN_T / 2.0 + FIN_KEEL_D / 2.0  # the rod lies against the left face of the plate
FIN_KEEL_X = (-262.0, -140.5)               # from the trailing edge of the fin to the floor of the boss
FIN_KEEL_BOSS = (-153.0, -140.0, 1.2)       # boss x0, x1 and its wall round the bore
# Head (owner, 2026-12-13, second sketch: "a bird head, one round eye, no beak; a mounting for an FPV camera at the
# knee").  Two parts on four 3 mm rods from the knees and the tray-edge feet, whose axes meet at the node point HD
# inside the head (tools/hinge_frame.py HEAD_AIM):
#   head frame  (connector HD, PA12) a rear wall with the four sockets and, in front of it, a rectangular plug;
#               the wall stands out round the plug by the wall of the head - the shoulder its rim bears on;
#   head        (KitHead, TPU 95A) a hollow wedge in the shape of a bird's head - crown, pointed nose, one round eye
#               through both sides - pushed over the plug until four bumps snap into its holes.  It is the bumper:
#               in a crash its walls buckle and fold; it is replaced after a hard hit.
# The camera is NOT in the head: each knee connector carries an ear with an M2 clearance hole; a 19 mm "micro" FPV
# camera (or a similar unit on a 19 mm adapter) is held between the two ears by its two side screws and can be
# tilted about them.  Nothing is installed.
HEAD_SLEEVE_ROOT = (1.6, 5.0)           # the sleeves on the rear wall: a cone at the wall, radius + this over this length
HEAD_BLEED_LENGTH = 4.5                 # bleed holes of the four sockets: from 0.5 mm inside the bore through the rear wall
HEAD_HALF_W = 11.7                      # half width of the head frame (rear wall and plug)
HEAD_UP, HEAD_DOWN = 11.0, 14.0         # top / bottom of the frame above / below the node point
HEAD_REAR_WALL, HEAD_PLUG_WALL = 2.0, 1.6
HEAD_SNAP = (-7.0, (6.0, -8.0))         # snap holes of the head in the plug: x from the node point, heights above it
HEAD_WALL = 1.2                         # wall of the TPU head over the plug and on its flanks
HEAD_EYE = (6.5, 3.0, 4.0)              # the eye: centre ahead of and above the node point, radius
HEAD_WEB = 1.2                          # web in the plane of symmetry, from the front of the plug to the nose
# Outer and inner outline of the TPU head in side view, in front of the plug, from its underside round the nose to
# its top: (x ahead of the node point, z above it), one smooth curve each.  In top view the head tapers from its
# full width at the front of the plug to HEAD_NOSE_HALF_W at the nose.
HEAD_OUTLINE = ((-3.0, -15.2), (7.0, -13.6), (17.0, -10.4), (25.0, -7.3), (28.6, -5.5), (30.0, -4.0), (28.6, -2.5),
                (25.0, 0.6), (20.0, 5.5), (12.0, 10.8), (4.0, 12.9), (-3.0, 12.2))
HEAD_OUTLINE_IN = ((-3.0, -14.0), (7.0, -12.3), (17.0, -8.9), (22.5, -6.6), (25.2, -5.0), (26.2, -4.0), (25.2, -3.0),
                   (22.5, -0.6), (19.0, 3.6), (12.0, 9.2), (4.0, 11.5), (-3.0, 11.0))
HEAD_NOSE_HALF_W, HEAD_NOSE_HALF_W_IN = 2.8, 2.8
# Camera ears on the knees: a rounded triangle from the nose-bar socket and the head-rod socket of a knee up to the
# hole.  CAMERA_AXIS: (x, z) of the lateral axis of the two side screws; CAMERA_GAP: between the inner faces.
CAMERA_AXIS = (156.0, 46.0)
CAMERA_GAP, CAMERA_EAR_T, CAMERA_EAR_R = 19.4, 1.6, 3.0
CAMERA_EAR_FEET = ((146.5, 28.0), (157.5, 28.0))     # (x, z) of the two lower corners of an ear
MERGED_INTO = {"LR_L": "RB_T", "LR_R": "RB_T", "FY_L": "CF_T", "FY_R": "CF_T", "LE_L": "AN_L", "LE_R": "AN_R"}
BUILT_ELSEWHERE = ("servo_tray", "wing_knuckle")


CONNECTOR_REVISION = 6               # raise when the code that shapes a connector changes (key of the part cache)


# What shapes one kind of connector only: a change there rebuilds that kind, not the whole kit (a rebuild of all
# parts takes minutes and the kernel does not finish every part the same way twice; FAILURES.md 42).
KIND_SETTINGS = {
    "yoke_front": lambda: [YOKE_FRONT_T, YOKE_BAND, YOKE_BAND_CHAMFER_HALF, YOKE_FRONT_TOP, YOKE_ROD_CHANNEL],
    "head": lambda: [HEAD_WALL, HEAD_SLEEVE_ROOT, HEAD_BLEED_LENGTH],
}


def part_key(c, extra=()):
    """Key of a finished connector in the part cache: every constant that shapes connectors, the constants of its
    kind, and its own entry (and those of the nodes printed with it) in the kit."""
    settings = [CONNECTOR_REVISION, YOKE_CUP_END_X, YOKE_CUP_ROOT, GAP, WALL, BLEED_D, JUNCTION_RADII, JUNCTION_MOST, BALL_EXTRAS,
                INSERT_HOLE, INSERT_DEPTH, TRAY_TOP, TRAY_T, TRAY_PINS, PIN_D, GPS_PEDESTAL, GPS_BOARD_TOP, COMPONENT_BOXES["gps"],
                FIN_SOCKET, FIN_SLOT, YOKE_BOLTS, CUP_R, FLANGE_RECESS_R, FLANGE_RECESS_DEPTH, INNER_RING_CLEAR_R,
                CLAMP_LOBE_R, TUBE_FRONT_X, TUBE_REAR_X, ANCHOR_BOLT_Y, FIN_T, FIN_KEEL_D, FIN_KEEL_Z, FIN_KEEL_X,
                FIN_KEEL_BOSS, HEAD_HALF_W, HEAD_UP, HEAD_DOWN, HEAD_REAR_WALL, HEAD_PLUG_WALL, HEAD_SNAP, CAMERA_AXIS,
                CAMERA_GAP, CAMERA_EAR_T, CAMERA_EAR_R, CAMERA_EAR_FEET]
    settings += KIND_SETTINGS.get(c["mount"].get("type"), lambda: [])()
    return hashlib.sha1(json.dumps([settings, c, list(extra)], sort_keys=True, default=str).encode()).hexdigest()[:20]


def connector_shape(c, extra=()):
    """The printed part of one node.  Where the kernel cannot finish it cleanly with the first choice of node
    body (a fillet next to a flange can leave a face the bores cannot be cut through), the next larger ball is
    tried.  The finished part is kept in build/kit_cache with the inserts it needs."""
    key = part_key(c, extra)
    os.makedirs(NODE_CACHE, exist_ok=True)
    brep = f"{NODE_CACHE}/part_{c['name']}_{key}.brep"
    note = f"{NODE_CACHE}/part_{c['name']}_{key}.json"
    if os.path.exists(brep) and os.path.exists(note):
        shape = Part.Shape()
        shape.read(brep)
        if sound(shape):
            with open(note) as handle:
                kept = json.load(handle)
            for owner, point, axis in kept["inserts"]:
                INSERTS.append((owner, V(*point), V(*axis)))
            SOCKET_REPORT.update(kept["report"])
            return shape
    first_insert = len(INSERTS)
    shape = None
    for attempt in range(len(BALL_EXTRAS)):
        del INSERTS[first_insert:]
        shape = connector_attempt(c, extra, BALL_EXTRAS[attempt:] if attempt < 3 else BALL_EXTRAS[-1:])
        if sound(shape) and node_blend.clean(shape):
            SOCKET_REPORT.setdefault(c["name"], {}).pop("final", None)
            break
        SOCKET_REPORT.setdefault(c["name"], {})["retries"] = attempt + 1
    if sound(shape):
        shape.exportBrep(brep)
        names = [c["name"]] + [e["name"] for e in extra]
        with open(note, "w") as handle:
            json.dump({"inserts": [[owner, [p.x, p.y, p.z], [a.x, a.y, a.z]] for owner, p, a in INSERTS[first_insert:]],
                       "report": {name: SOCKET_REPORT[name] for name in names if name in SOCKET_REPORT}}, handle, default=str)
    return shape


def head_frame(c):
    """Planes of the head frame from its node point: x of the rear face, of the front face of the rear wall and of
    the front of the plug; its half width; z of its underside and its top."""
    xa, _, za = c["xyz"]
    return {"xa": xa, "za": za, "x_rear": c["mount"]["rear_x"], "x_wall": c["mount"]["rear_x"] + HEAD_REAR_WALL,
            "x_plug": c["mount"]["plug_x"], "y_out": HEAD_HALF_W, "z_bottom": za - HEAD_DOWN, "z_top": za + HEAD_UP}


def head_cradle(c):
    """The head frame: rear wall with the four sockets and a rectangular plug in front of it, over which the TPU
    head is pushed until its rim meets the shoulder of the rear wall (the wall is flush with the outside of the
    head).  A crash load goes from the walls of the head straight into that shoulder.  The sockets are sleeves on
    the rear wall with a cone at their root - the node point where their axes meet is inside the head, there is
    no ball on it."""
    f = head_frame(c)
    p = V(*c["xyz"])
    w = HEAD_PLUG_WALL
    plug = box(f["x_wall"], f["x_plug"], -f["y_out"], f["y_out"], f["z_bottom"], f["z_top"]).cut(
        box(f["x_wall"] - 0.1, f["x_plug"] + 0.1, -f["y_out"] + w, f["y_out"] - w, f["z_bottom"] + w, f["z_top"] - w))
    s = HEAD_WALL          # the rear wall stands out by the wall of the head all round: a shoulder its rim bears on
    parts = [box(f["x_rear"], f["x_wall"], -f["y_out"] - s, f["y_out"] + s, f["z_bottom"] - s, f["z_top"] + s), plug]
    span = 2.0 * f["y_out"] + 2.0
    holes = [box(f["x_rear"] - 0.1, f["x_wall"] + 0.1, -4.0, 4.0, f["za"] - 6.5, f["za"] + 0.5)]     # window in the rear wall
    for above in HEAD_SNAP[1]:                                                                      # snap holes of the head
        holes.append(cyl((f["xa"] + HEAD_SNAP[0], -f["y_out"] - 1.0, f["za"] + above), (0, 1, 0), CLEAR_M2 / 2.0, span))
    behind = box(f["x_wall"] - 60.0, f["x_wall"], -60.0, 60.0, f["za"] - 60.0, f["za"] + 60.0)
    bodies, lengths = [], []
    wall = c["mount"].get("sleeve_wall", WALL)   # thicker than on the other connectors (tools/hinge_frame.py)
    grow, taper = HEAD_SLEEVE_ROOT
    for direction, d, start, depth in zip(c["directions"], c["rod_diameter"], c["socket_start"], c["socket_depth"]):
        e = V(*direction)
        r_out = d / 2.0 + GAP + wall
        sleeve = Part.makeCylinder(r_out, depth + 4.0, p + e * (start - 4.0), e)
        root = Part.makeCone(r_out + grow * (taper + 2.0) / taper, r_out, taper + 2.0, p + e * (start - 2.0), e)
        bodies.append(sleeve.fuse(root).common(behind))
        holes.append(Part.makeCylinder(d / 2.0 + GAP, depth + 0.05, p + e * start, e))
        # bleed hole: the floor of the bore is the rear wall - straight on through it into the hollow of the plug
        holes.append(Part.makeCylinder(BLEED_D / 2.0, HEAD_BLEED_LENGTH, p + e * (start + 0.5), e * -1.0))
        lengths.append(start + depth)
    SOCKET_REPORT[c["name"]] = {"sleeves": len(bodies), "merged": [], "valid": True, "solids": 1, "ball_extra": 0.0,
                                "creases": 0, "radius": None, "left": [], "clean": True, "lengths": lengths,
                                "note": "sleeves with cone roots on the rear wall of the head frame"}
    mount = fuse_all(parts)
    part = finished(fuse_all(bodies + [mount]), bodies, mount, holes, [], c["name"])
    SOCKET_REPORT[c["name"]]["bleed"] = "along the rod axis, through the rear wall into the plug"
    return part


def head_outline(f, points, x_rear):
    """Closed outline of the head in the plane y = 0: straight over the plug, then one smooth curve from the
    underside round the nose to the top.  Points are (x ahead of the node point, z above it)."""
    curve = Part.BSplineCurve()
    nodes = [V(f["xa"] + x, 0.0, f["za"] + z) for x, z in points]
    curve.interpolate(nodes)
    rear_bottom, rear_top = V(x_rear, 0.0, nodes[0].z), V(x_rear, 0.0, nodes[-1].z)
    edges = [Part.makeLine(rear_bottom, nodes[0]), curve.toShape(), Part.makeLine(nodes[-1], rear_top),
             Part.makeLine(rear_top, rear_bottom)]
    return Part.Wire(Part.__sortEdges__(edges))


def head_solid(f, points, x_rear, half_w, nose_half_w):
    """The outline pulled through the width of the head and trimmed to its plan: full width over the plug, a
    straight taper from the front of the plug to the nose."""
    slab = Part.Face(head_outline(f, points, x_rear)).extrude(V(0, 2.0 * half_w + 2.0, 0))
    slab.translate(V(0, -half_w - 1.0, 0))
    x_nose = f["xa"] + max(x for x, _ in points) + 0.5
    plan = [V(x_rear - 0.5, -half_w, 0), V(f["x_plug"], -half_w, 0), V(x_nose, -nose_half_w, 0), V(x_nose, nose_half_w, 0),
            V(f["x_plug"], half_w, 0), V(x_rear - 0.5, half_w, 0)]
    prism = Part.Face(Part.makePolygon(plan + [plan[0]])).extrude(V(0, 0, 80.0))
    prism.translate(V(0, 0, f["za"] - 40.0))
    return slab.common(prism)


def head_shell(c):
    """The head (TPU 95A): a hollow wedge in the shape of a bird's head, pushed over the plug of the head frame.
    One round eye goes through both sides.  A web in the plane of symmetry stiffens the nose.  Four bumps inside
    its rear end snap into the holes of the plug."""
    f = head_frame(c)
    t = HEAD_WALL
    outer = head_solid(f, HEAD_OUTLINE, f["x_wall"], f["y_out"] + t, HEAD_NOSE_HALF_W)
    inner = head_solid(f, HEAD_OUTLINE_IN, f["x_wall"] - 0.2, f["y_out"], HEAD_NOSE_HALF_W_IN)
    web = outer.common(box(f["x_plug"] + 1.0, f["xa"] + 60.0, -HEAD_WEB / 2.0, HEAD_WEB / 2.0, f["za"] - 40.0, f["za"] + 40.0))
    ahead, above, radius = HEAD_EYE
    eye = cyl((f["xa"] + ahead, -f["y_out"] - t - 1.0, f["za"] + above), (0, 1, 0), radius, 2.0 * (f["y_out"] + t) + 2.0)
    bumps = [Part.makeSphere(1.0, V(f["xa"] + HEAD_SNAP[0], s * f["y_out"], f["za"] + above))
             for above in HEAD_SNAP[1] for s in (1.0, -1.0)]
    shape = fuse_all([outer.cut(inner), web] + bumps).cut(eye)
    try:
        refined = shape.removeSplitter()
        if sound(refined):
            shape = refined
    except Exception:
        pass
    return shape


def camera_ear(side):
    """One ear of the camera mount (side +1 left, -1 right): a rounded triangle in a plane x-z, CAMERA_EAR_T thick,
    its inner face CAMERA_GAP / 2 from the middle; the M2 clearance hole is cut by the caller."""
    y0 = side * CAMERA_GAP / 2.0
    y1 = side * (CAMERA_GAP / 2.0 + CAMERA_EAR_T)
    corners = [V(x, min(y0, y1), z) for x, z in CAMERA_EAR_FEET + (CAMERA_AXIS,)]
    thickness = V(0, CAMERA_EAR_T, 0)
    pieces = [Part.Face(Part.makePolygon(corners + [corners[0]])).extrude(thickness)]
    for a, b in zip(corners, corners[1:] + corners[:1]):
        along = b - a
        normal = V(-along.z, 0, along.x)
        normal.normalize()
        normal = normal * CAMERA_EAR_R
        pieces.append(Part.Face(Part.makePolygon([a + normal, b + normal, b - normal, a - normal, a + normal])).extrude(thickness))
        pieces.append(Part.makeCylinder(CAMERA_EAR_R, CAMERA_EAR_T, a, V(0, 1, 0)))
    return fuse_all(pieces)


def connector_attempt(c, extra, ball_extras):
    if c["mount"].get("type") == "head":
        return head_cradle(c)
    bodies, holes, r_max, bleeds = sockets(c, ball_extras)
    for e in extra:                              # nodes printed in one piece with this one (yoke lobes, anchor cups)
        p2, h2, _, b2 = sockets(e)
        bodies += p2
        holes += h2
        bleeds += b2
    parts = []                                   # the mounting features (flange, cups, feet ...)
    x, y, z = c["xyz"]
    kind = c["mount"].get("type")
    if kind in ("bulkhead", "yoke_rear"):        # 4 mm flange on the rear face of the rear bulkhead (x 41.3)
        bz = c["mount"].get("bolt_z", z)          # bolt in the bulkhead hole; the hub may sit above the bulkhead
        parts.append(box(37.3, 41.3, y - 6.0, y + 6.0, bz - 5.0, max(bz + 5.0, z + 2.0)))
        holes.append(insert_hole(c["name"] + " flange", (41.4, y, bz), (-1, 0, 0)))
        if kind == "yoke_rear":                   # yoke across both hinge lines with the longeron cups
            parts.append(box(37.3, 41.3, -(HINGE_Y + CUP_R), HINGE_Y + CUP_R, 28.0, 44.0))
            for s in (1.0, -1.0):
                parts.append(cyl((41.3, s * HINGE_Y, HINGE_Z), (-1, 0, 0), CUP_R, 41.3 - YOKE_CUP_END_X))
                parts.append(cyl((41.3, s * HINGE_Y, HINGE_Z), (-1, 0, 0), YOKE_CUP_ROOT[0], 4.0))        # lobe of the plate
                parts.append(Part.makeCone(YOKE_CUP_ROOT[0], CUP_R, YOKE_CUP_ROOT[1], V(37.3, s * HINGE_Y, HINGE_Z), V(-1, 0, 0)))
                # flange counterbore (x 41.3 -> 40.7), then clearance of the inner ring and the rocker end to x 39.8
                holes.append(cyl((41.4, s * HINGE_Y, HINGE_Z), (-1, 0, 0), FLANGE_RECESS_R, 0.1 + FLANGE_RECESS_DEPTH))
                holes.append(cyl((40.8, s * HINGE_Y, HINGE_Z), (-1, 0, 0), INNER_RING_CLEAR_R, 40.8 - 39.8))
                holes.append(cyl((39.9, s * HINGE_Y, HINGE_Z), (-1, 0, 0), 2.2, 1.0))           # torsion bar passage
                holes.append(cyl((TUBE_FRONT_X, s * HINGE_Y, HINGE_Z), (-1, 0, 0), TUBE_OD / 2.0,
                                 TUBE_FRONT_X - YOKE_CUP_END_X + 0.5))                                    # tube seat
            for by, bz2 in YOKE_BOLTS:
                holes.append(insert_hole(f"rear yoke y{by:+.0f}", (41.4, by, bz2), (-1, 0, 0)))
    elif kind in ("bulkhead_front", "yoke_front"):   # flange on the front face of the front bulkhead (x 82)
        bz = c["mount"].get("bolt_z", z)
        front = 82.0 + (YOKE_FRONT_T if kind == "yoke_front" else 4.0)
        parts.append(box(82.0, front, y - 6.0, y + 6.0, bz - 5.0, max(bz + 5.0, z + 2.0)))
        if x > front:                             # neck from the flange to the hub in front of it
            parts.append(Part.makeCylinder(r_max, x - front + 0.5, V(front - 0.5, y, z), V(1, 0, 0)))
        holes.append(insert_hole(c["name"] + " flange", (81.9, y, bz), (1, 0, 0)))
        if kind == "yoke_front":                  # yoke plate with the arch lobes; clears the rocker shafts
            parts.append(box(82.0, front, -18.8, 18.8, 28.0, 46.0))
            band_z, slope = YOKE_BAND
            band_front = max(e["xyz"][0] for e in extra)                 # the band reaches the lobe nodes
            band_top = max(e["xyz"][2] for e in extra) + YOKE_FRONT_TOP
            parts.append(box(82.0, band_front, -18.8, 18.8, band_z, band_top))
            run = band_front - front                                    # the step from the plate to the band: a chamfer
            half = YOKE_BAND_CHAMFER_HALF
            profile = [V(front, -half, band_z - run * slope), V(band_front, -half, band_z), V(front, -half, band_z)]
            parts.append(Part.Face(Part.makePolygon(profile + [profile[0]])).extrude(V(0, 2.0 * half, 0)))
            for s in (1.0, -1.0):
                # clamp lobe around the front rocker bearing: counterbore for the flange (x 82.0 -> 82.6) and a
                # through hole clearing the inner ring and the rocker tube - through the band as well
                parts.append(cyl((82.0, s * HINGE_Y, HINGE_Z), (1, 0, 0), CLAMP_LOBE_R, front - 82.0))
                holes.append(cyl((81.9, s * HINGE_Y, HINGE_Z), (1, 0, 0), FLANGE_RECESS_R, 0.1 + FLANGE_RECESS_DEPTH))
                holes.append(cyl((81.9, s * HINGE_Y, HINGE_Z), (1, 0, 0), INNER_RING_CLEAR_R, band_front - 81.9 + 0.5))
            for by, bz2 in YOKE_BOLTS:
                holes.append(insert_hole(f"front yoke y{by:+.0f}", (81.9, by, bz2), (1, 0, 0)))
            # the two rods from the hub to the cage corners run down across the face of the band: beyond the end
            # of their sockets they lie in a channel
            hub = V(x, y, z)
            for direction, d, length in zip(c["directions"], c["rod_diameter"], SOCKET_REPORT[c["name"]]["lengths"]):
                e = V(*direction)
                if e.z < -0.5:
                    holes.append(Part.makeCylinder(d / 2.0 + YOKE_ROD_CHANNEL, 20.0, hub + e * (length - 0.05), e))
    elif kind == "tray_edge":                    # foot on the tray edge: M2 from below into an insert, and a pin
        s = 1.0 if y > 0 else -1.0
        side = "L" if s > 0 else "R"
        px, py = TRAY_PINS["tray_edge_" + side]
        parts.append(box(x - 4.0, px + 2.0, min(s * 16.5, s * 21.0), max(s * 16.5, s * 21.0), TRAY_TOP, TRAY_TOP + 4.0))
        parts.append(locating_pin(px, py))
        holes.append(insert_hole(c["name"] + " tray-edge foot", (x, s * 18.8, TRAY_TOP - 0.1), (0, 0, 1)))
    elif kind == "anchor":                       # flange under the anchor block (bottom face z 33.5), bolt inboard
        s = 1.0 if y > 0 else -1.0
        parts.append(box(x - 4.0, x + 4.0, min(s * 4.5, s * 16.5), max(s * 4.5, s * 16.5), 31.5, 33.5))
        parts.append(Part.makeCylinder(r_max, 33.5 - z, V(x, y, z), V(0, 0, 1)))
        holes.append(cyl((x, s * ANCHOR_BOLT_Y, 31.0), (0, 0, 1), CLEAR_M2 / 2.0, 3.0))
        if extra:                                 # longeron cup on the front face of the anchor, web to the flange
            parts.append(cyl((-69.0, s * HINGE_Y, HINGE_Z), (1, 0, 0), CUP_R, 6.0))
            parts.append(box(-69.0, -65.0, min(s * 12.0, s * (HINGE_Y - 2.0)), max(s * 12.0, s * (HINGE_Y - 2.0)), 31.5, HINGE_Z))
            # tube seat; it runs on forwards: the sockets of the X arms start on the tube axis
            holes.append(cyl((-45.0, s * HINGE_Y, HINGE_Z), (-1, 0, 0), TUBE_OD / 2.0, -45.0 - TUBE_REAR_X))
            holes.append(cyl((-68.4, s * HINGE_Y, HINGE_Z), (-1, 0, 0), 2.2, 0.8))           # torsion bar passage
    elif kind == "collar":                       # collar on the longeron tube
        parts.append(cyl((x - 4.0, y, z), (1, 0, 0), CUP_R, 8.0))
        holes.append(cyl((x - 20.0, y, z), (1, 0, 0), TUBE_OD / 2.0, 40.0))
    elif kind == "gps_hub":                      # X hub of the front arch = GPS cradle (open sky, highest point)
        cz = z + GPS_PEDESTAL                     # above the sockets of the rear X arms, which climb to the yoke lobes
        half = COMPONENT_BOXES["gps"][0] / 2.0    # square board; the rim is 0.2 mm clear of it and 1 mm thick
        rim_in, rim_out = half + 0.2, half + 1.2
        rim_top = cz + 1.5 + GPS_BOARD_TOP        # the module sits on its shield can; the rim reaches the top of its board
        plate = rim_out + 1.8                     # room for the two cable-tie slots outside the rim
        parts += [Part.makeCylinder(2.6, cz - z, V(x, y, z), V(0, 0, 1)),
                  box(x - plate, x + plate, -plate, plate, cz, cz + 1.5),
                  box(x - rim_out, x + rim_out, -rim_out, rim_out, cz + 1.5, rim_top).cut(
                      box(x - rim_in, x + rim_in, -rim_in, rim_in, cz + 1.4, rim_top + 0.1))]
        holes += [box(x - 1.5, x + 1.5, rim_out + 0.2, rim_out + 1.4, cz - 1, cz + 3),
                  box(x - 1.5, x + 1.5, -rim_out - 1.4, -rim_out - 0.2, cz - 1, cz + 3),
                  # notch in the front rim for the connector of the module and its lead (the module is mounted
                  # with the connector forward: the lead runs down the front arch to the flight controller)
                  box(x + rim_in - 0.5, x + plate + 0.1, -5.0, 5.0, cz + 1.5, rim_top + 0.1)]
    elif kind == "arch_knee":                    # ear of the camera mount (the camera is held between both knees)
        side = 1.0 if y > 0 else -1.0
        parts.append(camera_ear(side))
        holes.append(cyl((CAMERA_AXIS[0], side * (CAMERA_GAP / 2.0 - 1.0), CAMERA_AXIS[1]), (0, side, 0), CLEAR_M2 / 2.0,
                         CAMERA_EAR_T + 2.0))
    elif kind == "tail_hub":
        ax, ay, az = c["mount"]["axle"]
        parts.append(box(-153.0, -141.0, -5.0, 5.0, 18.0, 30.5))
        # V4 bilateral horn-end clearance, provisional 7.7 mm central web.
        for side in (-1.0,1.0):
            holes.append(cyl((-145.15, side*3.85, 17.9), (0,side,0), 2.1, 3.0))
        holes.append(cyl((ax, -6.0, az), (0, 1, 0), 2.0 / 2.0, 12.0))           # tail axle (2 mm steel, press fit)
        # socket of the dorsal fin on top of the hub: 0.6 mm slot, 5 mm deep, the fin tab is glued in
        x0, x1, z0, z1 = FIN_SOCKET
        parts.append(box(x0, x1, -2.5, 2.5, 30.0, z1))
        holes.append(box(x0 + 1.0, x1 - 1.0, -FIN_SLOT / 2.0, FIN_SLOT / 2.0, z0, z1 + 0.1))
        # boss of the fin's keel rod: it stands on the hub beside the slot (no overhang) and is open towards the
        # plate, so that the rod is glued to the boss and to the plate in one pocket; the rod enters from behind
        bx0, bx1, wall = FIN_KEEL_BOSS
        bore = FIN_KEEL_D / 2.0 + GAP
        parts.append(box(bx0, bx1, FIN_SLOT / 2.0, FIN_KEEL_Y + bore + wall, 30.0, FIN_KEEL_Z + bore + wall))
        holes.append(cyl((bx0 - 0.1, FIN_KEEL_Y, FIN_KEEL_Z), (1, 0, 0), bore, FIN_KEEL_X[1] - bx0 + 0.1))
    mount = fuse_all(parts) if parts else None
    blank = fuse_all(bodies + ([mount] if mount is not None else []))
    return finished(blank, bodies, mount, holes, bleeds, c["name"])


def boom_rods(kit):
    nodes = kit["nodes"]
    start = {(c["node"], r): s for c in kit["connectors"] for r, s in zip(c["rods"], c["socket_start"])}
    out = []
    for m in kit["members"]:
        if m.get("kind", "rod") != "rod":
            continue                              # tubes, printed webs and the anchor block are built elsewhere
        a, b = V(*nodes[m["a"]]["xyz"]), V(*nodes[m["b"]]["xyz"])
        e = b - a
        e.normalize()
        pa = a + e * start[(m["a"], m["index"])]
        pb = b - e * start[(m["b"], m["index"])]
        out.append((m, (pb - pa).Length, Part.makeCylinder(m["d"] / 2.0, (pb - pa).Length, pa, e)))
    return out


def longerons():
    """The two 6 x 4 mm carbon tubes on the wing hinge lines (the titanium torsion bars run free inside)."""
    length = TUBE_FRONT_X - TUBE_REAR_X
    return [(s, length, tube((TUBE_REAR_X, s * HINGE_Y, HINGE_Z), (1, 0, 0), TUBE_OD / 2.0, TUBE_ID / 2.0, length))
            for s in (1.0, -1.0)]


def servo_tray(kit):
    t = SERVO_PLATE_TOP
    parts = [box(37.3, 41.3, -20.5, 20.5, -9.0, t),        # 4 mm flange on the rear face of the rear bulkhead
             box(0.0, 37.3, -20.5, 20.5, t - 2.0, t),       # plate: the servo lugs rest on it
             box(2.0, 37.3, 18.5, 20.5, t - 8.0, t - 2.0),  # side rails
             box(2.0, 37.3, -20.5, -18.5, t - 8.0, t - 2.0)]
    # pockets for the cases of the two HS-55, 0.3 mm clear all round
    x0, x1 = SERVO_AXIS_X + hs55.X_FAR_END - 0.3, SERVO_AXIS_X + hs55.X_LEAD_END + 0.3
    half = hs55.CASE_W / 2.0 + 0.3
    holes = [box(x0, x1, s * SERVO_Y - half, s * SERVO_Y + half, t - 3.0, t + 1.0) for s in (1.0, -1.0)]
    for y in (15.0, -15.0):                             # clamped under the gearbox standoff screws (M2 x 10)
        holes.append(cyl((37.0, y, -4.5), (1, 0, 0), CLEAR_M2 / 2.0, 5.0))
    for x in servo_screw_x():                           # pilots of the mounting screws, in bosses under the plate
        for y in (SERVO_Y, -SERVO_Y):
            parts.append(cyl((x, y, t - 5.0), (0, 0, 1), 2.3, 3.0))
            holes.append(cyl((x, y, t - 5.1), (0, 0, 1), TAP_M2 / 2.0, 5.2))
    for s in (1.0, -1.0):                               # cable-tie windows in the side rails (servo leads)
        for x in (9.0, 30.0):
            holes.append(box(x - 1.5, x + 1.5, min(s * 18.4, s * 20.6), max(s * 18.4, s * 20.6), t - 4.0, t - 2.0))
    bodies, bleeds = [], []
    for c in kit["connectors"]:
        if c["mount"].get("type") == "servo_tray":
            sleeves, bores, _, bleed = sockets(c)
            bodies += sleeves
            holes += bores
            bleeds += bleed
    # Pushrod bridge at the rear edge (x 0..3): two posts and a bar holding the front ends of the 3 mm guide tubes
    # at (y +-(SERVO_Y + SERVO_ARM_R), PUSHROD_Z).  The posts stay inside |y| <= 10.5 (the ST_L/ST_R sockets and
    # their rods occupy |y| >= 11.9 up to z 8); the bar starts at z 12.  The far lug of each servo ends 0.9 mm in
    # front of the posts, and its screw is reached from above past the bar.
    yt = SERVO_Y + SERVO_ARM_R
    for s in (1.0, -1.0):
        parts.append(box(0.0, 3.0, min(s * 4.5, s * 10.5), max(s * 4.5, s * 10.5), t, 14.0))
    parts.append(box(0.0, 3.0, -(yt + 2.9), yt + 2.9, 12.0, PUSHROD_Z + 3.0))
    holes.append(box(-0.1, 3.1, -(yt - 5.5), yt - 5.5, 14.0, PUSHROD_Z + 3.1))          # lightening window
    for s in (1.0, -1.0):
        holes.append(cyl((-0.1, s * yt, PUSHROD_Z), (1, 0, 0), 1.65, 3.2))              # guide tube bores (3.3, glued)
    mount = fuse_all(parts)
    return finished(fuse_all(bodies + [mount]), bodies, mount, holes, bleeds, "servo_tray", budget=25.0)


def servo_screw_x():
    """x of the two mounting screws of each servo (far and near the lead end)."""
    return SERVO_AXIS_X - hs55.HOLE_FAR, SERVO_AXIS_X + hs55.HOLE_NEAR


# ----------------------------------------------------------------------------------------------- front
# ----------------------------------------------------------------------------------------------- front


def locating_pin(x, y):
    """Printed pin under a foot: 2.0 mm, as long as the tray is thick, in the 2.1 mm hole of the tray."""
    return cyl((x, y, TRAY_Z0), (0, 0, 1), PIN_D / 2.0, TRAY_T + 0.2)


def tie_slots(x, y, run):
    """The two slots of one cable-tie point ("x" / "y": wires along x / y; "edge": one slot, the tie goes round
    the edge of the tray)."""
    long_side, short_side = TIE_SLOT
    if run == "edge":
        return [box(x - long_side / 2.0, x + long_side / 2.0, y - short_side / 2.0, y + short_side / 2.0,
                    TRAY_Z0 - 1, TRAY_TOP + 1)]
    if run == "x":
        return [box(x - long_side / 2.0, x + long_side / 2.0, y + s * 2.6 - short_side / 2.0, y + s * 2.6 + short_side / 2.0,
                    TRAY_Z0 - 1, TRAY_TOP + 1) for s in (1.0, -1.0)]
    return [box(x + s * 2.6 - short_side / 2.0, x + s * 2.6 + short_side / 2.0, y - long_side / 2.0, y + long_side / 2.0,
                TRAY_Z0 - 1, TRAY_TOP + 1) for s in (1.0, -1.0)]


def tray():
    plate = fuse_all([box(52.0, 160.0, -21.0, 21.0, TRAY_Z0, TRAY_TOP), box(160.0, 165.0, -16.0, 16.0, TRAY_Z0, TRAY_TOP),
                      cyl((160.0, 16.0, TRAY_Z0), (0, 0, 1), 5.0, TRAY_T), cyl((160.0, -16.0, TRAY_Z0), (0, 0, 1), 5.0, TRAY_T)])
    holes = [cyl((x, y, TRAY_Z0 - 1), (0, 0, 1), CLEAR_M2 / 2.0, TRAY_T + 2) for x, y in TRAY_SCREWS.values()]
    holes += [cyl((x, y, TRAY_Z0 - 1), (0, 0, 1), PIN_HOLE / 2.0, TRAY_T + 2) for x, y in TRAY_PINS.values()]
    holes += [cyl((x, y, TRAY_Z0 - 1), (0, 0, 1), 3.2 / 2.0, TRAY_T + 2) for x, y in FC_HOLES]
    y_in, y_out = BATTERY_W / 2.0, BATTERY_W / 2.0 + STRAP_T + 0.3       # slot for the strap beside the battery
    for x0, x1 in STRAPS:                                                # (on the lead side the strap goes round the edge)
        holes.append(box(x0 - 0.5, x1 + 0.5, min(-LEAD_SIDE * y_in, -LEAD_SIDE * y_out), max(-LEAD_SIDE * y_in, -LEAD_SIDE * y_out),
                         TRAY_Z0 - 1, TRAY_TOP + 1))
    for x, y, run in TRAY_TIES.values():
        holes += tie_slots(x, y, run)
    return plate.cut(fuse_all(holes))


def fin():
    """Dorsal fin plate (FIN_OUTLINE in the x-z plane, FIN_T thick, centred on y = 0)."""
    points = [V(x, -FIN_T / 2.0, z) for x, z in FIN_OUTLINE]
    face = Part.Face(Part.makePolygon(points + [points[0]]))
    return face.extrude(V(0, FIN_T, 0))


def pad():
    """EVA pad under the tray over the whole range the battery can slide in (BATTERY_SLIDE)."""
    x0, x1 = BATTERY_SLIDE[0] - BATTERY_L / 2.0 - 0.5, BATTERY_SLIDE[1] + BATTERY_L / 2.0 + 0.5
    # behind x 57 the underside of the tray belongs to the band of the cable tie of the ESC leads (TRAY_TIES
    # "power_leads", 1 mm thick, its head is on top of the tray): at the rear end of its slide the last 5 mm of the
    # pack are not on the pad, 2 mm under that band
    x0 = max(x0, TRAY_TIES["power_leads"][0] + 2.4)
    half = BATTERY_W / 2.0
    shape = box(x0, x1, -half, half, BATTERY_TOP, TRAY_Z0)
    cut = [cyl((x, y, BATTERY_TOP - 1), (0, 0, 1), 3.2, PAD_T + 2) for x, y in
           list(TRAY_SCREWS.values()) + FC_HOLES if x0 - 3.2 <= x <= x1 + 3.2 and abs(y) <= half + 3.2]
    return shape.cut(fuse_all(cut)) if cut else shape


def straps():
    """Velcro straps round the tray, the pad, the battery and - on the lead side - the two discharge leads.  On
    the other side the strap passes through its slot in the tray."""
    out = []
    zb = BATTERY_TOP - BATTERY_H
    y_slot = BATTERY_W / 2.0                          # inner face of the run through the slot
    y_edge = max(21.0, BATTERY_W / 2.0 + LEAD_D)      # inner face of the run round the edge and the leads
    for x0, x1 in STRAPS:
        if LEAD_SIDE > 0:
            y_low, y_high = -(y_slot + STRAP_T), y_edge + STRAP_T
            runs = [box(x0, x1, y_edge, y_edge + STRAP_T, zb - STRAP_T, TRAY_TOP + STRAP_T),
                    box(x0, x1, -(y_slot + STRAP_T), -y_slot, zb - STRAP_T, TRAY_TOP + STRAP_T)]
        else:
            y_low, y_high = -(y_edge + STRAP_T), y_slot + STRAP_T
            runs = [box(x0, x1, -(y_edge + STRAP_T), -y_edge, zb - STRAP_T, TRAY_TOP + STRAP_T),
                    box(x0, x1, y_slot, y_slot + STRAP_T, zb - STRAP_T, TRAY_TOP + STRAP_T)]
        out.append(fuse_all(runs + [box(x0, x1, y_low, y_high, zb - STRAP_T, zb),
                                    box(x0, x1, y_low, y_high, TRAY_TOP, TRAY_TOP + STRAP_T)]))
    return out


def ear_nest(bulkhead, face_x, into, window):
    """Rim on the back of a bracket flange that nests the lobe of the bulkhead it is screwed to.  bulkhead: its
    solid in the layout frame; face_x: the face of the bulkhead the flange sits on; into: -1 / +1, the side of that
    face the bulkhead lies on; window (y0, y1, z0, z1): the footprint of the flange.  The rim is the footprint,
    EAR_NEST deep, less the bulkhead grown by EAR_CLEAR: the lobe can no longer turn about its one screw."""
    y0, y1, z0, z1 = window
    x_low, x_high = (face_x - EAR_NEST, face_x) if into < 0 else (face_x, face_x + EAR_NEST)
    block = box(x_low, x_high, y0, y1, z0, z1)
    if bulkhead is None:
        return None
    middle = face_x + into * 0.5
    wires = bulkhead.slice(V(1, 0, 0), middle)
    grown = []
    for wire in wires:
        b = wire.BoundBox
        if b.YMax < y0 - 3 or b.YMin > y1 + 3 or b.ZMax < z0 - 3 or b.ZMin > z1 + 3:
            continue
        try:
            face = Part.Face(wire)
            if face.Area < 4.0:                       # a hole of the plate (screw, lightening): no lobe
                continue
            grown.append(face.makeOffset2D(EAR_CLEAR).extrude(V(2.0 * EAR_NEST + 1.0, 0, 0)).translated(
                V(x_low - middle - 0.5 + (0.0), 0, 0)))
        except Exception:
            continue
    if not grown:
        return None
    rim = block
    for cutter in grown:
        rim = rim.cut(cutter)
    solids = [s for s in rim.Solids if s.Volume > 0.5]
    return fuse_all(solids) if len(solids) > 1 else (solids[0] if solids else None)


def bracket_front(s, bulkhead=None):
    y0, y1 = (10.0, 20.0) if s > 0 else (-20.0, -10.0)
    f0, f1 = (10.0, FOOT_OUT) if s > 0 else (-FOOT_OUT, -10.0)
    side = "L" if s > 0 else "R"
    px, py = TRAY_PINS["bracket_front_" + side]
    parts = [box(82.0, 86.0, y0, y1, -9.0, -0.5),                         # 4 mm flange on the front bulkhead (x 82)
             box(83.0, 86.5, min(s * 13.0, s * 17.0), max(s * 13.0, s * 17.0), TRAY_TOP, -9.0),
             box(84.0, 92.0, f0, f1, TRAY_TOP, TRAY_TOP + 4.0),           # foot on the tray; the 3.5 mm strip to
             locating_pin(px, py)]                                        # the edge is the lane of the loom
    nest = ear_nest(bulkhead, 82.0, -1.0, (y0, y1, -9.0, -0.5))
    MOUNT_REPORT["front bracket " + side] = "ear nest" if nest is not None else "NO ear nest (no bulkhead given)"
    if nest is not None:
        parts.append(nest)
    holes = [cyl((80.0, s * 15.0, -4.5), (1, 0, 0), CLEAR_M2 / 2.0, 6.5),   # M2 x 10 from the front into the standoff
             insert_hole("front tray bracket " + side + " foot", (88.0, s * 15.0, TRAY_TOP - 0.1), (0, 0, 1))]
    return fuse_all(parts).cut(fuse_all(holes))


def bracket_mid(bulkhead=None):
    px, py = TRAY_PINS["bracket_mid"]
    parts = [box(62.5, 66.5, -5.0, 5.0, -11.0, -6.0),                    # 4 mm flange on the mid bulkhead (x 62.5)
             box(62.5, 66.5, -1.2, 1.2, TRAY_TOP, -11.0),                 # leg
             box(58.5, 67.0, -5.0, 5.0, TRAY_TOP, TRAY_TOP + 3.5),        # foot
             locating_pin(px, py)]
    nest = ear_nest(bulkhead, 62.5, -1.0, (-5.0, 5.0, -11.7, -6.0))
    MOUNT_REPORT["mid bracket"] = "ear nest" if nest is not None else "NO ear nest (no bulkhead given)"
    if nest is not None:
        parts.append(nest)
    holes = [insert_hole("mid tray bracket flange", (62.4, 0.0, -8.5), (1, 0, 0)),
             cyl((60.9, 0.0, -8.5), (1, 0, 0), CLEAR_M2 / 2.0, 1.7),      # the screw passes the nest
             insert_hole("mid tray bracket foot", (63.5, 0.0, TRAY_TOP - 0.1), (0, 0, 1), extra=0.6)]
    return fuse_all(parts).cut(fuse_all(holes))


def clip(x0, x1, half_w, body_h, screw_x, owner="clip", pin=None, lead_gap=()):
    """Snap clip for a brick-shaped component lying on the tray (ESC, receiver).  pin: (x, y) of a locating pin
    (clips with one screw); lead_gap: x ranges (g0, g1) where both walls are left out for wires that leave
    sideways, or (g0, g1, side) for the wall on one side only (+1: +y, -1: -y)."""
    z1 = CLIP_FLOOR
    parts = [box(x0, x1, -half_w - 2.0, half_w + 2.0, TRAY_TOP, z1),
             box(x0 + 4.0, x1 - 4.0, half_w + 0.2, half_w + 2.0, z1, z1 + body_h + 0.1),
             box(x0 + 4.0, x1 - 4.0, -half_w - 2.0, -half_w - 0.2, z1, z1 + body_h + 0.1),
             box(x0 + 4.0, x1 - 4.0, half_w - 0.6, half_w + 2.0, z1 + body_h + 0.1, z1 + body_h + 0.8),
             box(x0 + 4.0, x1 - 4.0, -half_w - 2.0, -half_w + 0.6, z1 + body_h + 0.1, z1 + body_h + 0.8)]
    parts += [cyl((sx, 0.0, TRAY_TOP), (0, 0, 1), 2.6, 3.6) for sx in screw_x]
    if pin is not None:
        parts.append(locating_pin(*pin))
    holes = [insert_hole(owner, (sx, 0.0, TRAY_TOP - 0.1), (0, 0, 1)) for sx in screw_x]
    for gap in lead_gap:
        g0, g1 = gap[0], gap[1]
        side = gap[2] if len(gap) > 2 else 0.0
        y0 = -half_w - 2.1 if side <= 0 else half_w - 0.7
        y1 = half_w + 2.1 if side >= 0 else -half_w + 0.7
        holes.append(box(g0, g1, y0, y1, z1, z1 + body_h + 1.0))
    return fuse_all(parts).cut(fuse_all(holes))


# ----------------------------------------------------------------------------------------------- components


def component_placements(hub_xyz, battery_x):
    """Where every bought part sits: name -> (shape builder result, origin, x axis, z axis) in the layout frame."""
    gps_seat = hub_xyz[2] + GPS_PEDESTAL + 1.5
    return {
        "Battery": (avionics.battery_shape(lead_end=1.0), (battery_x, 0.0, BATTERY_TOP), (1, 0, 0), (0, 0, 1)),
        "ESC": (avionics.esc_shape(), (ESC_X, 0.0, CLIP_FLOOR), (1, 0, 0), (0, 0, 1)),
        "BEC": (avionics.bec_shape(), (BEC_XY[0], BEC_XY[1], TRAY_TOP + BEC_TAPE), (1, 0, 0), (0, 0, 1)),
        "Receiver": (avionics.receiver_shape(), (RX_X, 0.0, CLIP_FLOOR), (1, 0, 0), (0, 0, 1)),
        "GPS": (avionics.gps_shape(), (hub_xyz[0], 0.0, gps_seat), (-1, 0, 0), (0, 0, 1)),
        "KitFlightControllerBoard": (avionics.flight_controller_shape(), (FC_X, 0.0, FC_BOARD_Z), (1, 0, 0), (0, 0, 1)),
    }


def fc_hardware():
    out = []
    board_t = avionics.FC_BOARD[2]
    for x, y in FC_HOLES:
        out.append((f"standoff M3 nylon F-F {FC_STANDOFF:g} mm", tube((x, y, TRAY_TOP), (0, 0, 1), 2.75, 1.55, FC_STANDOFF), "nylon"))
        out.append(("grommet, lower", tube((x, y, TRAY_TOP + FC_STANDOFF), (0, 0, 1), 3.5, 1.55, 1.0), "silicone"))
        # upper grommet with the neck that sits in the 4 mm hole of the board
        out.append(("grommet, upper", tube((x, y, FC_BOARD_Z + board_t), (0, 0, 1), 3.5, 1.55, 1.0).fuse(
            tube((x, y, FC_BOARD_Z), (0, 0, 1), 2.0, 1.55, board_t)).removeSplitter(), "silicone"))
        top = FC_BOARD_Z + board_t + 1.0
        out.append(("screw M3 x 6 nylon, top", Part.makeCylinder(2.75, 1.8, V(x, y, top)).fuse(
            Part.makeCylinder(1.5, 6.0, V(x, y, top - 6.0))), "nylon"))
        out.append(("screw M3 x 4 nylon, under the tray", Part.makeCylinder(2.75, 1.8, V(x, y, TRAY_Z0 - 1.8)).fuse(
            Part.makeCylinder(1.5, 4.0, V(x, y, TRAY_Z0))), "nylon"))
    return out


def servo_parts(s):
    """One Hitec HS-55 in the layout frame: case (with lugs, tower, spline), single arm pointing outboard at
    neutral, and its two mounting screws through the lugs into the pilots of the servo tray."""
    origin = (SERVO_AXIS_X, s * SERVO_Y, SERVO_PLATE_TOP)
    shapes = hs55.hs55_shapes(arm_radius=SERVO_ARM_R, arm_direction=(0.0, s))
    case = avionics.placed(shapes["case"], origin)
    horn = avionics.placed(shapes["horn"], origin)
    lug_top = SERVO_PLATE_TOP + hs55.LUG_T
    screws = [screw((x, s * SERVO_Y, lug_top), (0, 0, -1), 6.0, head_d=3.2, head_h=1.2) for x in servo_screw_x()]
    lead = tuple(a + b for a, b in zip(origin, hs55.LEAD_PORT))
    return case, horn, screws, lead


# ----------------------------------------------------------------------------------------------- build


def _add(doc, group, name, shape, label, material, process, stock, notes, colour):
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = shape
    obj.Label = label
    for prop, value in (("Material", material), ("Process", process), ("Supplier_or_stock", stock), ("Notes", notes)):
        obj.addProperty("App::PropertyString", prop, "Manufacturing")
        setattr(obj, prop, value)
    group.addObject(obj)
    if App.GuiUp and colour is not None:
        obj.ViewObject.ShapeColor = colour
    return obj


def remove_kit(doc):
    old = doc.getObject("FrameKit")
    if old is None:
        return
    for child in list(old.Group):
        if child.TypeId == "App::DocumentObjectGroup":
            for grandchild in list(child.Group):
                doc.removeObject(grandchild.Name)
        doc.removeObject(child.Name)
    doc.removeObject(old.Name)


def progress(message):
    """One line with the time into build/kit_build.log: a long build can be followed while FreeCAD is busy."""
    import time
    with open(ROOT + "/build/kit_build.log", "a", encoding="utf-8") as handle:
        handle.write(f"{time.strftime('%H:%M:%S')} {message}\n")


def mechanism_shape(doc, link_name):
    """Solid of a link of the mechanism (MechanismA3) in the layout frame, or None."""
    link, parent = doc.getObject(link_name), doc.getObject("MechanismA3")
    if link is None or parent is None:
        return None
    shape = link.Shape.copy()
    shape.Placement = parent.Placement.multiply(shape.Placement)
    return shape


def set_layout(doc, values):
    """Write {alias: value in mm} into the sheet "Layout" (new rows get the alias in column A)."""
    layout = doc.getObject("Layout")
    if layout is None:
        return None
    for alias, value in values.items():
        cell = layout.getCellFromAlias(alias)
        if cell is None:                     # new row; column A carries the name (pd.parameters needs it)
            row = 1
            while layout.getContents(f"A{row}") or layout.getContents(f"B{row}"):
                row += 1
            layout.set(f"A{row}", alias)
            cell = f"B{row}"
            layout.set(cell, f"={value:g} mm")
            layout.setAlias(cell, alias)
        else:
            layout.set(cell, f"={value:g} mm")
    layout.recompute()
    return layout


def place_component(doc, name, shape, label, expression, colour, properties):
    """A bought part as a Part::Feature in its own frame, placed by an expression on the sheet "Layout" (so that
    it follows the sheet); it replaces the object of that name (the layout box it used to be)."""
    old = doc.getObject(name)
    if old is not None:
        doc.removeObject(name)
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = shape
    obj.Label = label
    for prop, value in properties.items():
        obj.addProperty("App::PropertyString", prop, "Manufacturing")
        setattr(obj, prop, value)
    obj.setExpression("Placement", expression)
    if App.GuiUp:
        obj.ViewObject.ShapeColor = colour
    return obj


def build_kit(doc, report=print):
    kit = json.load(open(ROOT + "/results/generative/frame_kit/frame_kit.json"))
    progress("build_kit: start")
    remove_kit(doc)
    del INSERTS[:]
    SOCKET_REPORT.clear()
    MOUNT_REPORT.clear()
    root = doc.addObject("App::DocumentObjectGroup", "FrameKit")
    root.Label = "FrameKit (generated: tools/hinge_frame.py + tools/freecad/build_frame_kit.py)"
    groups = {}
    for key, label in (("rods", "Kit rods (pultruded carbon)"), ("connectors", "Kit connectors (PA12)"),
                       ("plates", "Kit trays, brackets and clips"), ("hardware", "Kit fasteners, pad and straps"),
                       ("components", "Kit component details (servo arms, FC board)")):
        g = doc.addObject("App::DocumentObjectGroup", "Kit_" + key)
        g.Label = label
        root.addObject(g)
        groups[key] = g
    carbon, nylon, steel, pa12 = (0.15, 0.15, 0.17), (0.95, 0.95, 0.9), (0.6, 0.6, 0.65), (0.93, 0.93, 0.88)
    nodes = kit["nodes"]
    for m, length, shape in boom_rods(kit):
        a, b = nodes[m["a"]]["name"], nodes[m["b"]]["name"]
        _add(doc, groups["rods"], f"KitRod_{a}_{b}", shape, f"Rod {a}-{b} d{m['d']:g} x {length:.1f} mm",
             "pultruded carbon rod", "cut to length, sand the ends, glue with epoxy", f"CFRP rod {m['d']:g} mm",
             f"cut length {length:.1f} mm", carbon)
    by_name = {c["name"]: c for c in kit["connectors"]}
    labels = {"yoke_rear": "rear yoke (bolted to the gearbox rear face, longeron cups)",
              "yoke_front": "front yoke (bolted to the gearbox front face, arch lobes)",
              "collar": "longeron collar", "gps_hub": "front-arch X hub and GPS cradle", "hub": "X hub",
              "anchor": "anchor connector with the longeron cup", "arch_knee": "arch knee with a camera ear",
              "tray_edge": "tray-edge foot",
              "tail_hub": "tail hub (elevon axle)", "head": "head frame (four sockets, plug of the TPU head)"}
    # A right-hand connector is the mirror image of its left-hand twin.  The kernel does not always finish both
    # hands of a part the same way (CF_L could not be finished cleanly with any ball, its mirror image CF_R at the
    # first attempt; FAILURES.md 42): the hand that comes out clean is the master, the other one its mirror image.
    built, part_inserts, kinds = {}, {}, {}

    def mirror_y(shape):
        return shape.mirror(V(0, 0, 0), V(0, 1, 0))

    def is_clean(name):
        return sound(built.get(name)) and "final" not in SOCKET_REPORT.get(name, {})

    def take_from(name, source):
        """The part `name` becomes the mirror image of its twin `source`, with its inserts and its report."""
        built[name] = mirror_y(built[source])
        part_inserts[name] = [(owner.replace(source, name), V(p.x, -p.y, p.z), V(a.x, -a.y, a.z))
                              for owner, p, a in part_inserts[source]]
        pairs = [(name, source)] + [(n, n[:-2] + source[-2:]) for n, host in MERGED_INTO.items() if host == name]
        for target, origin in pairs:
            if origin in SOCKET_REPORT:
                entry = dict(SOCKET_REPORT[origin], mirrored_from=origin)
                if "bleed" in entry:
                    entry["bleed"] = [None if u is None else [u[0], -u[1], u[2]] for u in entry["bleed"]]
                SOCKET_REPORT[target] = entry

    for c in kit["connectors"]:
        kind, name = c["mount"].get("type"), c["name"]
        if kind in BUILT_ELSEWHERE or name in MERGED_INTO or kind == "gps_cradle":
            continue                              # servo tray sockets, wing knuckles, parts printed with another node
        kinds[name] = kind
        twin = name[:-2] + "_L" if name.endswith("_R") else None
        if twin in built and is_clean(twin):
            take_from(name, twin)
        else:
            extra = [by_name[n] for n, host in MERGED_INTO.items() if host == name and n in by_name]
            first = len(INSERTS)
            built[name] = connector_shape(c, extra)
            part_inserts[name] = INSERTS[first:]
            del INSERTS[first:]
            if twin in built and is_clean(name):  # only the right-hand part came out clean
                take_from(twin, name)
        progress(f"connector {name}: volume {built[name].Volume:.1f}"
                 + (f" (mirror image of {SOCKET_REPORT[name]['mirrored_from']})" if "mirrored_from" in SOCKET_REPORT.get(name, {}) else ""))
    for name, shape in built.items():
        kind = kinds[name]
        INSERTS.extend(part_inserts[name])
        _add(doc, groups["connectors"], f"KitConnector_{name}", shape,
             f"Connector {name} ({labels.get(kind, 'node')})", "PA12", "MJF/SLS print", "print",
             "sockets = rod + 0.2 mm, 1.5 mm wall, blended (twin sockets below 45 deg, 1.2 mm fillets), 1 mm bleed hole "
             "at the floor of every bore; flange: M2 heat-set insert or clearance hole; tube seats = 6.0 mm", pa12)
    if "HD" in by_name:
        _add(doc, groups["plates"], "KitHead", head_shell(by_name["HD"]), "Head (bumper), TPU 95A", "TPU 95A",
             "FDM print, standing on its rear end: 4 perimeters (the walls are solid), no infill, no support",
             "print", "the bird's head: pushed over the plug of the head frame until its four bumps snap into the "
             "holes; hollow, it buckles and folds in a crash (estimate: 60 - 120 N, to be confirmed by a drop test) - "
             "replace it after a hard hit", (0.86, 0.47, 0.16))
    for s, length, shape in longerons():
        side = "L" if s > 0 else "R"
        _add(doc, groups["rods"], f"KitLongeron{side}", shape, f"Longeron {side} carbon tube 6 x 4 x {length:.1f} mm",
             "pultruded carbon tube", "cut to length, sand the ends; glue into the yoke and anchor cups, collars slid on "
             "before (the torsion bar runs free inside)", "CFRP tube 6 x 4 mm", f"cut length {length:.1f} mm", (0.1, 0.25, 0.5))
    _add(doc, groups["plates"], "KitServoTray", servo_tray(kit), "Servo tray (boom root)", "PA12", "MJF/SLS print", "print",
         "2 x M2 x 10 through the flange and the rear bulkhead into the gearbox standoffs; 2 x 2 servo mounting screws "
         "(1.6 mm pilots in 3 mm bosses); boom sockets ST_L/ST_R; tie windows in the rails for the servo leads", pa12)
    _add(doc, groups["plates"], "KitFin", fin(), "Dorsal fin 0.5 mm CFRP (54.6 cm^2)", "CFRP plate 0.5 mm",
         "CNC router (DXF export)", "CFRP plate 0.5 mm",
         "tab glued (epoxy) into the slot on top of the tail hub; sits between the elevon spines (8 mm each side)",
         (0.12, 0.12, 0.14))
    keel_length = FIN_KEEL_X[1] - FIN_KEEL_X[0]
    _add(doc, groups["rods"], "KitFinKeel", cyl((FIN_KEEL_X[0], FIN_KEEL_Y, FIN_KEEL_Z), (1, 0, 0), FIN_KEEL_D / 2.0, keel_length),
         f"Fin keel rod d{FIN_KEEL_D:g} x {keel_length:.1f} mm", "pultruded carbon rod",
         "cut to length, sand; glue the front end into the boss of the tail hub (epoxy), then bond the rod to the fin "
         "along its whole length (thin CA, then an epoxy fillet on both sides of the rod)", f"CFRP rod {FIN_KEEL_D:g} mm",
         f"cut length {keel_length:.1f} mm; stiffens the foot of the fin (first fin mode 13.8 -> about 28 Hz)", carbon)
    _add(doc, groups["plates"], "KitTray", tray(), "Avionics tray 1.0 mm CFRP", "CFRP plate 1.0 mm", "CNC router (DXF export)",
         "CFRP sheet 1.0 mm", "battery underneath on the EVA pad with two velcro straps; parts on top screwed from below; "
         "2.1 mm holes for the locating pins of the feet; slots for the cable ties of the harness", carbon)
    progress("servo tray, fin, tray done")
    front, mid = mechanism_shape(doc, "L_BulkheadFront"), mechanism_shape(doc, "L_BulkheadMid")
    _add(doc, groups["plates"], "KitBracketFrontL", bracket_front(1.0, front), "Tray bracket front L", "PA12", "MJF/SLS print", "print",
         "M2 x 10 from the front through the flange and the front bulkhead into the gearbox standoff, the flange nests "
         "the lobe of the bulkhead; foot: M2 from below the tray into an insert, and a 2 mm locating pin", pa12)
    _add(doc, groups["plates"], "KitBracketFrontR", bracket_front(-1.0, front), "Tray bracket front R", "PA12", "MJF/SLS print", "print",
         "mirror of L", pa12)
    _add(doc, groups["plates"], "KitBracketMid", bracket_mid(mid), "Tray bracket mid", "PA12",
         "MJF/SLS print", "print", "M2 from behind the mid bulkhead into an insert, the flange nests the lobe of the "
         "bulkhead; foot: M2 from below the tray into an insert, and a 2 mm locating pin", pa12)
    esc, rx, bec = COMPONENT_BOXES["esc"], COMPONENT_BOXES["rx"], COMPONENT_BOXES["bec"]
    _add(doc, groups["plates"], "KitEscClip",
         clip(ESC_CLIP_X[0], ESC_CLIP_X[1], esc[1] / 2.0, esc[2], (TRAY_SCREWS["esc_clip_rear"][0], TRAY_SCREWS["esc_clip_front"][0]),
              "ESC clip"),
         f"ESC clip ({esc[0]:g} x {esc[1]:g} x {esc[2]:g} ESC)", "PA12", "MJF/SLS print", "print",
         "ESC snaps under the lips; two screws; the leads leave aft on both sides of the rear boss", pa12)
    _add(doc, groups["plates"], "KitRxClip",
         clip(RX_CLIP_X[0], RX_CLIP_X[1], rx[1] / 2.0, rx[2], (TRAY_SCREWS["rx_clip"][0],), "receiver clip", pin=TRAY_PINS["rx_clip"],
              lead_gap=(RX_COAX_GAP,)),
         f"Receiver clip ({rx[0]:g} x {rx[1]:g} x {rx[2]:g})", "PA12", "MJF/SLS print", "print",
         "receiver snaps under the lips; one screw and a 2 mm locating pin; the right wall is left out at the antenna "
         "socket: the coax leaves sideways", pa12)
    progress("brackets and clips done")
    hub = next((c for c in kit["connectors"] if c["mount"].get("type") == "gps_hub"), None)
    hub_xyz = hub["xyz"] if hub is not None else (119.5, 0.0, 38.5)
    # ---- the bought parts: sizes and positions into the sheet "Layout", shapes placed from the sheet
    values = {}
    for key, (length, width, height) in COMPONENT_BOXES.items():
        values.update({key + "_l": length, key + "_w": width, key + "_h": height})
    servo_centre_x = SERVO_AXIS_X + (hs55.X_FAR_END + hs55.X_LEAD_END) / 2.0
    values.update({"bat_z": BATTERY_TOP - BATTERY_H / 2.0, "esc_x": ESC_X, "esc_z": CLIP_FLOOR + esc[2] / 2.0,
                   "bec_x": BEC_XY[0], "bec_y": BEC_XY[1], "bec_z": TRAY_TOP + BEC_TAPE + bec[2] / 2.0,
                   "rx_x": RX_X, "rx_z": CLIP_FLOOR + rx[2] / 2.0, "fc_x": FC_X, "fc_z": FC_BOARD_Z + 2.4,
                   "fc_l": avionics.FC_BOARD[0], "fc_w": avionics.FC_BOARD[1], "fc_h": 4.8,
                   "servo_axis_x": SERVO_AXIS_X, "servo_plate_z": SERVO_PLATE_TOP, "servo_x": servo_centre_x,
                   "servo_y": SERVO_Y, "servo_z": SERVO_PLATE_TOP - hs55.LUG_Z + hs55.TOWER_H / 2.0,
                   "gps_x": hub_xyz[0], "gps_z": hub_xyz[2] + GPS_PEDESTAL + 1.5 + COMPONENT_BOXES["gps"][2] / 2.0})
    layout = doc.getObject("Layout")
    battery_x = BATTERY_SLIDE[0]
    if layout is not None:
        current = layout.get("bat_x")
        current = current.Value if hasattr(current, "Value") else float(current)
        battery_x = min(max(current, BATTERY_SLIDE[0]), BATTERY_SLIDE[1])
    values["bat_x"] = battery_x
    set_layout(doc, values)
    if doc.getObject("FlightController") is not None:        # the old layout envelope of the flight controller
        doc.removeObject("FlightController")
    ports = {}
    upright = "rotation(vector(0; 0; 1); 0 deg)"
    facing_aft = "rotation(vector(0; 0; 1); 180 deg)"
    bought = {"Material": "bought part", "Process": "buy"}
    specs = {
        "Battery": ("Battery Gens ace 3S 1300 mAh 25C (72 x 35 x 24, 108 g)",
                    f"placement(vector(Layout.bat_x; 0 mm; Layout.bat_z + Layout.bat_h / 2); {upright})", (0.2, 0.3, 0.75),
                    "Gens ace 3S1P 1300 mAh 25C soft case", "discharge leads 14 AWG with XT60, balance lead JST-XH"),
        "ESC": ("ESC Hobbywing XRotor Micro 20A BLHeli (24 x 13.9 x 5.5, 7 g)",
                f"placement(vector(Layout.esc_x; 0 mm; Layout.esc_z - Layout.esc_h / 2); {upright})", (0.1, 0.1, 0.12),
                "Hobbywing XRotor Micro 20A BLHeli, 30901066", "20 A continuous / 30 A peak, 2-4S, no BEC; motor tabs forward"),
        "BEC": ("BEC Matek Micro BEC 6-30 V to 5 V (14 x 10 x 3, 1 g)",
                f"placement(vector(Layout.bec_x; Layout.bec_y; Layout.bec_z - Layout.bec_h / 2); {upright})", (0.05, 0.35, 0.2),
                "Matek Systems MBEC6S", "1.5 A continuous, 2.5 A peak: supply of the two servos; on double-sided foam tape, "
                "its four pads forward: 6-30V IN and GND from the battery pads of the ESC, 5V OUT and GND to the "
                "servo-rail pads of the flight controller"),
        "Receiver": ("Receiver RadioMaster RP1 V2 ExpressLRS (13 x 11 x 3, 2.2 g)",
                     f"placement(vector(Layout.rx_x; 0 mm; Layout.rx_z - Layout.rx_h / 2); {upright})", (0.1, 0.1, 0.12),
                     "RadioMaster RP1 V2 ExpressLRS 2.4 GHz nano receiver", "65 mm U.FL T antenna on the nose bar"),
        "GPS": ("GPS + compass, generic M10 module (22 x 22 x 8.2, 7.8 g)",
                f"placement(vector(Layout.gps_x; 0 mm; Layout.gps_z - Layout.gps_h / 2); {facing_aft})", (0.85, 0.8, 0.6),
                "M10 GPS + compass module, 22 x 22 mm (GEPRC GEP-M10 class)", "connector forward; foam tape and a cable tie"),
    }
    placements = component_placements(hub_xyz, battery_x)
    for name, (label, expression, colour, stock, notes) in specs.items():
        (shape, local_ports), origin, x_axis, z_axis = placements[name]
        place_component(doc, name, shape, label, expression, colour, dict(bought, Supplier_or_stock=stock, Notes=notes))
        ports[name] = avionics.placed_ports(local_ports, origin, x_axis, z_axis)
    (fc_shape, fc_ports), fc_origin, fc_x, fc_z = placements["KitFlightControllerBoard"]
    _add(doc, groups["components"], "KitFlightControllerBoard", avionics.placed(fc_shape, fc_origin, fc_x, fc_z),
         "Flight controller, generic 30.5 mm board (36 x 36, 9 g)", "PCB", "buy", "30.5 x 30.5 mm flight controller (F405 class)",
         "on four grommets; battery and motor pads and the two servo headers aft, receiver and GPS connectors forward",
         (0.1, 0.45, 0.2))
    ports["FlightController"] = avionics.placed_ports(fc_ports, fc_origin, fc_x, fc_z)
    for s, side in ((1.0, "L"), (-1.0, "R")):
        case, horn, tab_screws, lead = servo_parts(s)
        sign = "" if s > 0 else "-"
        servo = place_component(
            doc, "Servo" + side, hs55.case_shape(), f"Servo {side} Hitec HS-55 (22.8 x 11.6 x 24, 8 g)",
            f"placement(vector(Layout.servo_axis_x; {sign}Layout.servo_y; Layout.servo_plate_z); {upright})",
            (0.12, 0.12, 0.14), dict(bought, Supplier_or_stock="Hitec HS-55", Notes="lugs on the servo tray, lead forward"))
        _add(doc, groups["components"], f"KitServoHorn{side}", horn, f"Servo {side} arm (single arm, hole at {SERVO_ARM_R} mm)",
             "part of the servo", "buy", "arm from the horn set of the HS-55, cut to one arm",
             "points outboard at neutral, perpendicular to the pushrod; screw-lock connector in the 1.5 mm hole", (0.9, 0.9, 0.9))
        for shape in tab_screws:
            _add(doc, groups["hardware"], "KitScrew", shape, f"Screw 2 x 8 self-tapping - servo {side} mounting screw",
                 "steel", "buy", "servo mounting screw 2 x 8 (supplied with the servo)", "", steel)
        ports["Servo" + side] = {"lead": (lead, (1.0, 0.0, 0.0))}
    # the motor's leads leave the stub under its base (tools/freecad/hacker_a10.py)
    motor = mechanism_shape(doc, "L_Motor")
    if motor is not None:
        stub = min(motor.Faces, key=lambda f: (f.BoundBox.ZMax, f.BoundBox.ZMin))
        centre = stub.BoundBox.Center
        ports["Motor"] = {"leads": ((centre.x, centre.y, stub.BoundBox.ZMin), (0.0, 0.0, -1.0))}
    with open(ROOT + "/results/generative/frame_kit/ports.json", "w") as handle:
        json.dump({"_doc": "Where the wires leave the bought parts: name -> port -> [point, direction], layout frame mm. "
                           "Written by tools/freecad/build_frame_kit.py, read by tools/freecad/build_wiring.py.",
                   "battery_x": battery_x, "battery_slide": list(BATTERY_SLIDE), "lead_side": LEAD_SIDE,
                   "ports": ports, "tray_ties": {k: list(v) for k, v in TRAY_TIES.items()}}, handle, indent=1)
    _add(doc, groups["hardware"], "KitPad", pad(), "Battery pad, EVA 3 mm", "EVA foam", "cut", "EVA sheet 3 mm",
         "cut-outs for the screw heads under the tray", (0.2, 0.2, 0.2))
    bec_l, bec_w, _ = COMPONENT_BOXES["bec"]
    _add(doc, groups["hardware"], "KitBecTape",
         box(BEC_XY[0] - bec_l / 2.0, BEC_XY[0] + bec_l / 2.0, BEC_XY[1] - bec_w / 2.0, BEC_XY[1] + bec_w / 2.0, TRAY_TOP,
             TRAY_TOP + BEC_TAPE),
         f"BEC foam tape {bec_l:g} x {bec_w:g} x {BEC_TAPE:g} mm", "double-sided foam tape", "cut", "double-sided foam tape 1 mm",
         "holds the BEC on the tray", (0.85, 0.85, 0.8))
    for k, shape in enumerate(straps()):
        _add(doc, groups["hardware"], f"KitStrap{k + 1}", shape, f"Battery strap {k + 1} (velcro 10 mm)", "velcro", "buy",
             "velcro strap 10 x 200 mm", "through the slot on the right, round the edge of the tray and the two "
             "discharge leads on the left", (0.1, 0.1, 0.1))
    countersunk = Part.makeCone(0.95, 1.9, 0.95, V(41.85, 0.0, 42.5), V(1, 0, 0)).fuse(
        Part.makeCylinder(1.0, 3.9, V(41.85, 0.0, 42.5), V(-1, 0, 0)))
    countersunk_front = Part.makeCone(0.95, 1.9, 0.95, V(81.45, 0.0, 42.5), V(-1, 0, 0)).fuse(
        Part.makeCylinder(1.0, 3.9, V(81.45, 0.0, 42.5), V(1, 0, 0)))
    screws = [("RB_T connector to the rear bulkhead (countersunk M2 CAD 4.85 overall, HOLD, head flush in the bulkhead)", countersunk),
              ("CF_T connector to the front bulkhead (countersunk M2 CAD 4.85 overall, HOLD, head flush in the bulkhead)", countersunk_front)]
    for by, bz in YOKE_BOLTS:                  # yokes: countersunk from inside the gearbox into the yoke inserts
        screws.append((f"rear yoke y{by:+.0f} (countersunk M2 CAD 4.85 overall, HOLD, head flush in the rear bulkhead)",
                       countersunk.copy().translated(V(0.0, by, bz - 42.5))))
        screws.append((f"front yoke y{by:+.0f} (countersunk M2 CAD 4.85 overall, HOLD, head flush in the front bulkhead)",
                       countersunk_front.copy().translated(V(0.0, by, bz - 42.5))))
    for y in (15.0, -15.0):    # M2 x 10 replace the gearbox standoff screws: kit flange + bulkhead + 4.5 mm thread
        screws.append((f"servo tray + rear bulkhead into standoff y{y:+.0f} (M2 x 10)", screw((37.3, y, -4.5), (1, 0, 0), 10.0)))
        screws.append((f"front tray bracket + front bulkhead into standoff y{y:+.0f} (M2 x 10)", screw((86.0, y, -4.5), (-1, 0, 0), 10.0)))
    screws.append(("mid tray bracket", screw((61.0, 0.0, -8.5), (1, 0, 0), 4.8)))
    for name, (x, y) in TRAY_SCREWS.items():
        screws.append((f"tray: {name} (M2 x 4 into the insert)", screw((x, y, TRAY_Z0), (0, 0, 1), 4.0)))
    for s in (1.0, -1.0):
        screws.append((f"anchor connector y{s * ANCHOR_BOLT_Y:+.0f} (tapped M2 in the anchor)",
                       screw((-71.0, s * ANCHOR_BOLT_Y, 31.5), (0, 0, 1), 7.0)))
    for name, shape in screws:
        if "countersunk" in name:
            _add(doc, groups["hardware"], "KitScrew", shape, f"Screw M2 countersunk - {name}", "stainless A2", "buy",
                 "M2 ISO 10642", "", steel)
        else:
            _add(doc, groups["hardware"], "KitScrew", shape, f"Screw M2 button head - {name}", "stainless A2", "buy",
                 "M2 ISO 7380", "", steel)
    for name, shape, material in fc_hardware():
        _add(doc, groups["hardware"], "KitFcHardware", shape, f"FC {name}", material, "buy", name, "", nylon)
    for owner, point, axis in INSERTS:           # every M2 screw that does not go into metal ends in one of these
        _add(doc, groups["hardware"], "KitInsert", insert_shape(point, axis), f"Heat-set insert M2 x 3 - {owner}", "brass",
             "buy", "M2 x 3 mm heat-set insert for plastic, OD 3.2-3.5 mm (knurled brass)",
             "melted into the 3.2 mm hole with a soldering iron (220 C), flush with the face", (0.8, 0.65, 0.25))
    progress("components, fasteners, inserts done; recompute")
    doc.recompute()
    with open(ROOT + "/results/generative/frame_kit/socket_report.json", "w") as handle:
        json.dump({"sockets": SOCKET_REPORT, "mounts": MOUNT_REPORT}, handle, indent=1, default=str)
    unrounded = {name: r.get("left") for name, r in SOCKET_REPORT.items() if r.get("left")}
    junctions = {name: r["junction"]["left"] for name, r in SOCKET_REPORT.items() if r.get("junction", {}).get("left")}
    summary = (f"FrameKit: {sum(len(g.Group) for g in groups.values())} parts; sockets without a fillet: {unrounded or 'none'}; "
               f"flange junctions left sharp: {sorted(junctions) or 'none'}; mounts: {MOUNT_REPORT}")
    progress("build_kit: " + summary)
    report(summary)
    return root
