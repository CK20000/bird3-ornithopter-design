# FreeCAD macro: wings, tail (split elevons) and the tail steering of bird3 in cad/bird3_airframe.FCStd
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/build_frame_kit.py").read())    # helpers + FrameKit
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/build_wings_tail.py").read())
#     build_wings_tail(App.getDocument("bird3_airframe"))
#
# Everything is built in the layout frame (mm) at the pose of the CAD (crank angle 0: spar 12.1 deg above the
# horizontal, elevons at 0 deg) into the group "WingsAndTail", one object per manufactured part, with the
# Manufacturing properties (Material, Process, Supplier_or_stock, Notes) that tools/kit_bom.py reads.
#
# Wing (per side): planform = the simulated planform (airframes/bird3/airframe.json, bird2's wing); section = the
#   simulator's wing section, a 4 % cambered plate.  The structure is the owner's sketch of 13 Dec - leading-edge
#   spar, root rib and ONE diagonal form a triangle - with a few printed aerofoil ribs threaded on that truss; the
#   fabric lies on the ribs and is sewn to them.  Nothing is laminated over a mould and nothing floats.
#   spar         5 x 3 mm pultruded carbon tube glued into the spar socket of the mechanism (bore 5 mm), to r 400 mm,
#                3 x 2 mm carbon tube glued 25 mm into its bore, to the tip (r 550 mm)
#   root fitting PA12 collar on the spar outboard of the socket with the socket of the root rib and the tab the
#                tack (front root corner) of the sail is lashed to
#   root rib     3 mm carbon rod parallel to the flapping axis (r 30.5 mm): held in the root fitting at the shoulder
#                and, 144 mm behind it, in the rear knuckle, a PA12 arm on a polymer plain bearing (6 x 8 x 6) that
#                turns on the frame's longeron tube - i.e. on the flapping axis itself.  The wing root is held at two
#                points of the hinge line and cannot twist about the spar.
#   diagonal     2 mm carbon rod from a socket in the rear knuckle to the junction fitting on the spar at r 340 mm
#                (62 % of the span): it closes the triangle and is the rear support of the inner ribs
#   junction     PA12 Y fitting glued on the spar tube with the socket of the diagonal and its own aerofoil rib
#   ribs         PA12 (MJF/SLS), one piece each: truss web 0.8 mm, top flange 3 x 0.8 mm along the aerofoil line.
#                rib 0 sits on the root rib rod (four sleeves, the last one is the nock the clew is lashed to);
#                ribs 1, 2 (r 135, 240 mm) have a collar on the spar tube and a boss on the diagonal: two
#                supports, the inner wing keeps its section; rib 3 (r 343 mm, part of the junction fitting) and
#                rib 4 (r 445 mm) have one collar: the outer wing twists with the spar (washout under load)
#   aerofoil     membrane line eta = h + 4 f s (1 - s), s = xi / xi_te, f = 4 % of the chord, h = radius of the
#                spar: a parabolic arc from the top of the spar to the trailing edge, zero incidence
#   sail         ripstop polyester (Icarex PC31 class) with the methods of kite and sail making and of fabric-
#                covered aircraft (docs/wing_design.md): leading-edge sleeve round the spar in segments between the
#                collars (seam tape + straight stitch); bonded to every rib flange with seam tape and laced round
#                the rib's top chord through the truss openings and lacing holes (rib lacing, pitch 12 mm), 12 mm
#                finishing tape over the stitches; double-folded trailing-edge hem with a leech line tied to the
#                root nock, to the eye in every rib tail and to the tip nock; the three corners (tack, clew, head)
#                carry Dacron patches with 2 mm eyelets and are lashed to the root-fitting tab, the nock of rib 0
#                and the nock of the tip cap.  Modelled 0.1 mm thick at 50 g/m^2 (cloth, seam tape, thread).
#   tip cap      PA12 on the tip rod with the nock groove of the head lashing and the leech line
# Tail (per half): an elevon on the 2 mm steel axle in the tail hub (press fit in the hub, the elevons run on it
#   between a PTFE washer and a wheel collar).  Root fitting (PA12) = hub + spine socket + 10 mm horn; frame of
#   pultruded carbon rods (spine 2 mm along the inner edge, leading edge 1.5 mm with a corner connector, one 1 mm
#   batten; the thinner rods sit higher so that all tops lie in one plane), membrane glued on top of the frame
#   with cut-outs at the connectors, end caps.
# Steering (per side): servo arm (FrameKit) -> screw-lock connector -> 0.8 mm music wire in a PTFE liner (2 x 1)
#   inside a 3 x 0.5 mm aluminium guide tube bent flat to the route of tools/route_tail_pushrods.py
#   (results/generative/tail_controls/route.json), front end glued in the bridge of the servo tray, middle in a
#   snap clip on the AN-C71_B rod, rear end in the tail anchor clip on the C71_B-TAIL rod -> 20 mm free wire ->
#   Z-bend in the elevon horn.  +-45 deg at the servo = +-30 deg at the elevon (arm 7.1 mm, horn 10 mm).
import json
import math

import FreeCAD as App
import Part

WT_ROOT = "D:/vector/ornithopter-v4/ornithopter-v3"
V = App.Vector

SPAR_OD, SPAR_ID = 5.0, 3.0
SPAR_TUBE_END = 400.0
TIP_ROD_D, TIP_ROD_ID, TIP_ROD_START = 3.0, 2.0, 375.0   # tip spar: 3 x 2 mm tube
WING_TIP_R = 550.0
ROOT_COLLAR = (26.5, 34.5)
ROOT_BATTEN_R = 30.5
ROOT_RIB_D = 3.0
DIAGONAL_D = 2.0                              # diagonal spar: knuckle -> junction fitting on the spar
JUNCTION_R = 340.0                            # where the diagonal meets the spar (62 % of the span)
KNUCKLE_X, KNUCKLE_LEN = -44.0, 6.0           # wing rear knuckle on the longeron (tools/hinge_frame.py X_KNUCKLE)
BUSH = (8.0, 6.0)                             # polymer plain bearing OD x ID (on the 6 mm longeron)
CAMBER = 0.04                                 # membrane line: parabolic arc, 4 % of the chord (the simulator's section)
MEMBRANE_T = 0.1
MEMBRANE_END_R = 541.5
MEMBRANE_ROOT_R = ROOT_BATTEN_R - 1.5         # root edge = inner edge of the flange of rib 0
# Aerofoil ribs (PA12, printed in one piece)
RIB_WEB_T = 0.8
RIB_FLANGE_W, RIB_FLANGE_T = 3.0, 0.8
RIB_BAND_TOP, RIB_BAND_LOW = 0.2, 0.5         # truss web: solid bands under the flange and along the lower edge
RIB_MEMBER, RIB_BAY = 1.0, 12.0               # member width, bay (= lacing pitch)
RIB_WALL = 1.2                                # collars, bosses, sleeves
RIB_TAIL_DEPTH = 2.6                          # least web depth under the flange (room for a lacing hole)
LACING_HOLE_D = 1.2
LACING_LAND = 0.6                             # web left between a lacing hole and the flange
INNER_RIBS_R = (135.0, 240.0)                 # ribs 1, 2: collar on the spar tube, boss on the diagonal
JUNCTION_RIB_R = JUNCTION_R + 3.5             # rib 3, part of the junction fitting
TIP_RIBS_R = (445.0,)                         # rib 4: one collar on the tip spar
# Sail details
TAPE_W, TAPE_T = 12.0, 0.08                   # finishing tape over every rib (adhesive ripstop)
PATCH_T = 0.2                                 # corner patches, Dacron 170 g/m^2
PATCH_SPAN, PATCH_CHORD = 25.0, 0.16          # root corner patches: span [mm], chord fraction
TIP_PATCH_R = 505.0                           # the tip patch covers the sail from here to its end
EYELET_HOLE, EYELET_FLANGE = 2.0, 4.0         # brass eyelets in the corner patches
TACK_EYE = (35.4, 9.0)                        # (r, xi) of the tack eyelet = hole of the root-fitting tab
CLEW_EYE = (35.5, 164.0)
HEAD_EYE = (537.5, 6.0)

AXLE_HALF = 16.3                     # axle y extent
HUB_HALF = 5.0                       # tail hub block |y|
WASHER_T = 0.3
FITTING_W = 8.0                      # elevon hub width (y)
HORN_R = 10.0                        # elevon horn hole below the axle
SPINE_Y = 9.3
TAIL_A = (-220.0, SPINE_Y)           # spine / leading-edge corner
TAIL_B = (-223.0, 54.2)              # leading-edge kink (corner connector)
TAIL_C = (-353.8, 113.1)             # tip
TAIL_D_X = -401.5                    # inner trailing-edge corner (spine end)
TAIL_SPINE_END = -400.0
# Spine and root part of the leading edge are 3 x 2 mm carbon TUBES (the stock of the wing tip) since the
# vibration analysis (tools/airframe_modes.py, docs/structure_fea.md): with a 2 mm rod and a 1.5 mm rod the outer
# frame of the elevon rocked about them at 8.7 - 9.4 Hz, inside the wing-beat range; with the tubes at 17 Hz.
ELEVON_SPINE_D, ELEVON_LE_D, ELEVON_BATTEN_D = 3.0, 1.5, 1.0
ELEVON_SPINE_ID = 2.0
ELEVON_LE_ROOT = (3.0, 2.0)          # leading edge between the corners A and B: OD, ID
ELEVON_LE_LAP = 1.0                  # the membrane reaches this far in front of the leading-edge rod axes
WIRE_D, LINER = 0.8, (2.0, 1.0)
GUIDE = (3.0, 2.0)
EZ_X = 25.5                          # output axes of the servos (tools/freecad/build_frame_kit.py, SERVO_AXIS_X)
SERVO_ARM_TOP = 2.5 + 11.1           # servo plate 2.5 + top of the HS-55 arm above the lug plane (hitec_hs55.Z_HORN_TOP)
SERVO_ARM_T = 1.0


# ----------------------------------------------------------------------------------------------- geometry helpers


def _shape_in_layout(doc, name):
    obj = doc.getObject(name)
    shape = obj.Shape.copy()
    if obj.TypeId == "App::Link":
        shape.Placement = doc.getObject("MechanismA3").Placement.multiply(shape.Placement)
    return shape


def wing_frame(doc):
    """Hinge point H on the spar line, span direction u at the CAD pose, chord c (aft), normal n (up) - left wing."""
    socket = _shape_in_layout(doc, "L_SparSocketL")
    bore = [f for f in socket.Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - SPAR_OD / 2) < 1e-6]
    bore = max(bore, key=lambda f: f.Area)
    u = V(bore.Surface.Axis)
    if u.y < 0:
        u = -u
    bar = _shape_in_layout(doc, "L_TorsionBarL")
    hinge = [f for f in bar.Faces if isinstance(f.Surface, Part.Cylinder)][0].Surface.Center
    p = bore.Surface.Center
    t = -((p.y - hinge.y) * u.y + (p.z - hinge.z) * u.z) / (u.y ** 2 + u.z ** 2)
    H = p + u * t
    radii = [(V(v.Point) - H).dot(u) for v in bore.Vertexes]
    elevation = math.degrees(math.atan2(u.z, u.y))
    c = V(-1, 0, 0)
    n = u.cross(c)                                   # (0, -sin e, cos e): up (u x c; c x u points down)
    return {"H": H, "u": u, "c": c, "n": n, "elevation": elevation, "bore_r": (min(radii), max(radii)),
            "hinge_y": hinge.y, "hinge_z": hinge.z}


def planform(name):
    airframe = json.load(open(WT_ROOT + "/airframes/bird3/airframe.json"))
    surface = next(s for s in airframe["surfaces"] if s["name"] == name)
    link = next(l for l in airframe["links"] if l["name"] == surface["link"])
    length = surface["planform"]["span_length"] * 1000.0
    joint_x = link["joint"]["xyz"][0] * 1000.0
    return [(eta * length, chord * 1000.0, le * 1000.0 + joint_x) for eta, chord, le in surface["planform"]["stations"]]


def interp(rows, r, k):
    for a, b in zip(rows, rows[1:]):
        if a[0] <= r <= b[0]:
            w = 0.0 if b[0] == a[0] else (r - a[0]) / (b[0] - a[0])
            return a[k] + w * (b[k] - a[k])
    return rows[-1][k] if r > rows[-1][0] else rows[0][k]


GAP_R = 0.1                                    # radial clearance of a glued bore (rod + 0.2 mm, as in the frame kit)


def top_height(r):
    """Height of the membrane line above the spar axis at the spar: the radius of the tube, of the tip rod outboard."""
    lo, hi = SPAR_TUBE_END, SPAR_TUBE_END + 4.0
    if r <= lo:
        return SPAR_OD / 2.0
    if r >= hi:
        return TIP_ROD_D / 2.0
    return SPAR_OD / 2.0 + (r - lo) / (hi - lo) * (TIP_ROD_D / 2.0 - SPAR_OD / 2.0)


class WingSection:
    """Membrane line of the wing at span r in the local coordinates (xi aft of the spar axis, eta along n):
    eta = top + 4 f s (1 - s) with s = xi / xi_te, i.e. a quadratic Bezier with the poles (0, top),
    (xi_te / 2, top + 2 f), (xi_te, top).  f = CAMBER x chord."""

    def __init__(self, frame, stations, r):
        chord = interp(stations, r, 1)
        x_le = interp(stations, r, 2)
        self.r = r
        self.chord = chord
        self.xi_te = frame["H"].x - x_le + chord        # trailing edge; the leading edge is the front of the spar
        self.top = top_height(r)
        self.camber = CAMBER * chord

    def poles(self):
        return ((0.0, self.top), (self.xi_te / 2.0, self.top + 2.0 * self.camber), (self.xi_te, self.top))

    def eta(self, xi):
        s = xi / self.xi_te
        return self.top + 4.0 * self.camber * s * (1.0 - s)


class MembraneSurface:
    """The lower face of the sail: the membrane lines of a list of spans, ruled between neighbours.  Between two of
    them the line is again a quadratic Bezier with interpolated poles, so a strip built through the same spans has
    exactly the faces of the sail (rib flanges under it, tapes and patches on it)."""

    def __init__(self, frame, stations, rib_sections):
        self.frame = frame
        zones = [(max(sec.r - TAPE_W / 2.0, MEMBRANE_ROOT_R), sec.r + TAPE_W / 2.0, sec) for sec in rib_sections]
        radii = {MEMBRANE_ROOT_R, MEMBRANE_END_R, SPAR_TUBE_END, SPAR_TUBE_END + 4.0, TIP_PATCH_R,
                 MEMBRANE_ROOT_R + PATCH_SPAN}
        radii |= {s[0] for s in stations if MEMBRANE_ROOT_R < s[0] < MEMBRANE_END_R}
        self.poles = {r: WingSection(frame, stations, r).poles() for r in radii
                      if not any(lo - 0.5 < r < hi + 0.5 for lo, hi, _ in zones)}
        for lo, hi, sec in zones:
            for r in (max(sec.r - RIB_FLANGE_W / 2.0, MEMBRANE_ROOT_R), sec.r + RIB_FLANGE_W / 2.0):
                self.poles[r] = sec.poles()                # the same line across the flange: an extrusion
            for r in (lo, hi):
                if r not in self.poles:
                    self.poles[r] = WingSection(frame, stations, r).poles()
        self.radii = sorted(self.poles)

    def poles_at(self, r):
        radii = self.radii
        if r <= radii[0]:
            return self.poles[radii[0]]
        if r >= radii[-1]:
            return self.poles[radii[-1]]
        for a, b in zip(radii, radii[1:]):
            if a <= r <= b:
                w = (r - a) / (b - a)
                return tuple((pa[0] + w * (pb[0] - pa[0]), pa[1] + w * (pb[1] - pa[1]))
                             for pa, pb in zip(self.poles[a], self.poles[b]))

    def xi_te(self, r):
        return self.poles_at(r)[2][0]

    def point(self, r, xi, offset=0.0):
        """Point of the lower face of the sail at (r, xi), raised by offset; and the slope d eta / d xi there."""
        (x0, e0), (x1, e1), (x2, e2) = self.poles_at(r)
        s = xi / x2
        eta = (1 - s) ** 2 * e0 + 2 * s * (1 - s) * e1 + s * s * e2
        slope = 2.0 * ((1 - s) * (e1 - e0) + s * (e2 - e1)) / x2
        return local_point(self.frame, r, xi, eta + offset), slope

    def wire(self, r, s0, s1, low, high):
        """Closed section at span r of a strip between the chord fractions s0 and s1 and the heights low and high
        above the membrane line."""
        (x0, e0), (x1, e1), (x2, e2) = self.poles_at(r)

        def blossom(a, b):
            w0, w1, w2 = (1 - a) * (1 - b), (1 - a) * b + a * (1 - b), a * b
            return w0 * x0 + w1 * x1 + w2 * x2, w0 * e0 + w1 * e1 + w2 * e2

        sub = (blossom(s0, s0), blossom(s0, s1), blossom(s1, s1))
        lower = [local_point(self.frame, r, x, e + low) for x, e in sub]
        upper = [local_point(self.frame, r, x, e + high) for x, e in sub]
        first, second = Part.BezierCurve(), Part.BezierCurve()
        first.setPoles(lower)
        second.setPoles(list(reversed(upper)))
        return Part.Wire([first.toShape(), Part.LineSegment(lower[2], upper[2]).toShape(), second.toShape(),
                          Part.LineSegment(upper[0], lower[0]).toShape()])

    def strip(self, r0, r1, s0, s1, low, high):
        """Solid strip of the sail's shape between two spans, ruled through every span in between."""
        radii = [r0] + [r for r in self.radii if r0 + 1e-6 < r < r1 - 1e-6] + [r1]
        solid = Part.makeLoft([self.wire(r, s0, s1, low, high) for r in radii], True, True)
        if solid.Volume < 0:
            solid.reverse()
        return solid


def local_point(frame, r, xi, eta):
    return frame["H"] + frame["u"] * r + frame["c"] * xi + frame["n"] * eta


def local_box(frame, r0, r1, xi0, xi1, eta0, eta1):
    return framed_box(local_point(frame, r0, xi0, eta0), frame["c"], frame["n"], frame["u"],
                      (xi1 - xi0, eta1 - eta0, r1 - r0))


def framed_box(origin, ex, ey, ez, lengths):
    """Box with its edges along the orthonormal ex, ey, ez from origin.  The matrix is applied directly
    (App.Rotation from a matrix is unreliable for 180 deg turns, which these frames often are)."""
    m = App.Matrix(ex.x, ey.x, ez.x, origin.x, ex.y, ey.y, ez.y, origin.y, ex.z, ey.z, ez.z, origin.z, 0, 0, 0, 1)
    return Part.makeBox(*lengths).transformGeometry(m)


def sleeve_socket(node, direction, d, s0, depth, wall=1.5, gap=0.1):
    """Printed socket for a rod of diameter d leaving node along direction: (sleeve, bore, rod start point)."""
    e = V(direction)
    e.normalize()
    r_out = d / 2 + gap + wall
    sleeve = Part.makeCylinder(r_out, s0 + depth, node, e)
    bore = Part.makeCylinder(d / 2 + gap, depth + 0.05, node + e * s0, e)
    return sleeve, bore, node + e * s0


def rod_between(p0, p1, d):
    e = p1 - p0
    length = e.Length
    e.normalize()
    return Part.makeCylinder(d / 2.0, length, p0, e), length


def refined(shape):
    """removeSplitter where it gives a valid shape: it repairs most boolean results, but on a fuse with a ruled
    loft (the sail) it can return an unorientable shell - then the unrefined result is kept."""
    try:
        clean = shape.removeSplitter()
    except Exception:
        return shape
    if clean.isValid() or not shape.isValid():
        return clean
    return shape


def fuse_list(shapes):
    out = shapes[0]
    if len(shapes) > 1:
        out = out.multiFuse(shapes[1:])
    return refined(out)


def mirror_y(shape):
    return shape.mirror(V(0, 0, 0), V(0, 1, 0))


def oriented_box(origin, ex, ey, lengths, offsets):
    """Box with edges along ex, ey and ex x ey (right-handed), lengths (lx, ly, lz), starting at origin + offsets."""
    ex, ey = V(ex), V(ey)
    ex.normalize()
    ey.normalize()
    ez = ex.cross(ey)
    return framed_box(origin + ex * offsets[0] + ey * offsets[1] + ez * offsets[2], ex, ey, ez, lengths)


# ----------------------------------------------------------------------------------------------- wing


def piecewise(knots, x):
    """Linear interpolation through (x, y) knots; constant outside."""
    if x <= knots[0][0]:
        return knots[0][1]
    for (xa, ya), (xb, yb) in zip(knots, knots[1:]):
        if x <= xb:
            return ya + (yb - ya) * (x - xa) / (xb - xa)
    return knots[-1][1]


def _polygon_wire(frame, r, points):
    pts = [local_point(frame, r, x, e) for x, e in points]
    return Part.makePolygon(pts + [pts[0]])


def _inset_triangle(tri, inset, least=0.9):
    """The triangle moved inwards by inset on every side, or None when what is left is smaller than least."""
    (ax, ay), (bx, by), (cx, cy) = tri
    a, b, c = math.hypot(bx - cx, by - cy), math.hypot(ax - cx, ay - cy), math.hypot(ax - bx, ay - by)
    area = abs((bx - ax) * (cy - ay) - (cx - ax) * (by - ay)) / 2.0
    perimeter = a + b + c
    rho = 2.0 * area / perimeter
    if rho - inset < least:
        return None
    ix, iy = (a * ax + b * bx + c * cx) / perimeter, (a * ay + b * by + c * cy) / perimeter
    k = (rho - inset) / rho
    return [(ix + k * (x - ix), iy + k * (y - iy)) for x, y in tri]


def rib_web(frame, sec, r, xi0, xi1, bottom, truss_from, skip=(), tail_depth=RIB_TAIL_DEPTH, tail_eye=True, breaks=()):
    """Truss web of a rib in the plane of span r, between the flange and the line bottom(xi): (solid, hole cutters).

    The web is divided into bays of RIB_BAY.  Every bay has a triangular opening under the flange - the lacing of
    the sail goes round the rib's top chord through it - or, where the web is too shallow or a boss is in the way,
    a lacing hole.  The hole 2 mm from the tail is the eye the trailing-edge hem and the leech line are tied to."""
    u = frame["u"]
    under = lambda x: sec.eta(x) - RIB_FLANGE_T                       # underside of the flange
    low = lambda x: min(bottom(x), under(x) - tail_depth)
    count = max(int(round((xi1 - xi0) / 3.0)), 8)
    xs = [xi0 + (xi1 - xi0) * k / count for k in range(count + 1)]
    lower_xs = sorted(set(xs) | {x for x in breaks if xi0 < x < xi1})       # steps of the lower edge, exactly
    outline = [(x, under(x) + RIB_FLANGE_T / 2.0) for x in xs] + [(x, low(x)) for x in reversed(lower_xs)]
    top_in = lambda x: under(x) - RIB_BAND_TOP
    low_in = lambda x: low(x) + RIB_BAND_LOW
    blocked = lambda xa, xb: any(xa < hi and xb > lo for lo, hi in skip)
    room = LACING_HOLE_D + 2.0 * LACING_LAND
    hole_at = lambda x: (x, under(x) - LACING_LAND - LACING_HOLE_D / 2.0)
    openings, lacing = [], []
    bays = max(int((xi1 - 1.5 - truss_from) / RIB_BAY), 1)
    pitch = (xi1 - 1.5 - truss_from) / bays
    for k in range(bays):
        xa, xb = truss_from + k * pitch, truss_from + (k + 1) * pitch
        xm = 0.5 * (xa + xb)
        opening = None
        if not blocked(xa, xb):
            opening = _inset_triangle([(xa, top_in(xa)), (xb, top_in(xb)), (xm, low_in(xm))], RIB_MEMBER / 2.0)
        if opening:
            openings.append(opening)
        elif not blocked(xm - 1.2, xm + 1.2) and under(xm) - low(xm) >= room:
            lacing.append(hole_at(xm))
        if k + 1 < bays and not blocked(xm, xm + pitch):
            second = _inset_triangle([(xm, low_in(xm)), (xm + pitch, low_in(xm + pitch)), (xb, top_in(xb))],
                                     RIB_MEMBER / 2.0)
            if second:
                openings.append(second)
    if tail_eye:
        lacing.append(hole_at(xi1 - 2.0))
    face = Part.makeFace([_polygon_wire(frame, r - RIB_WEB_T / 2.0, outline)]
                         + [_polygon_wire(frame, r - RIB_WEB_T / 2.0, tri) for tri in openings], "Part::FaceMakerBullseye")
    cutters = [Part.makeCylinder(LACING_HOLE_D / 2.0, RIB_WEB_T + 2.0,
                                 local_point(frame, r - RIB_WEB_T / 2.0 - 1.0, x, e), u) for x, e in lacing]
    return face.extrude(u * RIB_WEB_T), cutters


def aerofoil_rib(frame, surface, sec, bore_r, collar_len, boss=None):
    """Printed rib at span sec.r: collar on the spar (bore_r + GAP_R), truss web, flange under the sail and, for
    the inner ribs, the boss the diagonal passes through.  boss = (point of the diagonal axis in the plane of the
    web, direction of the diagonal, xi of that point).  Returns (solid, collar radius)."""
    r, u, H = sec.r, frame["u"], frame["H"]
    collar_r = bore_r + GAP_R + RIB_WALL
    xi1 = sec.xi_te - 1.0
    tail = sec.eta(xi1) - RIB_FLANGE_T - RIB_TAIL_DEPTH
    skip = []
    if boss:
        point, direction, xi_x = boss
        boss_r = DIAGONAL_D / 2.0 + GAP_R + RIB_WALL
        knots = [(0.0, -collar_r + 0.4), (xi_x, -boss_r), (xi1, tail)]
        reach = boss_r / abs(direction.dot(u)) + 1.0          # half width of the boss in the plane of the web
        skip.append((xi_x - reach, xi_x + reach))
    else:
        knots = [(0.0, -collar_r + 0.4), (xi1, tail)]
    web, cutters = rib_web(frame, sec, r, 0.5, xi1, lambda x: piecewise(knots, x), collar_r + 1.0, skip)
    flange = surface.strip(r - RIB_FLANGE_W / 2.0, r + RIB_FLANGE_W / 2.0, 2.0 / sec.xi_te, xi1 / sec.xi_te,
                           -RIB_FLANGE_T, 0.0)
    pieces = [web, flange, Part.makeCylinder(collar_r, collar_len, H + u * (r - collar_len / 2.0), u)]
    cutters.append(Part.makeCylinder(bore_r + GAP_R, collar_len + 2.0, H + u * (r - collar_len / 2.0 - 1.0), u))
    if boss:
        pieces.append(Part.makeCylinder(boss_r, 5.0, point - direction * 2.5, direction))
        cutters.append(Part.makeCylinder(DIAGONAL_D / 2.0 + GAP_R, 14.0, point - direction * 7.0, direction))
    rib = fuse_list(pieces)
    for cutter in cutters:
        rib = rib.cut(cutter)
    return refined(rib), collar_r


def root_rib_saddle(frame, surface, sec, rod_end):
    """Rib 0: sits on the 3 mm root rib rod with four sleeves.  The last sleeve closes the end of the rod and has
    the nock groove the clew of the sail and the leech line are lashed to."""
    c, r, H = frame["c"], sec.r, frame["H"]
    rod_top = ROOT_RIB_D / 2.0 + GAP_R
    eye = (H.x - (KNUCKLE_X + KNUCKLE_LEN / 2.0) - 1.0, H.x - (KNUCKLE_X - KNUCKLE_LEN / 2.0) + 1.0)   # knuckle eye
    xi0, xi1 = 17.0, rod_end - 5.5
    bottom = lambda x: 3.25 if eye[0] <= x <= eye[1] else rod_top
    web, cutters = rib_web(frame, sec, r, xi0, xi1, bottom, xi0 + 1.5, skip=[(eye[0] - 1.0, eye[1] + 1.0)],
                           tail_depth=0.0, tail_eye=False,
                           breaks=(eye[0] - 1.0e-3, eye[0], eye[1], eye[1] + 1.0e-3))
    # the flange starts where it clears the block of the root fitting (top at eta 3.0)
    flange = surface.strip(MEMBRANE_ROOT_R, r + RIB_FLANGE_W / 2.0, 9.0 / sec.xi_te, xi1 / sec.xi_te, -RIB_FLANGE_T, 0.0)
    sleeve_r = ROOT_RIB_D / 2.0 + GAP_R + RIB_WALL
    pieces = [web, flange]
    for a, b in ((19.0, 25.0), (77.0, 83.0), (131.0, 137.0), (xi1 - 3.0, rod_end + 1.0)):
        pieces.append(Part.makeCylinder(sleeve_r, b - a, local_point(frame, r, a, 0.0), c))
    rib = fuse_list(pieces)
    rib = rib.cut(Part.makeCylinder(ROOT_RIB_D / 2.0 + GAP_R, rod_end + 0.05 - 10.0, local_point(frame, r, 10.0, 0.0), c))
    groove_at = local_point(frame, r, rod_end - 3.3, 0.0)
    rib = rib.cut(Part.makeCylinder(sleeve_r + 0.5, 1.6, groove_at, c).cut(Part.makeCylinder(sleeve_r - 0.5, 1.6, groove_at, c)))
    for cutter in cutters:
        rib = rib.cut(cutter)
    return refined(rib)


def eyelet(frame, surface, r, xi, stack):
    """Brass eyelet through the sail and the patch on it at (r, xi): (solid, cutter of the hole in the cloth)."""
    base, _ = surface.point(r, xi)
    step = 0.5                                                 # normal of the sail from its two tangents
    along_chord = surface.point(r, xi + step)[0] - surface.point(r, xi - step)[0]
    along_span = surface.point(r + step, xi)[0] - surface.point(r - step, xi)[0]
    axis = along_span.cross(along_chord)
    axis.normalize()
    if axis.dot(frame["n"]) < 0.0:
        axis = axis * -1.0
    barrel_r = EYELET_HOLE / 2.0 + 0.3
    play = 0.05                                                # the sail is doubly curved at the tip: flat rims, 0.05 mm clear
    solid = fuse_list([Part.makeCylinder(barrel_r, stack + 0.7 + 2.0 * play, base - axis * (0.3 + play), axis),
                       Part.makeCylinder(EYELET_FLANGE / 2.0, 0.4, base + axis * (stack + play), axis),
                       Part.makeCylinder(EYELET_FLANGE / 2.0 - 0.3, 0.3, base - axis * (0.3 + play), axis)])
    solid = solid.cut(Part.makeCylinder(EYELET_HOLE / 2.0, stack + 3.0, base - axis * 1.5, axis))
    return solid, Part.makeCylinder(barrel_r + 0.02, stack + 3.0, base - axis * 1.5, axis)


def build_wing(frame, stations):
    """Left wing parts: list of (key, shape, label, material, process, stock, notes, colour).

    Local coordinates: r along the spar from the hinge axis, xi aft of the spar axis, eta up.  The sail lies on the
    flanges of the ribs; its lower face is the MembraneSurface of the rib sections.
    """
    parts = []
    u, c, n, H = frame["u"], frame["c"], frame["n"], frame["H"]
    r_bottom, r_socket_end = frame["bore_r"]
    carbon, pa12, cloth = (0.15, 0.15, 0.17), (0.93, 0.93, 0.88), (0.85, 0.35, 0.1)
    tape_colour, patch_colour, brass = (0.7, 0.28, 0.08), (0.95, 0.95, 0.92), (0.85, 0.7, 0.3)
    section = lambda r: WingSection(frame, stations, r)
    rib_radii = (ROOT_BATTEN_R,) + INNER_RIBS_R + (JUNCTION_RIB_R,) + TIP_RIBS_R
    sections = [section(r) for r in rib_radii]
    surface = MembraneSurface(frame, stations, sections)

    # ---- leading-edge spar
    tube_len = SPAR_TUBE_END - r_bottom
    spar = Part.makeCylinder(SPAR_OD / 2, tube_len, H + u * r_bottom, u).cut(
        Part.makeCylinder(SPAR_ID / 2, tube_len, H + u * r_bottom, u))
    parts.append(("SparTube", spar, f"spar tube 5 x 3 x {tube_len:.1f} mm", "pultruded carbon tube",
                  "cut to length, glue 21 mm into the spar socket (toughened epoxy)", "CFRP tube 5 x 3 mm",
                  f"socket bore r {r_bottom:.1f}..{r_socket_end:.1f} mm from the hinge axis; the root fitting, the "
                  "ribs 1 and 2 and the junction fitting are threaded on it", carbon))
    rod_len = WING_TIP_R - TIP_ROD_START
    tip_spar = Part.makeCylinder(TIP_ROD_D / 2, rod_len, H + u * TIP_ROD_START, u).cut(
        Part.makeCylinder(TIP_ROD_ID / 2, rod_len, H + u * TIP_ROD_START, u))
    parts.append(("SparTipRod", tip_spar, f"spar tip tube {TIP_ROD_D:g} x {TIP_ROD_ID:g} x {rod_len:.1f} mm",
                  "pultruded carbon tube", "cut, glue 25 mm into the bore of the spar tube",
                  f"CFRP tube {TIP_ROD_D:g} x {TIP_ROD_ID:g} mm", "carries rib 4 and the tip cap", carbon))

    # ---- root rib rod in the root fitting (front) and the rear knuckle
    root = sections[0]
    rib_start, rib_end = 4.5, root.xi_te - 2.0
    rib = Part.makeCylinder(ROOT_RIB_D / 2.0, rib_end - rib_start, local_point(frame, ROOT_BATTEN_R, rib_start, 0.0), c)
    collar = Part.makeCylinder(4.5, ROOT_COLLAR[1] - ROOT_COLLAR[0], H + u * ROOT_COLLAR[0], u)
    block = local_box(frame, ROOT_BATTEN_R - 3.0, ROOT_BATTEN_R + 3.0, 3.5, 15.5, -3.0, 3.0)
    # tab under the tack of the sail: the tack eyelet is lashed through its hole
    tab = local_box(frame, ROOT_BATTEN_R + 2.8, TACK_EYE[0] + 1.6, TACK_EYE[1] - 3.0, TACK_EYE[1] + 3.0, 1.2, 2.6)
    fitting = fuse_list([collar, block, tab])
    fitting = fitting.cut(Part.makeCylinder(SPAR_OD / 2, 60.0, H + u * (ROOT_COLLAR[0] - 10.0), u)).cut(rib)
    fitting = fitting.cut(Part.makeCylinder(0.75, 3.0, local_point(frame, TACK_EYE[0], TACK_EYE[1], 0.5), n))
    parts.append(("RootFitting", fitting, "wing root fitting (collar, root rib socket, tack tab)", "PA12", "MJF/SLS print",
                  "print", "slides on the spar 1.5 mm outboard of the socket, glued; root rib glued 11 mm deep; the "
                  "tack eyelet of the sail is lashed to the 1.5 mm hole of the tab (0.5 mm cord, three turns)", pa12))
    parts.append(("RootRib", rib, f"root rib 3 x {rib_end - rib_start:.1f} mm", "pultruded carbon rod",
                  "trial from forward through open sleeves and knuckle eye into the closed nock; slide loose fitting "
                  "into the root fitting, glued in all of them", "CFRP rod 3 mm", "carries rib 0", carbon))

    # ---- diagonal: from the rear knuckle (on the root rib, in the middle of the knuckle) to the spar at JUNCTION_R
    xi_knuckle = H.x - KNUCKLE_X
    node_rear = local_point(frame, ROOT_BATTEN_R, xi_knuckle, 0.0)
    node_front = local_point(frame, JUNCTION_R, 0.0, 0.0)
    e_diag = node_front - node_rear
    e_diag.normalize()
    sin_spar = c.dot(e_diag) * -1.0                           # sine of the angle between the diagonal and the spar
    start_rear = ROOT_RIB_D / 2.0 + 1.7                       # rod end 1.7 mm clear of the root rib
    start_front = (SPAR_OD / 2.0 + 0.1 + DIAGONAL_D / 2.0 + 0.9) / sin_spar   # rod end clear of the spar tube
    depth_rear, depth_front = 9.0, 10.0                       # >= 3.5 d glued length
    rear_sleeve, rear_bore, rod_a = sleeve_socket(node_rear, e_diag, DIAGONAL_D, start_rear, depth_rear)
    front_sleeve, front_bore, rod_b = sleeve_socket(node_front, e_diag * -1.0, DIAGONAL_D, start_front, depth_front)
    diagonal, diagonal_len = rod_between(rod_a, rod_b, DIAGONAL_D)
    parts.append(("Diagonal", diagonal, f"diagonal spar {DIAGONAL_D:g} x {diagonal_len:.1f} mm", "pultruded carbon rod",
                  "cut, sand the ends; glue into the knuckle socket, push through the bosses of the ribs 1 and 2 into "
                  "the junction fitting, glue (toughened epoxy)",
                  f"CFRP rod {DIAGONAL_D:g} mm", "rear support of the ribs 1 and 2", carbon))

    # rear knuckle: hub with a polymer plain bearing on the longeron (the flapping axis), arm to the root rib,
    # eye around the root rib and the socket of the diagonal
    axis = V(KNUCKLE_X - KNUCKLE_LEN / 2.0, frame["hinge_y"], frame["hinge_z"])
    hub = Part.makeCylinder(5.5, KNUCKLE_LEN, axis, V(1, 0, 0))
    arm = oriented_box(axis, V(1, 0, 0), u, (KNUCKLE_LEN, ROOT_BATTEN_R - 2.0 - 4.5, 6.0), (0.0, 4.5, -3.0))
    eye_centre = local_point(frame, ROOT_BATTEN_R, H.x - (KNUCKLE_X + KNUCKLE_LEN / 2.0), 0.0)
    eye = Part.makeCylinder(3.0, KNUCKLE_LEN, eye_centre, V(-1, 0, 0))
    knuckle = fuse_list([hub, arm, eye, rear_sleeve]).cut(
        Part.makeCylinder(BUSH[0] / 2.0, KNUCKLE_LEN + 2.0, axis - V(1, 0, 0), V(1, 0, 0))).cut(rib).cut(rear_bore)
    parts.append(("Knuckle", knuckle, "wing rear knuckle (second hinge on the longeron, diagonal socket)", "PA12",
                  "MJF/SLS print", "print",
                  "bush pressed in; root rib glued through the eye, diagonal glued 9 mm deep; axially free on the "
                  "longeron between the collar S2 and the anchor cup", pa12))
    bush = Part.makeCylinder(BUSH[0] / 2.0, KNUCKLE_LEN, axis, V(1, 0, 0)).cut(Part.makeCylinder(BUSH[1] / 2.0, KNUCKLE_LEN, axis, V(1, 0, 0)))
    parts.append(("KnuckleBush", bush, "knuckle plain bearing 6 x 8 x 6 (polymer)", "polymer bearing", "buy",
                  "iglidur G300 GSM-0608-06 class", "runs on the carbon longeron", (0.85, 0.75, 0.2)))

    # ---- ribs.  cut-outs of the sail and gaps of its leading-edge sleeve at every collar: (r0, r1, radius)
    collars = [(ROOT_COLLAR[0], ROOT_COLLAR[1], 4.5)]
    rib_parts = []
    parts.append(("Rib0", root_rib_saddle(frame, surface, root, rib_end),
                  f"aerofoil rib 0 on the root rib rod (r {ROOT_BATTEN_R:g} mm, chord {root.chord:.0f} mm)", "PA12",
                  "MJF/SLS print", "print",
                  "four sleeves glued on the root rib rod; the last one is the nock: the clew eyelet and the leech line "
                  "are lashed in its groove; the sail's root edge is bonded and laced to the flange", pa12))
    rib_parts.append(parts[-1][1])
    for k, sec in enumerate(sections[1:1 + len(INNER_RIBS_R)], start=1):
        t = (sec.r - ROOT_BATTEN_R) / u.dot(e_diag)             # where the diagonal passes the plane of the web
        crossing = node_rear + e_diag * t
        xi_x = (crossing - H).dot(c)
        shape, collar_r = aerofoil_rib(frame, surface, sec, SPAR_OD / 2.0, 4.0, boss=(crossing, e_diag, xi_x))
        collars.append((sec.r - 2.0, sec.r + 2.0, collar_r))
        parts.append((f"Rib{k}", shape, f"aerofoil rib {k} at r {sec.r:g} mm (chord {sec.chord:.0f} mm, diagonal at "
                      f"{100.0 * xi_x / sec.xi_te:.0f} % chord)", "PA12", "MJF/SLS print", "print",
                      "collar glued on the spar tube, boss glued on the diagonal; sail bonded and laced to the flange, "
                      "hem and leech line tied to the tail eye", pa12))
        rib_parts.append(shape)

    # junction fitting on the spar tube: collar under the socket boss, which leaves the spar at a shallow angle,
    # and the junction rib just outboard of the diagonal
    reach = (start_front + depth_front) * (u.dot(e_diag))     # how far inboard of JUNCTION_R the boss runs along the spar
    junction_r = (JUNCTION_R - reach - 1.0, JUNCTION_RIB_R + 2.0)
    junction_collar_r = SPAR_OD / 2.0 + GAP_R + RIB_WALL
    j_collar = Part.makeCylinder(junction_collar_r, junction_r[1] - junction_r[0], H + u * junction_r[0], u)
    j_sec = sections[1 + len(INNER_RIBS_R)]
    j_xi1 = j_sec.xi_te - 1.0
    j_knots = [(0.0, -junction_collar_r + 0.4), (j_xi1, j_sec.eta(j_xi1) - RIB_FLANGE_T - RIB_TAIL_DEPTH)]
    j_web, j_cutters = rib_web(frame, j_sec, j_sec.r, 0.5, j_xi1, lambda x: piecewise(j_knots, x), junction_collar_r + 1.0)
    j_flange = surface.strip(j_sec.r - RIB_FLANGE_W / 2.0, j_sec.r + RIB_FLANGE_W / 2.0, 2.0 / j_sec.xi_te,
                             j_xi1 / j_sec.xi_te, -RIB_FLANGE_T, 0.0)
    junction = fuse_list([j_collar, front_sleeve, j_web, j_flange]).cut(
        Part.makeCylinder(SPAR_OD / 2.0, junction_r[1] - junction_r[0] + 20.0, H + u * (junction_r[0] - 10.0), u)).cut(front_bore)
    for cutter in j_cutters:
        junction = junction.cut(cutter)
    junction = refined(junction)
    collars.append((junction_r[0], junction_r[1], junction_collar_r))
    parts.append(("Junction", junction, f"spar / diagonal junction fitting at r {JUNCTION_R:.0f} mm with the junction rib "
                  f"(chord {j_sec.chord:.0f} mm)", "PA12", "MJF/SLS print",
                  "print", "slides on the spar tube after rib 2, glued; diagonal glued 10 mm deep; its rib is rib 3: "
                  "sail bonded and laced to the flange, hem and leech line tied to the tail eye", pa12))
    rib_parts.append(junction)

    for k, sec in enumerate(sections[2 + len(INNER_RIBS_R):], start=2 + len(INNER_RIBS_R)):
        shape, collar_r = aerofoil_rib(frame, surface, sec, TIP_ROD_D / 2.0, 6.0)
        collars.append((sec.r - 3.0, sec.r + 3.0, collar_r))
        parts.append((f"Rib{k}", shape, f"aerofoil rib {k} at r {sec.r:g} mm (chord {sec.chord:.0f} mm, outer wing)",
                      "PA12", "MJF/SLS print", "print",
                      "collar glued on the tip spar (6 mm): the rib turns with the spar, the outer wing washes out under "
                      "load; sail bonded and laced to the flange, hem and leech line tied to the tail eye", pa12))
        rib_parts.append(shape)

    # ---- tip cap with the nock groove of the head lashing
    cap_at = H + u * (WING_TIP_R - 7.0)
    cap = Part.makeCylinder(2.5, 8.5, cap_at, u).cut(Part.makeCylinder(TIP_ROD_D / 2, 7.0, cap_at, u))
    cap = cap.cut(Part.makeCylinder(2.6, 1.5, cap_at + u * 1.5, u).cut(Part.makeCylinder(2.0, 1.5, cap_at + u * 1.5, u)))

    # ---- sail: sheet on the rib flanges + leading-edge sleeve round the spar between the collars
    sheet = surface.strip(MEMBRANE_ROOT_R, MEMBRANE_END_R, 0.0, 1.0, 0.0, MEMBRANE_T)
    collars.sort()
    sleeves = []
    edges = [collars[0][1] + 0.5]
    for r0, r1, _ in collars[1:]:
        edges += [r0 - 0.5, r1 + 0.5]
    edges.append(MEMBRANE_END_R)
    for r0, r1 in zip(edges[0::2], edges[1::2]):
        for a, b, inner in ((r0, min(r1, SPAR_TUBE_END), SPAR_OD / 2.0), (max(r0, SPAR_TUBE_END), r1, TIP_ROD_D / 2.0)):
            if b - a > 0.5:
                sleeves.append(Part.makeCylinder(inner + MEMBRANE_T, b - a, H + u * a, u).cut(
                    Part.makeCylinder(inner, b - a, H + u * a, u)))
    cut_outs = [Part.makeCylinder(radius + 0.3, r1 - r0 + 0.6, H + u * (r0 - 0.3), u) for r0, r1, radius in collars]
    stack = MEMBRANE_T + PATCH_T
    eyelets = [("EyeletTack", "tack (front root corner)", TACK_EYE, "lashed to the tab of the root fitting"),
               ("EyeletClew", "clew (rear root corner)", CLEW_EYE, "lashed in the nock groove of rib 0, with the leech line"),
               ("EyeletHead", "head (tip)", HEAD_EYE, "lashed in the nock groove of the tip cap, with the leech line")]
    eyelet_shapes = [eyelet(frame, surface, r, xi, stack) for _, _, (r, xi), _ in eyelets]
    membrane = fuse_list([sheet] + sleeves)
    for cutter in cut_outs + [hole for _, hole in eyelet_shapes]:
        membrane = membrane.cut(cutter)
    membrane = refined(membrane)
    parts.append(("Membrane", membrane, "wing sail (membrane on the rib flanges, leading-edge sleeve, hemmed trailing edge)",
                  "ripstop membrane 50 g/m2 (0.1 mm model)",
                  "cut from the flat pattern (DXF); sleeve: fold the leading edge round the spar between the collars, "
                  "6 mm seam tape + straight stitch (V-46 polyester thread, 3 mm); ribs: 3 mm seam tape on every "
                  "flange, then lace round the top chord through the truss openings and lacing holes (waxed "
                  "polyester thread, every bay = 12 mm, knot at each stitch), 12 mm finishing tape over the stitches; "
                  "trailing edge: double 5 mm hem over a 0.4 mm leech line, the line tied to the nock of rib 0, to "
                  "every rib tail eye and to the tip nock",
                  "ripstop polyester 31 g/m2 (Icarex PC31 class)",
                  "lies on the rib flanges; cut-outs at the collars; corners reinforced and lashed (patches, eyelets)", cloth))

    # ---- finishing tapes over the ribs, corner patches, eyelets
    for k, sec in enumerate(sections):
        lo, hi = max(sec.r - TAPE_W / 2.0, MEMBRANE_ROOT_R), sec.r + TAPE_W / 2.0
        if k == 0:
            s0, s1 = PATCH_CHORD, 1.0 - PATCH_CHORD            # between the tack and the clew patch
        else:
            collar_r = next(radius for r0, r1, radius in collars if r0 < sec.r < r1)
            s0, s1 = (collar_r + 0.8) / min(surface.xi_te(lo), surface.xi_te(hi)), 1.0
        tape = surface.strip(lo, hi, s0, s1, MEMBRANE_T, MEMBRANE_T + TAPE_T)
        parts.append((f"Tape{k}", tape, f"finishing tape over rib {k} (12 mm adhesive ripstop)",
                      "adhesive ripstop tape 65 g/m2 (0.08 mm model)", "cut, press on over the lacing",
                      "self-adhesive ripstop repair tape 12 mm", "covers the lacing stitches and spreads their load", tape_colour))
    patches = [("PatchTack", "tack", surface.strip(MEMBRANE_ROOT_R, MEMBRANE_ROOT_R + PATCH_SPAN, 0.0, PATCH_CHORD, MEMBRANE_T, stack)),
               ("PatchClew", "clew", surface.strip(MEMBRANE_ROOT_R, MEMBRANE_ROOT_R + PATCH_SPAN, 1.0 - PATCH_CHORD, 1.0, MEMBRANE_T, stack)),
               ("PatchHead", "head (tip)", surface.strip(TIP_PATCH_R, MEMBRANE_END_R, 0.0, 1.0, MEMBRANE_T, stack))]
    for (key, where, shape), (_, hole) in zip(patches, eyelet_shapes):
        for cutter in cut_outs + [hole]:
            shape = shape.cut(cutter)
        parts.append((key, refined(shape), f"sail corner patch, {where} (Dacron, two layers)",
                      "Dacron 170 g/m2 (0.2 mm model)", "cut two layers (the upper one 5 mm smaller), seam tape, zigzag stitch all round",
                      "self-adhesive Dacron (insignia cloth) or 3.9 oz sailcloth", "spreads the load of the corner eyelet", patch_colour))
    for (key, where, _, how), (shape, _) in zip(eyelets, eyelet_shapes):
        parts.append((key, shape, f"sail eyelet, {where} (brass, 2 mm)", "brass", "buy; set with the eyelet tool",
                      "brass eyelet 2 mm (sail / leather eyelet)", how + " (0.5 mm braided polyester or Dyneema cord, three turns, knot secured with CA)", brass))
    parts.append(("TipCap", cap, "wing tip cap with the tip nock", "PA12", "MJF/SLS print", "print",
                  "glued on the tip rod; the head eyelet of the sail and the leech line are lashed in its groove", pa12))
    return parts


# ----------------------------------------------------------------------------------------------- tail


def tail_axle_point():
    kit = json.load(open(WT_ROOT + "/results/generative/frame_kit/frame_kit.json"))
    hub = next(c for c in kit["connectors"] if c["mount"].get("type") == "tail_hub")
    ax, _, az = hub["mount"]["axle"]
    return ax, az, kit


def build_tail_static(ax, az):
    steel, ptfe = (0.6, 0.6, 0.65), (0.95, 0.95, 0.95)
    parts = [("TailAxle", Part.makeCylinder(1.0, 2 * AXLE_HALF, V(ax, -AXLE_HALF, az), V(0, 1, 0)),
              f"elevon axle 2 x {2 * AXLE_HALF:.1f} mm", "steel", "cut, deburr; press into the tail hub (+ retaining compound)",
              "silver steel / stainless rod 2 mm h6", "the elevons run on it", steel)]
    for s, side in ((1.0, "L"), (-1.0, "R")):
        y0 = s * HUB_HALF
        washer = Part.makeCylinder(2.5, WASHER_T, V(ax, min(y0, y0 + s * WASHER_T), az), V(0, 1, 0)).cut(
            Part.makeCylinder(1.0, 1.0, V(ax, min(y0, y0 + s * WASHER_T) - 0.3, az), V(0, 1, 0)))
        parts.append((f"Washer{side}", washer, f"elevon washer {side} (PTFE 2 x 5 x 0.3)", "PTFE", "buy", "PTFE washer M2", "", ptfe))
        yc = s * (HUB_HALF + WASHER_T + FITTING_W)
        collar = Part.makeCylinder(2.5, 3.0, V(ax, min(yc, yc + s * 3.0), az), V(0, 1, 0)).cut(
            Part.makeCylinder(1.0, 5.0, V(ax, min(yc, yc + s * 3.0) - 1.0, az), V(0, 1, 0)))
        parts.append((f"Collar{side}", collar, f"elevon wheel collar {side} (2 mm bore, M2 grub screw)", "steel", "buy",
                      "wheel collar 2 mm", "sets the axial play (0.1 mm)", steel))
    return parts


def build_elevon(ax, az, stations):
    """Left elevon parts (mirror for the right).

    The membrane is glued on top of the frame: the 3 mm spine tube lies on the axle height az, the thinner rods
    sit higher by the difference of the radii, so the tops of all rods lie in the plane z = az + 1.5 mm.
    """
    carbon, pa12, cloth = (0.15, 0.15, 0.17), (0.93, 0.93, 0.88), (0.85, 0.35, 0.1)
    parts = []
    top = az + ELEVON_SPINE_D / 2.0                           # lower face of the membrane
    lift_le = V(0, 0, (ELEVON_SPINE_D - ELEVON_LE_D) / 2.0)
    lift_root = V(0, 0, (ELEVON_SPINE_D - ELEVON_LE_ROOT[0]) / 2.0)
    lift_batten = V(0, 0, (ELEVON_SPINE_D - ELEVON_BATTEN_D) / 2.0)
    spine_r, spine_bore = ELEVON_SPINE_D / 2.0, ELEVON_SPINE_D / 2.0 + GAP_R

    def tube_between(p0, p1, d, d_in):
        solid, length = rod_between(p0, p1, d)
        direction = p1 - p0
        direction.normalize()
        return solid.cut(Part.makeCylinder(d_in / 2.0, length + 2.0, p0 - direction, direction)), length
    y0, y1 = HUB_HALF + WASHER_T, HUB_HALF + WASHER_T + FITTING_W
    hub = Part.makeCylinder(3.5, FITTING_W, V(ax, y0, az), V(0, 1, 0))
    horn = fuse_list([Part.makeCylinder(3.5, 2.0, V(ax, y0, az), V(0, 1, 0)),
                      Part.makeBox(5.0, 2.0, HORN_R, V(ax - 2.5, y0, az - HORN_R)),
                      Part.makeCylinder(2.5, 2.0, V(ax, y0, az - HORN_R), V(0, 1, 0))])
    sleeve = Part.makeCylinder(spine_bore + 1.5, 15.3, V(ax, SPINE_Y, az), V(-1, 0, 0))
    fitting = fuse_list([hub, horn, sleeve])
    fitting = fitting.cut(Part.makeCylinder(1.05, FITTING_W + 2, V(ax, y0 - 1, az), V(0, 1, 0)))
    fitting = fitting.cut(Part.makeCylinder(0.425, 3.0, V(ax, y0 - 0.5, az - HORN_R), V(0, 1, 0)))
    spine_start = ax - 4.3
    fitting = fitting.cut(Part.makeCylinder(spine_bore, 11.1, V(spine_start, SPINE_Y, az), V(-1, 0, 0)))
    parts.append(("Fitting", fitting, "elevon root fitting (hub, spine socket, 10 mm horn)", "PA12", "MJF/SLS print", "print",
                  "runs on the axle (bore 2.1); spine tube glued 11 mm deep; Z-bend of the pushrod in the 0.85 mm horn hole", pa12))
    spine, spine_len = tube_between(V(spine_start, SPINE_Y, az), V(TAIL_SPINE_END, SPINE_Y, az), ELEVON_SPINE_D, ELEVON_SPINE_ID)
    parts.append(("Spine", spine, f"elevon spine tube {ELEVON_SPINE_D:g} x {ELEVON_SPINE_ID:g} x {spine_len:.1f} mm",
                  "pultruded carbon tube", "cut, glue into the root fitting", "CFRP tube 3 x 2 mm",
                  "inner edge of the elevon; the membrane is glued on it; a tube for its torsional stiffness", carbon))
    A = V(TAIL_A[0], TAIL_A[1], az)
    B = V(TAIL_B[0], TAIL_B[1], az)
    C = V(TAIL_C[0], TAIL_C[1], az)
    te_at_b = interp(stations, TAIL_B[1], 2) - interp(stations, TAIL_B[1], 1)
    E = V(te_at_b + 2.0, TAIL_B[1], az)
    # corner A: sleeve on the spine + socket of the leading-edge rod towards B
    sleeve_a = Part.makeCylinder(spine_r + 1.6, 7.0, A + V(3.5, 0, 0), V(-1, 0, 0))
    sa, ba, ra = sleeve_socket(A + lift_root, B - A, ELEVON_LE_ROOT[0], spine_r + 1.6, 6.0)
    corner_a = fuse_list([sleeve_a, sa]).cut(fuse_list([ba, Part.makeCylinder(spine_r, 9.0, A + V(4.5, 0, 0), V(-1, 0, 0))]))
    parts.append(("CornerA", corner_a, "elevon corner A (spine / leading edge)", "PA12", "MJF/SLS print", "print",
                  "slides on the spine tube, glued; leading-edge tube glued 6 mm deep", pa12))
    sockets_b = [sleeve_socket(B + lift_root, A - B, ELEVON_LE_ROOT[0], 3.4, 6.0),
                 sleeve_socket(B + lift_le, C - B, ELEVON_LE_D, 3.4, 6.0),
                 sleeve_socket(B + lift_batten, E - B, ELEVON_BATTEN_D, 3.4, 6.0)]
    corner_b = fuse_list([s for s, _, _ in sockets_b] + [Part.makeSphere(ELEVON_LE_ROOT[0] / 2.0 + GAP_R + 1.5, B + lift_root)]).cut(
        fuse_list([b for _, b, _ in sockets_b]))
    parts.append(("CornerB", corner_b, "elevon corner B (leading-edge kink, batten)", "PA12", "MJF/SLS print", "print",
                  "the leading-edge tube, the outer leading-edge rod and the batten glued 6 mm deep", pa12))
    rod_ab, len_ab = tube_between(ra, sockets_b[0][2], *ELEVON_LE_ROOT)
    parts.append(("LeRoot", rod_ab, f"elevon leading edge, root part: tube {ELEVON_LE_ROOT[0]:g} x {ELEVON_LE_ROOT[1]:g} x {len_ab:.1f} mm",
                  "pultruded carbon tube", "cut, glue into the corners A and B", "CFRP tube 3 x 2 mm",
                  "carries the outer frame of the elevon in torsion", carbon))
    e_bc = C - B
    e_bc.normalize()
    rod_bc, len_bc = rod_between(sockets_b[1][2], C + lift_le, ELEVON_LE_D)
    parts.append(("LeOuter", rod_bc, f"elevon leading edge, outer part {ELEVON_LE_D:g} x {len_bc:.1f} mm", "pultruded carbon rod",
                  "cut, glue into the corner B", "CFRP rod 1.5 mm", "", carbon))
    tip_at = C + lift_le - e_bc * 6.0
    tip = Part.makeCylinder(1.9, 8.5, tip_at, e_bc).cut(Part.makeCylinder(ELEVON_LE_D / 2.0, 6.0, tip_at, e_bc))
    tip = tip.cut(Part.makeCylinder(2.0, 1.0, tip_at + e_bc * 6.6, e_bc).cut(Part.makeCylinder(1.3, 1.0, tip_at + e_bc * 6.6, e_bc)))
    parts.append(("TipCap", tip, "elevon tip cap with the tip nock", "PA12", "MJF/SLS print", "print",
                  "glued on the end of the leading-edge rod; the tip eyelet and the leech line are lashed in its groove", pa12))
    batten, len_b = rod_between(sockets_b[2][2], E + lift_batten, ELEVON_BATTEN_D)
    parts.append(("Batten", batten, f"elevon batten {ELEVON_BATTEN_D:g} x {len_b:.1f} mm", "pultruded carbon rod",
                  "cut, glue into the corner B, tape to the membrane (12 mm ripstop tape)", "CFRP rod 1 mm", "", carbon))
    end = V(TAIL_SPINE_END, SPINE_Y, az)
    cap_at = end + V(6.0, 0, 0)
    cap_r = spine_r + 0.9
    cap = Part.makeCylinder(cap_r, 8.5, cap_at, V(-1, 0, 0)).cut(Part.makeCylinder(spine_r, 6.0, cap_at, V(-1, 0, 0)))
    cap = cap.cut(Part.makeCylinder(cap_r + 0.1, 1.0, cap_at - V(6.6, 0, 0), V(-1, 0, 0)).cut(
        Part.makeCylinder(cap_r - 0.6, 1.0, cap_at - V(6.6, 0, 0), V(-1, 0, 0))))
    parts.append(("SpineCap", cap, "elevon spine end cap with the nock", "PA12", "MJF/SLS print", "print",
                  "glued on the end of the spine; the inner trailing-edge eyelet and the leech line are lashed in its groove", pa12))

    # membrane: flat sheet on top of the rods; its leading edge lies ELEVON_LE_LAP in front of the rod axes and its
    # inner edge 1 mm inboard of the spine axis, so that it covers the rods it is glued on
    def offset_line(p, q):                                    # the line p -> q moved to its left by ELEVON_LE_LAP
        d = V(q[0] - p[0], q[1] - p[1], 0)
        d.normalize()
        left = V(-d.y, d.x, 0) * ELEVON_LE_LAP
        return V(p[0], p[1], 0) + left, d

    def meet(line_a, line_b):
        (pa, da), (pb, db) = line_a, line_b
        s = ((pb.x - pa.x) * db.y - (pb.y - pa.y) * db.x) / (da.x * db.y - da.y * db.x)
        return pa + da * s

    inner_y = SPINE_Y - ELEVON_SPINE_D / 2.0
    line_ab = offset_line(TAIL_B, TAIL_A)                     # outward (forward) is to the left of B -> A
    line_bc = offset_line(TAIL_C, TAIL_B)
    a_in = line_ab[0] + line_ab[1] * ((inner_y - line_ab[0].y) / line_ab[1].y)
    corner = meet(line_ab, line_bc)
    c_out = line_bc[0]
    outline = [(a_in.x, a_in.y), (corner.x, corner.y), (c_out.x, c_out.y), (TAIL_C[0], TAIL_C[1])]
    for r, chord, le in reversed(stations):
        if 16.5 <= r < TAIL_C[1] - 0.5:
            outline.append((le - chord, r))
    outline.append((TAIL_D_X, inner_y))
    pts = [V(x, y, top) for x, y in outline]
    sheet_face = Part.Face(Part.makePolygon(pts + [pts[0]]))

    def pocket(p, q, d, clear_p=0.5, clear_q=0.5):
        """Sewn pocket round a rod of diameter d between the points p and q (the cloth folded round the rod)."""
        e = q - p
        length = e.Length - clear_p - clear_q
        e.normalize()
        start = p + e * clear_p
        return Part.makeCylinder(d / 2.0 + MEMBRANE_T, length, start, e).cut(Part.makeCylinder(d / 2.0, length, start, e))

    dir_ab = B - A
    dir_ab.normalize()
    pockets = [pocket(V(A.x - 3.5, SPINE_Y, az), V(TAIL_SPINE_END + 6.0, SPINE_Y, az), ELEVON_SPINE_D),
               pocket(A + lift_root + dir_ab * (spine_r + 1.6 + 6.0), B + lift_root - dir_ab * 9.4, ELEVON_LE_ROOT[0]),
               pocket(B + lift_le + e_bc * 9.4, tip_at, ELEVON_LE_D),
               pocket(sockets_b[2][2] + (E - B) * (6.0 / (E - B).Length), E + lift_batten, ELEVON_BATTEN_D, clear_q=0.0)]
    stack = MEMBRANE_T + PATCH_T
    te_tip = V(outline[4][0], outline[4][1], 0) - V(TAIL_C[0], TAIL_C[1], 0)        # trailing edge, from the tip inwards
    te_tip.normalize()
    bisector = V(-e_bc.x, -e_bc.y, 0) + te_tip
    bisector.normalize()
    corners = [("Tip", "tip", V(TAIL_C[0], TAIL_C[1], top), 24.0, V(TAIL_C[0], TAIL_C[1], top) + bisector * 9.0,
                "lashed in the nock groove of the tip cap, with the leech line"),
               ("Inner", "inner trailing-edge corner", V(TAIL_D_X, inner_y, top), 22.0, V(TAIL_D_X + 6.0, inner_y + 6.0, top),
                "lashed in the nock groove of the spine cap, with the leech line")]
    barrel_r = EYELET_HOLE / 2.0 + 0.3
    holes = [Part.makeCylinder(barrel_r, stack + 3.0, at - V(0, 0, 1.5)) for _, _, _, _, at, _ in corners]
    membrane = fuse_list([sheet_face.extrude(V(0, 0, MEMBRANE_T))] + pockets)
    tip_room = Part.makeCylinder(2.0, 8.5, tip_at, e_bc)
    cap_room = Part.makeCylinder(cap_r + 0.1, 8.5, cap_at, V(-1, 0, 0))
    for other in [fitting, corner_a, corner_b, tip_room, cap_room] + holes:
        membrane = membrane.cut(other)
    membrane = refined(membrane)
    parts.append(("Membrane", membrane, "elevon sail (membrane on top of the frame, rod pockets, hemmed trailing edge)",
                  "ripstop membrane 50 g/m2 (0.1 mm model)",
                  "cut from the flat pattern (DXF); pockets: fold the cloth round the spine and the leading-edge rods "
                  "between the fittings, 6 mm seam tape + straight stitch (V-46 polyester thread); batten pocket: "
                  "12 mm adhesive ripstop tape folded round the batten; trailing edge: double 5 mm hem over a 0.4 mm "
                  "leech line tied to the two nocks",
                  "ripstop polyester 31 g/m2 (Icarex PC31 class)",
                  "lies on top of the rods; cut-outs at the root fitting, the corners and the end caps; the two "
                  "trailing-edge corners are reinforced and lashed (patches, eyelets)", cloth))
    patch_colour, brass = (0.95, 0.95, 0.92), (0.85, 0.7, 0.3)
    for (key, where, centre, radius, at, how), hole in zip(corners, holes):
        disc = Part.Face(Part.Wire(Part.makeCircle(radius, centre)))
        patch = sheet_face.common(disc).extrude(V(0, 0, PATCH_T))
        patch.translate(V(0, 0, MEMBRANE_T))
        for other in (tip_room, cap_room, hole):
            patch = patch.cut(other)
        parts.append(("Patch" + key, refined(patch), f"elevon sail corner patch, {where} (Dacron, two layers)",
                      "Dacron 170 g/m2 (0.2 mm model)", "cut two layers (the upper one 5 mm smaller), seam tape, zigzag stitch all round",
                      "self-adhesive Dacron (insignia cloth) or 3.9 oz sailcloth", "spreads the load of the corner eyelet", patch_colour))
        ring = fuse_list([Part.makeCylinder(barrel_r, stack + 0.7, at - V(0, 0, 0.3)),
                          Part.makeCylinder(EYELET_FLANGE / 2.0, 0.4, at + V(0, 0, stack)),
                          Part.makeCylinder(EYELET_FLANGE / 2.0 - 0.3, 0.3, at - V(0, 0, 0.3))])
        ring = ring.cut(Part.makeCylinder(EYELET_HOLE / 2.0, stack + 3.0, at - V(0, 0, 1.5)))
        parts.append(("Eyelet" + key, ring, f"elevon sail eyelet, {where} (brass, 2 mm)", "brass", "buy; set with the eyelet tool",
                      "brass eyelet 2 mm (sail / leather eyelet)",
                      how + " (0.5 mm braided polyester or Dyneema cord, three turns, knot secured with CA)", brass))
    return parts


# ----------------------------------------------------------------------------------------------- steering


def route_curve(z=None):
    route = json.load(open(WT_ROOT + "/results/generative/tail_controls/route.json"))
    zr = route["z"] if z is None else z
    curve = Part.BSplineCurve()
    curve.buildFromPolesMultsKnots([V(x, y, zr) for x, y in route["poles_xy"]], route["mults"], route["knots"], False,
                                   route["degree"])
    return curve, route


def sweep_circle(path_wire, radius):
    edge0 = path_wire.Edges[0]
    p0 = edge0.valueAt(edge0.FirstParameter)
    t0 = edge0.tangentAt(edge0.FirstParameter)
    profile = Part.Wire(Part.makeCircle(radius, p0, t0))
    # all sweeps here lie in a horizontal plane: a fixed binormal (z) keeps the profile square to the path through
    # the inflections of the S-bends (the Frenet frame flips there and distorts the solid)
    builder = Part.BRepOffsetAPI.MakePipeShell(path_wire)
    builder.setBiNormalMode(V(0, 0, 1))
    builder.add(profile)
    builder.build()
    builder.makeSolid()
    return builder.shape()


def sweep_tube(path_wire, r_out, r_in):
    """Tube along the path: the bore is swept along the path extended 0.5 mm at both ends, so that the boolean
    has no coincident end faces (those give invalid solids)."""
    first, last = path_wire.Edges[0], path_wire.Edges[-1]
    p0, t0 = first.valueAt(first.FirstParameter), first.tangentAt(first.FirstParameter)
    p1, t1 = last.valueAt(last.LastParameter), last.tangentAt(last.LastParameter)
    extended = Part.Wire([Part.LineSegment(p0 - t0 * 0.5, p0).toShape()] + list(path_wire.Edges)
                         + [Part.LineSegment(p1, p1 + t1 * 0.5).toShape()])
    return sweep_circle(path_wire, r_out).cut(sweep_circle(extended, r_in))


def build_steering(doc, ax, az, kit):
    """Left steering parts (mirror for the right) and the shared tail anchor clip."""
    alu, ptfe, steel, brass, pa12 = (0.75, 0.75, 0.8), (0.97, 0.97, 0.97), (0.55, 0.55, 0.6), (0.85, 0.7, 0.3), (0.93, 0.93, 0.88)
    curve, route = route_curve()
    zr = route["z"]
    p_front = curve.value(curve.FirstParameter)
    p_rear = curve.value(curve.LastParameter)
    y_arm = p_front.y
    guide_path = Part.Wire([curve.toShape()])
    guide = sweep_tube(guide_path, GUIDE[0] / 2, GUIDE[1] / 2)
    liner = sweep_tube(guide_path, LINER[0] / 2, LINER[1] / 2)
    parts = [("Guide", guide, f"pushrod guide tube, aluminium 3 x 0.5, bent to the route ({route['length_mm']:.0f} mm)",
              "aluminium", "anneal-soft tube, bend flat on the printed template with the liner inside (R >= 25 mm)",
              "aluminium tube 3 x 0.5 mm", f"route: results/generative/tail_controls/route.json (min clearance "
              f"{route['min_clearance_centreline_mm']} mm at the centreline)", alu),
             ("Liner", liner, "pushrod liner PTFE 2 x 1", "PTFE", "cut, push into the guide", "PTFE tube 2 x 1 mm", "", ptfe)]
    # screw-lock connector on the servo arm (hole at (EZ_X, y_arm)): the body stands on the arm and carries the
    # cross hole for the wire at the route height, 2.9 mm above the arm
    arm_top, arm_bottom = SERVO_ARM_TOP, SERVO_ARM_TOP - SERVO_ARM_T
    ez = fuse_list([Part.makeCylinder(1.5, zr + 1.6 - arm_top, V(EZ_X, y_arm, arm_top), V(0, 0, 1)),
                    Part.makeCylinder(0.75, arm_top - arm_bottom + 0.8, V(EZ_X, y_arm, arm_bottom - 0.8), V(0, 0, 1)),
                    Part.makeCylinder(1.6, 0.8, V(EZ_X, y_arm, arm_bottom - 0.8), V(0, 0, 1))])
    ez = ez.cut(Part.makeCylinder(WIRE_D / 2 + 0.025, 4.0, V(EZ_X - 2.0, y_arm, zr), V(1, 0, 0)))
    parts.append(("Connector", ez, "screw-lock pushrod connector on the servo arm", "brass", "buy",
                  "pushrod connector (EZ type) for 0.8 mm wire, 1.5 mm shank", "clamps the wire: neutral is set here", brass))
    # wire: connector -> guide -> free end -> Z-bend in the horn
    horn_x = ax
    y_wire_tail = p_rear.y
    path = Part.Wire([Part.LineSegment(V(EZ_X + 3.5, y_arm, zr), p_front).toShape(), curve.toShape(),
                      Part.LineSegment(p_rear, V(horn_x, y_wire_tail, zr)).toShape()])
    wire = sweep_circle(path, WIRE_D / 2)
    leg = Part.makeCylinder(WIRE_D / 2, y_wire_tail + WIRE_D / 2 - (HUB_HALF - 0.4), V(horn_x, HUB_HALF - 0.4, zr), V(0, 1, 0))
    wire = wire.fuse(leg)
    free = (p_rear - V(horn_x, y_wire_tail, zr)).Length
    parts.append(("Wire", wire, f"pushrod wire 0.8 mm music wire ({path.Length + y_wire_tail - HUB_HALF:.0f} mm)", "steel",
                  "cut, Z-bend at the horn end", "music wire 0.8 mm", f"free length at the tail {free:.0f} mm", steel))
    # mid support clip on the AN_L - C71_B rod at the route height
    nodes = {n["name"]: V(*n["xyz"]) for n in kit["nodes"]}
    a, b = nodes["AN_L"], nodes["C71_B"]
    d_rod = b - a
    d_rod.normalize()
    rod_pt = a + d_rod * ((zr - a.z) / d_rod.z)
    params = [curve.parameter(V(rod_pt.x, y, zr)) for y in (10.0, 20.0)]
    g_par = min(params, key=lambda p: abs(curve.value(p).x - rod_pt.x))
    for _ in range(30):
        g_par += (rod_pt.x - curve.value(g_par).x) / curve.getD1(g_par)[1].x
    g_pt = curve.value(g_par)
    g_t = curve.tangent(g_par)[0]
    ring = Part.makeCylinder(2.7, 5.0, g_pt - g_t * 2.5, g_t)
    sleeve = Part.makeCylinder(2.5, 5.0, rod_pt - d_rod * 2.5, d_rod)
    web = Part.makeBox(4.0, (g_pt.y - rod_pt.y), 2.4, V(rod_pt.x - 2.0, rod_pt.y, zr - 1.2))
    clip = fuse_list([ring, sleeve, web])
    guide_solid = sweep_circle(guide_path, GUIDE[0] / 2)
    for cutter in (guide_solid,                                                     # seat = the bent guide itself
                   Part.makeCylinder(1.0, 40.0, rod_pt - d_rod * 20.0, d_rod),
                   Part.makeBox(8.0, 4.5, 2.4, g_pt + V(-4.0, 0.0, -1.2)),           # snap opening of the ring (2.4 wide, outboard)
                   oriented_box(rod_pt, d_rod, V(1, 0, 0), (7.0, 1.6, 3.0), (-3.5, -0.8, 0.0))):  # sleeve snap (inboard)
        clip = clip.cut(cutter)
    parts.append(("MidClip", clip, "pushrod guide mid clip (snaps on the AN-C71_B rod)", "PA12", "MJF/SLS print", "print",
                  "snap on the rod and the guide, drop of CA", pa12))
    # tail anchor clip (both sides) on the C71_B - TAIL rod
    a, b = nodes["C71_B"], nodes["TAIL"]
    d_b = b - a
    d_b.normalize()
    x_c = p_rear.x + 3.0
    c_pt = a + d_b * ((x_c - a.x) / d_b.x)
    body = fuse_list([Part.makeCylinder(2.5, 6.0, c_pt - d_b * 3.0, d_b),
                      Part.makeBox(6.0, 2 * (y_wire_tail + 2.7), 4.4, V(p_rear.x, -(y_wire_tail + 2.7), zr - 2.2)),
                      Part.makeCylinder(2.7, 6.0, V(p_rear.x, y_wire_tail, zr), V(1, 0, 0)),
                      Part.makeCylinder(2.7, 6.0, V(p_rear.x, -y_wire_tail, zr), V(1, 0, 0))])
    cuts = [guide_solid, mirror_y(guide_solid)]
    cuts += [Part.makeCylinder(1.0, 40.0, c_pt - d_b * 20.0, d_b),
                     oriented_box(c_pt, d_b, V(0, 1, 0), (8.0, 1.6, 6.0), (-4.0, -0.8, 0.0))]      # rod snap (downwards)
    for s in (1.0, -1.0):
        cuts.append(Part.makeBox(7.0, 2.4, 3.3, V(p_rear.x - 0.5, s * y_wire_tail - 1.2, zr - 3.3)))   # guide snaps (down)
    # relief for the tail hub's merged socket (the hull of its three sleeves): its flank came 0.2 mm into the rear
    # upper edge of the cross bar at |y| 3.6 (found by the clash check of 2026-12-13).  Between the two guide rings
    # the rear face of the cross bar is set back by 0.8 mm; the hub itself is cut away as well, should it ever
    # reach further.
    relief, y_half = 0.8, y_wire_tail - 2.7
    cuts.append(Part.makeBox(relief + 1.0, 2.0 * y_half, 4.8, V(p_rear.x - 1.0, -y_half, zr - 2.4)))
    hub = doc.getObject("KitConnector_TAIL")
    if hub is not None:
        box = body.BoundBox
        box.enlarge(1.5)
        local = hub.Shape.common(Part.makeBox(box.XLength, box.YLength, box.ZLength, V(box.XMin, box.YMin, box.ZMin)))
        if local.Volume > 1.0e-6:
            cuts.append(local)
    anchor = body
    for cutter in cuts:
        anchor = anchor.cut(cutter)
    return parts, ("TailAnchorClip", anchor, "pushrod tail anchor clip (snaps on the C71_B-TAIL rod, holds both guides)",
                   "PA12", "MJF/SLS print", "print", "guides snap in from below, drop of CA", pa12)


# ----------------------------------------------------------------------------------------------- build


def remove_wings_tail(doc):
    old = doc.getObject("WingsAndTail")
    if old is None:
        return
    stack = [old]
    order = []
    while stack:
        obj = stack.pop()
        order.append(obj)
        if obj.TypeId == "App::DocumentObjectGroup":
            stack += list(obj.Group)
    for obj in reversed(order):
        doc.removeObject(obj.Name)


def _add_part(doc, group, name, spec):
    key, shape, label, material, process, stock, notes, colour = spec
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = shape
    obj.Label = label
    for prop, value in (("Material", material), ("Process", process), ("Supplier_or_stock", stock), ("Notes", notes)):
        obj.addProperty("App::PropertyString", prop, "Manufacturing")
        setattr(obj, prop, value)
    group.addObject(obj)
    if App.GuiUp and colour is not None:
        obj.ViewObject.ShapeColor = colour
        if "membrane" in label:
            obj.ViewObject.Transparency = 35
    return obj


def build_wings_tail(doc, report=print):
    remove_wings_tail(doc)
    for name in ("WingRootRibL", "WingRootRibR"):          # layout placeholders, replaced by the wing root parts
        if doc.getObject(name) is not None:
            doc.removeObject(name)
    root = doc.addObject("App::DocumentObjectGroup", "WingsAndTail")
    root.Label = "WingsAndTail (generated: tools/freecad/build_wings_tail.py)"
    groups = {}
    for key, label in (("WingL", "Wing L"), ("WingR", "Wing R"), ("ElevonL", "Elevon L"), ("ElevonR", "Elevon R"),
                       ("TailAxle", "Tail axle and retention"), ("Steering", "Tail steering (pushrods, guides, clips)")):
        g = doc.addObject("App::DocumentObjectGroup", "WT_" + key)
        g.Label = label
        root.addObject(g)
        groups[key] = g
    frame = wing_frame(doc)
    stations = planform("left_wing")
    wing = build_wing(frame, stations)
    for spec in wing:
        _add_part(doc, groups["WingL"], "WingL_" + spec[0], (spec[0], spec[1], "Wing L " + spec[2]) + spec[3:])
        _add_part(doc, groups["WingR"], "WingR_" + spec[0], (spec[0], mirror_y(spec[1]), "Wing R " + spec[2]) + spec[3:])
    ax, az, kit = tail_axle_point()
    tail_stations = [(r, c, le - 0.0) for r, c, le in planform("left_tail")]
    for spec in build_tail_static(ax, az):
        _add_part(doc, groups["TailAxle"], "Tail_" + spec[0], spec)
    for spec in build_elevon(ax, az, tail_stations):
        _add_part(doc, groups["ElevonL"], "ElevonL_" + spec[0], (spec[0], spec[1], "Elevon L " + spec[2]) + spec[3:])
        _add_part(doc, groups["ElevonR"], "ElevonR_" + spec[0], (spec[0], mirror_y(spec[1]), "Elevon R " + spec[2]) + spec[3:])
    steering, anchor = build_steering(doc, ax, az, kit)
    for spec in steering:
        _add_part(doc, groups["Steering"], "SteerL_" + spec[0], (spec[0], spec[1], "Steering L " + spec[2]) + spec[3:])
        _add_part(doc, groups["Steering"], "SteerR_" + spec[0], (spec[0], mirror_y(spec[1]), "Steering R " + spec[2]) + spec[3:])
    _add_part(doc, groups["Steering"], "Steer_" + anchor[0], anchor)
    doc.recompute()
    report(f"WingsAndTail: {sum(len(g.Group) for g in groups.values())} parts; wing pose {frame['elevation']:.2f} deg, "
           f"hinge point {frame['H']}")
    return frame


def rebuild_elevons(doc, report=print):
    """Only the two elevons (their rods, tubes, fittings and sails): for a change of the tail surfaces that leaves
    the wings, the axle and the steering as they are."""
    groups = {side: doc.getObject("WT_Elevon" + side) for side in "LR"}
    if any(group is None for group in groups.values()):
        raise ValueError("no WingsAndTail in this document: run build_wings_tail first")
    ax, az, kit = tail_axle_point()
    tail_stations = [(r, c, le - 0.0) for r, c, le in planform("left_tail")]
    specs = build_elevon(ax, az, tail_stations)               # first: nothing is removed when the build fails
    for group in groups.values():
        for child in list(group.Group):
            doc.removeObject(child.Name)
    for spec in specs:
        _add_part(doc, groups["L"], "ElevonL_" + spec[0], (spec[0], spec[1], "Elevon L " + spec[2]) + spec[3:])
        _add_part(doc, groups["R"], "ElevonR_" + spec[0], (spec[0], mirror_y(spec[1]), "Elevon R " + spec[2]) + spec[3:])
    doc.recompute()
    report(f"Elevons: {len(groups['L'].Group)} + {len(groups['R'].Group)} parts")
    return groups


def rebuild_steering(doc, report=print):
    """Only the tail steering (pushrod wires, guides, liners, connectors on the servo arms, clips): for a change of
    the servos or the servo tray that leaves the wings and the tail as they are."""
    group = doc.getObject("WT_Steering")
    if group is None:
        raise ValueError("no WingsAndTail in this document: run build_wings_tail first")
    for child in list(group.Group):
        doc.removeObject(child.Name)
    ax, az, kit = tail_axle_point()
    steering, anchor = build_steering(doc, ax, az, kit)
    for spec in steering:
        _add_part(doc, group, "SteerL_" + spec[0], (spec[0], spec[1], "Steering L " + spec[2]) + spec[3:])
        _add_part(doc, group, "SteerR_" + spec[0], (spec[0], mirror_y(spec[1]), "Steering R " + spec[2]) + spec[3:])
    _add_part(doc, group, "Steer_" + anchor[0], anchor)
    doc.recompute()
    report(f"Steering: {len(group.Group)} parts")
    return group


# ----------------------------------------------------------------------------------------------- sail patterns


def _write_dxf(path, layers):
    """Minimal ASCII DXF: layers = {name: {"lines": [[(x, y), ...], ...], "circles": [(x, y, r), ...]}}."""
    out = ["0", "SECTION", "2", "ENTITIES"]
    for layer, content in layers.items():
        for polyline in content.get("lines", ()):
            for (xa, ya), (xb, yb) in zip(polyline, polyline[1:]):
                out += ["0", "LINE", "8", layer, "10", f"{xa:.3f}", "20", f"{ya:.3f}", "30", "0.0",
                        "11", f"{xb:.3f}", "21", f"{yb:.3f}", "31", "0.0"]
        for x, y, radius in content.get("circles", ()):
            out += ["0", "CIRCLE", "8", layer, "10", f"{x:.3f}", "20", f"{y:.3f}", "30", "0.0", "40", f"{radius:.3f}"]
    out += ["0", "ENDSEC", "0", "EOF"]
    with open(path, "w") as handle:
        handle.write("\n".join(out) + "\n")


def sail_patterns(doc, out_dir=WT_ROOT + "/cad/cnc"):
    """Flat cutting patterns of the left wing sail and the left elevon sail (mirror them for the right side).

    Wing: X = span r from the hinge axis, Y = developed length aft of the top of the spar (the arc length of the
    membrane line at that span); the sleeve flap lies at negative Y (round the spar and 8 mm seam).  Layers:
    CUT (cut line incl. the hem and sleeve allowances and the collar notches), FINISHED (edges of the finished
    sail: fold lines of the hem and the sleeve), RIBS (centre line of every rib flange = line of the lacing),
    PATCHES, EYELETS.  Elevon: X, Y = layout x, y; flaps for the rod pockets and the hem."""
    import os
    os.makedirs(out_dir, exist_ok=True)
    frame = wing_frame(doc)
    stations = planform("left_wing")
    rib_radii = (ROOT_BATTEN_R,) + INNER_RIBS_R + (JUNCTION_RIB_R,) + TIP_RIBS_R
    sections = [WingSection(frame, stations, r) for r in rib_radii]
    surface = MembraneSurface(frame, stations, sections)

    def developed(r, s, steps=60):
        (x0, e0), (x1, e1), (x2, e2) = surface.poles_at(r)
        length, previous = 0.0, (x0, e0)
        for k in range(1, steps + 1):
            t = s * k / steps
            point = ((1 - t) ** 2 * x0 + 2 * t * (1 - t) * x1 + t * t * x2, (1 - t) ** 2 * e0 + 2 * t * (1 - t) * e1 + t * t * e2)
            length += math.hypot(point[0] - previous[0], point[1] - previous[1])
            previous = point
        return length

    hem = 10.0                                               # double 5 mm hem
    radii = surface.radii
    trailing = [(r, developed(r, 1.0)) for r in radii]
    # collars: gaps of the sleeve and notches of the cut line; same list as in build_wing
    u, c, H = frame["u"], frame["c"], frame["H"]
    node_rear = local_point(frame, ROOT_BATTEN_R, H.x - KNUCKLE_X, 0.0)
    e_diag = local_point(frame, JUNCTION_R, 0.0, 0.0) - node_rear
    e_diag.normalize()
    sin_spar = c.dot(e_diag) * -1.0
    reach = ((SPAR_OD / 2.0 + 0.1 + DIAGONAL_D / 2.0 + 0.9) / sin_spar + 10.0) * u.dot(e_diag)
    collars = [(ROOT_COLLAR[0], ROOT_COLLAR[1], 4.5)]
    collars += [(r - 2.0, r + 2.0, SPAR_OD / 2.0 + GAP_R + RIB_WALL) for r in INNER_RIBS_R]
    collars.append((JUNCTION_R - reach - 1.0, JUNCTION_RIB_R + 2.0, SPAR_OD / 2.0 + GAP_R + RIB_WALL))
    collars += [(r - 3.0, r + 3.0, TIP_ROD_D / 2.0 + GAP_R + RIB_WALL) for r in TIP_RIBS_R]
    collars.sort()

    def flap(r):                                             # sleeve flap: round the spar and an 8 mm seam
        return math.pi * 2.0 * top_height(r) + 8.0

    leading = [(MEMBRANE_ROOT_R, collars[0][2] + 0.3)]       # cut line along the leading edge, root -> tip
    edges = [collars[0][1] + 0.5]
    for r0, r1, _ in collars[1:]:
        edges += [r0 - 0.5, r1 + 0.5]
    edges.append(MEMBRANE_END_R)
    notch = {round(r1 + 0.5, 3): radius + 0.3 for r0, r1, radius in collars}
    notch.update({round(r0 - 0.5, 3): radius + 0.3 for r0, r1, radius in collars})
    for r0, r1 in zip(edges[0::2], edges[1::2]):
        leading += [(r0, notch.get(round(r0, 3), 0.0)), (r0, -flap(r0)), (r1, -flap(r1)), (r1, notch.get(round(r1, 3), 0.0))]
    cut = leading + [(r, y + hem) for r, y in reversed(trailing)] + [leading[0]]
    finished = [[(radii[0], 0.0), (radii[-1], 0.0)], trailing, [(radii[0], 0.0), trailing[0]], [(radii[-1], 0.0), trailing[-1]]]
    ribs = [[(sec.r, 4.0), (sec.r, developed(sec.r, 1.0))] for sec in sections]
    patches = []
    for r0, r1, s0, s1 in ((MEMBRANE_ROOT_R, MEMBRANE_ROOT_R + PATCH_SPAN, 0.0, PATCH_CHORD),
                           (MEMBRANE_ROOT_R, MEMBRANE_ROOT_R + PATCH_SPAN, 1.0 - PATCH_CHORD, 1.0),
                           (TIP_PATCH_R, MEMBRANE_END_R, 0.0, 1.0)):
        patches.append([(r0, developed(r0, s0)), (r1, developed(r1, s0)), (r1, developed(r1, s1)), (r0, developed(r0, s1)),
                        (r0, developed(r0, s0))])
    eyelets = [(r, developed(r, xi / surface.xi_te(r)), EYELET_HOLE / 2.0 + 0.3) for r, xi in (TACK_EYE, CLEW_EYE, HEAD_EYE)]
    wing_path = out_dir + "/bird3_wing_sail_pattern.dxf"
    _write_dxf(wing_path, {"CUT": {"lines": [cut]}, "FINISHED": {"lines": finished}, "RIBS": {"lines": ribs},
                           "PATCHES": {"lines": patches}, "EYELETS": {"circles": eyelets}})
    area = sum(0.5 * (ya + yb) * (rb - ra) for (ra, ya), (rb, yb) in zip(trailing, trailing[1:]))

    # elevon: flat already; the pockets and the hem are flaps outside the finished outline
    tail_stations = planform("left_tail")
    inner_y = SPINE_Y - ELEVON_SPINE_D / 2.0
    le = [(TAIL_A[0], inner_y), (TAIL_B[0], TAIL_B[1]), (TAIL_C[0], TAIL_C[1])]
    te = [(lead - chord, r) for r, chord, lead in reversed(tail_stations) if 16.5 <= r < TAIL_C[1] - 0.5] + [(TAIL_D_X, inner_y)]
    outline = le + te + [le[0]]

    def offset(points, distance):                            # each segment moved to its left by distance
        moved = []
        for (xa, ya), (xb, yb) in zip(points, points[1:]):
            length = math.hypot(xb - xa, yb - ya)
            nx, ny = -(yb - ya) / length * distance, (xb - xa) / length * distance
            moved.append([(xa + nx, ya + ny), (xb + nx, yb + ny)])
        return moved

    le_flap = math.pi * ELEVON_LE_D + 6.0
    spine_flap = math.pi * ELEVON_SPINE_D + 6.0
    flaps = offset(list(reversed(le)), le_flap) + offset(te[:-1], -hem) + offset([te[-1], le[0]], -spine_flap)
    tip = (TAIL_C[0], TAIL_C[1])
    elevon_layers = {"FINISHED": {"lines": [outline]}, "CUT": {"lines": flaps},
                     "PATCHES": {"circles": [(tip[0], tip[1], 24.0), (TAIL_D_X, inner_y, 22.0)]},
                     "EYELETS": {"circles": []},
                     "BATTEN": {"lines": [[(TAIL_B[0], TAIL_B[1]),
                                           (interp(tail_stations, TAIL_B[1], 2) - interp(tail_stations, TAIL_B[1], 1) + 2.0, TAIL_B[1])]]}}
    for name in ("ElevonL_EyeletTip", "ElevonL_EyeletInner"):
        centre = doc.getObject(name).Shape.BoundBox.Center
        elevon_layers["EYELETS"]["circles"].append((centre.x, centre.y, EYELET_HOLE / 2.0 + 0.3))
    elevon_path = out_dir + "/bird3_elevon_sail_pattern.dxf"
    _write_dxf(elevon_path, elevon_layers)
    return {"wing": wing_path, "elevon": elevon_path, "wing_sail_area_cm2": round(area / 100.0, 1),
            "wing_pattern_mm": [round(MEMBRANE_END_R - MEMBRANE_ROOT_R, 1), round(max(y for _, y in trailing) + hem + flap(100.0), 1)],
            "elevon_sail_area_cm2": round(abs(sum(xa * yb - xb * ya for (xa, ya), (xb, yb) in zip(outline, outline[1:]))) / 200.0, 1)}


# ----------------------------------------------------------------------------------------------- mass properties


def _rpy_matrix(rpy):
    import numpy as np
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def mass_properties(doc, density, out_path=WT_ROOT + "/results/generative/wings_tail/mass_properties.json"):
    """Mass, centre of mass and inertia of the wings and elevons from the CAD, in the link frames of
    airframes/bird3/airframe.json at joint angle 0 (the CAD wings are rotated about the hinge axis from their pose to
    the planform's zero angle), plus the parts of WingsAndTail that stay with the body."""
    import os
    import numpy as np
    airframe = json.load(open(WT_ROOT + "/airframes/bird3/airframe.json"))
    body_y = 23.0
    frame = wing_frame(doc)
    planform_elev = {}
    for s in airframe["surfaces"]:
        if s["role"] == "wing":
            link = next(l for l in airframe["links"] if l["name"] == s["link"])
            span = _rpy_matrix(link["joint"]["rpy"]) @ np.array(s["planform"]["span_axis"])
            planform_elev[s["link"]] = math.degrees(math.atan2(span[2], abs(span[1])))
    groups = {"link_4": ("WT_WingL", 1.0), "link_6": ("WT_WingR", -1.0), "link_8": ("WT_ElevonL", 0.0), "link_10": ("WT_ElevonR", 0.0)}
    out = {"_doc": "CAD mass properties (tools/freecad/build_wings_tail.py mass_properties): mass [kg], com [m] and inertia "
                   "about the com [kg m^2] in the link frame at joint angle 0; parts and densities as in tools/freecad/check_kit.py"}
    for link_name, (group_name, side) in groups.items():
        link = next(l for l in airframe["links"] if l["name"] == link_name)
        origin = np.array(link["joint"]["xyz"]) * 1000.0 - np.array([0.0, body_y, 0.0])     # layout mm
        R = _rpy_matrix(link["joint"]["rpy"])
        turn = 0.0
        if side != 0.0:                                   # CAD pose elevation -> planform elevation at q = 0
            turn = -(frame["elevation"] - planform_elev[link_name]) * side
        total_m, moment, parts = 0.0, np.zeros(3), []
        for obj in doc.getObject(group_name).Group:
            shape = obj.Shape.copy()
            if turn:
                shape.rotate(V(0, side * frame["hinge_y"], frame["hinge_z"]), V(1, 0, 0), turn)
            rho = density.get(getattr(obj, "Material", ""), 1.0e-3)
            for solid in shape.Solids:
                m = solid.Volume * rho                     # g
                c = np.array([solid.CenterOfMass.x, solid.CenterOfMass.y, solid.CenterOfMass.z])
                M = solid.MatrixOfInertia
                I = np.array([[M.A11, M.A12, M.A13], [M.A21, M.A22, M.A23], [M.A31, M.A32, M.A33]]) * rho   # g mm^2 about c
                parts.append((m, c, I))
                total_m += m
                moment += m * c
        com = moment / total_m
        I_total = np.zeros((3, 3))
        for m, c, I in parts:
            d = c - com
            I_total += I + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        com_link = R.T @ (com - origin) / 1000.0
        I_link = R.T @ I_total @ R * 1e-9
        out[link_name] = {"group": group_name, "zero_pose_elevation_deg": planform_elev.get(link_name, 0.0), "mass": round(total_m / 1000.0, 6), "com": [round(v, 6) for v in com_link],
                          "inertia": {"ixx": float(f"{I_link[0, 0]:.6g}"), "iyy": float(f"{I_link[1, 1]:.6g}"),
                                      "izz": float(f"{I_link[2, 2]:.6g}"), "ixy": float(f"{I_link[0, 1]:.6g}"),
                                      "ixz": float(f"{I_link[0, 2]:.6g}"), "iyz": float(f"{I_link[1, 2]:.6g}")},
                          "mass_g": round(total_m, 2), "com_layout_mm_at_q0": [round(v, 2) for v in com]}
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w") as handle:
        json.dump(out, handle, indent=1)
    return out
