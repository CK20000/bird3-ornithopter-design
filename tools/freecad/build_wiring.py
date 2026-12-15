# FreeCAD macro: the wiring harness of bird3 in cad/bird3_airframe.FCStd (group "Wiring").
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/build_wiring.py").read())
#     build_wiring(App.getDocument("bird3_airframe"))
#
# Run after tools/freecad/build_frame_kit.py (it writes results/generative/frame_kit/ports.json: where the wires
# leave the bought parts).  Every wire is a solid swept along a centreline of straight runs and bends of a stated
# radius, so its length is the length that has to be cut, and it can be checked against every other part like any
# other solid (tools/freecad/check_kit.py, tools/clearance_check.py, tools/mate_check.py).
#
# Electrical layout (docs/wiring.md) - generic on purpose, the pins of a particular flight controller are not
# matched.  Mechanical detail only: every cable is one round solid on its routed centreline (a pair or a ribbon is
# drawn as one cable), it ENDS on its pad, cup or plug, and connectors are housings - no solder joints, no strands,
# no pins or sockets:
#   battery 3S (XT60, leads 14 AWG) --- XT60 --- ESC (20 AWG, cut to length) --- three leads to the motor
#   battery pads of the ESC --- input pair (2 x 26 AWG) --- BEC 5 V / 1.5 A --- output pair (2 x 26 AWG) --- the
#       servo-rail pads of the flight controller (5 V of the two servo headers)
#   flight controller --- ONE lead of three wires (motor signal, ground, battery +) --- ESC
#   servo leads (as supplied, 250 mm) --- servo headers
#   receiver (4 wires) and GPS (6 wires) --- flight controller;  receiver antenna on a printed mount clipped on
#   the right front pillar, 11 mm outboard of it, its coax up the outboard side of that pillar (the front of the
#   pillar and of its knee belong to the rods of the head)
# The ESC has no BEC.  The Matek BEC, which supplies the two servos only, has its OWN input pair: plus and minus
# are soldered onto the joints of the two ESC leads on the battery pads of the ESC (the pads are open at the rear
# end of its sleeve), so the servo current does not pass through the flight controller.  The flight controller
# takes the battery voltage for its own regulator (receiver, GPS) and for its voltage divider from the same pads
# through the third wire of its ESC lead (no separate feed from the battery plug).
#
# Cable management:
#   * the two battery leads turn back in front of the pack and run aft along its left side under both straps:
#     they move with the pack when it slides for trimming; the XT60 pair lies crosswise behind the pack (female
#     on the pack, male on the ESC leads; plus at the square end, minus at the chamfered end of both housings);
#   * everything else is tied down: one tie through two slots of the tray behind the battery pad (the two ESC
#     leads), two ties round the right edge of the tray (the ESC lead of the flight controller), two round its
#     left edge (the output pair of the BEC), ties on the carbon rods (servo leads on the side rails of the cage,
#     GPS lead and antenna coax on the right front pillar);
#   * the spare length of the servo leads (250 mm as supplied, about 115 mm needed) is laid in three runs along the
#     side rail and one hairpin under the servo tray - the leads are not cut;
#   * every bend is drawn with a radius the cable takes: at least its own diameter for the wires, 4.5 mm for the
#     1.13 mm coax of the antenna (build_wiring refuses a centreline that is tighter, see path_faults);
#   * no wire runs inside the gearbox or through the sweep of a wing root, a crank, a pushrod or an elevon linkage
#     (checked through the flap cycle by tools/clearance_check.py).
import json
import math
import sys

import FreeCAD as App
import Part

ROOT = "D:/vector/ornithopter-v4/ornithopter-v3"
if ROOT + "/tools/freecad" not in sys.path:
    sys.path.insert(0, ROOT + "/tools/freecad")
import avionics  # noqa: E402
import hitec_hs55 as hs55  # noqa: E402

V = App.Vector
TRAY_TOP, TRAY_BOTTOM, TRAY_EDGE = -18.0, -19.0, 21.0
TIE_W, TIE_T = 2.5, 1.0                    # nylon cable tie 2.5 x 1.0 mm (100 mm long, 0.25 g)
TIE_MASS_G = 0.25
PA12_G_PER_MM3 = 1.01e-3
# bundles of thin wires are drawn as one round cable: (wires, AWG, drawn diameter mm)
BUNDLE = {"esc": (3, 28, 2.2), "bec_out": (2, 26, 2.2), "servo": (3, 28, 2.4), "gps": (6, 30, 2.2),
          "receiver": (4, 30, 1.8), "balance": (4, 26, 2.4)}
BEC_WIRE_AWG = 26                          # input wires of the BEC (up to 1.6 A for seconds, 1 A continuous)
COAX_D, COAX_G_PER_M, COAX_BEND = avionics.UFL["coax_d"], 2.0, avionics.UFL["coax_bend"]
SERVO_LEAD = hs55.LEAD_LENGTH              # 250 mm from the case to the plug


def fillet_path(points, radius):
    """Wire through the points with every corner rounded to `radius`.  Where two corners share a leg that is too
    short for both bends, both get the same smaller share of it; the first and the last leg belong to one corner
    only.  (A radius that came out smaller than asked for shows in path_faults / least_bend.)"""
    pts = [V(*p) if not isinstance(p, App.Vector) else V(p) for p in points]
    count = len(pts)
    legs = [(pts[i + 1] - pts[i]).Length for i in range(count - 1)]
    turn, wanted = {}, {}
    for i in range(1, count - 1):
        u, v = pts[i] - pts[i - 1], pts[i + 1] - pts[i]
        theta = u.getAngle(v)
        if theta < 1.0e-3:
            continue
        turn[i] = theta
        wanted[i] = radius * math.tan(theta / 2.0)
    scale = {i: 1.0 for i in wanted}
    for j, leg in enumerate(legs):                       # leg j joins point j and point j + 1
        need = wanted.get(j, 0.0) + wanted.get(j + 1, 0.0)
        if need > 0.98 * leg:
            for i in (j, j + 1):
                if i in scale:
                    scale[i] = min(scale[i], 0.98 * leg / need)
    edges, current = [], pts[0]
    for i in range(1, count - 1):
        if i not in wanted:
            continue
        u, v = pts[i] - pts[i - 1], pts[i + 1] - pts[i]
        u.normalize()
        v.normalize()
        theta = turn[i]
        tangent = wanted[i] * scale[i]
        r = tangent / math.tan(theta / 2.0)
        a, b = pts[i] - u * tangent, pts[i] + v * tangent
        bisector = v - u
        bisector.normalize()
        centre = pts[i] + bisector * (r / math.cos(theta / 2.0))
        outward = pts[i] - centre
        outward.normalize()
        if (a - current).Length > 1.0e-6:
            edges.append(Part.makeLine(current, a))
        edges.append(Part.Arc(a, centre + outward * r, b).toShape())
        current = b
    if (pts[-1] - current).Length > 1.0e-6:
        edges.append(Part.makeLine(current, pts[-1]))
    return Part.Wire(edges)


def least_bend(path):
    """Smallest radius of curvature along a centreline [mm] (infinite for a straight one)."""
    tightest = 0.0
    for edge in path.Edges:
        if "Line" in edge.Curve.TypeId:
            continue
        samples = 200 if "BSpline" in edge.Curve.TypeId else 8
        for k in range(samples + 1):
            u = edge.FirstParameter + (edge.LastParameter - edge.FirstParameter) * k / samples
            tightest = max(tightest, edge.curvatureAt(u))
    return 1.0 / tightest if tightest > 0.0 else float("inf")


def path_faults(path, diameter, min_bend=None):
    """What makes a centreline unfit for a round cable of this diameter: kinks between consecutive edges, and a
    bend tighter than min_bend (default: the cable's own radius plus 0.1 mm - below that the swept solid cuts
    itself).  List of strings."""
    faults = []
    ordered = path.OrderedEdges
    for index in range(len(ordered) - 1):
        first, second = ordered[index], ordered[index + 1]
        end = first.valueAt(first.LastParameter)
        kink = math.degrees(first.tangentAt(first.LastParameter).getAngle(second.tangentAt(second.FirstParameter)))
        if kink > 2.0:
            faults.append(f"kink of {kink:.0f} deg at ({end.x:.1f}, {end.y:.1f}, {end.z:.1f})")
    limit = max(min_bend or 0.0, diameter / 2.0 + 0.1)
    for edge in ordered:
        if "Line" in edge.Curve.TypeId:
            continue
        samples = 200 if "BSpline" in edge.Curve.TypeId else 8
        for k in range(samples + 1):
            u = edge.FirstParameter + (edge.LastParameter - edge.FirstParameter) * k / samples
            curvature = edge.curvatureAt(u)
            if curvature > 1.0 / (limit - 0.01):
                at = edge.valueAt(u)
                faults.append(f"bend of radius {1.0 / curvature:.2f} mm (least allowed {limit:.2f}) at "
                              f"({at.x:.1f}, {at.y:.1f}, {at.z:.1f})")
                break
    return faults


def sweep(path, diameter):
    """Round cable along the path."""
    first = path.OrderedEdges[0]
    start = first.valueAt(first.FirstParameter)
    tangent = first.tangentAt(first.FirstParameter)
    profile = Part.Wire(Part.makeCircle(diameter / 2.0, start, tangent))
    for frenet in (False, True):
        try:
            solid = path.makePipeShell([profile], True, frenet)
        except Exception:
            continue
        if solid.isValid() and solid.Volume > 0:
            return solid
    raise ValueError("the cable could not be swept along its path")


def hairpin(start, end, lanes):
    """Runs to and fro along the line start -> end in the given lanes (offsets from the line), joined by half
    circles: the way spare cable is laid along a rod.  Returns the list of edges; the path enters lane 0 at
    `start` and leaves the last lane at `start` (even number of lanes) or `end` (odd)."""
    axis = end - start
    length = axis.Length
    axis.normalize()
    edges = []
    here = "start"
    for k, lane in enumerate(lanes):
        a, b = start + lane, end + lane
        if here == "end":
            a, b = b, a
        edges.append(Part.makeLine(a, b))
        here = "end" if here == "start" else "start"
        if k + 1 < len(lanes):
            nxt = (end if here == "end" else start) + lanes[k + 1]
            bulge = axis * ((nxt - b).Length / 2.0) * (1.0 if here == "end" else -1.0)
            edges.append(Part.Arc(b, (b + nxt) * 0.5 + bulge, nxt).toShape())
    return edges, length


def hull_points(circles, direction_u, direction_v, samples=40):
    """Convex hull (in the plane spanned by u, v) of circles [(centre offset (a, b), radius)]: list of (a, b)."""
    points = []
    for (a, b), radius in circles:
        for k in range(samples):
            angle = 2.0 * math.pi * k / samples
            points.append((a + radius * math.cos(angle), b + radius * math.sin(angle)))
    points = sorted(set((round(p[0], 6), round(p[1], 6)) for p in points))

    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])

    lower, upper = [], []
    for p in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def tie_round(centre, axis, circles, head_towards=(0.0, 0.0, -1.0)):
    """Cable tie pulled tight round what `circles` describe: [(offset vector from `centre`, radius)], all in the
    plane square to `axis` (a rod and the cables lying on it).  The band is the hull of the circles grown by the
    thickness of the tie, less the hull; the head sits on the side `head_towards`."""
    axis = V(axis)
    axis.normalize()
    helper = V(0, 0, 1) if abs(axis.z) < 0.9 else V(1, 0, 0)
    u = axis.cross(helper)
    u.normalize()
    v = axis.cross(u)
    flat = [((offset.dot(u), offset.dot(v)), radius + 0.04) for offset, radius in circles]     # the hull is a polygon
    base = centre - axis * (TIE_W / 2.0)

    def face(grow):
        outline = hull_points([(c, r + grow) for c, r in flat], u, v)
        points = [base + u * a + v * b for a, b in outline]
        return Part.Face(Part.makePolygon(points + [points[0]]))

    band = face(TIE_T).cut(face(0.0)).extrude(axis * TIE_W)
    towards = V(*head_towards)
    towards = towards - axis * towards.dot(axis)
    towards.normalize()
    reach = max(offset.dot(towards) + radius for offset, radius in circles) + TIE_T
    head_centre = centre + towards * (reach + 1.2 - 0.6)      # the head bites into the band: one solid
    side = axis.cross(towards)
    head = Part.makeBox(2.4, 4.0, 3.4)
    matrix = App.Matrix(towards.x, side.x, axis.x, head_centre.x - towards.x * 1.2 - side.x * 2.0 - axis.x * 1.7,
                        towards.y, side.y, axis.y, head_centre.y - towards.y * 1.2 - side.y * 2.0 - axis.y * 1.7,
                        towards.z, side.z, axis.z, head_centre.z - towards.z * 1.2 - side.z * 2.0 - axis.z * 1.7,
                        0, 0, 0, 1)
    head.transformShape(matrix)
    return band.fuse(head).removeSplitter()


def tie_through_tray(x, y, run, top, reach=None):
    """Cable tie through the slots of the tray at (x, y), over the wires whose top is at z = `top`.
    run "x": wires along x, two slots at y +- 2.6, the head on top of the tray beside the +y slot (under the tray
    there is 1 mm of band only: the pack slides below it); "edge": one slot, the tie goes round the edge of the tray."""
    if run == "x":
        outer = Part.makeBox(TIE_W, 6.2, top + TIE_T - (TRAY_BOTTOM - TIE_T), V(x - TIE_W / 2.0, y - 3.1, TRAY_BOTTOM - TIE_T))
        inner = Part.makeBox(TIE_W + 0.2, 4.2, top - TRAY_BOTTOM, V(x - TIE_W / 2.0 - 0.1, y - 2.1, TRAY_BOTTOM))
        head = Part.makeBox(4.0, 2.4, 3.4, V(x - 2.0, y + 3.1, TRAY_TOP))       # on the tray, inboard of its slot
        return outer.cut(inner).fuse(head).removeSplitter()
    side = 1.0 if y > 0 else -1.0
    y_slot_in, y_out = abs(y) + 0.5, TRAY_EDGE + (reach or 0.6)      # inner face in the slot, inner face outside
    outer = Part.makeBox(TIE_W, y_out + TIE_T - (y_slot_in - TIE_T), top + TIE_T - (TRAY_BOTTOM - TIE_T),
                         V(x - TIE_W / 2.0, y_slot_in - TIE_T, TRAY_BOTTOM - TIE_T))
    inner = Part.makeBox(TIE_W + 0.2, y_out - y_slot_in, top - TRAY_BOTTOM, V(x - TIE_W / 2.0 - 0.1, y_slot_in, TRAY_BOTTOM))
    head = Part.makeBox(4.0, 3.4, 2.4, V(x - 2.0, y_out + TIE_T, TRAY_BOTTOM - 1.2))
    loop = outer.cut(inner).fuse(head).removeSplitter()
    return loop if side > 0 else loop.mirror(V(0, 0, 0), V(0, 1, 0))


def in_frame(shape, origin, ex, ey, ez):
    """A shape built in a local frame moved to `origin` with its axes along ex, ey, ez (unit, right-handed)."""
    matrix = App.Matrix(ex.x, ey.x, ez.x, origin.x,
                        ex.y, ey.y, ez.y, origin.y,
                        ex.z, ey.z, ez.z, origin.z,
                        0, 0, 0, 1)
    moved = shape.copy()
    moved.transformShape(matrix)
    return moved


class Harness:
    """Collects the parts of the harness: (name, shape, label, material, process, stock, notes, colour, mass,
    length).  strict=False (dry run): a centreline that is not fit for its cable is listed in `faults` and drawn
    as a dot instead of stopping the build."""

    def __init__(self, strict=True):
        self.parts = []
        self.rows = []
        self.faults = []
        self.strict = strict

    def cable(self, name, points, diameter, radius, label, stock, grams_per_metre, colour, notes="", edges=None,
              min_bend=None):
        path = Part.Wire(edges) if edges is not None else fillet_path(points, radius)
        limit = diameter if min_bend is None else min_bend
        faults = path_faults(path, diameter, limit)
        if faults and self.strict:
            raise ValueError(f"{name}: the centreline is not fit for a cable of {diameter:.2f} mm: " + "; ".join(faults))
        if faults:
            self.faults.append((name, faults))
            start = path.OrderedEdges[0]
            solid = Part.makeSphere(0.3, start.valueAt(start.FirstParameter))
        else:
            solid = sweep(path, diameter)
        length = path.Length
        mass = length / 1000.0 * grams_per_metre
        self.parts.append((name, solid, f"{label}, {length:.0f} mm", "silicone wire", "cut to length, solder / crimp",
                           stock, notes, colour, mass, length))
        self.rows.append({"name": name, "what": label, "stock": stock, "length_mm": round(length, 1),
                          "mass_g": round(mass, 2), "tightest_bend_mm": round(min(least_bend(path), 999.0), 2),
                          "notes": notes})
        return path

    def part(self, name, shape, label, material, stock, mass, colour, notes="", process="buy"):
        self.parts.append((name, shape, label, material, process, stock, notes, colour, mass, 0.0))
        self.rows.append({"name": name, "what": label, "stock": stock, "length_mm": 0.0, "mass_g": round(mass, 2),
                          "notes": notes})


def wire_g_per_m(awg, count=1):
    return count * avionics.wire_mass_per_metre(awg)



def rod_point(a, b, x=None, t=None):
    """Point on the rod a -> b at the given x, or at the fraction t."""
    a, b = V(*a), V(*b)
    if t is None:
        t = (x - a.x) / (b.x - a.x)
    return a + (b - a) * t


def harness(doc, strict=True, battery_x=None):
    """Every cable, connector and tie of bird3 as shapes in the layout frame.  battery_x: draw it with the pack at
    another place of its slide (slide_check) - the ports of the pack move with it."""
    data = json.load(open(ROOT + "/results/generative/frame_kit/ports.json"))
    kit = json.load(open(ROOT + "/results/generative/frame_kit/frame_kit.json"))
    node = {n["name"]: V(*n["xyz"]) for n in kit["nodes"]}
    ports = {part: {name: (V(*p), V(*d)) for name, (p, d) in entry.items()} for part, entry in data["ports"].items()}
    bx = data["battery_x"]
    slide = data.get("battery_slide", [bx, bx])
    if battery_x is not None:
        shift = V(battery_x - bx, 0, 0)
        ports["Battery"] = {name: (p + shift, d) for name, (p, d) in ports["Battery"].items()}
        bx = battery_x
    h = Harness(strict)
    red, black, white, yellow, blue = (0.8, 0.1, 0.1), (0.08, 0.08, 0.08), (0.9, 0.9, 0.9), (0.9, 0.75, 0.1), (0.15, 0.3, 0.75)
    grey, tie_colour, pa12 = (0.45, 0.45, 0.48), (0.96, 0.96, 0.9), (0.92, 0.92, 0.88)

    # ------------------------------------------------------------------ battery leads and the XT60 pair
    lead_d = avionics.WIRE[avionics.BATTERY_LEAD_AWG][0]
    x_front, x_rear = bx + 36.0, bx - 36.0
    y_side = 17.5 + lead_d / 2.0                                   # the leads lie on the left side of the pack
    x_turn = x_front + 1.0 + 8.75                                  # U-turn in front of the pack
    z_mid = -34.0
    cup_y = y_side - 8.0 - 0.72                                    # where the leads end: the cups of the battery's XT60

    def battery_lead(port, z_cup, x_plug):
        p0, _ = ports["Battery"][port]
        return [p0, V(x_turn, p0.y, p0.z), V(x_turn, y_side, p0.z), V(x_plug, y_side, p0.z),
                V(x_plug, cup_y + 2.5, z_cup), V(x_plug, cup_y, z_cup)]

    low, high = x_rear - 40.0, x_rear - 9.0                        # the plug pair lies crosswise behind the pack,
    for _ in range(40):                                            # where leads of the stated length end
        x_plug = 0.5 * (low + high)
        if fillet_path(battery_lead("plus", z_mid + 3.6, x_plug), 7.0).Length > avionics.BATTERY_LEAD_LENGTH:
            low = x_plug
        else:
            high = x_plug
    for name, port, z_cup, colour in (("LeadBatteryPlus", "plus", z_mid + 3.6, red), ("LeadBatteryMinus", "minus", z_mid - 3.6, black)):
        h.cable(name, battery_lead(port, z_cup, x_plug), lead_d, 7.0, f"Battery lead {port} 14 AWG (part of the pack)",
                "discharge lead of the battery pack", 0.0, colour,
                "leaves the front of the pack, turns back and runs aft along its left side under both straps")
    # The mated pair, both halves from one frame: the female of the pack faces inboard (-y), its nose is in the
    # cavity of the male on the ESC leads; plus is the upper contact (the square end of both housings), minus the
    # lower one (the end with the two chamfered corners) - as the leads arrive.
    nose_y = cup_y - avionics.XT60["cup"] - avionics.XT60["length"]      # the cups of the female end at cup_y
    pair = avionics.xt60_pair((x_plug, nose_y, z_mid), (0, -1, 0), (0, 0, 1))
    if pair["overlap_mm3"] > 1.0e-3:
        raise ValueError(f"the two XT60 housings overlap by {pair['overlap_mm3']:.2f} mm3: they do not fit as placed")
    for half, z_cup in (("female_cups", {"plus": z_mid + 3.6, "minus": z_mid - 3.6}), ("male_cups", {"plus": z_mid + 3.6, "minus": z_mid - 3.6})):
        for pole, z in z_cup.items():
            if abs(pair[half][pole].z - z) > 1.0e-6:
                raise ValueError(f"XT60 {half} {pole}: the cup is at z {pair[half][pole].z:.2f}, its lead arrives at {z:.2f}")
    h.part("PlugBattery", pair["female"], "XT60 of the battery pack (female)", "bought part", "XT60 female on the battery leads",
           0.0, yellow, "mass in the 108 g of the pack; plus at the square end (upper contact), minus at the chamfered end")
    h.part("PlugEsc", pair["male"], "XT60 on the ESC leads (male)", "bought part", "Amass XT60 male", avionics.XT60["mass_g"],
           (0.95, 0.62, 0.08), "soldered to the two ESC leads, heat shrink over the cups; plus at the square end (upper "
           "contact), minus at the chamfered end; its shroud takes the nose of the female 7.5 mm deep")
    male_cups_y = pair["male_cups"]["plus"].y
    h.part("TieBatteryLeads", tie_round(V(x_rear - 4.0, y_side, z_mid), (1, 0, 0),
                                        [(V(0, 0, 2.0), lead_d / 2.0), (V(0, 0, -2.0), lead_d / 2.0)], (0, 1, 0)),
           "Cable tie: the two battery leads behind the pack", "nylon", "cable tie 2.5 x 100 mm", TIE_MASS_G, tie_colour,
           "keeps the pair together between the rear strap and the plug")

    # ------------------------------------------------------------------ the two ESC leads: tie on the tray
    tie_x, tie_y, _ = data["tray_ties"]["power_leads"]
    lane_low = TRAY_TOP + 0.9                                      # the two ESC leads lie on the tray
    esc_lead_d = avionics.WIRE[avionics.ESC_LEAD_AWG][0]
    z_cross = TRAY_TOP + 1.2 + 0.2 + 0.9                           # over the rear strap (1.2 mm)
    # The tie is fixed on the tray; the plug moves with the pack (BATTERY_SLIDE).  The two leads leave the plug
    # outboard, rise beside the tray and come in over its rear edge.  Each has its own plane to rise in - the lead
    # of the upper cup 2.2 mm aft of the plug and nearer the tray, the lead of the lower cup 2.2 mm forward and
    # 2.4 mm further out - so they do not meet although they lean differently.  Both go through the tie from
    # behind: they turn onto their lanes at x_up -+ 2.2, so far behind the tie that the bend has ended before it,
    # and they rise no further forward than x_up - 3 - leaning aft from the plug when the pack is slid forward.
    y_stub = male_cups_y - 1.5
    y_out = male_cups_y - 5.5
    x_up = tie_x - 8.0
    # Under the first-stage gear (x 75 - 79.5, lowest point z -9) the two leads stay down on the strap and rise to
    # the pads in front of it only: 5.9 mm under the gear, and low enough for the signal lead to cross over the
    # minus lead there with 3 mm to the gear (cad/checks/harness_clearance.md).
    x_gear_passed = 79.0

    def esc_lead(port, z_cup, y_lane, dx, y_rise, crossing, plug_x):
        pad, _ = ports["ESC"][port]
        x_rise = min(plug_x, x_up - 3.0)
        return [V(plug_x, male_cups_y, z_cup), V(plug_x, y_stub, z_cup), V(plug_x + dx, y_rise, z_cup),
                V(x_rise + dx, y_rise, lane_low), V(x_up + dx, y_lane, lane_low), V(64.0, y_lane, lane_low),
                V(crossing, y_lane + 2.5, z_cross), V(x_gear_passed, pad.y, z_cross + 0.15), V(83.0, pad.y, pad.z), pad]

    for name, port, z_cup, y_lane, dx, y_rise, colour, crossing in (
            ("LeadEscPlus", "battery_plus", z_mid + 3.6, tie_y + 0.925, -2.2, y_out, red, 69.0),
            ("LeadEscMinus", "battery_minus", z_mid - 3.6, tie_y - 0.925, 2.2, y_out - 2.4, black, 70.0)):
        # the length to cut: the longest over the slide of the pack (the plug moves with it), 2 mm spare
        cut = 2.0 + max(fillet_path(esc_lead(port, z_cup, y_lane, dx, y_rise, crossing, x_plug + end - bx), 5.0).Length
                        for end in slide)
        h.cable(name, esc_lead(port, z_cup, y_lane, dx, y_rise, crossing, x_plug), esc_lead_d, 5.0,
                f"ESC lead {port.split('_')[1]} 20 AWG", "lead of the ESC (100 mm supplied), cut to length",
                0.0, colour, f"XT60 behind the pack - tie on the tray - battery pad of the ESC; cut to {cut:.0f} mm: enough "
                f"wherever the pack sits on its slide (x {slide[0]:g} - {slide[1]:g}), drawn with the pack at x {bx:g}; "
                "mass in the 7 g of the ESC")
        h.rows[-1]["cut_length_mm"] = round(cut, 1)
    h.part("TiePowerLeads", tie_through_tray(tie_x, tie_y, "x", lane_low + esc_lead_d / 2.0),
           "Cable tie through the tray: the two ESC leads", "nylon", "cable tie 2.5 x 100 mm", TIE_MASS_G, tie_colour,
           "through the two slots behind the battery pad; its head lies on top of the tray beside the leads (under "
           "the tray is the pack at the rear end of its slide)")

    # ------------------------------------------------------------------ flight controller - ESC: one lead of three wires
    count, awg, esc_d = BUNDLE["esc"]
    signal_pad, _ = ports["ESC"]["signal"]
    fc_esc, _ = ports["FlightController"]["esc"]
    y_lane = -(TRAY_EDGE - 0.85)                                   # beside the slot of the strap; 0.25 mm over the edge
    z_esc = signal_pad.z + esc_d / 2.0                             # lying on the pad
    z_over = TRAY_TOP + 1.2 + 0.15 + esc_d / 2.0                   # over the rear strap
    z_lane = TRAY_TOP + esc_d / 2.0
    z_fc = fc_esc.z + esc_d / 2.0
    h.cable("LeadEscSignal",
            # (level on the pad and over the rear boss of the clip to x 82, then down: under the gear it is 3 mm
            #  or more below the teeth, and it crosses the minus lead of the ESC where that lies on the strap)
            [V(signal_pad.x, 0.0, z_esc), V(82.0, 0.0, z_esc), V(80.3, -0.5, z_esc - 0.85), V(77.4, -4.7, z_esc - 1.05),
             V(76.4, -13.5, -14.4),
             V(76.4, y_lane, z_over), V(79.5, y_lane, z_over), V(83.0, y_lane, z_lane), V(112.0, y_lane, z_lane),
             V(118.0, y_lane, z_fc), V(fc_esc.x, fc_esc.y - 0.6, z_fc)],
            esc_d, 2.5, "Lead flight controller - ESC, 3 wires: motor signal, ground, battery +",
            "silicone wire 2 x 28 AWG + 1 x 26 AWG, twisted", wire_g_per_m(28, 2) + wire_g_per_m(26, 1), white,
            "from the pad row on the right edge of the flight controller down to the tray, aft along its right edge "
            "(two ties), across over the rear strap and forward between the two ESC leads onto the pads at the rear of "
            "the ESC; the third wire brings the battery voltage to the flight controller")
    for index, key in enumerate(("loom_1", "loom_2")):
        x, y, _ = data["tray_ties"][key]
        h.part(f"TieEscLead{index + 1}", tie_through_tray(x, y, "edge", z_lane + esc_d / 2.0, reach=0.6),
               "Cable tie round the edge of the tray: lead flight controller - ESC", "nylon", "cable tie 2.5 x 100 mm",
               TIE_MASS_G, tie_colour, "through its slot and round the edge")

    # ------------------------------------------------------------------ BEC: input pair from the ESC, output pair to the servo rail
    # Input: two single wires, soldered onto the joints of the ESC leads on the battery pads of the ESC (they lie
    # on top of the leads there) and onto the pads 6-30V IN and GND of the BEC.  Both leave the pads aft like the
    # ESC leads.  Plus (the left pad) turns outboard at once, down behind the wall of the ESC clip and aft over
    # the rear strap, outboard of the first-stage gear.  Minus (the right pad) does the same on the right, runs
    # aft over the strap 1.8 mm to the right of the minus lead of the ESC - 6 mm under the gear, like that lead -
    # and crosses to the BEC BEHIND the strap, over the two ESC leads, 5 mm behind the gear.  (Its first route
    # crossed under the front bulkhead, 1.65 mm in front of the gear: cad/checks/harness_clearance.md.)
    bec_d = avionics.WIRE[BEC_WIRE_AWG][0]
    bec_in = {pole: ports["BEC"]["in_" + pole][0] for pole in ("plus", "minus")}
    esc_pad = {pole: ports["ESC"]["battery_" + pole][0] for pole in ("plus", "minus")}
    z_pad = bec_in["plus"].z + bec_d / 2.0                         # lying on the pads of the BEC
    z_strap = TRAY_TOP + 1.2 + 0.15 + bec_d / 2.0                  # over the rear strap and the floor of the ESC clip
    z_joint = esc_pad["plus"].z + esc_lead_d / 2.0 + bec_d / 2.0   # on top of the ESC lead at its pad
    x_joint = esc_pad["plus"].x - 0.3
    x_off = bec_in["plus"].x + 1.75                                # level until the wire is clear of the board of the BEC
    x_behind = 68.9                                                # crossing line: between the BEC and the rear strap
    z_high = z_cross + esc_lead_d / 2.0 + 0.2 + bec_d / 2.0        # 0.2 mm over the two ESC leads where they rise
    minus_a = V(70.0, tie_y - 0.925 + 2.5, 0.0)                    # the diagonal of the minus lead of the ESC ...
    minus_b = V(x_gear_passed, esc_pad["minus"].y, 0.0)            # ... over the strap (esc_lead above)
    along = minus_b - minus_a
    along.normalize()
    beside = V(along.y, -along.x, 0.0) * 1.8                       # 1.8 mm to its right
    lane_a, lane_b = minus_a + beside, minus_b + beside
    y_beside = esc_pad["minus"].y - 1.8
    x_corner = lane_a.x + (y_beside - lane_a.y) / along.y * along.x      # where that lane meets y = y_beside
    bec_in_points = {
        # (it rises beside the ESC lead and moves onto it level: a wire that comes down over the lead cuts into it)
        "plus": [V(bec_in["plus"].x, bec_in["plus"].y, z_pad), V(x_off, bec_in["plus"].y, z_pad), V(71.5, bec_in["plus"].y, z_strap),
                 V(80.2, 8.6, z_strap), V(82.2, 7.0, -13.8), V(83.4, 6.2, z_joint), V(84.6, esc_pad["plus"].y, z_joint),
                 V(x_joint, esc_pad["plus"].y, z_joint)],
        "minus": [V(bec_in["minus"].x, bec_in["minus"].y, z_pad), V(x_off - 0.3, bec_in["minus"].y, z_pad),
                  V(x_behind, bec_in["minus"].y - 1.4, z_high), V(x_behind, lane_a.y - 0.8, z_high),
                  V(lane_a.x, lane_a.y, z_strap), V(x_corner, y_beside, z_strap), V(82.2, -7.0, -13.8),
                  V(83.4, -6.2, z_joint), V(84.6, esc_pad["minus"].y, z_joint), V(x_joint, esc_pad["minus"].y, z_joint)],
    }
    for pole, sign, colour in (("plus", "+", red), ("minus", "-", black)):
        h.cable("LeadBecIn" + pole.capitalize(), bec_in_points[pole], bec_d, 2.0,
                f"BEC input {sign} {BEC_WIRE_AWG} AWG: battery {sign} from the ESC pad", f"silicone wire {BEC_WIRE_AWG} AWG",
                wire_g_per_m(BEC_WIRE_AWG), colour,
                f"from the pad {'6-30V IN' if pole == 'plus' else 'GND (input side)'} of the BEC forward over the rear strap "
                f"to the battery {sign} pad at the rear of the ESC, soldered onto the joint of the ESC lead"
                + ("" if pole == "plus" else "; it runs beside the minus lead of the ESC and crosses to the BEC behind the "
                   "rear strap, over the two ESC leads"),
                min_bend=1.5)
    # Output: one pair to the ground pad and the servo-rail pad on the left edge of the flight controller, along the
    # left edge of the tray (two ties round the edge, mirror images of those of the ESC lead on the right).
    count, awg, out_d = BUNDLE["bec_out"]
    out_pad, _ = ports["BEC"]["out"]
    rail, _ = ports["FlightController"]["servo_rail"]
    y_left = TRAY_EDGE - out_d / 2.0                               # flush with the edge of the tray
    z_out = out_pad.z + out_d / 2.0
    z_over = TRAY_TOP + 1.2 + 0.15 + out_d / 2.0                   # over the rear strap
    z_lane = TRAY_TOP + out_d / 2.0
    z_fc = rail.z + out_d / 2.0
    # (it comes up beside the rear left standoff, runs on along the edge of the board to the pad row and turns onto
    # it squarely: its end lies across the ground pad and the servo-rail pad, each wire on its pad)
    h.cable("LeadBecOut", [V(out_pad.x, out_pad.y, z_out), V(x_off, out_pad.y, z_out), V(72.5, y_left, z_over),
                           V(80.5, y_left, z_over), V(83.5, y_left, z_lane), V(109.5, y_left, z_lane), V(116.0, y_left, z_fc),
                           V(rail.x, y_left, z_fc), V(rail.x, rail.y - 0.3, z_fc)],
            out_d, 2.6, f"BEC output pair {count} x {awg} AWG: 5 V and ground to the servo rail", f"silicone wire {awg} AWG, twisted",
            wire_g_per_m(awg, count), (0.95, 0.5, 0.1),
            "from the pads 5V OUT and GND of the BEC over the rear strap, along the left edge of the tray (two ties) and up "
            "onto the ground pad and the servo-rail pad on the left edge of the flight controller", min_bend=2.0)
    for index, key in enumerate(("loom_3", "loom_4")):
        x, y, _ = data["tray_ties"][key]
        h.part(f"TieBecLead{index + 1}", tie_through_tray(x, y, "edge", z_lane + out_d / 2.0, reach=0.6),
               "Cable tie round the edge of the tray: output pair of the BEC", "nylon", "cable tie 2.5 x 100 mm",
               TIE_MASS_G, tie_colour, "through its slot and round the edge")

    # ------------------------------------------------------------------ motor leads
    stub, _ = ports["Motor"]["leads"]
    motor_d = avionics.WIRE[22][0]
    z_run = TRAY_TOP + 1.2 + avionics.ESC_SIZE[2] + 0.15 + motor_d / 2.0     # on top of the ESC
    for name, port, (dx, dy) in (("LeadMotorA", "motor_a", (-0.49, -0.85)), ("LeadMotorB", "motor_b", (0.98, 0.0)),
                                 ("LeadMotorC", "motor_c", (-0.49, 0.85))):
        tab, _ = ports["ESC"][port]
        x_down = tab.x + 0.45                                      # the lead bends down over the end of the sleeve
        points = [V(stub.x + dx, dy, stub.z), V(stub.x + dx, dy, z_run)]
        if abs(tab.y) > 0.1:
            points.append(V(88.6, tab.y, z_run))                   # the outer two fan out to their tabs
        points += [V(tab.x - 8.0, tab.y, z_run), V(x_down, tab.y, z_run + 0.2), V(x_down, tab.y, tab.z)]
        h.cable(name, points, motor_d, 1.8, f"Motor lead {port[-1].upper()} 22 AWG", "lead of the motor, cut to length",
                0.0, blue, "from the end of the motor's cable sleeve over the ESC and down onto its tab; mass in the "
                "20 g of the motor")

    # ------------------------------------------------------------------ servo leads (left; the right one is the mirror image)
    count, awg, servo_d = BUNDLE["servo"]
    plug_shape, _ = avionics.servo_plug_shape()
    header, _ = ports["FlightController"]["servo_l"]
    lead_port, _ = ports["ServoL"]["lead"]
    rail_a, rail_b = node["CR_L"], node["CF_L"]                     # side rail of the cage: a 2 mm rod along x
    rod_r, lane_r = 1.0, 1.0 + servo_d / 2.0 + 0.05
    lanes = [V(0, 0, -lane_r), V(0, lane_r, 0), V(0, 0, lane_r)]    # below, outboard, above
    plug_back = V(header.x - avionics.SERVO_PLUG[0], header.y, header.z)

    def servo_lead(x_front_turn):
        """Edges of the left servo lead from its plug to the servo; x_front_turn = where the two spare runs on the
        side rail turn back (it sets the length)."""
        x_join, x_rear_turn = 73.5, 33.0
        rail = V(0.0, rail_a.y, rail_a.z)

        def on_rail(x, lane):
            return V(x, rail.y, rail.z) + lane

        approach = fillet_path([plug_back, V(plug_back.x - 3.0, header.y, header.z), V(90.5, 15.0, -6.4), V(84.0, 27.0, -7.5),
                                V(79.0, 31.0, -7.5), V(76.0, rail.y, rail.z - lane_r), on_rail(x_join, lanes[0])], 3.5)
        edges = list(approach.Edges)
        edges.append(Part.makeLine(on_rail(x_join, lanes[0]), on_rail(x_rear_turn, lanes[0])))            # run 1, aft
        def turn(x, lane_from, lane_to, sense):
            """Half turn from one lane to the next: a U drawn on the cylinder of radius lane_r round the rail, so
            the lead keeps lying on the rod while it turns back; it leaves the first run and enters the next one
            tangentially (sense = +1: the U bulges forward)."""
            angle_from = math.atan2(lane_from.z, lane_from.y)
            angle_to = math.atan2(lane_to.z, lane_to.y)
            half_width = lane_r * abs(angle_to - angle_from) / 2.0      # radius of the U on the unrolled cylinder
            direction = 1.0 if angle_to > angle_from else -1.0
            points = []
            for k in range(33):
                t = math.pi * k / 32.0
                angle = angle_from + direction * half_width * (1.0 - math.cos(t)) / lane_r
                lift = lane_r + 0.15 * math.sin(t) ** 2      # the turn stands 0.15 mm off the rod at its apex
                points.append(V(x + sense * half_width * math.sin(t), rail.y + lift * math.cos(angle),
                                rail.z + lift * math.sin(angle)))
            curve = Part.BSplineCurve()
            curve.interpolate(Points=points)             # end tangents as constraints make it wiggle (FAILURES.md 21)
            return curve.toShape()

        edges.append(turn(x_rear_turn, lanes[0], lanes[1], -1.0))                                          # turn, aft end
        edges.append(Part.makeLine(on_rail(x_rear_turn, lanes[1]), on_rail(x_front_turn, lanes[1])))       # run 2, forward
        edges.append(turn(x_front_turn, lanes[1], lanes[2], 1.0))                                          # turn, front end
        b = on_rail(x_front_turn, lanes[2])
        x_leave = x_rear_turn + 4.0                 # the last run leaves its lane here: room for a 2.2 mm bend
        edges.append(Part.makeLine(b, on_rail(x_leave, lanes[2])))                                         # run 3, aft
        y_outer, y_inner, z_hair, x_hair = 17.3, 14.4, -7.6, 26.0
        # off the top of the rail level and inboard first (2.8 mm), only then down: the lead clears the rod
        down = fillet_path([on_rail(x_leave, lanes[2]), on_rail(31.6, lanes[2]), V(31.0, rail.y - 2.8, rail.z + lane_r - 0.15),
                            V(30.8, 27.0, -3.2), V(30.8, 22.5, z_hair), V(30.8, y_outer, z_hair), V(x_hair, y_outer, z_hair)], 2.2)
        edges += list(down.Edges)
        under, _ = hairpin(V(x_hair, 0.0, z_hair), V(9.0, 0.0, z_hair), [V(0, y_outer, 0), V(0, y_inner, 0)])
        edges += under
        last = fillet_path([V(x_hair, y_inner, z_hair), V(33.5, y_inner, z_hair), V(36.0, 14.0, lead_port.z + 0.1),
                            V(39.2, 12.0, lead_port.z - 0.1), V(39.4, 9.0, lead_port.z), V(37.2, lead_port.y, lead_port.z),
                            lead_port], 1.8)
        return edges + list(last.Edges)

    def length_of(x_front_turn):
        return Part.Wire(servo_lead(x_front_turn)).Length

    low, high = 36.0, 76.0                                          # the front turn of the spare runs sets the length
    for _ in range(40):
        middle = 0.5 * (low + high)
        if length_of(middle) > SERVO_LEAD:
            high = middle
        else:
            low = middle
    edges = servo_lead(0.5 * (low + high))
    path = h.cable("LeadServoL", None, servo_d, 0.0, "Servo L lead 3 x 28 AWG as supplied (flat ribbon, drawn round)",
                   "lead of the Hitec HS-55, not cut", 0.0, yellow,
                   "three runs along the side rail and one hairpin under the servo tray take up the spare length", edges=edges,
                   min_bend=1.3)
    servo_solid = h.parts[-1][1]
    h.parts.append(("LeadServoR", servo_solid.mirror(V(0, 0, 0), V(0, 1, 0)),
                    h.parts[-1][2].replace("Servo L", "Servo R"), "silicone wire", "as supplied", "lead of the Hitec HS-55, not cut",
                    "mirror image of the left lead", yellow, 0.0, path.Length))
    h.rows.append(dict(h.rows[-1], name="LeadServoR", what=h.rows[-1]["what"].replace("Servo L", "Servo R")))
    plug_l = avionics.placed(plug_shape, (header.x, header.y, header.z), (1, 0, 0), (0, 0, 1))
    h.part("PlugServoL", plug_l, "Servo L plug (3-pin) on its header", "bought part", "part of the servo", 0.0, black)
    h.part("PlugServoR", plug_l.mirror(V(0, 0, 0), V(0, 1, 0)), "Servo R plug (3-pin) on its header", "bought part",
           "part of the servo", 0.0, black)
    front_turn = 0.5 * (low + high)
    for index, x in enumerate((38.0, 52.0, front_turn - 4.0)):         # where all three runs lie straight on the rail
        circles = [(V(0, 0, 0), rod_r)] + [(lane, servo_d / 2.0) for lane in lanes]
        tie = tie_round(V(x, rail_a.y, rail_a.z), (1, 0, 0), circles, (0, 1, -1))
        h.part(f"TieServoRailL{index + 1}", tie, "Cable tie: servo lead on the side rail L", "nylon", "cable tie 2.5 x 100 mm",
               TIE_MASS_G, tie_colour)
        h.part(f"TieServoRailR{index + 1}", tie.mirror(V(0, 0, 0), V(0, 1, 0)), "Cable tie: servo lead on the side rail R", "nylon",
               "cable tie 2.5 x 100 mm", TIE_MASS_G, tie_colour)

    # ------------------------------------------------------------------ receiver: jumper to the flight controller
    count, awg, rx_d = BUNDLE["receiver"]
    rx_pads, _ = ports["Receiver"]["pads"]
    fc_rx, _ = ports["FlightController"]["receiver"]
    small_plug, _ = avionics.plug_shape(4)
    h.part("PlugReceiver", avionics.placed(small_plug, (fc_rx.x, fc_rx.y, fc_rx.z), (-1, 0, 0), (0, 0, 1)),
           "Receiver plug (4-pin, 1 mm pitch) on the flight controller", "bought part", "4-pin SH lead", 0.1, white)
    rx_z = rx_pads.z + 0.9                                           # (heights of the jumper as before the pad port
    #                                                                  was put on the surface of the pads)
    h.cable("JumperReceiver", [V(fc_rx.x + 3.0, fc_rx.y, fc_rx.z), V(fc_rx.x + 6.5, fc_rx.y, fc_rx.z), V(fc_rx.x + 6.5, 2.0, rx_z + 4.6),
                               V(rx_pads.x + 2.0, 0.0, rx_z + 4.0), V(rx_pads.x, 0.0, rx_z + 2.2), rx_pads],
            rx_d, 1.8, "Receiver jumper 4 x 30 AWG: 5 V, ground, TX, RX", "4-pin SH lead, cut", wire_g_per_m(awg, count), white,
            min_bend=1.2)

    # ------------------------------------------------------------------ the right front pillar: antenna and GPS lead
    foot, knee = node["TE_R"], node["NA_R"]
    up = knee - foot
    pillar_length = up.Length
    up.normalize()
    forward = V(1, 0, 0) - up * up.x                                 # square to the pillar, towards the nose
    forward.normalize()
    inboard = up.cross(forward)                                      # square to both: towards the middle (+y)

    def on_pillar(fraction):
        return foot + up * (pillar_length * fraction)

    # Antenna: the T element stands upright ARM mm OUTBOARD of the pillar on a printed mount that is clipped on the
    # pillar rod between its two sockets (10 mm of air between the element and the carbon rod).  In front of the
    # pillar and of its knee are the rods of the head now.  The coax leaves the receiver clip sideways, crosses the
    # tray in front of the foot - under the head socket of the foot, 5 mm of air - goes round outside the foot and
    # its sockets, up the outboard side of the pillar and out under the arm of the mount into the middle of the
    # element.
    outboard = inboard * -1.0
    arm, drop, rod_r = 11.0, 3.5, 1.0
    at_mount = 0.70                                                  # fraction of the pillar: on the rod, under the knee socket
    seat = on_pillar(at_mount)
    clip = Part.makeCylinder(rod_r + 1.3, 5.0, V(0, 0, -2.5), V(0, 0, 1))
    beam = Part.makeBox(arm - 3.1 - (rod_r + 0.6), 2.4, 3.0, V(rod_r + 0.6, -1.2, -1.5))
    pad = Part.makeBox(2.0, 6.0, 10.0, V(arm - 3.1, -3.0, -1.3))
    mount = clip.fuse(beam).fuse(pad).removeSplitter()
    mount = mount.cut(Part.makeCylinder(rod_r + 0.05, 7.0, V(0, 0, -3.5), V(0, 0, 1)))          # bore: the 2 mm rod
    mount = mount.cut(Part.makeBox(rod_r + 1.6, 1.7, 7.0, V(-rod_r - 1.6, -0.85, -3.5)))        # 1.7 mm slot: it snaps on
    mount = in_frame(mount, seat, outboard, forward, up)
    h.part("AntennaMount", mount, "Antenna mount (clip on the right front pillar)", "PA12", "print",
           mount.Volume * PA12_G_PER_MM3, pa12,
           "snaps on the rod of the right front pillar under its knee socket, arm outboard, and is bonded there (CA); "
           "the T element is tied to its pad, 11 mm outboard of the carbon rod", process="MJF/SLS print")
    feed = seat + outboard * arm - up * drop                         # the middle of the element
    element = Part.makeCylinder(1.1, 54.0, feed - up * 27.0, up)
    h.part("AntennaElement", element, "Receiver antenna: T element 54 mm (2.4 GHz dipole)", "bought part",
           "T antenna of the receiver (65 mm coax)", 0.0, black,
           "upright, outboard of the right front pillar: vertical polarisation; mass in the 2.2 g of the receiver")
    pad_mid = seat + outboard * (arm - 2.1) + up * 4.5
    corners = [(outboard * a + forward * b, 0.15) for a in (-0.85, 0.85) for b in (-2.85, 2.85)]
    h.part("TieAntenna", tie_round(pad_mid, up, corners + [(outboard * 2.1, 1.1)], (1, 0, 0)),
           "Cable tie: T element on the pad of its mount", "nylon", "cable tie 2.5 x 100 mm", TIE_MASS_G, tie_colour)
    antenna, exit_direction = ports["Receiver"]["antenna"]
    ufl, ufl_ports = avionics.ufl_plug_shape()
    h.part("PlugAntenna", avionics.placed(ufl, (antenna.x, antenna.y, antenna.z), (exit_direction.x, exit_direction.y, exit_direction.z),
                                          (0, 0, 1)),
           "U.FL plug of the antenna on the receiver", "bought part", "part of the T antenna", 0.0, (0.75, 0.6, 0.2),
           "the cable leaves sideways through the gap in the right wall of the receiver clip")
    coax_start = antenna + exit_direction * avionics.UFL["barrel_end"]
    rod_side = 1.0 + COAX_D / 2.0 + 0.05                             # the coax lies on the outboard side of the 2 mm rod
    join = on_pillar(0.33) + outboard * rod_side

    def coax(bight_x):
        """From the plug out through the wall of the clip, across the tray in front of the foot (bight_x sets the
        length), down over the edge of the tray, back and up outside the foot and its sockets, up the outboard
        side of the pillar, outboard under the mount into the element."""
        on_tray = -18.0 + COAX_D / 2.0 + 0.3                         # lying on the tray (top face z -18)
        return [coax_start, V(coax_start.x, -8.5, coax_start.z), V(bight_x, -13.5, on_tray), V(bight_x, -24.2, on_tray - 0.4),
                V(153.5, -24.6, -7.5), join, seat - up * drop + outboard * rod_side, feed - outboard * 1.1]

    coax_length = avionics.RX_ANTENNA_COAX - avionics.UFL["barrel_end"]
    low, high = 159.0, 164.2                                         # between the front of the foot and the front edge of the tray
    for _ in range(40):
        bight_x = 0.5 * (low + high)
        if fillet_path(coax(bight_x), COAX_BEND).Length > coax_length:
            high = bight_x
        else:
            low = bight_x
    h.cable("AntennaCoax", coax(bight_x), COAX_D, COAX_BEND, "Receiver antenna coax 1.13 mm (65 mm as supplied)",
            "part of the T antenna", 0.0, black, "U.FL plug on the receiver; the run across the front of the tray "
            "takes up the spare length; no bend under 4.5 mm", min_bend=COAX_BEND)

    # GPS lead: from the module forward and down to the inboard side of the same pillar, then to the flight controller
    count, awg, gps_d = BUNDLE["gps"]
    gps_port, _ = ports["GPS"]["connector"]
    fc_gps, _ = ports["FlightController"]["gps"]
    six, _ = avionics.plug_shape(6)
    h.part("PlugGpsModule", avionics.placed(six, (gps_port.x, gps_port.y, gps_port.z), (-1, 0, 0), (0, 0, 1)),
           "GPS plug (6-pin, 1 mm pitch) on the module", "bought part", "6-pin SH lead", 0.15, white)
    h.part("PlugGpsBoard", avionics.placed(six, (fc_gps.x, fc_gps.y, fc_gps.z), (-1, 0, 0), (0, 0, 1)),
           "GPS plug (6-pin, 1 mm pitch) on the flight controller", "bought part", "6-pin SH lead", 0.15, white)
    lead_side = 1.0 + gps_d / 2.0 + 0.05
    # (it meets the pillar under the clip of the antenna mount and leaves it above the socket of the foot)
    p1, p2 = on_pillar(0.54) + inboard * lead_side, on_pillar(0.35) + inboard * lead_side
    # (behind and below the camera ear of the right knee: the waypoint keeps it 2 mm clear of the ear)
    h.cable("LeadGps", [V(gps_port.x + 3.0, gps_port.y, gps_port.z), V(gps_port.x + 8.5, gps_port.y, gps_port.z),
                        V(143.0, -7.5, 27.0), p1, p2,
                        V(152.2, -12.5, fc_gps.z + 0.75), V(fc_gps.x + 7.0, fc_gps.y, fc_gps.z), V(fc_gps.x + 3.0, fc_gps.y, fc_gps.z)],
            gps_d, 3.0, "GPS lead 6 x 30 AWG: 5 V, ground, TX, RX, SDA, SCL", "6-pin SH lead", wire_g_per_m(awg, count), white,
            "from the module forward and down to the inboard side of the right front pillar (two ties), then into the "
            "front connector of the flight controller")
    for index, fraction in enumerate((0.40, 0.485)):                 # where both cables lie straight on the rod
        h.part(f"TiePillar{index + 1}", tie_round(on_pillar(fraction), up, [(V(0, 0, 0), 1.0), (inboard * lead_side, gps_d / 2.0),
                                                                             (outboard * rod_side, COAX_D / 2.0)], (-1, 0, 0)),
               "Cable tie: GPS lead and antenna coax on the right front pillar", "nylon", "cable tie 2.5 x 100 mm",
               TIE_MASS_G, tie_colour)

    # ------------------------------------------------------------------ balance lead of the battery
    count, awg, balance_d = BUNDLE["balance"]
    balance, _ = ports["Battery"]["balance"]
    x_flat = x_front + 3.0                                           # the plug lies against the front face of the pack
    h.cable("LeadBalance", [balance, V(x_flat, balance.y, balance.z), V(x_flat, balance.y - 7.0, balance.z),
                            V(x_flat, balance.y - 7.0, balance.z + 3.0)], balance_d, 2.0,
            "Balance lead of the battery 4 x 26 AWG (part of the pack)", "balance lead of the battery pack", 0.0, white,
            "folded up in front of the pack and taped", min_bend=1.9)
    # beside the lead cap of the pack (the cap stands 1 mm proud of the front face between y -9 and +9)
    xh = Part.makeBox(5.75, 7.0, 12.5, V(x_front, balance.y - 11.1, balance.z + 3.0))
    h.part("PlugBalance", xh, "Balance plug JST-XH 4-pin (part of the pack)", "bought part", "part of the battery pack", 0.0, white,
           "taped to the front face of the pack")
    return h


MOVES_WITH_PACK = ("LeadBatteryPlus", "LeadBatteryMinus", "PlugBattery", "PlugEsc", "TieBatteryLeads", "LeadEscPlus",
                   "LeadEscMinus", "LeadBalance", "PlugBalance")


def slide_check(doc, positions=None, least=0.02):
    """The harness with the pack at other places of its slide (default: both ends and where it is now): the parts
    that move with the pack - and the pack itself - against everything else.  Nothing in the document is changed.
    {x: {"faults": centrelines refused, "clashes": [(part, other, mm3)], "esc_leads_mm": drawn lengths}}"""
    import check_kit
    data = json.load(open(ROOT + "/results/generative/frame_kit/ports.json"))
    here = data["battery_x"]
    if positions is None:
        positions = sorted(set(data["battery_slide"] + [here]))
    others = [(obj.Name, shape) for _, _, shape, obj in check_kit.assembly_items(doc, groups=("FrameKit", "WingsAndTail"))]
    result = {}
    for x in positions:
        h = harness(doc, strict=False, battery_x=x)
        shapes = {name: shape for name, shape, *_ in h.parts}
        moved = [name for name in MOVES_WITH_PACK if name in shapes]
        fixed = [(name, shape.translated(V(x - here, 0, 0)) if name == "Battery" else shape) for name, shape in others]
        pack = next(shape for name, shape in fixed if name == "Battery")
        clashes = []

        def test(name_a, shape_a, name_b, shape_b):
            if check_kit._bb_gap(shape_a.BoundBox, shape_b.BoundBox) > 0.0:
                return
            try:
                volume = shape_a.common(shape_b).Volume
            except Exception:
                volume = -1.0
            if volume > least or volume < 0:
                clashes.append((name_a, name_b, round(volume, 3)))

        for index, name in enumerate(moved):
            for other_name, other_shape in fixed:
                test("Wire_" + name, shapes[name], other_name, other_shape)
            for other_name, other_shape in shapes.items():
                if other_name not in moved or moved.index(other_name) > index:
                    test("Wire_" + name, shapes[name], "Wire_" + other_name, other_shape)
        for other_name, other_shape in fixed:                       # the pack itself at this place
            if other_name != "Battery":
                test("Battery", pack, other_name, other_shape)
        for other_name, other_shape in shapes.items():
            if other_name not in moved:
                test("Battery", pack, "Wire_" + other_name, other_shape)
        lengths = {row["name"]: row["length_mm"] for row in h.rows if row["name"] in ("LeadEscPlus", "LeadEscMinus")}
        result[x] = {"faults": h.faults, "clashes": clashes, "esc_leads_mm": lengths}
    return result


def remove_wiring(doc):
    old = doc.getObject("Wiring")
    if old is None:
        return
    for child in list(old.Group):
        doc.removeObject(child.Name)
    doc.removeObject(old.Name)


def build_wiring(doc, report=print):
    raise RuntimeError("V4 loom HOLD: old 2.2 mm signal path is an invalid fit reference, not a cable to regenerate")
    h = harness(doc)                             # first: nothing is removed when a centreline is refused
    remove_wiring(doc)
    group = doc.addObject("App::DocumentObjectGroup", "Wiring")
    group.Label = "Wiring (generated: tools/freecad/build_wiring.py)"
    for name, shape, label, material, process, stock, notes, colour, mass, length in h.parts:
        obj = doc.addObject("Part::Feature", "Wire_" + name)
        obj.Shape = shape
        obj.Label = label
        for prop, value in (("Material", material), ("Process", process), ("Supplier_or_stock", stock), ("Notes", notes)):
            obj.addProperty("App::PropertyString", prop, "Manufacturing")
            setattr(obj, prop, value)
        obj.addProperty("App::PropertyFloat", "Mass_g", "Manufacturing")
        obj.Mass_g = float(mass)
        obj.addProperty("App::PropertyFloat", "Length_mm", "Manufacturing")
        obj.Length_mm = float(length)
        group.addObject(obj)
        if App.GuiUp:
            obj.ViewObject.ShapeColor = colour
    doc.recompute()
    total = sum(row["mass_g"] for row in h.rows)
    with open(ROOT + "/results/generative/frame_kit/harness.json", "w") as handle:
        json.dump({"_doc": "Wiring harness of bird3 (tools/freecad/build_wiring.py): lengths to cut, tightest bend of "
                           "each centreline, and masses.  Leads that belong to a bought part (battery, ESC, motor, "
                           "servos, antenna) carry no mass here: it is in the mass of that part.",
                   "total_added_mass_g": round(total, 2), "parts": h.rows}, handle, indent=1)
    report(f"Wiring: {len(h.parts)} parts, {total:.1f} g added (wires, plugs, ties, antenna mount)")
    return group
