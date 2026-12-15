# FreeCAD macro: the bearings, retaining rings, pins, bushes, spacers and screws of the bird3 flapping mechanism
# (cad/bird3_flapping_mechanism.FCStd, concept A iteration 5), and the part changes they need.
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/build_mechanism_hardware.py").read())
#     build_hardware(App.getDocument("bird3_flapping_mechanism"), App.getDocument("bird3_airframe"))
#
# Until now every joint of the gearbox was a shaft in a plain hole.  The strength analysis
# (results/linkage/bird3_a3/report.md) already sized the hardware; this macro models it (mechanism frame, mm):
#
#   rocker shafts (6 mm Ti tube)   MF106ZZ flanged bearings in the rear and front bulkheads, flanges on the outer faces
#                                  and clamped there by the frame's rear and front yokes; the rocker is held axially
#                                  between the two inner rings by two spacer tubes (POM 6 x 7.5) against its clevis hub
#   crankshafts (4 mm steel)       a BUILT-UP crank per side (the pushrod big end swings through the space between the
#                                  two webs, so no shaft may cross it): a rear journal (MF104ZZ in the rear bulkhead,
#                                  locating: E-clip DIN 6799-3.2 in a groove outside, spacer / shim + outer web inside)
#                                  and a front output shaft (MR104 in the mid bulkhead, floating; output gear between
#                                  a 0.5 mm shim ring against the inner ring of that bearing and an E-clip in a groove
#                                  in front of it).  Both shafts end flush with the inner faces of their
#                                  webs and carry 0.4 mm D-flats under the webs and under the gear; the two webs (one
#                                  part, made 4x) and the gear have matching D-holes.  The 3 mm crank pin pressed
#                                  through both webs makes journal + webs + output shaft one rigid crank.
#   crank pins, lever pins         3 mm h6 dowels pressed through both webs / both rocker cheeks; the pushrod eyes run on
#                                  them in DU 0303 bushes (4.5 OD) with PTFE thrust washers 0.3 mm each side
#   pinion shaft (3 mm)            MF63ZZ in the mid bulkhead + E-clip DIN 6799-2.3; flanged sintered bronze bush in the
#                                  front bulkhead (the motor sits on the front face).  The pinion teeth run 0.3 mm
#                                  past the output gears at both ends (Params.gear_overhang), so that the gear faces
#                                  clear the E-clip behind and the spacer in front.  The idler gear (z71, wire-cut)
#                                  sits on a 0.3 mm flat of the shaft with a D-bore, between a spacer ring against the
#                                  pinion shoulder and a PTFE shim against the bush flange
#   motor                          Hacker A10-9L, modelled as the part (stator "Motor", rotor "MotorRotor":
#                                  tools/freecad/hacker_a10.py), 21 x 25 mm, 2 mm shaft cut to 7.5 mm: 2 countersunk
#                                  M2 x 4 from inside the gearbox into its front plate (14 mm bolt circle, turned onto
#                                  the diagonal webs of the bulkhead), heads flush.  Pinion: Maedler brass module 0.3,
#                                  12 teeth, 5 mm wide, bore reamed to 2.0 and bonded on the shaft (Loctite 648)
#   torsion bars                   Ti-6Al-4V "dog-bone": 3 mm active length, 4 mm ends; each end cross-pinned (1.2 mm
#                                  hardened pin): at the front through the spar socket ring, the rocker and the bar, at the
#                                  rear through the anchor block and the bar
#   standoffs                      M2 studs joining the rear-mid and mid-front standoffs through the mid bulkhead
#                                  (thread engagement: the stud / motor screw overlaps with the tapped part are intended)
#
# Moving hardware carries the placement expression of the part it moves with (crank, pushrod, rocker), so it follows
# the kinematics sheet (Kin) like the rest of the mechanism.  Every object gets the Manufacturing properties.
# Hardware shapes are built from the Params sheet when the macro runs: re-run it after changing a dimension.
import math

import FreeCAD as App
import Part

V = App.Vector
HW_GROUP = "Hardware"
STEEL, BRASS, POM, PTFE, BEARING = (0.6, 0.6, 0.65), (0.85, 0.7, 0.3), (0.95, 0.95, 0.92), (0.97, 0.97, 0.97), (0.72, 0.74, 0.78)


def _p(params, alias):
    value = params.get(alias)
    return float(value.Value) if hasattr(value, "Value") else float(value)


def ring(x0, x1, y, z, r_out, r_in):
    shape = Part.makeCylinder(r_out, x1 - x0, V(x0, y, z), V(1, 0, 0))
    if r_in > 0:
        shape = shape.cut(Part.makeCylinder(r_in, x1 - x0 + 0.2, V(x0 - 0.1, y, z), V(1, 0, 0)))
    return shape


def flanged_bearing(x_body0, x_body1, flange_at, y, z, d, D, D1, c1):
    """Flanged ball bearing as one solid: body [x_body0, x_body1] (bore d, OD D), flange (OD D1, width c1) outside
    the body on the side flange_at ('low' or 'high')."""
    body = ring(x_body0, x_body1, y, z, D / 2.0, d / 2.0)
    if flange_at == "low":
        flange = ring(x_body0 - c1, x_body0, y, z, D1 / 2.0, d / 2.0)
    else:
        flange = ring(x_body1, x_body1 + c1, y, z, D1 / 2.0, d / 2.0)
    return body.fuse(flange).removeSplitter()


def countersunk_m2(x_head, y, z, direction, length):
    """Countersunk M2: head top at x_head (flush), cone and shank towards direction (+1 / -1 along x)."""
    a = V(direction, 0, 0)
    head = Part.makeCone(1.9, 1.0, 0.8, V(x_head, y, z), a)
    shank = Part.makeCylinder(1.0, length, V(x_head, y, z), a)
    return head.fuse(shank).removeSplitter()


GROOVE_R, GROOVE_W = 1.6, 0.64          # DIN 6799 size 3.2 on a 4 mm shaft: groove diameter 3.2, width 0.64
CLIP_T, CLIP_R = 0.6, 3.65              # DIN 6799-3.2: thickness 0.6, outer diameter 7.3


def d_flat_shaft(x0, x1, r, flat, flats, grooves):
    """Shaft along x on the local axis (y = z = 0): radius r from x0 to x1, D-flats 'flat' deep facing local -y over
    the x ranges in flats, retaining-ring grooves (radius GROOVE_R, width GROOVE_W) starting at the x in grooves."""
    shaft = Part.makeCylinder(r, x1 - x0, V(x0, 0, 0), V(1, 0, 0))
    for a, b in flats:
        a, b = max(a, x0 - 0.1), min(b, x1 + 0.1)
        shaft = shaft.cut(Part.makeBox(b - a, r + 0.5, 2 * r + 1.0, V(a, -(2 * r + 0.5 - flat), -r - 0.5)))
    for g in grooves:
        shaft = shaft.cut(ring(g, g + GROOVE_W, 0.0, 0.0, r + 0.1, GROOVE_R))
    return shaft.removeSplitter()


def _add(doc, group, name, shape, label, material, process, stock, notes, colour, placement_expr=None):
    old = doc.getObject(name)
    if old is not None:
        doc.removeObject(name)
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = shape
    obj.Label = label
    for prop, value in (("Material", material), ("Process", process), ("Supplier_or_stock", stock), ("Notes", notes)):
        obj.addProperty("App::PropertyString", prop, "Manufacturing")
        setattr(obj, prop, value)
    if placement_expr:
        obj.setExpression("Placement", placement_expr)
    group.addObject(obj)
    if App.GuiUp:
        obj.ViewObject.ShapeColor = colour
    return obj


def _local(body, point):
    """Point of the mechanism frame in the local frame of a (moving) body at the current pose."""
    return body.Placement.inverse().multVec(point)


def _ensure_param(params, alias, value):
    """Named value in the Params sheet (added in the first free row when it is not there yet)."""
    if params.getCellFromAlias(alias) is not None:
        return
    row = 1
    while params.getContents(f"A{row}") or params.getContents(f"B{row}"):
        row += 1
    params.set(f"A{row}", "'" + alias)
    params.set(f"B{row}", value)
    params.setAlias(f"B{row}", alias)


def modify_parts(doc):
    if doc.getObject("DriveKeys") is not None:
        raise RuntimeError("V4 detachable keys: do not reinstall the obsolete trapped D bores. Edit the existing native Params.")
    """Part changes the hardware needs (each is a native feature or expression, kept parametric)."""
    params = doc.getObject("Params")
    for alias, value in (("motor_bolt_circle", "14 mm"), ("motor_bolt_angle", "135 deg"), ("face1_gear", "4.5 mm"),
                         ("idler_flat", "0.3 mm"), ("motor_shaft_free", "7.5 mm"), ("gear_overhang", "0.3 mm")):
        _ensure_param(params, alias, value)
    doc.recompute()
    if params.getCellFromAlias("bar_end_d") is None:
        params.set("D70", "bar_end_d")
        params.set("E70", "4 mm")
        params.setAlias("E70", "bar_end_d")
    if params.getCellFromAlias("shaft_flat") is None:
        params.set("A72", "'shaft_flat")
        params.set("B72", "0.4 mm")
        params.setAlias("B72", "shaft_flat")
        doc.recompute()
    log = []
    # crank: webs only (the pin becomes a dowel, the journal a continuous shaft); holes for both
    for side in "LR":
        body = doc.getObject(f"Crank{side}")
        for feature in (f"Crank{side}Journal", f"Crank{side}Pin"):
            obj = doc.getObject(feature)
            if obj is not None:
                sketch = obj.Profile[0]
                body.removeObject(obj)
                doc.removeObject(obj.Name)
                body.removeObject(sketch)
                doc.removeObject(sketch.Name)
                log.append(f"removed {feature}")
        if doc.getObject(f"Crank{side}ShaftHole") is None:
            hole = body.newObject("PartDesign::SubtractiveCylinder", f"Crank{side}ShaftHole")
            hole.setExpression("Radius", "Params.shaft_out_d / 2")
            hole.Height = 60.0
            hole.Placement = App.Placement(V(-40.0, 0, 0), App.Rotation(V(0, 1, 0), 90))
            pin = body.newObject("PartDesign::SubtractiveCylinder", f"Crank{side}PinHole")
            pin.setExpression("Radius", "Params.pin_d / 2")
            pin.Height = 60.0
            pin.Placement = App.Placement(V(-40.0, 0, 0), App.Rotation(V(0, 1, 0), 90))
            pin.setExpression(".Placement.Base.y", "Params.crank_r")
            log.append(f"Crank{side}: shaft and pin holes")
        # D-holes: a key filling the flat side of the shaft hole in each web (flat towards local -y, away from the pin)
        for web, x_expr in (("Outer", f"Params.x_fork_{side.lower()}"),
                            ("Inner", f"Params.x_fork_{side.lower()} + Params.web_t + Params.eye_gap")):
            name = f"Crank{side}Key{web}"
            if doc.getObject(name) is None:
                key = body.newObject("PartDesign::AdditiveBox", name)
                key.Width, key.Height = 0.7, 4.6
                key.setExpression("Length", "Params.web_t")
                key.Placement = App.Placement(V(0, 0, -2.3), App.Rotation())
                key.setExpression(".Placement.Base.x", x_expr)
                key.setExpression(".Placement.Base.y", "-(Params.shaft_out_d / 2 - Params.shaft_flat) - 0.7 mm")
                log.append(f"Crank{side}: D-hole key {web.lower()} web")
    # output gears: D-bore matching the output shaft flat (gear frame: L turns with the crank, R is 180 deg from it)
    for side, sign in (("L", "-"), ("R", "")):
        name = f"OutputGear{side}Key"
        if doc.getObject(name) is None:
            gear = doc.getObject(f"OutputGear{side}")
            key = gear.newObject("PartDesign::AdditiveBox", name)
            key.Width, key.Height = 0.7, 4.6
            key.setExpression("Length", "Params.face2")
            key.Placement = App.Placement(V(0, 0, -2.3), App.Rotation())
            if sign == "-":
                key.setExpression(".Placement.Base.y", "-(Params.shaft_out_d / 2 - Params.shaft_flat) - 0.7 mm")
            else:
                key.setExpression(".Placement.Base.y", "Params.shaft_out_d / 2 - Params.shaft_flat")
            log.append(f"OutputGear{side}: D-bore key")
    # the output gears sit gear_overhang in front of the start of the pinion teeth, and the teeth run past them by
    # the same amount at the front: the gear faces stay clear of the pinion-shaft E-clip (behind, it turns at another
    # speed) and of the idler gear spacer (in front)
    for side, sign, turn in (("L", "", "Kin.crank"), ("R", "-", "-Kin.crank")):
        doc.getObject(f"OutputGear{side}").setExpression(
            "Placement", f"placement(vector(Params.x_out + Params.gear_overhang; {sign}Kin.crank_y; 0 mm); "
                         f"rotation(vector(1; 0; 0); {turn}))")
    doc.getObject("PinionShaftTeeth").setExpression("Length", "Params.face2 + 2 * Params.gear_overhang")
    # motor pinion: the bore pocket pointed away from the part (it cut nothing); turn it into the pinion
    bore = doc.getObject("MotorPinionBore")
    if bore is not None and bore.Reversed:
        bore.Reversed = False
        log.append("MotorPinionBore: direction fixed")
    # motor pinion = the stock part (Maedler 260 012 00): teeth over the whole width Params.face1, no hub, the bore
    # (reamed to the motor shaft) right through
    pinion = doc.getObject("MotorPinion")
    hub = doc.getObject("MotorPinionHub")
    if hub is not None:
        hub_sketch = hub.Profile[0]
        pinion.removeObject(hub)
        doc.removeObject(hub.Name)
        pinion.removeObject(hub_sketch)
        doc.removeObject(hub_sketch.Name)
        log.append("MotorPinion: hub removed (stock pinion has none)")
    doc.getObject("MotorPinionBoreSketch").setExpression(".AttachmentOffset.Base.z", "Params.face1")
    bore.setExpression("Length", "Params.face1")
    pinion.Tip = bore
    # idler gear: its own width, and a D-bore on a flat of the pinion shaft (the wire cut makes it for free)
    doc.getObject("Stage1GearTeeth").setExpression("Length", "Params.face1_gear")
    gear = doc.getObject("Stage1Gear")
    if doc.getObject("Stage1GearKey") is None:
        key = gear.newObject("PartDesign::AdditiveBox", "Stage1GearKey")
        key.Width, key.Height = 0.6, 3.6
        key.setExpression("Length", "Params.face1_gear")
        key.Placement = App.Placement(V(0, 0, -1.8), App.Rotation())
        key.setExpression(".Placement.Base.y", "-(Params.shaft_idler_d / 2 - Params.idler_flat) - 0.6 mm")
        log.append("Stage1Gear: D-bore key")
    shaft_body = doc.getObject("PinionShaft")
    if doc.getObject("PinionShaftGearFlat") is None:
        flat = shaft_body.newObject("PartDesign::SubtractiveBox", "PinionShaftGearFlat")
        flat.Width, flat.Height = 1.0, 4.0
        flat.setExpression("Length", "Params.face1_gear + 1 mm")
        flat.Placement = App.Placement(V(0, 0, -2.0), App.Rotation())
        flat.setExpression(".Placement.Base.x", "Params.x_stage1 - Params.x_out - 0.5 mm")   # body origin at x_out
        flat.setExpression(".Placement.Base.y", "-(Params.shaft_idler_d / 2 - Params.idler_flat) - 1 mm")
        log.append("PinionShaft: flat under the idler gear")
    # pushrod lever eye takes a DU bush too
    for side in "LR":
        sketch = doc.getObject(f"Pushrod{side}EyesSketch")
        sketch.setExpression(".Constraints.Upper_d", "Params.eye_bearing_d")
    # rocker and spar socket: cross hole of the torsion-bar front pin (local z through the axis at spar_x)
    for side in "LR":
        for part in (f"Rocker{side}", f"SparSocket{side}"):
            name = f"{part}BarPinHole"
            if doc.getObject(name) is None:
                body = doc.getObject(part)
                hole = body.newObject("PartDesign::SubtractiveCylinder", name)
                hole.Radius = 0.6
                hole.Height = 12.0
                hole.Placement = App.Placement(V(0, 0, -6.0), App.Rotation())
                hole.setExpression(".Placement.Base.x", "Params.spar_x")
                log.append(f"{part}: bar pin hole")
    # anchor: 4 mm bar-end bores and the vertical cross-pin holes
    anchor_sketch = doc.getObject("BarAnchorSketch")
    anchor_sketch.setExpression(".Constraints.BarL_d", "Params.bar_end_d")
    anchor_sketch.setExpression(".Constraints.BarR_d", "Params.bar_end_d")
    anchor = doc.getObject("BarAnchor")
    for s, side in ((1, "L"), (-1, "R")):
        name = f"BarAnchorPinHole{side}"
        if doc.getObject(name) is None:
            hole = anchor.newObject("PartDesign::SubtractiveCylinder", name)
            hole.Radius = 0.6
            hole.Height = 12.0
            hole.Placement = App.Placement(V(0, s * 22.0, 20.0), App.Rotation())
            hole.setExpression(".Placement.Base.x", "Params.rocker_x1 - Params.bar_active - 6 mm")
            hole.setExpression(".Placement.Base.y", f"{'' if s > 0 else '-'}(Kin.crank_y + Params.hinge_u)")
            log.append(f"anchor: pin hole {side}")
    # front bulkhead: countersinks of the motor screws (inside face)
    bulkhead = doc.getObject("BulkheadFront")
    for k, turn in ((1, ""), (2, " + 180 deg")):
        name = f"BulkheadFrontMotorCountersink{k}"
        cone = doc.getObject(name)
        if cone is None:
            cone = bulkhead.newObject("PartDesign::SubtractiveCone", name)
            cone.Radius1, cone.Radius2, cone.Height = 1.1, 1.9, 0.8
            cone.Placement = App.Placement(V(21.3, 0.0, 0.0), App.Rotation(0, -90, 0))
        # the motor moves with the tooth counts of stage 1 (Kin.motor_z): the countersinks follow its screw holes
        # (sketch constraints MotorM1 / MotorM2 of BulkheadFrontSketch carry the same expressions)
        cone.setExpression(".Placement.Base.y", f"Params.motor_bolt_circle / 2 * cos(Params.motor_bolt_angle{turn})")
        cone.setExpression(".Placement.Base.z", f"Kin.motor_z + Params.motor_bolt_circle / 2 * sin(Params.motor_bolt_angle{turn})")
    for k in (3, 4):                              # the four-screw pattern of the former motor class
        old_cone = doc.getObject(f"BulkheadFrontMotorCountersink{k}")
        if old_cone is not None:
            bulkhead.removeObject(old_cone)
            doc.removeObject(old_cone.Name)
    # the plain output-shaft cylinders are replaced by the journal + output shaft of the built-up crank (hardware);
    # they are retired (hidden) here and deleted by link_hardware once the airframe no longer links them
    for side in "LR":
        old = doc.getObject(f"OutputShaft{side}")
        if old is not None and not old.Label.startswith("RETIRED"):
            old.Label = f"RETIRED output shaft {side} (replaced by HwShaftJournal{side} + HwShaftOutput{side})"
            if App.GuiUp:
                old.ViewObject.Visibility = False
            log.append(f"OutputShaft{side}: retired")
    doc.recompute()
    return log


def build_motor(doc):
    """The motor as the bought part it is: Hacker A10-9L, stator and rotor (tools/freecad/hacker_a10.py).  Both
    follow the sheets by their placement: the stator is turned so that its two M2 threads meet the bulkhead holes
    (Params.motor_bolt_angle), the rotor turns with the pinion (Kin.pinion_angle)."""
    if "hacker_a10_shapes" not in globals():
        exec(open("D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/hacker_a10.py", encoding="utf-8").read(), globals())
    params = doc.getObject("Params")
    stator, rotor = hacker_a10_shapes(shaft_free=_p(params, "motor_shaft_free"),
                                      cable_angle_deg=-90.0 - _p(params, "motor_bolt_angle"))     # cable downwards
    for name in ("Motor", "MotorShaft", "MotorRotor"):
        if doc.getObject(name) is not None:
            doc.removeObject(name)
    face = "vector(Params.x_front + Params.plate_t; 0 mm; Kin.motor_z)"
    catalogue = "Hacker A10-9L, part 97100009 (kv 1700, 20 g, 21 x 25 mm, shaft 2 mm)"
    made = []
    for name, shape, label, notes, turn, colour in (
            ("Motor", stator, "Motor Hacker A10-9L, stator (base with 2 x M2 on 14 mm, winding, cable)",
             "base on the front face of the front bulkhead, two countersunk M2 x 4 from inside the gearbox; sizes "
             "other than the catalogue ones are read off photographs (tools/freecad/hacker_a10.py)",
             "Params.motor_bolt_angle", (0.12, 0.12, 0.13)),
            ("MotorRotor", rotor, "Motor Hacker A10-9L, rotor (shaft, flux ring, end cap)",
             "shaft cut from 11 to 7.5 mm in front of the mounting face; carries the pinion; runs in the two ball "
             "bearings of the stator", "Kin.pinion_angle", (0.55, 0.2, 0.6))):
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shape
        obj.Label = label
        for prop, value in (("Material", "bought"), ("Process", "buy"), ("Supplier_or_stock", catalogue), ("Notes", notes)):
            obj.addProperty("App::PropertyString", prop, "Manufacturing")
            setattr(obj, prop, value)
        obj.setExpression("Placement", f"placement({face}; rotation(vector(1; 0; 0); {turn}))")
        if App.GuiUp:
            obj.ViewObject.ShapeColor = colour
        made.append(obj)
    doc.recompute()
    return made


def torsion_bar_shape(params, s, rocker):
    """Dog-bone torsion bar: 3 mm active, 4 mm ends with the cross-pin holes (front hole along the rocker's local z)."""
    x0 = _p(params, "rocker_x1") - _p(params, "bar_active") - 8.0
    x1 = _p(params, "rocker_x1")
    d, D = _p(params, "bar_d"), _p(params, "bar_end_d")
    y, z = s * (_p(params, "hinge_u") + 8.5), _p(params, "hinge_h")
    pts = [V(x0, 0, 0), V(x0, 0, D / 2), V(x0 + 4.0, 0, D / 2), V(x0 + 5.5, 0, d / 2), V(x1 - 9.5, 0, d / 2),
           V(x1 - 8.0, 0, D / 2), V(x1, 0, D / 2), V(x1, 0, 0)]
    face = Part.Face(Part.makePolygon(pts + [pts[0]]))
    bar = face.revolve(V(0, 0, 0), V(1, 0, 0), 360).translated(V(0, y, z))
    rear_pin = Part.makeCylinder(0.6, 12.0, V(x0 + 2.0, y, z - 6.0), V(0, 0, 1))
    front_dir = rocker.Placement.Rotation.multVec(V(0, 0, 1))
    front_pin = Part.makeCylinder(0.6, 12.0, V(_p(params, "spar_x"), y, z) - front_dir * 6.0, front_dir)
    return bar.cut(rear_pin).cut(front_pin)


def build_hardware(doc, airframe=None, report=print):
    log = modify_parts(doc)
    build_motor(doc)
    params = doc.getObject("Params")
    group = doc.getObject(HW_GROUP) or doc.addObject("App::DocumentObjectGroup", HW_GROUP)
    group.Label = "Hardware (bearings, rings, pins, bushes, spacers, screws) - tools/freecad/build_mechanism_hardware.py"
    for obj in list(group.Group):
        doc.removeObject(obj.Name)
    x_rear, x_mid, x_front, t = (_p(params, k) for k in ("x_rear", "x_mid", "x_front", "plate_t"))
    hu, hh, cy = _p(params, "hinge_u"), _p(params, "hinge_h"), 8.5
    pin_d, eye_d, eye_w = _p(params, "pin_d"), _p(params, "eye_bearing_d"), _p(params, "eye_bearing_w")
    made = []

    def add(*args, **kwargs):
        made.append(_add(doc, group, *args, **kwargs))

    for s, side in ((1, "L"), (-1, "R")):
        ry, cyy = s * (cy + hu), s * cy
        # rocker bearings MF106ZZ (6 x 10 x 3, flange 11.2 x 0.6): flanges on the outer faces, bodies inside
        add(f"HwRockerBearingRear{side}", flanged_bearing(x_rear, x_rear + 2.4, "low", ry, hh, 6.0, 10.0, 11.2, 0.6),
            f"Rocker bearing rear {side} MF106ZZ", "bearing steel", "buy", "MF106ZZ 6 x 10 x 3 flanged",
            "pressed into the rear bulkhead from behind; the rear yoke clamps the flange", BEARING)
        add(f"HwRockerBearingFront{side}", flanged_bearing(x_front + t - 2.4, x_front + t, "high", ry, hh, 6.0, 10.0, 11.2, 0.6),
            f"Rocker bearing front {side} MF106ZZ", "bearing steel", "buy", "MF106ZZ 6 x 10 x 3 flanged",
            "pressed into the front bulkhead from the front; the front yoke clamps the flange", BEARING)
        rocker = doc.getObject(f"Rocker{side}")
        hub = [f for f in rocker.Shape.Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - 6.0) < 1e-6]
        hub_x0 = min(f.BoundBox.XMin for f in hub)
        hub_x1 = max(f.BoundBox.XMax for f in hub)
        add(f"HwRockerSpacerRear{side}", ring(x_rear + 2.4, hub_x0, ry, hh, 3.75, 3.0),
            f"Rocker spacer rear {side} POM 6 x 7.5 x {hub_x0 - x_rear - 2.4:.1f}", "POM", "cut from tube", "POM tube 7.5 x 6",
            "between the bearing inner ring and the clevis hub", POM)
        add(f"HwRockerSpacerFront{side}", ring(hub_x1, x_front + t - 2.4, ry, hh, 3.75, 3.0),
            f"Rocker spacer front {side} POM 6 x 7.5 x {x_front + t - 2.4 - hub_x1:.1f}", "POM", "cut from tube", "POM tube 7.5 x 6",
            "between the clevis hub and the bearing inner ring", POM)
        # crank bearings: MF104ZZ (4 x 10 x 4) locating in the rear bulkhead, flange inside; MR104 floating in the mid one
        add(f"HwCrankBearingRear{side}", flanged_bearing(x_rear + t - 3.4, x_rear + t, "high", cyy, 0.0, 4.0, 10.0, 11.2, 0.6),
            f"Crank bearing rear {side} MF104ZZ (locating)", "bearing steel", "buy", "MF104ZZ 4 x 10 x 4 flanged",
            "pressed into the rear bulkhead from inside, flange on the inner face", BEARING)
        mid_c = x_mid + t / 2.0
        add(f"HwCrankBearingMid{side}", ring(mid_c - 1.5, mid_c + 1.5, cyy, 0.0, 5.0, 2.0),
            f"Crank bearing mid {side} MR104 (floating)", "bearing steel", "buy", "MR104 4 x 10 x 3 open (greased)",
            "pressed into the mid bulkhead, sliding fit on the shaft", BEARING)
        x_clip = x_rear + t - 3.4
        add(f"HwCrankClip{side}", ring(x_clip - CLIP_T, x_clip, cyy, 0.0, CLIP_R, GROOVE_R),
            f"E-clip DIN 6799-3.2 crankshaft {side}", "steel", "buy", "DIN 6799 3.2 (shaft 4)",
            "in the journal groove outside the rear bearing: with the spacer and the outer web (inside) it locates "
            "the crank axially", STEEL)
        x_fork = _p(params, "x_fork_l" if side == "L" else "x_fork_r")
        inner_face = x_rear + t + 0.6
        if x_fork - inner_face > 1.0:
            add(f"HwCrankSpacer{side}", ring(inner_face, x_fork, cyy, 0.0, 3.0, 2.0),
                f"Crank spacer {side} 4 x 6 x {x_fork - inner_face:.1f}", "steel", "cut from tube", "steel tube 6 x 4",
                "between the rear bearing inner ring and the outer crank web", STEEL)
        else:
            add(f"HwCrankSpacer{side}", ring(inner_face, x_fork, cyy, 0.0, 3.5, 2.0),
                f"Crank shim {side} 4 x 7 x {x_fork - inner_face:.1f}", "steel", "buy", "shim washer DIN 988 4 x 7",
                "between the rear bearing inner ring and the outer crank web", STEEL)
        # moving with the crank: dowel pin and thrust washers (local frame of the crank body)
        crank = doc.getObject(f"Crank{side}")
        expr = crank.ExpressionEngine[0][1]
        r_c = _p(params, "crank_r")
        # built-up crank: rear journal and front output shaft (crank frame: axis on local x, crank pin at local +y)
        web_t, eye_gap, flat = _p(params, "web_t"), _p(params, "eye_gap"), _p(params, "shaft_flat")
        r_s = _p(params, "shaft_out_d") / 2.0
        x_out, face2 = _p(params, "x_out"), _p(params, "face2")
        x_gear = x_out + _p(params, "gear_overhang")            # rear face of the output gear
        inner0 = x_fork + web_t + eye_gap
        journal_x0, journal_x1 = x_rear - 2.8, x_fork + web_t
        add(f"HwShaftJournal{side}",
            d_flat_shaft(journal_x0, journal_x1, r_s, flat, [(x_fork - 0.3, journal_x1)], [x_clip - GROOVE_W + 0.02]),
            f"Crank journal {side} 4 h6 x {journal_x1 - journal_x0:.1f} (D-flat 0.4, E-clip groove)", "silver steel",
            "turn + mill flat", "silver steel 4 mm h6",
            "pressed into the outer web (D-hole) flush with its inner face; runs in the rear MF104ZZ", STEEL, expr)
        output_x1 = x_gear + face2 + 1.0
        add(f"HwShaftOutput{side}",
            d_flat_shaft(inner0, output_x1, r_s, flat, [(inner0, inner0 + web_t + 0.3), (x_gear - 0.3, x_gear + face2)],
                         [x_gear + face2]),
            f"Output shaft {side} 4 h6 x {output_x1 - inner0:.1f} (two D-flats 0.4, E-clip groove)", "silver steel",
            "turn + mill flats", "silver steel 4 mm h6",
            "pressed into the inner web (D-hole) flush with its inner face; MR104 on the round part; output gear on "
            "the front flat between the shim ring and the E-clip", STEEL, expr)
        shim_x0, shim_x1 = mid_c + 1.5, x_gear - 0.05
        add(f"HwGearShim{side}", ring(shim_x0, shim_x1, cyy, 0.0, 3.0, 2.0),
            f"Output gear shim {side} 4 x 6 x {shim_x1 - shim_x0:.1f}", "steel", "buy; turn the outer diameter down to 6",
            "shim ring DIN 988 4 x 8 x 0.5 (or cut from steel tube 6 x 4)",
            "between the inner ring of the mid bearing and the output gear: the gear cannot slide back (0.05 mm play)", STEEL)
        add(f"HwGearClip{side}", ring(x_gear + face2, x_gear + face2 + CLIP_T, cyy, 0.0, CLIP_R, GROOVE_R),
            f"E-clip DIN 6799-3.2 output gear {side}", "steel", "buy", "DIN 6799 3.2 (shaft 4)",
            "in the output-shaft groove against the gear's front face", STEEL)
        add(f"HwCrankPin{side}", Part.makeCylinder(pin_d / 2.0, 2 * 2.0 + 3.6, V(x_fork, r_c, 0), V(1, 0, 0)),
            f"Crank pin {side} dowel 3 h6 x 7.6", "steel", "buy", "dowel pin ISO 8734 3 x 8 (ground to 7.6)",
            "pressed through both webs; the pushrod bush runs on it", STEEL, expr)
        for k, (a, b) in enumerate(((x_fork + 2.0, x_fork + 2.3), (x_fork + 5.3, x_fork + 5.6))):
            add(f"HwCrankWasher{side}{k + 1}", ring(a, b, r_c, 0.0, 2.9, pin_d / 2.0),
                f"Thrust washer {side}{k + 1} PTFE 3 x 5.8 x 0.3 (crank pin)", "PTFE", "buy", "PTFE washer 3 x 6 x 0.3",
                "", PTFE, expr)
        # moving with the pushrod: DU bushes in both eyes
        rod = doc.getObject(f"Pushrod{side}")
        rod_expr = rod.ExpressionEngine[0][1]
        rod_l = _p(params, "rod_l")
        for end, dy in (("Crank", 0.0), ("Lever", rod_l)):
            add(f"HwPushrodBush{end}{side}", ring(x_fork + 2.3, x_fork + 2.3 + eye_w, dy, 0.0, eye_d / 2.0, pin_d / 2.0),
                f"Pushrod bush {end.lower()} end {side} DU 0303", "PTFE-lined bronze", "buy", "DU 0303 (3 x 4.5 x 3)",
                "pressed into the pushrod eye", BRASS, rod_expr)
        # moving with the rocker: lever pin + washers, torsion-bar front pin
        rocker_expr = rocker.ExpressionEngine[0][1]
        lever = [f for f in rocker.Shape.Faces if isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius - pin_d / 2.0) < 1e-6]
        pin_c = lever[0].Surface.Center
        local = _local(rocker, V(0.0, pin_c.y, pin_c.z))
        x_ch0 = hub_x0
        x_ch1 = hub_x1
        add(f"HwLeverPin{side}", Part.makeCylinder(pin_d / 2.0, x_ch1 - x_ch0, V(x_ch0, local.y, local.z), V(1, 0, 0)),
            f"Lever pin {side} dowel 3 h6 x {x_ch1 - x_ch0:.1f}", "steel", "buy", "dowel pin ISO 8734 3 x 8 (ground)",
            "pressed through both rocker cheeks", STEEL, rocker_expr)
        for k, (a, b) in enumerate(((x_fork + 2.0, x_fork + 2.3), (x_fork + 5.3, x_fork + 5.6))):
            add(f"HwLeverWasher{side}{k + 1}", ring(a, b, local.y, local.z, 2.9, pin_d / 2.0),
                f"Thrust washer {side}{k + 1} PTFE 3 x 5.8 x 0.3 (lever pin)", "PTFE", "buy", "PTFE washer 3 x 6 x 0.3",
                "", PTFE, rocker_expr)
        spar_x = _p(params, "spar_x")
        add(f"HwBarPinFront{side}", Part.makeCylinder(0.6, 8.0, V(spar_x, 0, -4.0), V(0, 0, 1)),
            f"Torsion bar pin front {side} 1.2 x 8", "steel", "buy", "hardened dowel / spring pin 1.2 x 8",
            "through the spar socket ring, the rocker and the 4 mm bar end", STEEL, rocker_expr)
        bar_x0 = _p(params, "rocker_x1") - _p(params, "bar_active") - 8.0
        add(f"HwBarPinRear{side}", Part.makeCylinder(0.6, 8.0, V(bar_x0 + 2.0, ry, hh - 4.0), V(0, 0, 1)),
            f"Torsion bar pin rear {side} 1.2 x 8", "steel", "buy", "hardened dowel 1.2 x 8",
            "through the anchor block and the 4 mm bar end", STEEL)
        # standoff studs through the mid bulkhead
        add(f"HwStandoffStud{side}", Part.makeCylinder(1.0, 8.0, V(x_mid - 3.25, s * 15.0, -16.0), V(1, 0, 0)),
            f"Standoff stud {side} M2 x 8 (thread)", "steel", "buy", "ISO 4026 M2 x 8 set screw",
            "joins the two standoffs through the mid bulkhead", STEEL)
    # pinion shaft supports
    pinion = doc.getObject("PinionShaft").Placement.Base
    py, pz = pinion.y, pinion.z
    add("HwPinionBearingMid", flanged_bearing(x_mid, x_mid + 1.9, "low", py, pz, 3.0, 6.0, 7.2, 0.6),
        "Pinion bearing mid MF63ZZ", "bearing steel", "buy", "MF63ZZ 3 x 6 x 2.5 flanged", "flange on the rear face", BEARING)
    add("HwPinionClip", ring(x_mid + 1.9, _p(params, "x_out"), py, pz, 2.8, 1.5),
        "E-clip DIN 6799-2.3 pinion shaft", "steel", "buy", "DIN 6799 2.3 (shaft 3)", "", STEEL)
    add("HwPinionBushFront", flanged_bearing(x_front, x_front + t, "low", py, pz, 3.0, 6.0, 8.0, 0.6),
        "Pinion bush front, flanged sintered bronze 3 x 6 x 1.5", "bronze", "buy", "sintered bronze flanged bush 3 x 6 x 1.5 F8",
        "flush with the motor face; oil-impregnated", BRASS)
    motor_z = _p(doc.getObject("Kin"), "motor_z")
    bolt_r, bolt_angle = _p(params, "motor_bolt_circle") / 2.0, math.radians(_p(params, "motor_bolt_angle"))
    for k in range(2):
        dy, dz = bolt_r * math.cos(bolt_angle + k * math.pi), bolt_r * math.sin(bolt_angle + k * math.pi)
        add(f"HwMotorScrew{k + 1}", countersunk_m2(x_front, dy, motor_z + dz, 1, 4.0),
            f"Motor screw {k + 1} countersunk M2 x 4 (thread)", "steel", "buy", "ISO 10642 M2 x 4",
            "from inside the gearbox into the motor's front plate, head flush", STEEL)
    # idler gear on the pinion shaft: spacer ring against the pinion shoulder, PTFE shim against the bush flange
    x_gear0, gear_w = _p(params, "x_stage1"), _p(params, "face1_gear")
    x_shoulder = _p(params, "x_out") + _p(params, "face2") + 2.0 * _p(params, "gear_overhang")   # end of the pinion teeth
    add("HwStage1Spacer", ring(x_shoulder, x_gear0, py, pz, 2.5, 1.5),
        f"Idler gear spacer 3 x 5 x {x_gear0 - x_shoulder:.1f} (brass tube)", "brass", "cut from tube, deburr",
        "brass tube 5 x 1", "between the pinion teeth and the idler gear", BRASS)
    add("HwStage1Shim", ring(x_gear0 + gear_w, x_gear0 + gear_w + 0.3, py, pz, 3.0, 1.5),
        "Idler gear shim PTFE 3 x 6 x 0.3", "PTFE", "buy", "PTFE washer M3 0.3 mm",
        "between the idler gear and the bush flange (0.1 mm play)", PTFE)
    # dog-bone torsion bars replace the plain cylinders
    for s, side in ((1, "L"), (-1, "R")):
        shape = torsion_bar_shape(params, s, doc.getObject(f"Rocker{side}"))
        bar = doc.getObject(f"TorsionBarStep{side}")
        if bar is None:
            bar = doc.addObject("Part::Feature", f"TorsionBarStep{side}")
            for prop in ("Material", "Process", "Supplier_or_stock", "Notes"):
                bar.addProperty("App::PropertyString", prop, "Manufacturing")
        bar.Shape = shape
        bar.Label = f"Torsion bar {side} (Ti-6Al-4V dog-bone, 3 mm active, 4 mm ends)"
        bar.Material, bar.Process = "Ti-6Al-4V", "turn from 4 mm bar (steady rest), R1.5 fillets, polish the active length"
        bar.Supplier_or_stock, bar.Notes = "Ti-6Al-4V bar 4 mm", "cross-pinned at both ends (1.2 mm pins)"
        old = doc.getObject(f"TorsionBar{side}")
        if old is not None:
            old.Visibility = False
    doc.recompute()
    if airframe is not None:
        link_hardware(doc, airframe)
    report(f"hardware: {len(made)} parts; changes: {', '.join(log) if log else 'none'}")
    return made


def link_hardware(doc, airframe):
    """App::Links of the hardware (and the dog-bone bars) in the airframe's MechanismA3 part."""
    part = airframe.getObject("MechanismA3")
    hardware_names = {obj.Name for obj in doc.getObject(HW_GROUP).Group}
    for link in [o for o in part.Group if o.TypeId == "App::Link" and o.Name.startswith("L_Hw")]:
        if link.Name[2:] not in hardware_names:            # hardware that no longer exists (e.g. the grub screws)
            airframe.removeObject(link.Name)
    for obj in doc.getObject(HW_GROUP).Group:
        name = "L_" + obj.Name
        link = airframe.getObject(name)
        if link is None:
            link = airframe.addObject("App::Link", name)
            part.addObject(link)
        link.LinkedObject = obj
        link.Label = name
        # Hardware on the cranks, pushrods and rockers is placed by the same expressions as its link
        # (Placement of the hardware object).  Without LinkTransform a link ignores that placement and
        # shows the part where it was modelled: pins, shafts and bushes beside their holes.
        link.LinkTransform = True
    for name in ("Motor", "MotorRotor"):                   # the motor: stator and rotor (build_motor)
        link = airframe.getObject("L_" + name)
        if link is None:
            link = airframe.addObject("App::Link", "L_" + name)
            part.addObject(link)
        link.LinkedObject = doc.getObject(name)
        link.Label = "L_" + name
        link.LinkTransform = True
    if airframe.getObject("L_MotorShaft") is not None:     # the plain shaft cylinder of the block model
        airframe.removeObject("L_MotorShaft")
    for side in "LR":
        link = airframe.getObject(f"L_TorsionBar{side}")
        if link is not None:
            link.LinkedObject = doc.getObject(f"TorsionBarStep{side}")
            link.LinkTransform = True
        # the retired one-piece output shafts: drop their links, then the objects themselves
        link = airframe.getObject(f"L_OutputShaft{side}")
        if link is not None:
            airframe.removeObject(link.Name)
        old = doc.getObject(f"OutputShaft{side}")
        if old is not None and old.Label.startswith("RETIRED") and not old.InList:
            doc.removeObject(old.Name)
    doc.recompute()
    airframe.recompute()
