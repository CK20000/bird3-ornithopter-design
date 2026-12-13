# FreeCAD helper: the Hitec HS-55 micro servo as the part that is bought, not a box.
#
# Source: Hitec "HS-55 General Specification" sheet v2.2 with its dimension drawing
# (https://www.hiteccs.com/public/uploads/data_sheet/HCS_HS-55_Specsheetv2.2_1026-1729887855.pdf):
#
#   dimensioned on the drawing (general tolerance +-0.1 mm)
#     case 22.8 x 11.6 mm; 20.8 mm to the top of the case, 24.0 mm to the top of the output tower
#     mounting lugs: 32.6 mm over both, 1.0 mm thick, underside 16.7 mm above the bottom of the case
#     mounting holes 2.0 mm, 19.6 mm and 9.0 mm from the output axis (28.6 mm apart)
#     output spline 15 teeth, 4.0 mm, 2.7 mm high; top of the horn 3.8 mm above the tower
#     lead 3 x 28 AWG, 250 mm, connector 14.0 mm long
#     8.0 g without horn; 1.2 kgf cm and 0.18 s / 60 deg at 4.8 V; idle 5 mA, running without load 150 mA
#   scaled off the same drawing (no dimension given; +-0.3 mm)
#     lugs 10.0 mm wide with 1.5 mm corners; tower = 5.8 mm circle round the output axis with a 2.9 mm lobe
#     6.3 mm towards the far end; lead leaves the end face 3.5 mm above the bottom
#   derived
#     the lugs overhang the case by (32.6 - 22.8) / 2 = 4.9 mm, so the output axis is 9.0 + 2.0 - 4.9 = 6.1 mm
#     from the end of the case where the lead comes out
#   not published by Hitec: the stall current.  0.8 A per servo is ASSUMED for sizing the BEC (typical of 8 g
#     analog servos, docs/wiring.md); measure it before relying on the number
#
#     shapes = hs55_shapes(arm_radius=7.1, arm_direction=(0, 1))      # {"case": solid, "horn": solid}
#
# Servo frame [mm]: origin on the output axis in the plane of the lug undersides (the mounting plane), +z along the
# output shaft, +x towards the end of the case where the lead comes out.
import math

import FreeCAD as App
import Part

V = App.Vector

CASE_L, CASE_W = 22.8, 11.6
BODY_H = 20.8                 # bottom of the case to its top
TOWER_H = 24.0                # bottom of the case to the top of the output tower
LUG_Z = 16.7                  # bottom of the case to the underside of the lugs
LUG_T = 1.0
LUG_SPAN = 32.6
LUG_W = 10.0                  # scaled
LUG_CORNER = 1.5              # scaled
HOLE_D = 2.0
HOLE_FAR, HOLE_NEAR = 19.6, 9.0
AXIS_TO_LEAD_END = HOLE_NEAR + 2.0 - (LUG_SPAN - CASE_L) / 2.0        # 6.1
SPLINE_D, SPLINE_H, SPLINE_TEETH = 4.0, 2.7, 15
HORN_TOP = 3.8                # top of the horn above the top of the tower
HORN_T = 1.0                  # arm thickness (scaled)
TOWER_R, LOBE_R, LOBE_X = 5.8, 2.9, 6.3                               # scaled
LEAD_Z = 3.5                  # lead above the bottom of the case (scaled)
LEAD_W, LEAD_T = 3.6, 1.2     # 3 x 28 AWG ribbon
LEAD_LENGTH, PLUG_L, PLUG_W, PLUG_T = 250.0, 14.0, 7.6, 2.6
MASS_G = 8.0
HORN_MASS_G = 0.3
STALL_TORQUE_NM = {4.8: 1.2 * 0.0980665, 6.0: 1.5 * 0.0980665}
SPEED_S_PER_60 = {4.8: 0.18, 6.0: 0.14}
RUNNING_CURRENT_A = {4.8: 0.150, 6.0: 0.180}
IDLE_CURRENT_A = 0.005
STALL_CURRENT_A = 0.8         # ASSUMED (not in the data sheet): design value for the BEC

# heights in the servo frame (z = 0 on the underside of the lugs)
Z_BOTTOM = -LUG_Z
Z_BODY_TOP = BODY_H - LUG_Z            # 4.1
Z_TOWER_TOP = TOWER_H - LUG_Z          # 7.3
Z_SPLINE_TOP = Z_TOWER_TOP + SPLINE_H  # 10.0
Z_HORN_TOP = Z_TOWER_TOP + HORN_TOP    # 11.1
X_LEAD_END = AXIS_TO_LEAD_END          # 6.1
X_FAR_END = AXIS_TO_LEAD_END - CASE_L  # -16.7
LEAD_PORT = (X_LEAD_END + 1.0, 0.0, Z_BOTTOM + LEAD_Z)    # where the lead starts, running +x


def _round_vertical_edges(solid, radius):
    edges = [e for e in solid.Edges if abs(abs(e.tangentAt(e.FirstParameter).z) - 1.0) < 1e-6]
    return solid.makeFillet(radius, edges)


def _spline(z0, height):
    outer, inner = SPLINE_D / 2.0, SPLINE_D / 2.0 - 0.25
    points = []
    for k in range(2 * SPLINE_TEETH):
        radius = outer if k % 2 == 0 else inner
        angle = math.pi * k / SPLINE_TEETH
        points.append(V(radius * math.cos(angle), radius * math.sin(angle), z0))
    return Part.Face(Part.makePolygon(points + [points[0]])).extrude(V(0, 0, height))


def case_shape():
    """Case with lugs, output tower, spline and the grommet of the lead: one solid."""
    body = Part.makeBox(CASE_L, CASE_W, BODY_H, V(X_FAR_END, -CASE_W / 2.0, Z_BOTTOM))
    body = _round_vertical_edges(body, 0.8)
    lugs = Part.makeBox(LUG_SPAN, LUG_W, LUG_T, V(HOLE_NEAR + 2.0 - LUG_SPAN, -LUG_W / 2.0, 0.0))
    lugs = _round_vertical_edges(lugs, LUG_CORNER)
    for x in (-HOLE_FAR, HOLE_NEAR):
        lugs = lugs.cut(Part.makeCylinder(HOLE_D / 2.0, LUG_T + 2.0, V(x, 0.0, -1.0)))
    height = Z_TOWER_TOP - Z_BODY_TOP
    tower = Part.makeCylinder(TOWER_R, height, V(0, 0, Z_BODY_TOP)).fuse(
        Part.makeCylinder(LOBE_R, height, V(-LOBE_X, 0, Z_BODY_TOP))).fuse(
        Part.makeBox(LOBE_X, 2.0 * LOBE_R, height, V(-LOBE_X, -LOBE_R, Z_BODY_TOP)))
    tower = tower.common(Part.makeBox(CASE_L, CASE_W, height, V(X_FAR_END, -CASE_W / 2.0, Z_BODY_TOP)))
    grommet = Part.makeBox(1.0, LEAD_W, LEAD_T, V(X_LEAD_END - 0.05, -LEAD_W / 2.0, Z_BOTTOM + LEAD_Z - LEAD_T / 2.0))
    shape = body.multiFuse([lugs, tower, _spline(Z_TOWER_TOP - 0.05, SPLINE_H + 0.05), grommet])
    return shape.removeSplitter()


def horn_shape(arm_radius=7.1, arm_direction=(0.0, 1.0), hole_d=1.5):
    """Single arm cut from the horn set of the servo, with the head of its screw: hub on the spline, arm with one
    hole `arm_radius` from the output axis."""
    direction = V(arm_direction[0], arm_direction[1], 0.0)
    direction.normalize()
    side = V(0, 0, 1).cross(direction)
    z_arm = Z_HORN_TOP - HORN_T
    hub = Part.makeCylinder(3.0, Z_HORN_TOP - (Z_TOWER_TOP + 0.25), V(0, 0, Z_TOWER_TOP + 0.25))
    tip = direction * arm_radius
    outline = [side * 2.1, tip + side * 1.7, tip - side * 1.7, side * -2.1]
    arm = Part.Face(Part.makePolygon([p + V(0, 0, z_arm) for p in outline + [outline[0]]])).extrude(V(0, 0, HORN_T))
    arm = arm.fuse(Part.makeCylinder(1.7, HORN_T, tip + V(0, 0, z_arm)))
    screw_head = Part.makeCylinder(1.5, 0.6, V(0, 0, Z_HORN_TOP))
    horn = hub.multiFuse([arm, screw_head]).removeSplitter()
    horn = horn.cut(Part.makeCylinder(SPLINE_D / 2.0 + 0.02, Z_SPLINE_TOP + 0.2 - Z_TOWER_TOP, V(0, 0, Z_TOWER_TOP)))
    horn = horn.cut(Part.makeCylinder(hole_d / 2.0, HORN_T + 0.4, tip + V(0, 0, z_arm - 0.2)))
    return horn


def hs55_shapes(arm_radius=7.1, arm_direction=(0.0, 1.0)):
    return {"case": case_shape(), "horn": horn_shape(arm_radius, arm_direction)}
