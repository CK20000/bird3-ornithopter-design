# FreeCAD helper: the bought electrical parts of bird3 as shapes, each in its own frame, with the points where the
# wires leave them ("ports").  tools/freecad/build_frame_kit.py places them; tools/freecad/build_wiring.py connects
# the ports.
#
#   part              product                                   size [mm]            mass     source
#   ESC               Hobbywing XRotor Micro 20A BLHeli         24.0 x 13.9 x 5.5    7 g      hobbywing.com, 30901066
#                     20 A continuous / 30 A peak, 2-4S, no BEC, 20 AWG input leads 100 mm, solder tabs to the motor
#   BEC               Matek Micro BEC 6-30 V to 5 V (MBEC6S)    14 x 10 x 3          1 g      mateksys.com
#                     1.5 A continuous, 2.5 A for 5 s per minute; feeds the two servos only; FOUR pads in a row on
#                     one 10 mm edge, 2.54 mm pitch: 5V/9V OUT, GND, GND, 6-30V IN (product photo)
#   battery           Gens ace 3S 1300 mAh 25C soft case        72 x 35 x 24         108 g    gensace product pages
#                     discharge leads 14 AWG about 120 mm (batch dependent) with XT60, balance lead JST-XH
#   receiver          RadioMaster RP1 V2 ExpressLRS 2.4 GHz     13 x 11 x 3          2.2 g    with its 65 mm T antenna
#   GPS               generic M10 GPS + compass module          22 x 22 x 8.2        7.8 g    size of the GEPRC GEP-M10
#   flight controller generic 30.5 x 30.5 mm board              36 x 36 x 1.6 + parts 9 g     F405 class
#
# The ESC, the BEC, the battery and the receiver are modelled as their catalogue envelopes with their pads, tabs
# and leads; what is inside the shrink sleeve is not published and not modelled.  The flight controller and the
# GPS are generic on purpose (owner's request): the hole pattern, the board size, the antenna and the connectors
# are typical, the placement of the chips is not that of a particular product.
#
# Frames [mm]: origin in the middle of the underside (the face the part is mounted on), +z up, +x as stated.
import math

import FreeCAD as App
import Part

V = App.Vector

ESC_SIZE = (24.0, 13.9, 5.5)
ESC_MASS_G = 7.0
ESC_CURRENT_A = (20.0, 30.0)
ESC_LEAD_AWG, ESC_LEAD_LENGTH = 20, 100.0
BEC_SIZE = (14.0, 10.0, 3.0)
BEC_MASS_G = 1.0
BEC_CURRENT_A = (1.5, 2.5)
BATTERY_SIZE = (72.0, 35.0, 24.0)
BATTERY_MASS_G = 108.0
BATTERY_LEAD_AWG, BATTERY_LEAD_LENGTH = 14, 120.0
RX_SIZE = (13.0, 11.0, 3.0)
RX_MASS_G = 2.2
RX_ANTENNA_COAX = 65.0
GPS_SIZE = (22.0, 22.0, 8.2)
GPS_MASS_G = 7.8
FC_BOARD = (36.0, 36.0, 1.6)
FC_HOLE_PITCH = 30.5
FC_MASS_G = 9.0
XT60 = {"length": 16.0, "width": 15.8, "height": 8.1, "cup": 3.5, "engaged": 24.0, "mass_g": 3.5}
SERVO_PLUG = (14.0, 7.6, 2.6)
# U.FL: receptacle 1.25 mm high, plug 2.4 mm high when mated, cable axis 1.5 mm above the board; 1.13 mm coax with
# a static bend radius of 4.5 mm or more (data-alliance.net, "Bend radiuses of U.FL cables")
UFL = {"socket_h": 1.25, "mated_h": 2.4, "cable_h": 1.5, "barrel_end": 4.2, "coax_d": 1.13, "coax_bend": 4.5}

# silicone wire: AWG -> (outside diameter mm, copper area mm2); mass per metre = copper + silicone
WIRE = {14: (3.5, 2.08), 16: (3.0, 1.31), 18: (2.3, 0.82), 20: (1.8, 0.52), 22: (1.7, 0.33), 24: (1.6, 0.20),
        26: (1.3, 0.13), 28: (1.2, 0.08), 30: (0.8, 0.05)}


def wire_mass_per_metre(awg):
    """g/m of a silicone-insulated stranded copper wire."""
    outside, copper = WIRE[awg]
    insulation = math.pi / 4.0 * outside ** 2 - copper
    return copper * 8.96 + insulation * 1.2


def _box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def _rounded_box(x0, x1, y0, y1, z0, z1, radius, axis="x"):
    """Box with the four edges along `axis` rounded."""
    solid = _box(x0, x1, y0, y1, z0, z1)
    direction = {"x": V(1, 0, 0), "y": V(0, 1, 0), "z": V(0, 0, 1)}[axis]
    edges = [e for e in solid.Edges if abs(abs(e.tangentAt(e.FirstParameter).dot(direction)) - 1.0) < 1e-6]
    return solid.makeFillet(radius, edges)


def _fuse(shapes):
    return shapes[0].multiFuse(list(shapes[1:])).removeSplitter()


def esc_shape():
    """XRotor Micro 20A in its shrink sleeve: +x = motor end (three solder tabs), -x = battery end (two leads and
    the signal pair, all leaving aft as on the product).  The board shows 1.5 mm at both open ends of the sleeve.
    Ports: where the wires are soldered and the direction they leave in."""
    length, width, height = ESC_SIZE
    tongue = 1.5
    sleeve = _rounded_box(-length / 2.0 + tongue, length / 2.0 - tongue, -width / 2.0, width / 2.0, 0.0, height, 1.2, "x")
    board_z = (2.2, 3.2)
    board = _box(-length / 2.0, length / 2.0, -width / 2.0 + 0.6, width / 2.0 - 0.6, *board_z)
    parts = [sleeve, board]
    ports = {}
    x_tab = length / 2.0 - tongue / 2.0
    for name, y in (("motor_a", -4.2), ("motor_b", 0.0), ("motor_c", 4.2)):           # solder tabs, top side
        parts.append(_box(length / 2.0 - tongue + 0.1, length / 2.0, y - 1.3, y + 1.3, board_z[1], board_z[1] + 0.35))
        ports[name] = ((length / 2.0 - 0.6, y, board_z[1] + 0.35), (0.0, 0.0, 1.0))    # the lead stands on the tab
    for name, y in (("battery_plus", 4.4), ("battery_minus", -4.4)):
        parts.append(_box(-length / 2.0, -length / 2.0 + tongue - 0.1, y - 1.4, y + 1.4, board_z[1], board_z[1] + 0.35))
        ports[name] = ((-x_tab, y, board_z[1] + 0.35 + 0.9), (-1.0, 0.0, 0.0))
    parts.append(_box(-length / 2.0, -length / 2.0 + tongue - 0.1, -1.2, 1.2, board_z[1], board_z[1] + 0.25))
    ports["signal"] = ((-x_tab, 0.0, board_z[1] + 0.25), (-1.0, 0.0, 0.0))             # the surface of the pad
    return _fuse(parts), ports


def bec_shape():
    """Matek Micro BEC (MBEC6S): board 14 x 10 with the inductor and the regulator.  Its FOUR pads are in a row
    along the +x end, 2.54 mm pitch, in the order of the product photo: 5V/9V OUT, GND, GND, 6-30V IN (here from
    +y to -y; check the print on the board, a board that is the other way round is mounted turned over).  The
    output pair leaves from the two pads at +y, the input pair from the two at -y, all towards +x.
    Ports: the surface of the pads."""
    length, width, height = BEC_SIZE
    parts = [_box(-length / 2.0, length / 2.0, -width / 2.0, width / 2.0, 0.0, 0.8),
             _box(-4.6, -0.4, -2.1, 2.1, 0.8, height),                      # inductor 4.2 x 4.2
             _box(0.6, 3.4, -1.5, 1.5, 0.8, 1.8),                           # regulator
             _box(-6.4, -5.2, -2.6, -1.0, 0.8, 1.7), _box(-6.4, -5.2, 1.0, 2.6, 0.8, 1.7)]      # capacitors
    pad_x, surface = length / 2.0 - 1.25, 1.05
    pads = {"out_plus": 3.81, "out_minus": 1.27, "in_minus": -1.27, "in_plus": -3.81}
    for y in pads.values():
        parts.append(_box(pad_x - 0.95, pad_x + 0.95, y - 0.9, y + 0.9, 0.8, surface))
    ports = {name: ((pad_x, y, surface), (1.0, 0.0, 0.0)) for name, y in pads.items()}
    ports["out"] = ((pad_x, 2.54, surface), (1.0, 0.0, 0.0))                 # the output pair: between its two pads
    return _fuse(parts), ports


def battery_shape(lead_end=1.0):
    """Soft-case 3S pack; the leads leave the end face at lead_end (+1: +x, -1: -x)."""
    length, width, height = BATTERY_SIZE
    pack = _rounded_box(-length / 2.0, length / 2.0, -width / 2.0, width / 2.0, -height, 0.0, 2.5, "x")
    x_face = lead_end * length / 2.0
    boot = _box(min(x_face, x_face + lead_end * 1.0), max(x_face, x_face + lead_end * 1.0), -9.0, 9.0, -height + 6.0, -6.0)
    ports = {"plus": ((x_face + lead_end * 1.0, 4.5, -height / 2.0 + 2.0), (lead_end, 0.0, 0.0)),
             "minus": ((x_face + lead_end * 1.0, 4.5, -height / 2.0 - 2.0), (lead_end, 0.0, 0.0)),
             "balance": ((x_face + lead_end * 1.0, -5.0, -height + 6.0), (lead_end, 0.0, 0.0))}
    return _fuse([pack, boot]), ports


def receiver_shape():
    """RP1 V2 nano receiver: board with its shield can; -x = four pads (5 V, GND, TX, RX), +x = antenna socket
    (U.FL receptacle, 1.25 mm high).  The plug of the antenna snaps on from above and its cable leaves PARALLEL to
    the board, 1.5 mm above it, in any direction (the plug swivels): the port gives the direction used here."""
    length, width, height = RX_SIZE
    parts = [_box(-length / 2.0, length / 2.0, -width / 2.0, width / 2.0, 0.0, 0.8),
             _box(-3.5, 3.5, -4.0, 4.0, 0.8, height - 0.6),                 # shield can (clear of the antenna plug)
             Part.makeCylinder(1.0, UFL["socket_h"], V(length / 2.0 - 1.4, 2.8, 0.8))]       # U.FL socket
    ports = {"pads": ((-length / 2.0 + 0.6, 0.0, 0.8), (0.0, 0.0, 1.0)),            # the jumper comes down and ENDS on
             #                                                                         the surface of the pads
             "antenna": ((length / 2.0 - 1.4, 2.8, 0.8 + UFL["cable_h"]), (0.0, -1.0, 0.0))}
    return _fuse(parts), ports


def ufl_plug_shape():
    """U.FL plug of the antenna (Hirose U.FL-LP-066 class, for 1.13 mm cable; 2.4 mm high when mated): origin on
    the axis of the socket at the height of the cable, +x = the direction the cable leaves in, +z up.  The cable
    starts at the end of the crimp barrel (port "cable")."""
    head = Part.makeCylinder(1.4, UFL["mated_h"] - UFL["socket_h"], V(0, 0, UFL["socket_h"] - UFL["cable_h"]))
    barrel = _box(1.2, UFL["barrel_end"], -0.75, 0.75, -0.65, 0.65)
    return _fuse([head, barrel]), {"cable": ((UFL["barrel_end"], 0.0, 0.0), (1.0, 0.0, 0.0))}


def gps_shape():
    """Generic GPS + compass module, 22 x 22 x 8.2: shield can underneath (the taped seat), board, ceramic patch
    antenna on top; side-entry connector under the board at the -x edge."""
    length, width, height = GPS_SIZE
    shield, board = 2.2, 1.2
    parts = [_box(-8.0, 8.0, -8.0, 8.0, 0.0, shield),
             _rounded_box(-length / 2.0, length / 2.0, -width / 2.0, width / 2.0, shield, shield + board, 1.5, "z"),
             _box(-9.0, 9.0, -9.0, 9.0, shield + board, height - 0.3),
             Part.makeCylinder(0.7, 0.3, V(2.5, -2.5, height - 0.3)),                         # feed pin
             _box(-length / 2.0, -length / 2.0 + 4.3, -4.0, 4.0, 0.2, shield)]                # connector, side entry
    ports = {"connector": ((-length / 2.0, 0.0, 1.2), (-1.0, 0.0, 0.0))}          # the mouth: the plug is seated on it
    return _fuse(parts), ports


def flight_controller_shape(servo_header_y=7.4):
    """Generic 30.5 mm flight controller, +x forward.  Board 36 x 36 x 1.6 with four 4 mm holes for the grommets.
      rear edge (-x)   one 3-pin servo header on each side (pins pointing aft; only its body is modelled)
      right edge (-y)  pad row for the lead of the ESC: battery +, ground, motor signal; USB-C
      left edge (+y)   pad row for the BEC: battery out (spare: the BEC is fed from the pads of the ESC), ground,
                       servo rail (5 V of the two servo headers)
      front edge (+x)  4-pin connector for the receiver (left), 6-pin connector for the GPS (right)
    The pads and connectors keep clear of the grommets (7 mm) round the mounting holes."""
    length, width, thickness = FC_BOARD
    board = _rounded_box(-length / 2.0, length / 2.0, -width / 2.0, width / 2.0, 0.0, thickness, 3.0, "z")
    half = FC_HOLE_PITCH / 2.0
    for x in (-half, half):
        for y in (-half, half):
            board = board.cut(Part.makeCylinder(2.0, thickness + 2.0, V(x, y, -1.0)))
    top = thickness
    chip = _box(-5.0, 5.0, -5.0, 5.0, top, top + 1.4)
    chip.rotate(V(0, 0, 0), V(0, 0, 1), 45.0)
    parts = [board, chip,
             _box(-11.0, -8.0, 0.5, 3.5, top, top + 0.9),                   # gyro
             _box(8.0, 10.5, -1.5, 1.0, top, top + 1.0),                    # barometer
             _box(-3.0, 2.0, 9.0, 14.0, top, top + 0.9),                    # OSD / flash
             _box(2.0, 11.0, -width / 2.0, -width / 2.0 + 7.3, top, top + 3.2),              # USB-C, right edge
             _box(length / 2.0 - 4.3, length / 2.0, -10.0, -2.0, top, top + 2.9),            # GPS connector, 6 pins
             _box(length / 2.0 - 4.3, length / 2.0, 2.0, 8.0, top, top + 2.9)]               # receiver connector, 4 pins
    ports = {}
    for name, y in (("servo_l", servo_header_y), ("servo_r", -servo_header_y)):
        parts.append(_box(-length / 2.0 + 0.3, -length / 2.0 + 2.8, y - 3.81, y + 3.81, top, top + 2.54))   # header body
        # (its three pins, 6 mm long, are inside the plug: connector internals are not modelled)
        # the plug is pushed on until its face meets the body of the header; its underside lies on the edge of
        # the board
        ports[name] = ((-length / 2.0 + 0.3, y, top + 1.30), (-1.0, 0.0, 0.0))
    for x in (-10.5, -7.96, -5.42):                                          # battery +, ground, motor signal
        parts.append(_box(x - 0.9, x + 0.9, -width / 2.0 + 0.3, -width / 2.0 + 2.5, top, top + 0.3))
    ports["esc"] = ((-7.96, -width / 2.0 + 1.4, top + 0.3), (0.0, -1.0, 0.0))          # the surface of the pads
    for x in (-10.5, -7.96, -5.42):                                          # battery out, ground, servo rail
        parts.append(_box(x - 0.9, x + 0.9, width / 2.0 - 2.5, width / 2.0 - 0.3, top, top + 0.3))
    ports["bec"] = ((-7.96, width / 2.0 - 1.4, top + 0.3), (0.0, 1.0, 0.0))            # the ground pad
    # the output pair of the BEC lies on the ground pad and on the servo-rail pad: the point between the two
    ports["servo_rail"] = ((-6.69, width / 2.0 - 1.4, top + 0.3), (0.0, 1.0, 0.0))
    ports["gps"] = ((length / 2.0, -6.0, top + 1.45), (1.0, 0.0, 0.0))               # the mouths of the two connectors:
    ports["receiver"] = ((length / 2.0, 5.0, top + 1.45), (1.0, 0.0, 0.0))            # the plugs are seated on them
    return _fuse(parts), ports


XT60_KEY = 2.4            # leg of the two chamfered corners of the housing (the key)
XT60_PIN_Y = 3.6          # the contacts are 7.2 mm apart
XT60_DEPTH = 7.5          # the nose of the female goes this far into the cavity of the male


def _xt60_prism(x0, x1, inset):
    """Prism along x with the section of an XT60 housing drawn `inset` mm inside its outline: a rectangle
    width x height with the two corners of the -y end cut off at 45 deg.  That chamfered end is the MINUS end of
    the connector, the square end is PLUS (as moulded on the part)."""
    half_w, half_h = XT60["width"] / 2.0 - inset, XT60["height"] / 2.0 - inset
    key = XT60_KEY - inset * (2.0 - math.sqrt(2.0))          # a parallel outline: the same gap all round
    outline = [(-half_w + key, -half_h), (half_w, -half_h), (half_w, half_h), (-half_w + key, half_h),
               (-half_w, half_h - key), (-half_w, -half_h + key)]
    points = [V(x0, y, z) for y, z in outline]
    return Part.Face(Part.makePolygon(points + [points[0]])).extrude(V(x1 - x0, 0, 0))


def xt60_shape(gender):
    """XT60 housing with the two cups its leads end in: mating face at x = 0, cups towards -x, PLUS at +y (the
    square end), MINUS at -y (the end with the two chamfered corners).  The male housing has the cavity, the
    female the nose that goes XT60_DEPTH into it.  Nose and cavity carry the key like the housing, so a pair that
    is put together the wrong way round overlaps and is caught by the checks.  The contacts (pins, sockets) are
    inside and not modelled.  Place a mated pair with xt60_pair."""
    length = XT60["length"]
    cups = [Part.makeCylinder(1.9, XT60["cup"], V(-length, y, 0.0), V(-1, 0, 0)) for y in (-XT60_PIN_Y, XT60_PIN_Y)]
    if gender == "male":
        shape = _fuse([_xt60_prism(-length, 0.0, 0.0)] + cups)
        shape = shape.cut(_xt60_prism(-XT60_DEPTH, 0.1, 1.2))                # cavity, walls 1.2 mm
    else:
        shape = _fuse([_xt60_prism(-length, -XT60_DEPTH, 0.0), _xt60_prism(-XT60_DEPTH - 0.1, 0.0, 1.3)] + cups)
    ports = {"plus": ((-length - XT60["cup"], XT60_PIN_Y, 0.0), (-1.0, 0.0, 0.0)),
             "minus": ((-length - XT60["cup"], -XT60_PIN_Y, 0.0), (-1.0, 0.0, 0.0))}
    return shape, ports


def xt60_pair(nose_tip, facing, plus):
    """A mated XT60 pair placed from ONE frame, so that the two halves cannot come out turned against each other:
    nose_tip = the middle of the end face of the female's nose (it touches the floor of the male's cavity),
    facing = the direction the female faces in, plus = the direction from the minus to the plus contact (square
    to `facing`).  The female lies behind nose_tip (against `facing`), the male in front of it.
    Returns {"female", "male": shapes, "female_cups", "male_cups": {"plus", "minus": the point where the lead
    leaves the cup}, "overlap_mm3": the volume the two solids share - 0 for a pair that fits}."""
    d, p = V(*facing), V(*plus)
    d.normalize()
    p.normalize()
    if abs(d.dot(p)) > 1.0e-6:
        raise ValueError("xt60_pair: `plus` must be square to `facing`")
    up = d.cross(p)
    tip = V(*nose_tip)
    female_shape, female_ports = xt60_shape("female")
    male_shape, male_ports = xt60_shape("male")
    female = placed(female_shape, (tip.x, tip.y, tip.z), (d.x, d.y, d.z), (up.x, up.y, up.z))
    rim = tip - d * XT60_DEPTH                               # the rim of the male's shroud sits on the female's shoulder
    male = placed(male_shape, (rim.x, rim.y, rim.z), (-d.x, -d.y, -d.z), (-up.x, -up.y, -up.z))
    female_cups = placed_ports(female_ports, (tip.x, tip.y, tip.z), (d.x, d.y, d.z), (up.x, up.y, up.z))
    male_cups = placed_ports(male_ports, (rim.x, rim.y, rim.z), (-d.x, -d.y, -d.z), (-up.x, -up.y, -up.z))
    return {"female": female, "male": male,
            "female_cups": {name: V(*point) for name, (point, _) in female_cups.items()},
            "male_cups": {name: V(*point) for name, (point, _) in male_cups.items()},
            "overlap_mm3": female.common(male).Volume}


def servo_plug_shape():
    """3-pin servo connector housing as a plain block: its face at x = 0 meets the body of the header, the lead
    leaves at -x.  (The pins of the header are inside it; connector internals are not modelled.)"""
    length, width, thickness = SERVO_PLUG
    body = _box(-length, 0.0, -width / 2.0, width / 2.0, -thickness / 2.0, thickness / 2.0)
    return body, {"lead": ((-length, 0.0, 0.0), (-1.0, 0.0, 0.0))}


def plug_shape(pins, pitch=1.0):
    """Small wire-to-board plug (JST-SH class): mates at x = 0, wires leave at -x."""
    width = pitch * (pins - 1) + 2.0
    body = _box(-3.0, 0.0, -width / 2.0, width / 2.0, -1.1, 1.1)
    return body, {"lead": ((-3.0, 0.0, 0.0), (-1.0, 0.0, 0.0))}


def placed(shape, origin, x_axis=(1.0, 0.0, 0.0), z_axis=(0.0, 0.0, 1.0)):
    """The shape moved from its own frame to origin with its +x along x_axis and +z along z_axis."""
    ex, ez = V(*x_axis), V(*z_axis)
    ex.normalize()
    ez.normalize()
    ey = ez.cross(ex)
    matrix = App.Matrix(ex.x, ey.x, ez.x, origin[0],
                        ex.y, ey.y, ez.y, origin[1],
                        ex.z, ey.z, ez.z, origin[2],
                        0, 0, 0, 1)
    moved = shape.copy()
    moved.transformShape(matrix)
    return moved


def placed_ports(ports, origin, x_axis=(1.0, 0.0, 0.0), z_axis=(0.0, 0.0, 1.0)):
    """Ports {name: (point, direction)} of a part placed with `placed`, in the frame it was placed in."""
    ex, ez = V(*x_axis), V(*z_axis)
    ex.normalize()
    ez.normalize()
    ey = ez.cross(ex)
    result = {}
    for name, (point, direction) in ports.items():
        p = V(*origin) + ex * point[0] + ey * point[1] + ez * point[2]
        d = ex * direction[0] + ey * direction[1] + ez * direction[2]
        result[name] = ((p.x, p.y, p.z), (d.x, d.y, d.z))
    return result
