# FreeCAD macro: the flapping motor of bird3 and bird3b as the bought part it is - Hacker A10-9L (part 97100009).
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/hacker_a10.py").read())
#     stator, rotor = hacker_a10_shapes(shaft_free=7.5)
#
# Outrunner, 12 poles, kv 1700 rpm/V, 20 g, 2-3 LiPo cells, 75 W for 15 s.  Two solids in the motor's own frame:
# origin in the centre of the mounting face, x along the axis into the motor, the free end of the shaft at -x.
#
#   stator (fixed)   black aluminium base, 21 mm diameter: the mounting face with the two M2 threads on a 14 mm
#                    circle (on the local y axis) and six ventilation holes; bearing tube; lamination stack with
#                    the winding; the cable (three leads in a sleeve) leaves the rim of the base
#   rotor (turns)    2 mm shaft with its collar in front of the base, purple flux ring with the magnets, black
#                    spoked end cap, the stub of the shaft behind it (the prop saver of the airscrew drive is not
#                    used and not fitted)
#
# CATALOGUE values (Hacker): diameter 21 mm, length 25 mm, shaft 2 mm with 11 mm free length, two M2 on a 14 mm
# circle.  The other sizes are READ OFF THE MANUFACTURER'S PHOTOGRAPHS (to about 0.5 mm): thickness of the base,
# ventilation holes, collar, length of the flux ring, shape of the end cap, rear stub, cable exit.  They do not
# affect the mounting; check them on the motor before relying on a clearance of less than 1 mm.
import math

import FreeCAD as App
import Part

A10_CATALOGUE = {"name": "Hacker A10-9L", "part": "97100009", "kv_rpm_per_v": 1700, "mass_g": 20.0,
                 "diameter": 21.0, "length": 25.0, "shaft_d": 2.0, "shaft_free": 11.0, "bolt_circle": 14.0, "thread": "M2",
                 "poles": 12, "ri_ohm": 0.18, "io_a_at_8v4": 0.72, "power_w_15s": 75.0, "cells": "2-3 LiPo"}
A10_PHOTO = {"base_t": 4.6, "vent_d": 3.4, "vent_circle": 12.4, "vent_count": 6, "tap_drill": 1.6, "collar_d": 5.0,
             "collar_t": 1.5, "tube_d": 5.5, "stator_d": 17.0, "stator_x": (5.2, 16.6), "gap": 0.4, "ring_len": 12.6,
             "ring_wall": 0.9, "magnet_t": 0.7, "cap_rim": 2.0, "cap_hub_d": 7.0, "cap_wall": 1.0, "window_d": 6.0,
             "window_circle": 12.6, "rear_stub": 4.0, "cable_d": 4.0, "cable_len": 14.0, "cable_angle_deg": -90.0}


def hacker_a10_shapes(shaft_free=A10_CATALOGUE["shaft_free"], cable_angle_deg=None):
    """(stator, rotor) of the A10-9L in the motor frame.  shaft_free: length of the shaft in front of the mounting
    face (11 mm as delivered; the gearboxes cut it).  cable_angle_deg: direction of the cable about the axis,
    measured from the local y axis (the line of the two M2 threads)."""
    c, p = A10_CATALOGUE, A10_PHOTO
    V, X = App.Vector, App.Vector(1, 0, 0)
    radius, length = c["diameter"] / 2.0, c["length"]

    def cyl(r, x0, x1, y=0.0, z=0.0):
        return Part.makeCylinder(r, x1 - x0, V(x0, y, z), X)

    # ---- stator
    base = cyl(radius, 0.0, p["base_t"])
    base = base.cut(cyl(radius + 1.0, 0.0, 0.5).cut(Part.makeCone(radius - 0.5, radius, 0.5, V(0, 0, 0), X)))   # 0.5 mm chamfer
    for k in range(p["vent_count"]):                                   # ventilation holes, 30 deg off the threads
        angle = math.radians(30.0 + 360.0 * k / p["vent_count"])
        base = base.cut(cyl(p["vent_d"] / 2.0, -1.0, p["base_t"] + 1.0,
                            p["vent_circle"] / 2.0 * math.cos(angle), p["vent_circle"] / 2.0 * math.sin(angle)))
    for sign in (1.0, -1.0):                                           # M2 threads on the local y axis
        base = base.cut(cyl(p["tap_drill"] / 2.0, -1.0, p["base_t"] + 1.0, sign * c["bolt_circle"] / 2.0, 0.0))
    tube = cyl(p["tube_d"] / 2.0, 0.0, p["stator_x"][1] + 0.4)
    stack = cyl(p["stator_d"] / 2.0, *p["stator_x"])
    angle = math.radians(p["cable_angle_deg"] if cable_angle_deg is None else cable_angle_deg)
    out = V(0, math.cos(angle), math.sin(angle))
    cable = Part.makeCylinder(p["cable_d"] / 2.0, p["cable_len"], V(p["base_t"] / 2.0, 0, 0) + out * (radius - 2.0), out)
    stator = base.fuse([tube, stack, cable]).removeSplitter()
    stator = stator.cut(cyl(c["shaft_d"] / 2.0 + 0.1, -1.0, length))    # bore of the two ball bearings, simplified

    # ---- rotor
    shaft = cyl(c["shaft_d"] / 2.0, -shaft_free, length + p["rear_stub"])
    collar = cyl(p["collar_d"] / 2.0, -p["collar_t"], 0.0)
    ring_x0 = p["base_t"] + p["gap"]
    ring_x1 = ring_x0 + p["ring_len"]
    ring = cyl(radius, ring_x0, ring_x1).cut(cyl(radius - p["ring_wall"] - p["magnet_t"], ring_x0 - 0.1, ring_x1 + 0.1))
    rim_x1 = ring_x1 + p["cap_rim"]
    rim = cyl(radius, ring_x1, rim_x1).cut(cyl(radius - p["cap_wall"], ring_x1 - 0.1, rim_x1 - p["cap_wall"]))
    hub_r = p["cap_hub_d"] / 2.0
    cone_len = length - rim_x1
    cone = Part.makeCone(radius, hub_r, cone_len, V(rim_x1, 0, 0), X).cut(
        Part.makeCone(radius - p["cap_wall"], hub_r - 0.5, cone_len - p["cap_wall"], V(rim_x1 - 0.01, 0, 0), X))
    hub = cyl(hub_r, p["stator_x"][1] + 0.8, length)
    cap = rim.fuse([cone, hub])
    for k in range(3):                                                 # three windows of the spoked end cap
        angle = math.radians(60.0 + 120.0 * k)
        cap = cap.cut(cyl(p["window_d"] / 2.0, ring_x1 + 0.5, length + 1.0,
                          p["window_circle"] / 2.0 * math.cos(angle), p["window_circle"] / 2.0 * math.sin(angle)))
    cap = cap.fuse(hub)                                                # the windows do not cut the hub
    rotor = shaft.fuse([collar, ring, cap]).removeSplitter()
    return stator, rotor
