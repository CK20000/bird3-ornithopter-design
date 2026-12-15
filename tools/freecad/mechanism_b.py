# FreeCAD macro: checks and mass budget of concept B (cad/bird3b_inplane_mechanism.FCStd)
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/mechanism_b.py").read())
#     doc = App.getDocument("bird3b_inplane_mechanism")
#     build_motor_b(doc)                   # the motor as the bought part (tools/freecad/hacker_a10.py)
#     collisions(doc, 0.0)                 # one crank angle per call (a recompute and ~200 boolean commons)
#     write_masses_b(doc)                  # -> cad/bird3b_mechanism_masses.json (read by tools/make_bird3_airframes.py)
#
# Concept B is a concept model: its bearings, rod ends and fasteners are catalogue masses at their positions, not
# CAD parts (concept A has all of them: tools/freecad/build_mechanism_hardware.py).  The gear train and the motor are
# real parts since iteration 4: Hacker A10-9L, Maedler module 0.3 pinion z12, wire-EDM 7075 gears.
import json

import FreeCAD as App

ROOT = "D:/vector/ornithopter-v4/ornithopter-v3"
DENSITY_B = {"CFRP": 1.55, "7075": 2.81, "steel": 7.85, "Ti-6Al-4V": 4.43, "brass": 8.5, "PETG": 1.27}
MATERIAL_B = {
    "OutputGear": "7075", "Intermediate": "steel", "Stage1Gear": "7075", "MotorPinion": "brass",
    "Crankshaft": "7075 + steel crank pin", "PushrodL": "CFRP", "PushrodR": "CFRP",
    "RockerL": "Ti-6Al-4V", "RockerR": "Ti-6Al-4V", "SparSocketL": "7075", "SparSocketR": "7075",
    "SidePlateL": "CFRP", "SidePlateR": "CFRP", "ShoulderFrameRear": "CFRP", "ShoulderFrameFront": "CFRP",
    "Enclosure": "PETG", "TorsionBarL": "Ti-6Al-4V", "TorsionBarR": "Ti-6Al-4V", "BarAnchor": "7075",
}
CRANK_PIN_STEEL_FRACTION = 0.2      # share of the crankshaft volume that is the 4 mm steel crank pin
MOTOR_B_G = 20.0                    # Hacker A10-9L (97100009)
MOTOR_B_LABEL = "motor Hacker A10-9L (kv 1700, 21 x 25 mm, catalogue mass)"
# catalogue items that are not modelled: (label, mass [g], position in the mechanism frame [mm])
BOUGHT_B = [
    ("M3 rod ends, steel, PTFE liner x4", 4.8, (0.0, 0.0, 13.0)),
    ("695ZZ crank bearings x2 (5x13x4)", 4.4, (0.0, 0.0, 0.0)),
    ("MR63ZZ intermediate bearings x2", 0.6, None),          # at the idler shaft
    ("MR106ZZ rocker bearings x4", 3.4, (0.0, 0.0, 26.0)),
    ("pins, screws, adhesive", 2.0, (0.0, 0.0, 10.0)),
]
PREVIOUS_B_TOTAL_G = 88.21          # iteration 3: nylon gears, 18 g catalogue motor, module 0.4 z9 pinion
# pairs that touch by design (shaft in bore, gear on shaft, bar in socket): a common volume below this is noise
TOUCH_NOISE_MM3 = 0.05


def _number(value):
    return float(value.Value) if hasattr(value, "Value") else float(value)


def build_motor_b(doc):
    """Motor of concept B as the bought part: Hacker A10-9L, base on the inner face of side plate L, shaft through
    the plate to the pinion.  Stator "Motor" and rotor "MotorRotor" (it turns with Kin.pinion_angle); the shapes are
    built for the current Params.motor_bolt_angle and Params.motor_shaft_free - re-run after changing those."""
    if "hacker_a10_shapes" not in globals():
        exec(open(ROOT + "/tools/freecad/hacker_a10.py", encoding="utf-8").read(), globals())
    params = doc.getObject("Params")
    bolt = _number(params.get("motor_bolt_angle"))
    stator, rotor = hacker_a10_shapes(shaft_free=_number(params.get("motor_shaft_free")), cable_angle_deg=90.0 - bolt)
    import Part
    origin = App.Vector(0, 0, 0)
    stator.rotate(origin, App.Vector(1, 0, 0), bolt)                    # threads onto the two holes of the plate
    for shape in (stator, rotor):
        shape.rotate(origin, App.Vector(0, 0, 1), -90.0)               # motor axis from the plate towards -y
    # rotate() only moves the location of a shape, and the object's own Placement would replace it: keep the
    # turned solids inside compounds, whose location the Placement expression then drives
    stator, rotor = Part.makeCompound([stator]), Part.makeCompound([rotor])
    for name in ("Motor", "MotorShaft", "MotorRotor"):
        if doc.getObject(name) is not None:
            doc.removeObject(name)
    face = "vector(Params.motor_x; Params.plate_y; Params.motor_z)"
    catalogue = "Hacker A10-9L, part 97100009 (kv 1700, 20 g, 21 x 25 mm, shaft 2 mm)"
    made = []
    for name, shape, label, notes, rotation, colour in (
            ("Motor", stator, "Motor Hacker A10-9L, stator (base with 2 x M2 on 14 mm, winding, cable)",
             "base on the inner face of side plate L, two M2 x 4 through the plate",
             "rotation(vector(0; 0; 1); 0 deg)", (0.12, 0.12, 0.13)),
            ("MotorRotor", rotor, "Motor Hacker A10-9L, rotor (shaft, flux ring, end cap)",
             "shaft cut from 11 to 7.5 mm in front of the mounting face; carries the pinion; the rear stub passes "
             "through the 7 mm hole of side plate R", "rotation(vector(0; -1; 0); Kin.pinion_angle)", (0.55, 0.2, 0.6))):
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shape
        obj.Label = label
        for prop, value in (("Material", "bought"), ("Process", "buy"), ("Supplier_or_stock", catalogue), ("Notes", notes)):
            obj.addProperty("App::PropertyString", prop, "Manufacturing")
            setattr(obj, prop, value)
        obj.setExpression("Placement", f"placement({face}; {rotation})")
        if App.GuiUp:
            obj.ViewObject.ShapeColor = colour
        made.append(obj)
    doc.recompute()
    return made


def _solids(doc):
    parts = []
    for obj in doc.Objects:
        if obj.Name in MATERIAL_B or obj.Name in ("Motor", "MotorRotor") or obj.Name.startswith("RodEnd"):
            if obj.Shape.Solids:
                parts.append(obj)
    return parts


def collisions(doc, crank_angle_deg, skip=("Enclosure",)):
    """Common volume of every pair of parts at one crank angle; returns the pairs above the noise level."""
    sheet = doc.getObject("Params")
    for row in range(1, 200):
        if sheet.getContents("A%d" % row).lstrip("'") == "crank_angle":
            sheet.set("B%d" % row, "=%.6f deg" % crank_angle_deg)
            break
    doc.recompute()
    parts = [p for p in _solids(doc) if p.Name not in skip]
    found = []
    for i, first in enumerate(parts):
        box = first.Shape.BoundBox
        for second in parts[i + 1:]:
            if not box.intersect(second.Shape.BoundBox):
                continue
            volume = first.Shape.common(second.Shape).Volume
            if volume > TOUCH_NOISE_MM3:
                found.append((first.Name, second.Name, round(volume, 3)))
    return found


def write_masses_b(doc, path=ROOT + "/cad/bird3b_mechanism_masses.json"):
    kin = doc.getObject("Kin")
    sheet = doc.getObject("Params")
    rows = []
    for name, material in MATERIAL_B.items():
        shape = doc.getObject(name).Shape
        volume = shape.Volume
        if name == "Crankshaft":
            density = (1.0 - CRANK_PIN_STEEL_FRACTION) * DENSITY_B["7075"] + CRANK_PIN_STEEL_FRACTION * DENSITY_B["steel"]
        else:
            density = DENSITY_B[material]
        centre = App.Vector(0, 0, 0)
        for solid in shape.Solids:
            centre += solid.CenterOfMass * (solid.Volume / volume)
        rows.append({"part": name, "material": material, "volume_mm3": round(volume, 1),
                     "mass_g": round(volume * density / 1000.0, 3), "com_mm": [round(v, 2) for v in centre]})
    motor = doc.getObject("Motor").Placement.Base - App.Vector(0, _number(sheet.get("motor_len")) / 2.0, 0)   # envelope centre
    rows.append({"part": MOTOR_B_LABEL, "material": "bought", "volume_mm3": 0.0, "mass_g": MOTOR_B_G,
                 "com_mm": [round(v, 2) for v in motor]})
    idler = (float(kin.get("idler_x")), 0.0, float(kin.get("idler_z")))
    for label, mass, position in BOUGHT_B:
        rows.append({"part": label, "material": "bought", "volume_mm3": 0.0, "mass_g": mass,
                     "com_mm": [round(v, 2) for v in (position or idler)]})
    total = sum(r["mass_g"] for r in rows)
    enclosure = next(r["mass_g"] for r in rows if r["part"] == "Enclosure")
    centre = App.Vector(0, 0, 0)
    for r in rows:
        centre += App.Vector(*r["com_mm"]) * (r["mass_g"] / total)
    summary = {
        "design": "bird3b concept B iteration 4 (bought motor Hacker A10-9L, stock brass pinion m0.3 z12, wire-EDM 7075 "
                  "gears z80 and z36, steel pinion shaft m0.6 z10; Ti-6Al-4V rockers, 5 mm spar, 695ZZ crank bearings)",
        "source": "tools/freecad/mechanism_b.py on cad/bird3b_inplane_mechanism.FCStd at crank angle "
                  f"{sheet.get('crank_angle')}",
        "gear_ratio": round(float(kin.get("gear_ratio")), 4),
        "parts": rows, "total_g": round(total, 2), "total_without_enclosure_g": round(total - enclosure, 2),
        "mass_centre_mm_mechanism_frame": [round(v, 2) for v in centre],
        "motor_centre_mm_mechanism_frame": [round(v, 2) for v in motor],
        "density_g_cm3": DENSITY_B, "previous_iteration_total_without_enclosure_g": PREVIOUS_B_TOTAL_G,
    }
    with open(path, "w") as handle:
        json.dump(summary, handle, indent=1)
    return summary
