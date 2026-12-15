# FreeCAD macro: mass budget of the bird3 flapping mechanism (cad/bird3_flapping_mechanism.FCStd) from its CAD volumes
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/mechanism_masses.py").read())
#     summary = write_masses(App.getDocument("bird3_flapping_mechanism"))
#
# Writes cad/bird3_mechanism_masses.json, read by tools/make_bird3_airframes.py (fuselage mass, centre of mass, rocker
# and torsion-bar masses).  Every made part gets volume x density of its material; the hardware group
# (tools/freecad/build_mechanism_hardware.py) is weighed from its own Material property, ball bearings with a fill
# factor (they are modelled as solid rings); the motor is the catalogue mass at its CAD position.
import json

import FreeCAD as App

ROOT = "D:/vector/ornithopter-v4/ornithopter-v3"
DENSITY_G_CM3 = {"CFRP": 1.55, "PA66-GF30": 1.36, "7075": 2.81, "steel": 7.85, "silver steel": 7.85,
                 "Ti-6Al-4V": 4.43, "Al standoff": 2.7, "bearing steel": 7.8, "POM": 1.41, "PTFE": 2.2,
                 "PTFE-lined bronze": 7.0, "bronze": 6.6, "brass": 8.5}
BEARING_FILL = 0.7          # ball bearing mass / solid-ring mass (MF106ZZ: 0.9 g catalogue vs 1.27 g solid)
# Every part can be bought or made by a standard process (docs/mechanism_v3.md, "buy or make"): the gears and the
# spar sockets are no longer glass-filled nylon mouldings - a mould for three gears is not a way to build one bird.
#   output gears, idler gear   7075-T6, cut by wire EDM (or hobbed) with their D-bores
#   motor pinion               Maedler 260 012 00, brass module 0.3 z12, bore reamed to 2.0
#   spar sockets               7075-T6, milled
MADE_PARTS = {
    "OutputGearL": "7075", "OutputGearR": "7075", "Stage1Gear": "7075",
    "PinionShaft": "steel", "MotorPinion": "brass",
    "CrankL": "7075", "CrankR": "7075", "PushrodL": "7075", "PushrodR": "7075",
    "RockerL": "Ti-6Al-4V", "RockerR": "Ti-6Al-4V", "SparSocketL": "7075", "SparSocketR": "7075",
    "BulkheadRear": "CFRP", "BulkheadMid": "CFRP", "BulkheadFront": "CFRP",
    "StandoffRearMidL": "Al standoff", "StandoffRearMidR": "Al standoff",
    "StandoffMidFrontL": "Al standoff", "StandoffMidFrontR": "Al standoff",
    "TorsionBarStepL": "Ti-6Al-4V", "TorsionBarStepR": "Ti-6Al-4V", "BarAnchor": "7075",
}
GROUPS = {
    "gear train": ("OutputGear", "Stage1Gear", "PinionShaft", "MotorPinion", "HwShaftOutput", "HwGearClip",
                   "HwGearShim", "HwPinion", "HwStage1"),
    "crank-rocker": ("Crank", "Pushrod", "Rocker", "SparSocket", "HwCrank", "HwShaftJournal", "HwPushrod",
                     "HwLever", "HwRocker", "HwBarPinFront"),
    "frame": ("Bulkhead", "Standoff", "HwStandoff", "HwMotorScrew"),
    "springs": ("TorsionBarStep", "BarAnchor", "HwBarPinRear"),
}
MOTOR_G = 20.0              # Hacker A10-9L (97100009): 20 g, 21 x 25 mm, Kv 1700, shaft 2 mm
MOTOR_LABEL = "motor Hacker A10-9L (kv 1700, 21 x 25 mm, catalogue mass)"
ADHESIVE_G = 0.5            # retaining compound, epoxy, grease
PREVIOUS_TOTAL_G = 98.7     # iteration 4: moulded-nylon gears, a generic 18 g motor and the impossible z9 pinion


def _centroid(shape):
    solids = shape.Solids
    volume = sum(s.Volume for s in solids)
    c = App.Vector(0, 0, 0)
    for s in solids:
        c += s.CenterOfMass * (s.Volume / volume)
    return c, volume


def _group(name):
    for group, prefixes in GROUPS.items():
        if any(name.startswith(p) for p in prefixes):
            return group
    return "other"


def write_masses(doc, path=ROOT + "/cad/bird3_mechanism_masses.json"):
    rows = []
    for name, material in MADE_PARTS.items():
        obj = doc.getObject(name)
        com, volume = _centroid(obj.Shape)
        mass = volume * DENSITY_G_CM3[material] / 1000.0
        rows.append({"part": name, "material": material, "volume_mm3": round(volume, 1), "mass_g": round(mass, 3),
                     "com_mm": [round(v, 2) for v in com], "group": _group(name)})
    for obj in doc.getObject("Hardware").Group:
        material = obj.Material
        com, volume = _centroid(obj.Shape)
        fill = BEARING_FILL if material == "bearing steel" else 1.0
        mass = volume * DENSITY_G_CM3[material] / 1000.0 * fill
        rows.append({"part": obj.Name, "label": obj.Label, "material": material, "volume_mm3": round(volume, 1),
                     "mass_g": round(mass, 3), "com_mm": [round(v, 2) for v in com], "group": _group(obj.Name)})
    params = doc.getObject("Params")                       # catalogue mass at the centre of the 21 x 25 mm envelope
    motor_len = params.get("motor_len")
    motor_com = doc.getObject("Motor").Placement.Base + App.Vector(float(getattr(motor_len, "Value", motor_len)) / 2.0, 0, 0)
    rows.append({"part": MOTOR_LABEL, "material": "bought", "volume_mm3": 0.0,
                 "mass_g": MOTOR_G, "com_mm": [round(v, 2) for v in motor_com], "group": "bought (motor, adhesive)"})
    rows.append({"part": "retaining compound, epoxy, grease", "material": "bought", "volume_mm3": 0.0,
                 "mass_g": ADHESIVE_G, "com_mm": [0.0, 0.0, 8.0], "group": "bought (motor, adhesive)"})
    total = sum(r["mass_g"] for r in rows)
    com = App.Vector(0, 0, 0)
    for r in rows:
        com += App.Vector(*r["com_mm"]) * (r["mass_g"] / total)
    groups = {}
    for r in rows:
        groups[r["group"]] = round(groups.get(r["group"], 0.0) + r["mass_g"], 2)
    summary = {
        "design": "bird3 concept A iteration 5: bought motor (Hacker A10-9L) and stock brass pinion (m0.3 z12), "
                  "wire-EDM 7075 gears (z71, 2 x z34), flanged bearings, built-up D-flat cranks, E-clips, DU-bushed "
                  "rod eyes on dowel pins, dog-bone Ti torsion bars; no gearbox enclosure (open frame kit)",
        "source": "tools/freecad/mechanism_masses.py on cad/bird3_flapping_mechanism.FCStd at crank angle "
                  f"{doc.getObject('Params').get('crank_angle')}",
        "groups_g": groups, "total_g": round(total, 2), "total_without_enclosure_g": round(total, 2),
        "mass_centre_mm_mechanism_frame": [round(v, 2) for v in com],
        "density_g_cm3": DENSITY_G_CM3, "bearing_fill_factor": BEARING_FILL,
        "previous_iteration_total_without_enclosure_g": PREVIOUS_TOTAL_G,
        "parts": rows,
    }
    with open(path, "w") as handle:
        json.dump(summary, handle, indent=1)
    return summary
