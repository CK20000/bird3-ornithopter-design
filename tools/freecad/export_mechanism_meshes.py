# FreeCAD macro: clearance meshes of the bird3 flapping mechanism for tools/clearance_check.py
#
#     exec(open(r"D:/vector/ornithopter-v4/ornithopter-v3/tools/freecad/export_mechanism_meshes.py").read())
#     export_mechanism_meshes(App.getDocument("bird3_flapping_mechanism"), App.getDocument("bird3_airframe"))
#
# Each pose needs a recompute of the mechanism (~10 s), so the sweep can be split over several calls:
#     export_mechanism_meshes(mech, airframe, angles=range(0, 120, 5))                 # clears, statics, first third
#     export_mechanism_meshes(mech, airframe, angles=range(120, 240, 5), fresh=False)
#     export_mechanism_meshes(mech, airframe, angles=range(240, 360, 5), fresh=False)  # writes wing_angles.npz
#
# Writes, in the airframe (layout) frame = mechanism frame + MechanismA3.Placement:
#     build/clearance/static_<part>.npz          static mechanism parts and static hardware (bearings, clips, ...)
#     build/clearance/moving_<crank>_<part>.npz  moving parts and moving hardware at every crank angle (5 deg steps)
#     build/clearance/wing_angles.npz            wing angle (Kin.wing) at each crank angle
# The crank angle (Params.crank_angle) is restored afterwards.  The frame kit, wings and components are exported
# by tools/freecad/check_kit.py (export_kit).
import os

import FreeCAD as App

ROOT = "D:/vector/ornithopter-v4/ornithopter-v3"
MOVING = ("CrankL", "CrankR", "MotorPinion", "OutputGearL", "OutputGearR", "PinionShaft", "PushrodL", "PushrodR",
          "RockerL", "RockerR", "SparSocketL", "SparSocketR", "Stage1Gear",
          "HwShaftJournalL", "HwShaftJournalR", "HwShaftOutputL", "HwShaftOutputR", "HwCrankPinL", "HwCrankPinR",
          "HwPushrodBushCrankL", "HwPushrodBushCrankR", "HwPushrodBushLeverL", "HwPushrodBushLeverR",
          "HwLeverPinL", "HwLeverPinR")
STATIC = ("BarAnchor", "BulkheadFront", "BulkheadMid", "BulkheadRear", "Motor", "MotorRotor",
          "StandoffMidFrontL", "StandoffMidFrontR", "StandoffRearMidL", "StandoffRearMidR",
          "TorsionBarStepL", "TorsionBarStepR")
STATIC_HARDWARE_PREFIXES = ("HwRockerBearing", "HwRockerSpacer", "HwCrankBearing", "HwCrankClip", "HwCrankSpacer",
                            "HwGearClip", "HwGearShim", "HwPinion", "HwStage1", "HwMotorScrew", "HwStandoffStud",
                            "HwBarPinRear")
RETIRED = ("OutputShaftL", "OutputShaftR", "TorsionBarL", "TorsionBarR", "MotorShaft")


def _save(path, shape, offset, tolerance):
    import numpy as np
    shape = shape.copy()
    shape.Placement = offset.multiply(shape.Placement)
    points, facets = shape.tessellate(tolerance)
    np.savez_compressed(path, points=np.array([[p.x, p.y, p.z] for p in points], np.float32),
                        facets=np.array(facets, np.int32))


def export_mechanism_meshes(mech, airframe, angles=range(0, 360, 5), tolerance=0.05, fresh=True):
    import numpy as np
    out = ROOT + "/build/clearance"
    os.makedirs(out, exist_ok=True)
    offset = airframe.getObject("MechanismA3").Placement
    params, kin = mech.getObject("Params"), mech.getObject("Kin")
    original = params.get("crank_angle")
    static = list(STATIC) + [o.Name for o in mech.getObject("Hardware").Group if o.Name.startswith(STATIC_HARDWARE_PREFIXES)]
    if fresh:
        for name in os.listdir(out):
            if name.startswith("moving_") or name == "wing_angles_partial.npz" or \
                    (name.startswith("static_") and (name[7:-4] in STATIC + RETIRED or name.startswith("static_Hw"))):
                os.remove(os.path.join(out, name))
        for name in static:
            _save(f"{out}/static_{name}.npz", mech.getObject(name).Shape, offset, tolerance)
    partial = f"{out}/wing_angles_partial.npz"
    cranks, wings = [], []
    if not fresh and os.path.exists(partial):
        with np.load(partial) as data:
            cranks, wings = list(data["crank"]), list(data["wing"])
    try:
        for angle in angles:
            params.set("crank_angle", f"{angle} deg")
            mech.recompute()
            cranks.append(float(angle))
            wing = kin.get("wing")
            wings.append(float(wing.Value) if hasattr(wing, "Value") else float(wing))
            for name in MOVING:
                _save(f"{out}/moving_{angle}_{name}.npz", mech.getObject(name).Shape, offset, tolerance)
    finally:
        params.set("crank_angle", str(original))
        mech.recompute()
    order = np.argsort(cranks)
    np.savez_compressed(partial, crank=np.array(cranks)[order], wing=np.array(wings)[order])
    complete = len(set(int(c) for c in cranks)) * 5 >= 360
    if complete:
        np.savez_compressed(f"{out}/wing_angles.npz", crank=np.array(cranks)[order], wing=np.array(wings)[order])
        os.remove(partial)
    return {"static": len(static), "moving": len(MOVING), "angles": len(cranks), "complete": complete,
            "wing_range_deg": [round(min(wings), 2), round(max(wings), 2)]}


def refresh_rockers(mech, airframe, names=("RockerL", "RockerR", "SparSocketL", "SparSocketR"), tolerance=0.05):
    """Fast refresh of the parts that turn rigidly about a wing hinge axis (rockers, spar sockets) after a change
    of their shape: the current shape is turned by the wing angle of wing_angles.npz (no recompute per pose)."""
    import numpy as np
    out = ROOT + "/build/clearance"
    with np.load(f"{out}/wing_angles.npz") as data:
        cranks, wings = data["crank"].astype(int), data["wing"].astype(float)
    offset = airframe.getObject("MechanismA3").Placement
    wing_now = mech.getObject("Kin").get("wing")
    wing_now = float(wing_now.Value) if hasattr(wing_now, "Value") else float(wing_now)
    for name in names:
        obj = mech.getObject(name)
        sign = -1.0 if name.endswith("R") else 1.0          # the right side turns with -Kin.wing
        centre = obj.Placement.Base
        for crank, wing in zip(cranks, wings):
            turn = App.Placement(App.Vector(0, 0, 0), App.Rotation(App.Vector(1, 0, 0), sign * (wing - wing_now)), centre)
            shape = obj.Shape.copy()
            shape.Placement = turn.multiply(shape.Placement)
            _save(f"{out}/moving_{crank}_{name}.npz", shape, offset, tolerance)
    return {"parts": len(names), "poses": len(cranks)}
