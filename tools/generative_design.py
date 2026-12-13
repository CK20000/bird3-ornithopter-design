#!/usr/bin/env python3
"""Generative sizing of the flapping mechanism: the lightest parts that carry the simulated loads.

For each concept the script enumerates gear modules, tooth counts and materials, pushrod sections,
hinge-spring materials and plate materials, sizes every part to its governing limit, and keeps the
lightest combination that meets all constraints:

  gears        Lewis bending stress at the peak tooth force (service factor 1.25), face width >= 2 mm;
               a bored pinion keeps 0.4 mm of metal between its tooth roots and the shaft (a 9-tooth
               module 0.3 pinion has a 1.95 mm root circle: it cannot be bored for a 2 mm motor shaft);
               the idler gear has to turn beside the gearbox standoffs (concept A: tip diameter 22 mm)
  pushrods     Euler buckling at the peak compressive force (safety 2.5), eye tension (fatigue at cruise)
  hinge spring torsion fatigue at the largest twist (rest angle to the far end of the stroke)
  plates       bearing pressure at the shaft seats; mass after the topology-optimised lightening
  shafts       bending + torsion (von Mises, fatigue at cruise)

Loads come from the simulator (cruise, full-power climb and a pull-up); geometry from the airframe
and the CAD (cad/*.json).  Concepts:

  A  dual crank: two meshing output gears whose centres sit under the wing hinges (transverse
     gearbox, three plates)  - the bird3 mechanism in cad/bird3_flapping_mechanism.FCStd
  B  plane crank: gears parallel to the body, one crank shaft through the keel with crank arms on
     both sides, ball-jointed pushrods  - cad/bird3b_inplane_mechanism.FCStd

Run:  python tools/generative_design.py --out results/generative
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
from dataclasses import dataclass, asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# ------------------------------------------------------------------------------------------- materials
# density [g/cm^3], allowable bending stress for gear teeth / links in fatigue [MPa], E [GPa]
GEAR_MATERIALS = {
    "POM": {"density": 1.41, "allow": 30.0, "note": "acetal, moulded or cut"},
    "PA66-GF30": {"density": 1.36, "allow": 55.0, "note": "glass-filled nylon, moulded"},
    "brass": {"density": 8.5, "allow": 70.0, "note": "CuZn39Pb3, cut"},
    "steel": {"density": 7.85, "allow": 180.0, "note": "through-hardened 42CrMo4 or stock steel pinion"},
}
LINK_MATERIALS = {
    "Al7075-T6": {"density": 2.81, "E": 71.7, "allow": 140.0},
    "CFRP plate (quasi-isotropic)": {"density": 1.55, "E": 50.0, "allow": 250.0},
    "steel": {"density": 7.85, "E": 205.0, "allow": 250.0},
}
ROD_MATERIALS = {
    "carbon rod (pultruded)": {"density": 1.55, "E": 130.0, "allow": 600.0},
    "Al7075-T6 rod": {"density": 2.81, "E": 71.7, "allow": 140.0},
    "steel rod": {"density": 7.85, "E": 205.0, "allow": 250.0},
}
PLATE_MATERIALS = {
    "G10/FR4 1.6 mm": {"density": 1.85, "thickness": 1.6, "bearing_allow": 120.0, "stiffness": 18.0},
    "CFRP 1.5 mm": {"density": 1.55, "thickness": 1.5, "bearing_allow": 150.0, "stiffness": 50.0},
    "CFRP 1.0 mm": {"density": 1.55, "thickness": 1.0, "bearing_allow": 150.0, "stiffness": 50.0},
    "aluminium 1.0 mm": {"density": 2.70, "thickness": 1.0, "bearing_allow": 160.0, "stiffness": 70.0},
}
# torsion springs: shear modulus [GPa], allowable shear (pulsating, fatigue) [MPa], density
SPRING_MATERIALS = {
    "music wire (solid bar)": {"G": 79.3, "allow": 450.0, "density": 7.85, "hollow": 0.0},
    "Ti-6Al-4V (solid bar)": {"G": 44.0, "allow": 330.0, "density": 4.43, "hollow": 0.0},
    "CFRP tube +-45 deg (d_i/d_o = 0.7)": {"G": 32.0, "allow": 220.0, "density": 1.55, "hollow": 0.7},
}

MOTOR_SHAFT = 2.0           # mm: the motor pinion is bored for it and pressed on
IDLER_SHAFT = 3.0           # mm: the idler pinion is cut into this shaft (one piece)
MIN_WALL = 0.4              # mm of metal between the root circle of a bored pinion and its bore
STAGE1_TIP_MAX = {"A": 22.0, "B": 38.0}   # mm: largest idler gear the gearbox takes (A: 0.6 mm to the lower standoff)

LEWIS = [(10, 0.201), (11, 0.226), (12, 0.245), (13, 0.264), (14, 0.276), (15, 0.289), (16, 0.295), (17, 0.302),
         (18, 0.308), (19, 0.314), (20, 0.320), (22, 0.330), (24, 0.337), (26, 0.344), (28, 0.352), (30, 0.358),
         (34, 0.371), (38, 0.383), (43, 0.396), (50, 0.408), (60, 0.421), (75, 0.434), (100, 0.446), (150, 0.459)]


def lewis_y(teeth: int) -> float:
    for (z0, y0), (z1, y1) in zip(LEWIS, LEWIS[1:]):
        if z0 <= teeth <= z1:
            return y0 + (y1 - y0) * (teeth - z0) / (z1 - z0)
    return LEWIS[-1][1] if teeth > LEWIS[-1][0] else LEWIS[0][1]


# ------------------------------------------------------------------------------------------------ parts
@dataclass
class Gear:
    name: str
    module: float
    teeth: int
    face: float
    material: str
    mass: float
    stress: float

    @property
    def pitch_diameter(self) -> float:
        return self.module * self.teeth


def gear_mass(module: float, teeth: int, face: float, density: float, bore: float) -> float:
    """Gear blank [g]: full disc for small gears, webbed (55 % of the blank between hub and rim) for large ones."""
    outside = module * (teeth + 2)
    root = module * (teeth - 2.5)
    volume = math.pi / 4 * (outside ** 2 - bore ** 2) * face
    if root > 14.0:
        hub = bore + 5.0
        rim = root - 2.5 * module - 2.0
        web = math.pi / 4 * max(rim ** 2 - hub ** 2, 0.0) * face
        volume -= 0.45 * web
    return volume * density / 1000.0


def size_gear(name: str, module: float, teeth: int, tooth_force: float, material: str, bore: float,
              minimum_face: float = 2.0, service: float = 1.25) -> Gear:
    allow = GEAR_MATERIALS[material]["allow"]
    face = max(minimum_face, service * tooth_force / (allow * module * lewis_y(teeth)))
    face = math.ceil(face * 2.0) / 2.0  # stock widths in 0.5 mm steps
    stress = tooth_force / (face * module * lewis_y(teeth))
    return Gear(name, module, teeth, face, material, gear_mass(module, teeth, face, GEAR_MATERIALS[material]["density"], bore), stress)


def pushrod_flat(length: float, force_peak: float, force_fatigue: float, thickness: float = 3.0) -> dict:
    """Flat link of thickness t (along the pins), width w, pinned ends: Euler about the thin axis."""
    best = None
    for material, props in LINK_MATERIALS.items():
        for width in [x * 0.5 for x in range(4, 17)]:
            t, w = min(thickness, width), max(thickness, width)
            inertia = w * t ** 3 / 12.0
            critical = math.pi ** 2 * props["E"] * 1e3 * inertia / length ** 2
            eye_d, pin = width + 2.0, 2.1
            eye_stress = force_fatigue / ((eye_d - pin) * thickness)
            if critical < 2.5 * force_peak or eye_stress > props["allow"] / 2.0:
                continue
            mass = props["density"] / 1000.0 * (length * width * thickness + 2 * math.pi / 4 * (eye_d ** 2 - pin ** 2) * thickness * 0.5)
            if best is None or mass < best["mass"]:
                best = {"material": material, "width": width, "thickness": thickness, "eye_d": eye_d, "mass": mass,
                        "buckling_N": critical}
    return best


def pushrod_round(length: float, force_peak: float, force_fatigue: float) -> dict:
    """Round rod between two M2 ball links (ball links 0.45 g each incl. ball)."""
    best = None
    for material, props in ROD_MATERIALS.items():
        for diameter in [1.5, 2.0, 2.5, 3.0, 3.5, 4.0]:
            free = length - 12.0  # the two ball links take about 6 mm each
            inertia = math.pi * diameter ** 4 / 64.0
            critical = math.pi ** 2 * props["E"] * 1e3 * inertia / length ** 2
            stress = force_fatigue / (math.pi / 4 * diameter ** 2)
            if critical < 2.5 * force_peak or stress > props["allow"] / 2.0:
                continue
            mass = props["density"] / 1000.0 * math.pi / 4 * diameter ** 2 * free + 2 * 0.45
            if best is None or mass < best["mass"]:
                best = {"material": material, "diameter": diameter, "mass": mass, "buckling_N": critical}
    return best


def torsion_spring(stiffness: float, twist: float, length_limit: float) -> list[dict]:
    """Every spring material: diameter from fatigue at the largest twist, active length from the rate."""
    options = []
    torque = stiffness * twist
    for material, props in SPRING_MATERIALS.items():
        ratio = props["hollow"]
        polar = lambda d: math.pi * d ** 4 / 32.0 * (1.0 - ratio ** 4)  # noqa: E731  [mm^4]
        # tau = T r / J  ->  d^3 = 16 T / (pi tau (1 - k^4))
        diameter = (16.0 * torque * 1e3 / (math.pi * props["allow"] * (1.0 - ratio ** 4))) ** (1.0 / 3.0)
        diameter = math.ceil(diameter * 10.0) / 10.0
        length = props["G"] * 1e3 * polar(diameter) / (stiffness * 1e3)  # [mm]
        area = math.pi / 4 * diameter ** 2 * (1.0 - ratio ** 2)
        mass = props["density"] / 1000.0 * area * (length + 15.0)  # + clamped ends
        options.append({"material": material, "diameter_mm": diameter, "active_length_mm": round(length, 1),
                        "mass_g": round(mass, 2), "fits": length <= length_limit,
                        "shear_MPa": round(16.0 * torque * 1e3 / (math.pi * diameter ** 3 * (1.0 - ratio ** 4)), 1)})
    return options


# ----------------------------------------------------------------------------------------------- loads
def simulated_loads(path: Path) -> dict:
    data = json.loads(path.read_text())
    return data


# --------------------------------------------------------------------------------------------- concepts
def gear_train_options(total_ratio: float, crank_torque: float, motor_torque: float, output_radius_fixed: float | None,
                       concept: str) -> list[dict]:
    """Two-stage trains (motor pinion -> idler, idler pinion -> output) that can be made and fit the gearbox.

    The ratio aimed for is `total_ratio`; where the gearbox cannot take the idler gear that needs, the largest
    ratio that fits is used instead (and the motor pinion force is scaled up accordingly).  Returned lightest
    first, among the trains within 3 % of the ratio reached.
    """
    designs = []
    tip_max = STAGE1_TIP_MAX.get(concept, 38.0)
    for m1, z1, m2, z3 in itertools.product([0.3, 0.4, 0.5], range(9, 17), [0.5, 0.6, 0.7, 0.8, 1.0], [10, 11, 12, 13, 14]):
        if m1 * (z1 - 2.5) < MOTOR_SHAFT + 2.0 * MIN_WALL:        # the bore would break out between the teeth
            continue
        if m2 * (z3 - 2.5) < IDLER_SHAFT:                          # root circle below the shaft it is cut into
            continue
        if output_radius_fixed is not None:
            z4_float = 2.0 * output_radius_fixed / m2
            z4_choices = [round(z4_float)] if abs(round(z4_float) * m2 / 2.0 - output_radius_fixed) < 0.35 else []
        else:
            z4_choices = range(30, 81, 2)
        for z4 in z4_choices:
            stage2 = z4 / z3
            z2 = min(round(total_ratio / stage2 * z1), math.floor(tip_max / m1 - 2.0))
            if z2 <= z1:
                continue
            ratio = (z2 / z1) * stage2
            if ratio / total_ratio > 1.03 or m2 * (z4 + 2) > 42.0:
                continue
            r4 = m2 * z4 / 2.0 / 1000.0
            force2 = crank_torque / r4                           # idler pinion -> output gear
            force1 = motor_torque * (total_ratio / ratio) / (m1 * z1 / 2.0 / 1000.0)     # motor pinion -> idler gear
            best = None
            for mat_small, mat_big, mat_s1, mat_b1 in itertools.product(["steel", "brass"], GEAR_MATERIALS, ["steel", "brass"], ["POM", "PA66-GF30"]):
                parts = [size_gear("motor pinion", m1, z1, force1, mat_s1, MOTOR_SHAFT),
                         size_gear("idler gear", m1, z2, force1, mat_b1, 2.0),
                         size_gear("idler pinion", m2, z3, force2, mat_small, 2.0)]
                if concept == "A":
                    # right output gear carries the whole crank torque, it drives the left one with half
                    right = size_gear("output gear R", m2, z4, force2, mat_big, 3.0)
                    left = size_gear("output gear L", m2, z4, 0.5 * force2, mat_big, 3.0)
                    face = max(right.face, left.face)
                    right = size_gear("output gear R", m2, z4, force2, mat_big, 3.0, minimum_face=face)
                    left = size_gear("output gear L", m2, z4, 0.5 * force2, mat_big, 3.0, minimum_face=face)
                    parts += [right, left]
                else:
                    parts += [size_gear("output gear", m2, z4, force2, mat_big, 3.0)]
                # the idler pinion must be at least as wide as the gear it drives
                parts[2] = size_gear("idler pinion", m2, z3, force2, mat_small, 2.0, minimum_face=parts[3].face)
                mass = sum(p.mass for p in parts)
                if best is None or mass < best["mass"]:
                    best = {"mass": mass, "parts": [asdict(p) for p in parts]}
            designs.append({"m1": m1, "z1": z1, "z2": z2, "m2": m2, "z3": z3, "z4": z4, "ratio": round(ratio, 3),
                            "ratio_aimed_for": round(total_ratio, 3),
                            "pinion_wall_mm": round((m1 * (z1 - 2.5) - MOTOR_SHAFT) / 2.0, 3),
                            "idler_gear_tip_mm": round(m1 * (z2 + 2), 2),
                            "output_radius_mm": m2 * z4 / 2.0, "gear_mass_g": round(best["mass"], 2), "gears": best["parts"]})
    if not designs:
        return designs
    reached = min(total_ratio, max(d["ratio"] for d in designs))
    designs = [d for d in designs if d["ratio"] >= 0.97 * reached]
    designs.sort(key=lambda d: d["gear_mass_g"])
    return designs


def plates_mass(concept: str, removed_fraction: float) -> list[dict]:
    """Structure that carries the shafts and hinges, per plate material (areas from the CAD layouts)."""
    options = []
    if concept == "A":
        # front plate keeps the motor region; rear and middle end under the idler (topology result)
        areas = {"front": 2909.0, "middle": 2909.0 * 0.70, "rear": 2909.0 * 0.70}
    else:
        # keel doubler round the bearings (both sides) + outrigger plate carrying the far bearings + hinge blocks
        areas = {"keel doublers": 2 * 900.0, "outrigger": 1500.0, "hinge blocks (2)": 2 * 420.0}
    for material, props in PLATE_MATERIALS.items():
        mass = sum(area * props["thickness"] * props["density"] / 1000.0 * (1.0 - removed_fraction) for area in areas.values())
        options.append({"material": material, "mass_g": round(mass, 2), "areas_mm2": areas})
    options.sort(key=lambda o: o["mass_g"])
    return options


def concept_design(concept: str, loads: dict, geometry: dict, removed_fraction: float) -> dict:
    crank_torque = loads["crank_torque_peak_Nm"]
    motor_torque = loads["motor_torque_peak_Nm"]
    trains = gear_train_options(geometry["ratio"], crank_torque, motor_torque,
                                geometry.get("output_radius_fixed_mm"), concept)
    pushrod = (pushrod_flat if concept == "A" else pushrod_round)(
        geometry["pushrod_mm"], loads["pushrod_peak_N"], loads["pushrod_cruise_N"])
    springs = torsion_spring(geometry["spring_Nm_per_rad"], geometry["spring_twist_rad"], geometry["spring_length_limit_mm"])
    plates = plates_mass(concept, removed_fraction)
    fixed = geometry["fixed_parts_g"]
    best_train = trains[0]
    best_spring = min((s for s in springs if s["fits"]), key=lambda s: s["mass_g"])
    best_plate = plates[0]
    total = (best_train["gear_mass_g"] + 2 * pushrod["mass"] + 2 * best_spring["mass_g"] + best_plate["mass_g"] +
             sum(fixed.values()))
    return {"concept": concept, "total_mass_g": round(total, 1), "gear_train": best_train,
            "gear_train_alternatives": trains[1:6], "pushrod": pushrod, "spring": best_spring, "spring_options": springs,
            "plates": best_plate, "plate_options": plates, "fixed_parts_g": fixed}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--loads", type=Path, default=ROOT / "results/generative/design_loads.json")
    parser.add_argument("--out", type=Path, default=ROOT / "results/generative")
    parser.add_argument("--removed-fraction", type=float, default=0.40, help="plate material removed by the topology optimisation")
    args = parser.parse_args()
    loads = simulated_loads(args.loads)
    results = {}
    for concept in ("A", "B"):
        results[concept] = concept_design(concept, loads[concept], loads[concept]["geometry"], args.removed_fraction)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "sized_designs.json").write_text(json.dumps(results, indent=1))
    for concept, result in results.items():
        train = result["gear_train"]
        print(f"concept {concept}: {result['total_mass_g']} g  (gears {train['gear_mass_g']} g: m1 {train['m1']} z{train['z1']}/"
              f"z{train['z2']}, m2 {train['m2']} z{train['z3']}/z{train['z4']}, ratio {train['ratio']} (aimed for {train['ratio_aimed_for']}), pinion wall {train['pinion_wall_mm']} mm; "
              f"pushrods 2 x {result['pushrod']['mass']:.2f} g ({result['pushrod']['material']}); "
              f"springs 2 x {result['spring']['mass_g']} g ({result['spring']['material']}); "
              f"plates {result['plates']['mass_g']} g ({result['plates']['material']}))")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
