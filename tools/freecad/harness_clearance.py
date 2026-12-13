#!/usr/bin/env python3
"""Clearance of the wiring harness and of the bought parts to everything that moves, through the flap cycle.

    python tools/freecad/harness_clearance.py          # plain Python, not a FreeCAD macro
        -> cad/checks/harness_clearance.md, harness_clearance.json

tools/clearance_check.py reports for every moving part its NEAREST static part of the kit - usually a printed
part bolted to the gearbox.  A cable that passes a little further away does not show there, and a cable is the
part that must keep its distance: it is flexible.  This script measures the moving parts against the harness alone
and against the bought parts alone (same meshes, same distance code: imported from tools/clearance_check.py).

Moving: every `build/clearance/moving_<crank>_<part>.npz` (cranks, pushrods, rockers, gears, pins, the inboard wing
parts, 72 crank angles) and the rotor of the motor (`static_MotorRotor.npz`, a body of revolution).
Meshes: `check_kit.export_kit(doc, stages=("meshes", "components"))` and `check_kit.export_wing_poses(doc)`.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from clearance_check import MeshDistance, load, merge, sample_surface  # noqa: E402

BOUGHT = ("Battery", "ESC", "BEC", "Receiver", "GPS", "ServoL", "ServoR")
ROTATING_STATIC = ("MotorRotor",)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dir", type=Path, default=ROOT / "build/clearance")
    parser.add_argument("--out", type=Path, default=ROOT / "cad/checks")
    parser.add_argument("--required", type=float, default=3.0, help="required clearance of a cable to a moving part [mm]")
    parser.add_argument("--spacing", type=float, default=0.5)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    harness = {}
    for path in sorted(args.dir.glob("kit_*.npz")):        # the object name ends the file name: ..._Wire_<Name>.npz
        match = re.search(r"_(Wire_[A-Za-z0-9]+)$", path.stem)     # (a glob is not case-sensitive on Windows and would
        if match:                                                   # also take the steering pushrod "wire")
            harness[match.group(1)] = load(path)
    bought = {name: load(args.dir / f"static_{name}.npz") for name in BOUGHT if (args.dir / f"static_{name}.npz").exists()}
    board = sorted(args.dir.glob("kit_*_KitFlightControllerBoard.npz"))
    if board:
        bought["FlightController"] = load(board[0])
    targets = {"harness": MeshDistance(*merge(harness)), "bought": MeshDistance(*merge(bought))}

    pattern = re.compile(r"moving_(\d+)_(.+)")
    poses = []
    for path in sorted(args.dir.glob("moving_*.npz")):
        match = pattern.match(path.stem)
        poses.append((match.group(2), int(match.group(1)), path))
    for name in ROTATING_STATIC:
        path = args.dir / f"static_{name}.npz"
        if path.exists():
            poses.append((name, 0, path))
    best = {key: {} for key in targets}                    # target set -> moving part -> (distance, crank, owner, point)
    started = time.time()
    for count, (part, crank, path) in enumerate(poses):
        points, facets = load(path)
        samples = sample_surface(points, facets, args.spacing)
        for key, mesh in targets.items():
            distance, sample, _, owner = mesh.query(samples, cutoff=15.0)
            if part not in best[key] or distance < best[key][part][0]:
                best[key][part] = (distance, crank, owner, None if sample is None else [round(float(v), 2) for v in sample])
        if count % 400 == 0:
            print(f"{time.strftime('%H:%M:%S')} {count} of {len(poses)} poses, {time.time() - started:.0f} s", file=sys.stderr, flush=True)

    report = {"required_mm": args.required, "harness_parts": len(harness), "bought_parts": sorted(bought),
              "moving_parts": len(best["harness"]), "to_harness": {}, "to_bought": {}}
    lines = ["# Clearance of the harness and of the bought parts to the moving parts, through the flap cycle", "",
             f"Written by `tools/freecad/harness_clearance.py`.  {len(harness)} parts of the harness, {len(bought)} bought parts, "
             f"{len(best['harness'])} moving parts at 72 crank angles (the rotor of the motor as a body of revolution); "
             f"exact point-to-triangle distances, sample spacing {args.spacing} mm.  Required for a cable: {args.required} mm.  "
             "Only what comes within 15 mm is measured.", ""]
    for key, title, store in (("harness", "Moving part to the harness", "to_harness"), ("bought", "Moving part to the bought parts", "to_bought")):
        lines += [f"## {title}", "", "| moving part | least distance [mm] | at crank [deg] | nearest | at (x, y, z) |", "|---|---:|---:|---|---|"]
        for part, (distance, crank, owner, point) in sorted(best[key].items(), key=lambda item: item[1][0]):
            report[store][part] = {"min_mm": round(distance, 3), "crank_deg": crank, "nearest": owner, "point": point}
            if owner is None:
                continue
            flag = " **below requirement**" if key == "harness" and distance < args.required else ""
            lines.append(f"| {part} | {distance:.2f}{flag} | {crank} | {owner} | {point} |")
        far = sum(1 for value in best[key].values() if value[2] is None)
        lines += ["", f"{far} moving parts never come within 15 mm.", ""]
    near = [(value[0], part, value[2]) for part, value in best["harness"].items() if value[2] is not None]
    worst = min(near) if near else (15.0, "-", "-")
    report["least_to_harness"] = {"min_mm": round(worst[0], 3), "moving": worst[1], "cable": worst[2]}
    lines.append(f"Least distance of a moving part to the harness: **{worst[0]:.2f} mm** ({worst[1]} to {worst[2]}).")
    (args.out / "harness_clearance.json").write_text(json.dumps(report, indent=1), encoding="utf-8", newline="\n")
    (args.out / "harness_clearance.md").write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
