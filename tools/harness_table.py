#!/usr/bin/env python3
"""Table of the wiring harness of bird3 for the build: every lead, plug and tie with what to cut and where it goes.

    python tools/harness_table.py
        results/generative/frame_kit/harness.json  ->  results/generative/frame_kit/harness.md

harness.json is written by tools/freecad/build_wiring.py (in FreeCAD) from the centrelines of the modelled cables:
the lengths are the lengths of those centrelines.  Run this after every rebuild of the wiring.
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "results/generative/frame_kit/harness.json"
TARGET = ROOT / "results/generative/frame_kit/harness.md"


def kind(row: dict) -> str:
    name = row["name"]
    if name.startswith("Tie"):
        return "tie"
    if name.startswith("Plug") or name in ("AntennaMount", "AntennaElement"):
        return "plug / part"
    return "lead"


def main() -> int:
    data = json.loads(SOURCE.read_text(encoding="utf-8"))
    rows = data["parts"]
    lines = ["# bird3 wiring harness: leads, plugs and ties", "",
             "Written by `tools/harness_table.py` from `results/generative/frame_kit/harness.json` "
             "(`tools/freecad/build_wiring.py`).  Lengths are the centrelines of the modelled cables; \"cut\" is the "
             "length to cut where it differs (the two ESC leads have to reach over the whole slide of the battery).  "
             "Leads that belong to a bought part carry no mass here.", "",
             "## Leads", "",
             "| Lead | Wire | Length [mm] | Cut [mm] | Tightest bend [mm] | Added mass [g] | Route |",
             "|---|---|---:|---:|---:|---:|---|"]
    for row in rows:
        if kind(row) != "lead":
            continue
        cut = row.get("cut_length_mm")
        lines.append(f"| {row['what']} | {row['stock']} | {row['length_mm']:.0f} | {'' if cut is None else f'{cut:.0f}'} | "
                     f"{row.get('tightest_bend_mm', 0.0):.1f} | {row['mass_g']:.2f} | {row['notes']} |")
    lines += ["", "## Plugs and parts", "", "| Part | Stock | Added mass [g] | Notes |", "|---|---|---:|---|"]
    for row in rows:
        if kind(row) == "plug / part":
            lines.append(f"| {row['what']} | {row['stock']} | {row['mass_g']:.2f} | {row['notes']} |")
    ties = [row for row in rows if kind(row) == "tie"]
    lines += ["", "## Cable ties", "", f"{len(ties)} ties 2.5 x 100 mm, {sum(row['mass_g'] for row in ties):.2f} g:", ""]
    counted: dict[str, int] = {}
    for row in ties:
        counted[row["what"]] = counted.get(row["what"], 0) + 1
    lines += [f"* {count} x {what}" for what, count in counted.items()]
    lines += ["", f"Mass added by the harness (wires that are not part of a bought component, plugs, ties, antenna "
                  f"mount): **{data['total_added_mass_g']:.2f} g**."]
    TARGET.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    print(f"{TARGET}: {sum(1 for row in rows if kind(row) == 'lead')} leads, {len(ties)} ties, "
          f"{data['total_added_mass_g']:.2f} g added")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
