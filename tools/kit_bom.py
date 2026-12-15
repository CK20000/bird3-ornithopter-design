#!/usr/bin/env python3
"""Generate the bird3 frame-kit BOM and cut list from the same exports as the simulator.

    python tools/kit_bom.py

The CSV is the item register. Each CAD item is counted once; zero mass means
that item is already included with a bought component. The assembly total uses
the higher precision wing, elevon and gearbox totals used by the simulator.
"""
from __future__ import annotations

import csv
import json
import re
from collections import defaultdict
from pathlib import Path

if __package__:
    from . import make_bird3_airframes as mk
else:
    import make_bird3_airframes as mk

ROOT = Path(__file__).resolve().parents[1]
KIT = ROOT / "results/generative/frame_kit"
CNC = {"KitFin": "bird3_kit_fin_cfrp_0.5mm", "KitTray": "bird3_kit_tray_cfrp_1.0mm"}
MOVING = {"wing_L": "link_4", "wing_R": "link_6", "elevon_L": "link_8", "elevon_R": "link_10"}


def safe(label: str) -> str:
    return re.sub(r"[^A-Za-z0-9]", "_", label).strip("_")


def bucket(part: dict) -> str:
    if part["moving"]:
        return part["moving"]
    if part["group"].startswith("Wiring"):
        return "harness"
    if part["material"].startswith("pultruded"):
        return "frame carbon"
    if part["material"] in ("PA12", "TPU 95A"):
        return "frame printed"
    if part["name"] in CNC:
        return "frame CNC"
    if part["group"].startswith("Tail"):
        return "tail steering and axle"
    return "fittings and mounts"


def kit_item(p: dict) -> tuple[str, str, str]:
    label = p["label"]
    stock = p["stock"]
    if p["material"] in ("PA12", "TPU 95A"):
        target = ("cad/print/bird3_TPU_bumper_fit_only.stl" if p["name"] == "KitHead"
                  else f"cad/print/kit/{safe(label)}.stl")
        return "printed", label, target if (ROOT / target).is_file() else f"Print export pending: {p['process']}"
    if p["name"] in CNC:
        return "cnc", label, f"cad/cnc/{CNC[p['name']]}.dxf"
    if p["material"].startswith("pultruded"):
        return ("tube" if "tube" in p["material"] else "rod"), label, stock
    if p["name"].startswith("KitScrew"):
        for pattern, description in (
                ("countersunk", "M2 x 6 countersunk, bulkhead connectors and yokes"),
                ("tray:", "M2 x 4 button head, tray into inserts"),
                ("mid tray bracket", "M2 x 5 button head, mid bracket"),
                ("anchor connector", "M2 x 8 button head, tapped anchor"),
                ("into standoff", "M2 x 10 button head, tray/brackets into standoffs"),
                ("self-tapping", "2 x 8 servo mounting screw, supplied with servo")):
            if pattern in label:
                return "hardware", description, stock
        raise ValueError(f"Unknown fastener: {label}")
    if p["name"].startswith("KitInsert"):
        return "hardware", "M2 x 3 brass heat-set insert", stock
    if p["name"].startswith("KitFcHardware"):
        return "hardware", f"FC {stock}", stock
    if p["name"].startswith("KitStrap"):
        return "hardware", "Battery strap, velcro 10 x 200 mm", stock
    if p["name"].startswith("Wire_Tie"):
        return "harness", "Cable tie 2.5 x 100 mm, trimmed", stock
    if bucket(p) == "harness":
        return "harness", label, stock
    if p["moving"]:
        return "wing/tail", label, stock
    return "hardware", label, stock


def annotate(rows: list[dict]) -> None:
    """Keep CAD IDs, procurement holds and the wire ledger on a single data path."""
    harness = json.loads((KIT / "harness.json").read_text(encoding="utf-8"))
    wires = {"Wire_"+p["name"]: p for p in harness["parts"] if p["length_mm"]}
    matched = set()
    for row in rows:
        ids = row["source_ids"]
        block = "HOLD • fit and material evidence; build engineer"
        route = nominal = stock = ""
        if row["assembly"] == "gearbox":
            block = "PRICE ONLY • profile, access, rating and retention review; drive engineer"
        if "Membrane" in ids or "sail" in row["item"].lower():
            block = "PAPER TRIAL ONLY • closed path, folded coupons and signed pattern; sail lead"
        if "KitScrew" in ids:
            block = "HOLD • fitted length, clamping and bottom clearance; mechanical lead"
        if "Bumper" in ids or "bumper" in row["item"].lower():
            block = "HOLD • TPU fit master only; verify retention, mass and balance; airframe lead"
        if "HwCrankBearingMid" in ids:
            row["item"] += " • open 4/10/3 mm (not 4/10/4)"
        if "HwCrankBearingRear" in ids:
            row["item"] += " • flanged 4/10/4 mm"
        if "KitScrew009" in ids or "KitScrew004" in ids:
            row["item"] = "M2 yoke countersunk • 4.85 mm CAD overall; 6 mm withdrawn"
        if "KitScrew014" in ids:
            row["item"] = "M2 mid bracket • 4.8 mm CAD under head; 5 mm withdrawn"
        if "KitScrew023" in ids:
            row["item"] = "M2 anchor • 7 mm CAD under head; 8 mm withdrawn"
        if ids in wires:
            p = wires[ids]
            matched.add(ids)
            stock = p["stock"].replace(", cut to length", "").replace(", cut", "")
            route = p["length_mm"]
            supplied = any(t in ids for t in ("Battery", "Servo", "Balance", "Antenna"))
            nominal = "retain" if supplied else round(p.get("cut_length_mm", route))
            row["item"] = p["what"]
            row["file_or_note"] = f"Route {route:g} mm; nominal {nominal} {'mm' if not supplied else ''}; {stock}"
            block = "HOLD • not for cutting; qualify termination, sweep and strain relief; electrical lead"
        row.update(route_mm=route, nominal_mm=nominal, stock=stock, disposition=block)
    if matched != set(wires):
        raise ValueError("Unmatched wire IDs: " + str(set(wires) - matched))


def register(parts: list[dict], mechanism: dict) -> list[dict]:
    items = defaultdict(list)
    for part in parts:
        kind, label, note = kit_item(part)
        items[bucket(part), kind, label, part["material"], note].append((part["name"], part["mass_g"]))
    for name, (label, group, mass) in mk.KIT_BOUGHT.items():
        items["components", "bought", label, group, "catalogue mass"].append((name, mass))
    for part in mechanism["parts"]:
        name = part["part"]
        kind = "mechanism hardware" if name.startswith("Hw") else "mechanism"
        label = part.get("label", name)
        items["gearbox", kind, label, part["material"], part["group"]].append((name, part["mass_g"]))
    rows = []
    for (group, kind, label, material, note), members in sorted(items.items()):
        mass = sum(m[1] for m in members)
        rows.append(dict(kind=kind, item=label, count=len(members), mass_g=round(mass, 3),
                         material_or_process=material, file_or_note=note, assembly=group,
                         source_ids="; ".join(m[0] for m in members)))
    if sum(r["count"] for r in rows) != len(parts) + len(mk.KIT_BOUGHT) + len(mechanism["parts"]):
        raise ValueError("The BOM is missing items")
    annotate(rows)
    return rows


def table(lines: list[str], title: str, rows: list[dict]) -> None:
    lines.extend(["", f"## {title}", "", "| Item | Qty | Line mass [g] | Material / system | Stock or reference | Disposition / sign-off |",
                  "|---|---:|---:|---|---|---|"])
    for row in rows:
        note = row["file_or_note"]
        if note.startswith("cad/"):
            note = f"`{note}`"
        mass = f"{row['mass_g']:.3f}" if row["mass_g"] else "included"
        lines.append(f"| {row['item']} | {row['count']} | {mass} | {row['material_or_process']} | {note} | {row['disposition']} |")


def main() -> int:
    parts = json.loads(mk.KIT_PARTS.read_text(encoding="utf-8"))
    gearbox = json.loads((ROOT / mk.MECHANISMS["A3"]["masses"]).read_text(encoding="utf-8"))
    moving = json.loads(mk.WINGS_TAIL_MASS.read_text(encoding="utf-8"))
    aircraft = json.loads((ROOT / "airframes/bird3/airframe.json").read_text(encoding="utf-8"))
    if len({p["name"] for p in parts}) != len(parts):
        raise ValueError("Duplicate kit part names")
    if {p["moving"] for p in parts if p["moving"]} != set(MOVING):
        raise ValueError("Incomplete or unrecognised moving groups")
    rows = register(parts, gearbox)
    by_group = defaultdict(float)
    for row in rows:
        by_group[row["assembly"]] += row["mass_g"]
    detail_total = sum(by_group.values())
    totals = dict(by_group)
    totals["gearbox"] = gearbox["total_without_enclosure_g"]
    for group, link in MOVING.items():
        totals[group] = moving[link]["mass"] * 1000
    for group, total in totals.items():
        if abs(total - by_group[group]) > 0.02:
            raise ValueError(f"Check the CAD exports: {group} differs by {total - by_group[group]:.3f} g")
    all_up = sum(totals.values())
    model_g = sum(link["mass"] * 1000 for link in aircraft["links"])
    if abs(all_up - model_g) > 0.001:
        raise ValueError(f"BOM {all_up:.3f} g but airframe {model_g:.3f} g. Regenerate the airframes first.")
    stationary = sum(p["mass_g"] for p in parts if not p["moving"])
    lines = ["# bird3 • frame kit and complete aircraft bill of materials", "",
             "> HOLD: pricing and unpowered fit review only. No cutting or purchasing from this register. See the [continuity schedule](../../../docs/wiring.md).", "",
             f"**{all_up:.3f} g modelled all-up mass** without a camera. Battery setting x {aircraft['_layout']['battery_x_mm']:.1f} mm; "
             f"whole-aircraft CG x {aircraft['_layout']['cg_x_mm']:.2f} mm. "
             "CAD volume estimates and catalogue masses, not a weighed assembly.", "",
             "Generated by `tools/kit_bom.py` from the kit, mechanism and moving-link exports. "
             "`bom.csv` contains the complete register including cut-piece IDs, gearbox internals, sail materials, "
             "patches, tapes and eyelets. Mass is per **line**, not per item. 'Included' means supplied and weighed "
             "with its parent part, not a second purchase or a massless component.", "",
             "| Assembly | Mass [g] |", "|---|---:|"]
    for group, total in sorted(totals.items()):
        lines.append(f"| {group.replace('_', ' ')} | {total:.3f} |")
    lines += [f"| **Aircraft** | **{all_up:.3f}** |", "",
              f"**Fixed kit {stationary:.3f} g** including harness and steering, excluding the bought components and gearbox. "
              f"Wiring adds {totals['harness']:.1f} g with its antenna mount. The summed rounded detail rows "
              f"({detail_total:.3f} g) differ from the aircraft by {detail_total-all_up:+.3f} g: "
              "the simulator uses the aggregate mechanism and moving-link properties."]
    table(lines, "Bought components (motor is in the gearbox)", [r for r in rows if r["kind"] == "bought"])
    table(lines, "Wires, plugs and ties", [r for r in rows if r["kind"] == "harness"])
    lines += ["", "The antenna mount is in the print list. The BEC foam tape is in the hardware list. "
              "Lead lengths are the routed lengths. The supplied battery half of the XT60 is not counted again.", "",
              "## Pultruded carbon cut list", "",
              "Nominal finished lengths in mm; totals exclude kerf and finishing allowance. Tube dimensions are OD x ID. "
              "Frame stock includes the CF–TE struts, CF–NA diagonals, four head rods and fin keel.", "",
              "| Assembly | Stock | Qty | Total [mm] | Cuts [mm] | Mass [g] |", "|---|---|---:|---:|---|---:|"]
    cuts = defaultdict(list)
    for part in parts:
        if part["material"].startswith("pultruded"):
            match = re.search(r"x ([\d.]+) mm$", part["label"])
            if not match:
                raise ValueError(f"Missing cut length: {part['label']}")
            group = part["moving"].split("_")[0] or "frame"
            cuts[group, part["stock"]].append((float(match[1]), part["mass_g"]))
    for (group, stock), pieces in sorted(cuts.items()):
        lengths = sorted(length for length, _ in pieces)
        sizes = ", ".join(f"{n:.1f} ({lengths.count(n)})" if lengths.count(n) > 1 else f"{n:.1f}"
                          for n in sorted(set(lengths)))
        lines.append(f"| {group} | {stock} | {len(pieces)} | {sum(lengths):.1f} | {sizes} | "
                     f"{sum(m for _, m in pieces):.3f} |")
    lines += ["", "Repeated lengths show quantity in parentheses. For the frame, leave 0.5 mm to sand to fit. "
              "Check one test socket before printing all nodes; confirm the final fit and bond on actual material."]
    printed = [r for r in rows if r["kind"] == "printed"]
    table(lines, "Printed parts (PA12 MJF/SLS; TPU 95A bumper FDM)", printed)
    lines += ["", f"{len(printed)} prints, {sum(r['mass_g'] for r in printed):.2f} g including wing and elevon fittings. "
              "References are export targets; use the current CAD export for fabrication. The camera ears are included, not a camera."]
    table(lines, "CNC (matching STEP files alongside outlines)", [r for r in rows if r["kind"] == "cnc"])
    table(lines, "Fasteners, mounting, tail axle and steering", [r for r in rows if r["kind"] == "hardware"])
    lines += ["", "Use the longer tray/bracket screws in place of the lower gearbox standoff screws, not in addition. "
              "Allow for epoxy and PA12 primer for the kit; these consumables have no separate weighed allowance."]
    table(lines, "Mechanism and motor", [r for r in rows if r["assembly"] == "gearbox"])
    table(lines, "Wing and elevon detail (other than prints and carbon cuts)", [r for r in rows if r["kind"] == "wing/tail"])
    (KIT / "bom.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    with (KIT / "bom.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f"{len(parts)} kit items, {len(printed)} prints. Fixed kit {stationary:.3f} g, "
          f"BOM {all_up:.3f} g, airframe {model_g:.3f} g.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
