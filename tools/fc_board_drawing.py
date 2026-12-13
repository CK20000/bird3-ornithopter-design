#!/usr/bin/env python3
"""Dimensioned sketch and DXF of the bird3 flight-controller board, for the PCB design.

The numbers are those of the board modelled in the airframe (tools/freecad/avionics.py, flight_controller_shape,
and the mounting in tools/freecad/build_frame_kit.py): change them there and here together.

    python tools/fc_board_drawing.py
        -> docs/images/bird3_fc_board.png          top view with dimensions
           cad/pcb/bird3_fc_board.dxf              outline, holes, connector outlines, keep-outs (mm, origin = centre)
           cad/pcb/bird3_fc_board.json             the same positions as a table

Board frame: origin in the centre of the board, +x towards the nose of the aircraft, +y to its left, top side up.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]

SIZE = 36.0                # board 36 x 36 mm, 1.6 mm thick
CORNER = 3.0
HOLE_PITCH, HOLE_D, GROMMET_D = 30.5, 4.0, 7.0
HALF = SIZE / 2.0
PAD_X = (-10.5, -7.96, -5.42)          # the three pads of each edge row (2.54 mm pitch), 1.8 x 2.2 mm
PAD_SIZE = (1.8, 2.2)
PAD_INSET = 0.3                         # from the edge of the board to the pad
SERVO_Y = 7.4                           # centre of each 3-pin servo header on the rear edge
HEADER = {"x0": -HALF + 0.3, "x1": -HALF + 2.8, "half_width": 3.81, "pin_reach": 6.0, "pitch": 2.54}
USB = {"x0": 2.0, "x1": 11.0, "depth": 7.3}                    # USB-C receptacle on the right edge
GPS = {"x0": HALF - 4.3, "x1": HALF, "y0": -10.0, "y1": -2.0}  # JST-SH 6-pin, side entry, plug from the front
RX = {"x0": HALF - 4.3, "x1": HALF, "y0": 2.0, "y1": 8.0}      # JST-SH 4-pin, side entry, plug from the front
REAR_STRIP = 3.0                        # no parts on the underside this far from the rear edge (motor leads below)


def features():
    half_pitch = HOLE_PITCH / 2.0
    rows = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            rows.append({"name": f"mounting hole {'front' if sx > 0 else 'rear'} {'left' if sy > 0 else 'right'}",
                         "kind": "hole", "x": sx * half_pitch, "y": sy * half_pitch, "d": HOLE_D,
                         "note": f"{HOLE_D:g} mm for an M3 grommet; keep {GROMMET_D + 1.0:g} mm clear of parts"})
    for side, sy in (("left", 1), ("right", -1)):
        rows.append({"name": f"J_SERVO_{side[0].upper()} (servo {side})", "kind": "header", "x": 0.5 * (HEADER["x0"] + HEADER["x1"]),
                     "y": sy * SERVO_Y, "w": HEADER["x1"] - HEADER["x0"], "h": 2 * HEADER["half_width"],
                     "note": "3-pin 2.54 mm right-angle header, top side, pins pointing aft; pin order from the middle "
                             "of the board outwards: signal, +5 V servo rail, ground"})
    # (the BEC takes its input from the battery pads of the ESC: VBAT_OUT is a spare pad, not used by the harness)
    names = {1: ("VBAT_OUT (spare)", "GND (BEC output -)", "5V_SERVO (BEC output +)"),
             -1: ("VBAT (from the ESC lead)", "GND", "ESC signal")}
    for sy, label in ((1, "left edge, BEC"), (-1, "right edge, ESC")):
        for x, net in zip(PAD_X, names[sy]):
            y_centre = sy * (HALF - PAD_INSET - PAD_SIZE[1] / 2.0)
            rows.append({"name": f"pad {net}", "kind": "pad", "x": x, "y": y_centre, "w": PAD_SIZE[0], "h": PAD_SIZE[1],
                         "note": label + "; solder pad on the top side (a plated slot or a 1 mm hole in it is welcome)"})
    rows.append({"name": "J_USB (USB-C)", "kind": "connector", "x": 0.5 * (USB["x0"] + USB["x1"]), "y": -HALF + USB["depth"] / 2.0,
                 "w": USB["x1"] - USB["x0"], "h": USB["depth"], "note": "mouth flush with the right edge"})
    rows.append({"name": "J_GPS (JST-SH 6)", "kind": "connector", "x": 0.5 * (GPS["x0"] + GPS["x1"]), "y": 0.5 * (GPS["y0"] + GPS["y1"]),
                 "w": GPS["x1"] - GPS["x0"], "h": GPS["y1"] - GPS["y0"], "note": "side entry, mouth flush with the front edge"})
    rows.append({"name": "J_RX (JST-SH 4)", "kind": "connector", "x": 0.5 * (RX["x0"] + RX["x1"]), "y": 0.5 * (RX["y0"] + RX["y1"]),
                 "w": RX["x1"] - RX["x0"], "h": RX["y1"] - RX["y0"], "note": "side entry, mouth flush with the front edge"})
    for row in rows:
        row["x_from_rear_edge"] = round(row["x"] + HALF, 3)
        row["y_from_right_edge"] = round(row["y"] + HALF, 3)
        row["x"], row["y"] = round(row["x"], 3), round(row["y"], 3)
    return rows


def dimension(ax, p0, p1, offset, text, vertical=False):
    """Dimension line between two points (model coordinates), drawn `offset` away."""
    if vertical:
        x = p0[0] + offset
        ax.annotate("", xy=(x, p0[1]), xytext=(x, p1[1]), arrowprops={"arrowstyle": "<->", "lw": 0.7, "color": "0.25"})
        ax.plot([p0[0], x], [p0[1], p0[1]], color="0.6", lw=0.4)
        ax.plot([p1[0], x], [p1[1], p1[1]], color="0.6", lw=0.4)
        ax.text(x + (0.5 if offset > 0 else -0.5), 0.5 * (p0[1] + p1[1]), text, rotation=90, va="center",
                ha="left" if offset > 0 else "right", fontsize=7)
    else:
        y = p0[1] + offset
        ax.annotate("", xy=(p0[0], y), xytext=(p1[0], y), arrowprops={"arrowstyle": "<->", "lw": 0.7, "color": "0.25"})
        ax.plot([p0[0], p0[0]], [p0[1], y], color="0.6", lw=0.4)
        ax.plot([p1[0], p1[0]], [p1[1], y], color="0.6", lw=0.4)
        ax.text(0.5 * (p0[0] + p1[0]), y + (0.5 if offset > 0 else -0.5), text, ha="center",
                va="bottom" if offset > 0 else "top", fontsize=7)


def draw(path):
    fig, ax = plt.subplots(figsize=(11.5, 10.5), dpi=140)
    ax.add_patch(FancyBboxPatch((-HALF + CORNER, -HALF + CORNER), SIZE - 2 * CORNER, SIZE - 2 * CORNER,
                                boxstyle=f"round,pad={CORNER},rounding_size={CORNER}", fc="#dfeee0", ec="black", lw=1.4))
    half_pitch = HOLE_PITCH / 2.0
    for sx in (-1, 1):
        for sy in (-1, 1):
            ax.add_patch(Circle((sx * half_pitch, sy * half_pitch), (GROMMET_D + 1.0) / 2.0, fc="none", ec="#c05020", lw=0.7, ls="--"))
            ax.add_patch(Circle((sx * half_pitch, sy * half_pitch), HOLE_D / 2.0, fc="white", ec="black", lw=1.0))
    ax.add_patch(Rectangle((-HALF, -HALF), REAR_STRIP, SIZE, fc="none", ec="#c05020", lw=0.6, ls=":", hatch="///", alpha=0.35))
    for sy in (-1, 1):
        ax.add_patch(Rectangle((HEADER["x0"], sy * SERVO_Y - HEADER["half_width"]), HEADER["x1"] - HEADER["x0"],
                               2 * HEADER["half_width"], fc="#404040", ec="black", lw=0.8))
        for pin in (-HEADER["pitch"], 0.0, HEADER["pitch"]):
            ax.add_patch(Rectangle((-HALF - HEADER["pin_reach"], sy * SERVO_Y + pin - 0.32), HEADER["pin_reach"] + 0.4, 0.64,
                                   fc="#c8a030", ec="black", lw=0.4))
        for x in PAD_X:
            ax.add_patch(Rectangle((x - PAD_SIZE[0] / 2.0, sy * HALF - (PAD_INSET + PAD_SIZE[1] if sy > 0 else -PAD_INSET)),
                                   PAD_SIZE[0], PAD_SIZE[1], fc="#c8a030", ec="black", lw=0.6))
    ax.add_patch(Rectangle((USB["x0"], -HALF), USB["x1"] - USB["x0"], USB["depth"], fc="#b0b0b8", ec="black", lw=0.8))
    for block, colour in ((GPS, "#f0f0e0"), (RX, "#f0f0e0")):
        ax.add_patch(Rectangle((block["x0"], block["y0"]), block["x1"] - block["x0"], block["y1"] - block["y0"], fc=colour, ec="black", lw=0.8))
    # suggested placement of the parts that matter mechanically (not binding)
    ax.add_patch(Circle((0.0, 0.0), 8.0, fc="none", ec="#2060a0", lw=0.7, ls="--"))
    ax.text(0.0, 5.0, "IMU 1 and IMU 2\ninside this 16 mm circle", ha="center", va="center", fontsize=7, color="#2060a0")
    ax.plot([-1.2, 1.2], [0, 0], color="black", lw=0.6)
    ax.plot([0, 0], [-1.2, 1.2], color="black", lw=0.6)

    labels = [(-HALF - 3.2, SERVO_Y + 5.3, "J_SERVO_L\n3 x 2.54 RA", "center"), (-HALF - 3.2, -SERVO_Y - 5.3, "J_SERVO_R\n3 x 2.54 RA", "center"),
              (PAD_X[1], HALF + 1.2, "BEC pads:  VBAT_OUT (spare) | GND | 5V_SERVO", "center"),
              (PAD_X[1], -HALF - 1.2, "ESC pads:  VBAT | GND | SIGNAL", "center"),
              (6.5, -HALF + 3.6, "USB-C", "center"), (GPS["x0"] + 2.1, -6.0, "GPS\nSH-6", "center"), (RX["x0"] + 2.1, 5.0, "RX\nSH-4", "center")]
    for x, y, text, align in labels:
        ax.text(x, y, text, ha=align, va="center" if "pads" not in text else ("bottom" if y > 0 else "top"), fontsize=7)
    ax.annotate("", xy=(HALF + 12.0, HALF + 6.5), xytext=(HALF + 2.0, HALF + 6.5), arrowprops={"arrowstyle": "->", "lw": 1.0})
    ax.text(HALF + 7.0, HALF + 7.2, "FRONT (nose)  +x", ha="center", va="bottom", fontsize=8)
    ax.annotate("+y (left)", xy=(-HALF - 9.0, HALF + 6.5), xytext=(-HALF - 9.0, HALF + 1.5), ha="center", fontsize=8,
                arrowprops={"arrowstyle": "->", "lw": 1.0})

    dimension(ax, (-HALF, -HALF), (HALF, -HALF), -13.0, f"{SIZE:g}  (board, corners R{CORNER:g})")
    dimension(ax, (-half_pitch, -half_pitch), (half_pitch, -half_pitch), -11.0, f"{HOLE_PITCH:g}  (4 holes {HOLE_D:g} mm)")
    dimension(ax, (HALF, -HALF), (HALF, HALF), 15.5, f"{SIZE:g}", vertical=True)
    dimension(ax, (half_pitch, -half_pitch), (half_pitch, half_pitch), 14.5, f"{HOLE_PITCH:g}", vertical=True)
    dimension(ax, (-HALF, HALF), (-half_pitch, HALF), 8.5, f"{HALF - half_pitch:g}")
    dimension(ax, (GPS["x0"], GPS["y0"]), (HALF, GPS["y0"]), -4.0, f"{GPS['x1'] - GPS['x0']:g}")
    dimension(ax, (-HALF, 0.0), (-HALF, SERVO_Y), -10.5, f"{SERVO_Y:g}", vertical=True)
    dimension(ax, (-HALF, 0.0), (-HALF, -SERVO_Y), -10.5, f"{SERVO_Y:g}", vertical=True)
    dimension(ax, (-HALF, HALF), (PAD_X[0], HALF), 5.0, f"{PAD_X[0] + HALF:g}")
    dimension(ax, (PAD_X[0], HALF), (PAD_X[2], HALF), 5.0, "2 x 2.54")
    dimension(ax, (-HALF, -HALF), (USB["x0"], -HALF), -3.2, f"{USB['x0'] + HALF:g}")
    dimension(ax, (USB["x0"], -HALF), (USB["x1"], -HALF), -3.2, f"{USB['x1'] - USB['x0']:g}")
    dimension(ax, (HALF, 0.0), (HALF, RX["y0"]), 3.0, f"{RX['y0']:g}", vertical=True)
    dimension(ax, (HALF, RX["y0"]), (HALF, RX["y1"]), 3.0, f"{RX['y1'] - RX['y0']:g}", vertical=True)
    dimension(ax, (HALF, 0.0), (HALF, GPS["y1"]), 6.5, f"{-GPS['y1']:g}", vertical=True)
    dimension(ax, (HALF, GPS["y1"]), (HALF, GPS["y0"]), 6.5, f"{GPS['y1'] - GPS['y0']:g}", vertical=True)
    ax.text(-HALF + REAR_STRIP / 2.0, 0.0, "underside: no parts", rotation=90, ha="center", va="center", fontsize=6, color="#a04010")
    ax.text(half_pitch, half_pitch + 5.2, f"dashed: {GROMMET_D + 1.0:g} mm clear\nround each hole", ha="center", fontsize=6, color="#a04010")
    ax.set_title("bird3 flight controller board, top view (component side).  All dimensions in mm.\n"
                 "Origin: centre of the board.  Thickness 1.6 mm.", fontsize=10)
    ax.set_xlim(-HALF - 14, HALF + 21)
    ax.set_ylim(-HALF - 17, HALF + 12)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


def write_dxf(path):
    """Plain DXF (R12): outline on Edge.Cuts, holes, connector outlines and keep-outs on their own layers."""
    out = ["0", "SECTION", "2", "ENTITIES"]

    def line(layer, x0, y0, x1, y1):
        out.extend(["0", "LINE", "8", layer, "10", f"{x0:.4f}", "20", f"{y0:.4f}", "11", f"{x1:.4f}", "21", f"{y1:.4f}"])

    def arc(layer, x, y, r, a0, a1):
        out.extend(["0", "ARC", "8", layer, "10", f"{x:.4f}", "20", f"{y:.4f}", "40", f"{r:.4f}", "50", f"{a0:.3f}", "51", f"{a1:.3f}"])

    def circle(layer, x, y, r):
        out.extend(["0", "CIRCLE", "8", layer, "10", f"{x:.4f}", "20", f"{y:.4f}", "40", f"{r:.4f}"])

    def box(layer, x0, y0, x1, y1):
        line(layer, x0, y0, x1, y0)
        line(layer, x1, y0, x1, y1)
        line(layer, x1, y1, x0, y1)
        line(layer, x0, y1, x0, y0)

    inner = HALF - CORNER
    line("Edge.Cuts", -inner, -HALF, inner, -HALF)
    line("Edge.Cuts", HALF, -inner, HALF, inner)
    line("Edge.Cuts", inner, HALF, -inner, HALF)
    line("Edge.Cuts", -HALF, inner, -HALF, -inner)
    arc("Edge.Cuts", inner, inner, CORNER, 0.0, 90.0)
    arc("Edge.Cuts", -inner, inner, CORNER, 90.0, 180.0)
    arc("Edge.Cuts", -inner, -inner, CORNER, 180.0, 270.0)
    arc("Edge.Cuts", inner, -inner, CORNER, 270.0, 360.0)
    half_pitch = HOLE_PITCH / 2.0
    for sx in (-1, 1):
        for sy in (-1, 1):
            circle("Edge.Cuts", sx * half_pitch, sy * half_pitch, HOLE_D / 2.0)
            circle("Keepout", sx * half_pitch, sy * half_pitch, (GROMMET_D + 1.0) / 2.0)
    box("Keepout_underside", -HALF, -HALF, -HALF + REAR_STRIP, HALF)
    for sy in (-1, 1):
        box("Connectors", HEADER["x0"], sy * SERVO_Y - HEADER["half_width"], HEADER["x1"], sy * SERVO_Y + HEADER["half_width"])
        for x in PAD_X:
            y0 = sy * HALF - (PAD_INSET + PAD_SIZE[1] if sy > 0 else -PAD_INSET)
            box("Pads", x - PAD_SIZE[0] / 2.0, y0, x + PAD_SIZE[0] / 2.0, y0 + PAD_SIZE[1])
    box("Connectors", USB["x0"], -HALF, USB["x1"], -HALF + USB["depth"])
    box("Connectors", GPS["x0"], GPS["y0"], GPS["x1"], GPS["y1"])
    box("Connectors", RX["x0"], RX["y0"], RX["x1"], RX["y1"])
    circle("Sensors", 0.0, 0.0, 8.0)
    out.extend(["0", "ENDSEC", "0", "EOF"])
    path.write_text("\n".join(out) + "\n")


def main() -> int:
    images = ROOT / "docs/images"
    pcb = ROOT / "cad/pcb"
    images.mkdir(parents=True, exist_ok=True)
    pcb.mkdir(parents=True, exist_ok=True)
    draw(images / "bird3_fc_board.png")
    write_dxf(pcb / "bird3_fc_board.dxf")
    table = {"_doc": "bird3 flight controller board (tools/fc_board_drawing.py).  mm; origin = centre of the board, +x to "
                     "the nose, +y to the left, top view.  x_from_rear_edge / y_from_right_edge: the same positions from "
                     "the rear right corner of the 36 x 36 outline.",
             "board": {"size": [SIZE, SIZE], "thickness": 1.6, "corner_radius": CORNER, "hole_pitch": HOLE_PITCH,
                       "hole_diameter": HOLE_D, "underside_keepout_from_rear_edge": REAR_STRIP},
             "features": features()}
    (pcb / "bird3_fc_board.json").write_text(json.dumps(table, indent=1))
    for row in table["features"]:
        print(f"{row['name']:34s} x {row['x']:7.2f}  y {row['y']:7.2f}   from the rear right corner: {row['x_from_rear_edge']:6.2f}, {row['y_from_right_edge']:6.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
