"""Re-arrange the bird3 flight controller schematic into framed functional blocks.

Run inside a kicad_script call (mode "files"), after the helpers:

    exec(Path(r"pcb\\tools\\sch_helpers.py").read_text(encoding="utf-8"), globals())
    exec(Path(r"pcb\\tools\\sch_reorganize.py").read_text(encoding="utf-8"), globals())
    layout = Layout()                 # reads the saved schematic
    text(layout.report())             # every group of joined items with the box it takes on the sheet

Only positions change. A group of items that are joined by wires (an "island") moves as one rigid piece, by
multiples of 2.54 mm, so every wire stays on its pins. Every symbol, wire, label and junction keeps its UUID, so
the board's links to the symbols stay valid. Nothing is added but frames and titles.
"""
raise SystemExit('Retired helper: obsolete connector numbering. Use the v4 wiring schedule.')
from uuid import uuid4

STEP = 2.54
TEXT_HEIGHT = 1.9                 # mm a line of 1.27 mm text takes, with a little air

# One member names each island: (name of the island, reference of a part that only this island holds).
ISLAND_KEYS = {
    "supply": "U6", "servo": "J4", "servo_l": "J1", "servo_r": "J2", "ldo_mcu": "U7", "ldo_sens": "U8",
    "usb": "J5", "crystal": "Y1", "boot0": "SW1", "boot1": "R13", "mcu": "U1", "rx": "J6", "gps": "J7",
    "led1": "D5", "led2": "D6", "imu1": "U2", "imu2": "U3", "baro": "U4", "flash": "U5", "pullups": "R14",
    "buzzer": "Q1", "tp1": "TP1", "tp2": "TP2", "tp3": "TP3", "tp4": "TP4", "tp5": "TP5", "tp6": "TP6",
    "tp7": "TP7", "tp8": "TP8", "tp9": "TP9", "tp10": "TP10", "tp11": "TP11", "tp12": "TP12", "tp13": "TP13",
    "h1": "H1", "h2": "H2", "h3": "H3", "h4": "H4",
}
GROUND_FLAG = "ground_flag"       # the island without a part: a GND symbol with a PWR_FLAG on it


def _key(point):
    return (round(float(point[0]), 3), round(float(point[1]), 3))


def _on_segment(point, start, end):
    (x1, y1), (x2, y2), (px, py) = start, end, point
    if not (min(x1, x2) - 1e-6 <= px <= max(x1, x2) + 1e-6 and min(y1, y2) - 1e-6 <= py <= max(y1, y2) + 1e-6):
        return False
    return abs((px - x1) * (y2 - y1) - (py - y1) * (x2 - x1)) < 1e-4


def _union_box(boxes):
    return (min(box[0] for box in boxes), min(box[1] for box in boxes),
            max(box[2] for box in boxes), max(box[3] for box in boxes))


def _overlap(first, second, air=0.0):
    return (first[0] < second[2] - air and second[0] < first[2] - air
            and first[1] < second[3] - air and second[1] < first[3] - air)


def _hidden(prop):
    effects = kicad.child(prop, "effects")
    hide = kicad.child(effects, "hide") if effects is not None else None
    return hide is not None and (len(hide) < 2 or str(hide[1]) == "yes")


def _text_size(node):
    effects = kicad.child(node, "effects")
    font = kicad.child(effects, "font") if effects is not None else None
    size = kicad.child(font, "size") if font is not None else None
    return float(size[1]) if size is not None else 1.27


def _justify(node):
    effects = kicad.child(node, "effects")
    justify = kicad.child(effects, "justify") if effects is not None else None
    return [str(word) for word in justify[1:]] if justify is not None else []


class Layout:
    """The saved schematic as movable items: symbols, wires, labels, junctions, no-connect marks and notes."""

    def __init__(self, path=None):
        self.sch = kicad.Schematic.load(path or sch_path)
        self.source_sha256 = self.sch.source_sha256
        self.tree = self.sch.tree
        self.items = []                     # {"kind", "node", "points": [...], "boxes": [...], "name"}
        self._read()
        self._join()

    # ------------------------------------------------------------------ reading
    def _symbol_boxes(self, node, reference, value, lib, origin, rotation, mirror, pins):
        boxes = []
        nickname, symbol = lib.split(":", 1)
        body = None
        if not reference.startswith("#"):
            try:
                body = body_box(nickname, symbol, rotation, mirror)
            except Exception:                              # a symbol the helper cannot measure: use its pins
                body = None
        if body is not None:
            boxes.append((origin[0] + body[0], origin[1] + body[1], origin[0] + body[2], origin[1] + body[3]))
        else:
            xs = [origin[0]] + [point[0] for point in pins]
            ys = [origin[1]] + [point[1] for point in pins]
            reach = 2.7 if (reference.startswith("#") or len(pins) < 2) else 2.1
            along_x = (max(xs) - min(xs)) >= (max(ys) - min(ys)) and len(pins) >= 2
            pad_x, pad_y = (0.2, reach) if along_x else (reach, 0.2)
            if len(pins) < 2:
                pad_x = pad_y = reach
            boxes.append((min(xs) - pad_x, min(ys) - pad_y, max(xs) + pad_x, max(ys) + pad_y))
        for prop in kicad.children(node, "property"):
            if _hidden(prop) or not str(prop[2]):
                continue
            where = kicad.child(prop, "at")
            size = _text_size(prop)
            width, height = len(str(prop[2])) * CHAR * size / 1.27, size * 1.5
            angle = (float(where[3]) if len(where) > 3 else 0.0) + rotation
            if int(round(angle)) % 180 == 90:
                width, height = height, width
            justify = _justify(prop)
            left = where[1] if "left" in justify else where[1] - width if "right" in justify else where[1] - width / 2
            boxes.append((left, where[2] - height / 2, left + width, where[2] + height / 2))
        return boxes

    def _read(self):
        for node in kicad.children(self.tree, "symbol"):
            fields = {prop[1]: prop for prop in kicad.children(node, "property")}
            where, unit, mirror = kicad.child(node, "at"), kicad.child(node, "unit"), kicad.child(node, "mirror")
            reference, value = fields["Reference"][2], fields["Value"][2]
            rotation = int(where[3]) if len(where) > 3 else 0
            pins = [_key(entry["at"]) for entry in self.sch.pins(reference, unit=int(unit[1]) if unit else 1)]
            origin = _key(where[1:3])
            lib = str(kicad.child(node, "lib_id")[1])
            self.items.append({
                "kind": "symbol", "node": node, "name": reference, "value": value, "points": pins or [origin],
                "pins": pins,
                "boxes": self._symbol_boxes(node, reference, value, lib, origin, rotation,
                                            str(mirror[1]) if mirror else None, pins),
            })
        for node in kicad.children(self.tree, "wire"):
            start, end = [_key(xy[1:3]) for xy in kicad.children(kicad.child(node, "pts"), "xy")]
            self.items.append({"kind": "wire", "node": node, "name": "wire", "points": [start, end],
                               "boxes": [(min(start[0], end[0]) - 0.1, min(start[1], end[1]) - 0.1,
                                          max(start[0], end[0]) + 0.1, max(start[1], end[1]) + 0.1)]})
        for node in kicad.children(self.tree, "label"):
            where = kicad.child(node, "at")
            x, y = _key(where[1:3])
            width = len(str(node[1])) * CHAR * _text_size(node) / 1.27
            rotation = int(where[3]) if len(where) > 3 else 0
            box = {0: (x, y - TEXT_HEIGHT, x + width, y + 0.3), 180: (x - width, y - TEXT_HEIGHT, x, y + 0.3),
                   90: (x - TEXT_HEIGHT, y - width, x + 0.3, y), 270: (x - TEXT_HEIGHT, y, x + 0.3, y + width)}[rotation]
            self.items.append({"kind": "label", "node": node, "name": str(node[1]), "points": [(x, y)], "boxes": [box]})
        for kind in ("junction", "no_connect"):
            for node in kicad.children(self.tree, kind):
                x, y = _key(kicad.child(node, "at")[1:3])
                self.items.append({"kind": kind, "node": node, "name": kind, "points": [(x, y)],
                                   "boxes": [(x - 0.6, y - 0.6, x + 0.6, y + 0.6)]})
        self.notes = []
        for node in kicad.children(self.tree, "text"):
            self.notes.append({"kind": "note", "node": node, "name": str(node[1]), "boxes": [self.note_box(node)]})

    @staticmethod
    def note_box(node):
        where, size = kicad.child(node, "at"), _text_size(node)
        lines = str(node[1]).split("\n")
        width = max(len(line) for line in lines) * CHAR * size / 1.27
        return (where[1], where[2] - size * 1.3 * len(lines), where[1] + width, where[2] + 0.3)

    # ------------------------------------------------------------------ islands
    def _join(self):
        parent = list(range(len(self.items)))

        def find(index):
            while parent[index] != index:
                parent[index] = parent[parent[index]]
                index = parent[index]
            return index

        wires = [index for index, item in enumerate(self.items) if item["kind"] == "wire"]
        owner = {}
        for index in wires:
            for point in self.items[index]["points"]:
                if point in owner:
                    parent[find(index)] = find(owner[point])
                else:
                    owner[point] = index
        for index, item in enumerate(self.items):
            if item["kind"] == "wire":
                continue
            for point in item["points"]:
                if point in owner:
                    parent[find(index)] = find(owner[point])
                    continue
                hit = next((wire for wire in wires if _on_segment(point, *self.items[wire]["points"])), None)
                if hit is not None:
                    parent[find(index)] = find(hit)
                elif item["kind"] == "symbol":
                    owner[point] = index
        groups = {}
        for index in range(len(self.items)):
            groups.setdefault(find(index), []).append(index)
        by_reference = {}
        for members in groups.values():
            for index in members:
                if self.items[index]["kind"] == "symbol":
                    by_reference[self.items[index]["name"]] = members
        self.islands = {}
        claimed = set()
        for name, reference in ISLAND_KEYS.items():
            members = by_reference[reference]
            if id(members) in claimed:
                raise RuntimeError(f"{reference} shares its island with another named island")
            claimed.add(id(members))
            self.islands[name] = members
        rest = [members for members in groups.values() if id(members) not in claimed]
        if len(rest) != 1 or any(not self.items[index]["name"].startswith("#") for index in rest[0]
                                 if self.items[index]["kind"] == "symbol"):
            raise RuntimeError(f"{len(rest)} islands are not named in ISLAND_KEYS")
        self.islands[GROUND_FLAG] = rest[0]

    def box(self, name):
        return _union_box([box for index in self.islands[name] for box in self.items[index]["boxes"]])

    def references(self, name):
        return sorted(self.items[index]["name"] for index in self.islands[name]
                      if self.items[index]["kind"] == "symbol" and not self.items[index]["name"].startswith("#"))

    def report(self):
        lines = []
        for name in self.islands:
            box = self.box(name)
            lines.append(f"{name:12} x {box[0]:6.1f}-{box[2]:6.1f}  y {box[1]:6.1f}-{box[3]:6.1f}  "
                         f"w {box[2] - box[0]:5.1f} h {box[3] - box[1]:5.1f}  {' '.join(self.references(name))[:60]}")
        for note in self.notes:
            box = note["boxes"][0]
            lines.append(f"note         x {box[0]:6.1f}-{box[2]:6.1f}  y {box[1]:6.1f}-{box[3]:6.1f}  {note['name'][:64]}")
        return "\n".join(lines)


# ----------------------------------------------------------------------------------------------------------
# The new arrangement. Frames: name -> (left, top, right, bottom) in mm, all on the 2.54 mm grid.
# The title block of the A3 sheet takes x > 300 mm, y > 253 mm: nothing goes there.
FRAMES = {
    "supply": (15.24, 15.24, 220.98, 66.04),
    "flash": (223.52, 15.24, 317.5, 66.04),
    "sensors": (320.04, 15.24, 403.86, 144.78),
    "servo": (15.24, 68.58, 142.24, 157.48),
    "regulators": (15.24, 160.02, 142.24, 218.44),
    "usb": (15.24, 220.98, 142.24, 281.94),
    "mcu": (144.78, 68.58, 317.5, 205.74),
    "pads": (144.78, 208.28, 218.44, 264.16),
    "holes": (144.78, 266.7, 218.44, 281.94),
    "connectors": (220.98, 208.28, 297.18, 264.16),
    "indicators": (320.04, 147.32, 403.86, 215.9),
    "pullups": (320.04, 218.44, 403.86, 246.38),
}
TITLE_BLOCK = (300.0, 253.0, 420.0, 297.0)

# Island -> (frame it belongs to, steps to the right, steps down); one step is 2.54 mm.
MOVES = {
    "supply": ("supply", -3, 0), GROUND_FLAG: ("supply", 0, 0),
    "flash": ("flash", -33, -53),
    "imu1": ("sensors", -2, 0), "imu2": ("sensors", -2, 0), "baro": ("sensors", -2, -2),
    "servo": ("servo", -2, 3), "servo_l": ("servo", -2, 3), "servo_r": ("servo", -2, 3),
    "ldo_mcu": ("regulators", 2, 3), "ldo_sens": ("regulators", 2, 3),
    "usb": ("usb", -5, -1),
    "mcu": ("mcu", -5, -4), "crystal": ("mcu", -4, -3), "boot0": ("mcu", -2, -3), "boot1": ("mcu", -2, -3),
    **{f"tp{number}": ("pads", -2, -4) for number in range(1, 9)},
    **{f"tp{number}": ("pads", -6, -4) for number in range(9, 14)},
    **{f"h{number}": ("holes", -2, -2) for number in range(1, 5)},
    "rx": ("connectors", -10, -5), "gps": ("connectors", -12, -5),
    "led1": ("indicators", 33, -44), "led2": ("indicators", 33, -44), "buzzer": ("indicators", -2, -14),
    "pullups": ("pullups", -3, 1),
}

# Notes, found by how their text begins -> what happens to them:
#   ("title", frame[, new text])        the frame's title: 2 mm text in its upper left corner
#   ("with", island[, new text])        moves with that island
#   ("shift", dx mm, dy mm)             moves by that much
#   ("at", x, y[, size[, new text]])    goes to that place (lower left corner of the text)
NOTES = {
    "Supply input": ("title", "supply"),
    "Log flash": ("title", "flash"),
    "Sensors on": ("title", "sensors"),
    "Servo rail": ("title", "servo", "Servo rail: BEC pad row, 220 uF, monitor, servo headers"),
    "3.3 V for MCU": ("title", "regulators"),
    "USB-C device": ("title", "usb"),
    "MCU STM32": ("title", "mcu"),
    "Solder and probe": ("title", "pads"),
    "Receiver and GPS": ("title", "connectors"),
    "Mounting holes": ("title", "holes", "Mounting holes"),
    "IMU 1": ("with", "imu1"),
    "IMU 2": ("with", "imu2"),
    "Barometer": ("with", "baro"),
    "U2: pin 7": ("at", 322.58, 64.77, 1.27, "U2 pins 7 and 9 (INT2 / FSYNC / CLKIN, not used) to ground"),
    "JP1: close": ("with", "servo", "JP1: close only when"),
    "J2: footprint": ("with", "servo_r"),
    "(signal) is nearest": ("with", "servo_r"),
    "R24: damps": ("with", "ldo_sens"),
    "R25: damps": ("at", 83.82, 259.59),
    "HSE 8 MHz": ("at", 149.86, 102.87, 1.6),
    "R23: place": ("with", "crystal"),
    "Buzzer driver": ("with", "buzzer"),
    "J_GPS: bird3": ("shift", -10.16, -5.08),
    "Pins 1": ("shift", -10.16, -5.08),
    "Wire order": ("shift", -10.16, -5.08),
    "J_RX: +5V": ("shift", -10.16, -5.08),
}
# Notes that are new: (text, ("title", frame)), (text, ("below", start of the note it continues)) or
# (text, ("at", x, y, size)).
NEW_NOTES = [
    ("Status LEDs and buzzer driver", ("title", "indicators")),
    ("I2C1 pull-ups to +3V3", ("title", "pullups")),
    ("no BEC is fitted", ("below", "JP1: close")),
    ("4.0 mm unplated, M3 grommets", ("at", 179.07, 271.78, 1.27)),
]
TITLE_SIZE = 2.0


def _shift_at(node, dx, dy):
    where = kicad.child(node, "at")
    where[1], where[2] = round(where[1] + dx, 4), round(where[2] + dy, 4)


def _set_size(node, size):
    font = kicad.child(kicad.child(node, "effects"), "font")
    font[font.index(kicad.child(font, "size"))] = kicad.node("size", size, size)


def _shift_boxes(item, dx, dy):
    item["boxes"] = [(box[0] + dx, box[1] + dy, box[2] + dx, box[3] + dy) for box in item["boxes"]]
    if "points" in item:
        item["points"] = [(round(x + dx, 3), round(y + dy, 3)) for x, y in item["points"]]


def _note_node(words, x, y, size):
    return kicad.node("text", words, kicad.node("at", round(x, 4), round(y, 4), 0),
                      kicad.node("effects", kicad.node("font", kicad.node("size", size, size)),
                                 kicad.node("justify", "left", "bottom")),
                      kicad.node("uuid", str(uuid4())))


def rearrange(layout):
    """Move every island and note of a freshly read Layout to its place and draw the frames."""
    if set(MOVES) != set(layout.islands):
        raise RuntimeError(f"islands without a move: {sorted(set(layout.islands) ^ set(MOVES))}")
    layout.frame_of = {}
    for name, (frame, right, down) in MOVES.items():
        dx, dy = right * STEP, down * STEP
        layout.frame_of[name] = frame
        for index in layout.islands[name]:
            item = layout.items[index]
            node = item["node"]
            if item["kind"] == "wire":
                for xy in kicad.children(kicad.child(node, "pts"), "xy"):
                    xy[1], xy[2] = round(xy[1] + dx, 4), round(xy[2] + dy, 4)
            else:
                _shift_at(node, dx, dy)
                if item["kind"] == "symbol":
                    for prop in kicad.children(node, "property"):
                        _shift_at(prop, dx, dy)
            _shift_boxes(item, dx, dy)

    def title_place(frame):
        left, top, _right, _bottom = FRAMES[frame]
        return left + STEP, top + 2 * STEP

    used = set()
    for note in layout.notes:
        node = note["node"]
        found = [start for start in NOTES if str(node[1]).startswith(start)]
        if len(found) != 1:
            raise RuntimeError(f"note {node[1]!r} matches {found}")
        used.add(found[0])
        rule = NOTES[found[0]]
        where = kicad.child(node, "at")
        new_text = None
        if rule[0] == "title":
            where[1], where[2] = title_place(rule[1])
            _set_size(node, TITLE_SIZE)
            new_text = rule[2] if len(rule) > 2 else None
        elif rule[0] == "with":
            _frame, right, down = MOVES[rule[1]]
            where[1], where[2] = round(where[1] + right * STEP, 4), round(where[2] + down * STEP, 4)
            new_text = rule[2] if len(rule) > 2 else None
        elif rule[0] == "shift":
            where[1], where[2] = round(where[1] + rule[1], 4), round(where[2] + rule[2], 4)
        elif rule[0] == "at":
            where[1], where[2] = rule[1], rule[2]
            if len(rule) > 3 and rule[3]:
                _set_size(node, rule[3])
            new_text = rule[4] if len(rule) > 4 else None
        if new_text:
            node[1] = new_text
        note["name"] = str(node[1])
        note["boxes"] = [layout.note_box(node)]
    if used != set(NOTES):
        raise RuntimeError(f"notes not found on the sheet: {sorted(set(NOTES) - used)}")

    for words, place in NEW_NOTES:
        if place[0] == "title":
            x, y = title_place(place[1])
            size = TITLE_SIZE
        elif place[0] == "at":
            x, y, size = place[1], place[2], place[3]
        else:                                             # ("below", start of the note it continues)
            above = next(note for note in layout.notes if note["name"].startswith(place[1][:10]))
            where = kicad.child(above["node"], "at")
            x, y, size = where[1], where[2] + 2.794, _text_size(above["node"])
        node = _note_node(words, x, y, size)
        layout.tree.append(node)
        layout.notes.append({"kind": "note", "node": node, "name": words, "boxes": [layout.note_box(node)]})

    for name, (left, top, right, bottom) in FRAMES.items():
        layout.tree.append(kicad.node(
            "rectangle", kicad.node("start", left, top), kicad.node("end", right, bottom),
            kicad.node("stroke", kicad.node("width", 0.2), kicad.node("type", "dash")),
            kicad.node("fill", kicad.node("type", "none")), kicad.node("uuid", str(uuid4()))))
    return layout


def problems(layout, air=0.0):
    """What is wrong with the arrangement: items of different islands that touch, items outside their frame,
    notes on anything, frames that overlap or reach the title block."""
    found = []
    frames = list(FRAMES.items())
    for index, (name, box) in enumerate(frames):
        if _overlap(box, TITLE_BLOCK):
            found.append(f"frame {name} reaches the title block")
        for other, other_box in frames[index + 1:]:
            if _overlap(box, other_box):
                found.append(f"frames {name} and {other} overlap")
    owner = {}
    for name, members in layout.islands.items():
        for index in members:
            owner[index] = name
    flat = [(owner[index], item["kind"], item["name"], box)
            for index, item in enumerate(layout.items) for box in item["boxes"]]
    for name in layout.islands:
        left, top, right, bottom = FRAMES[layout.frame_of[name]]
        box = layout.box(name)
        title_band = 5.5
        if box[0] < left + 1.5 or box[2] > right - 1.5 or box[3] > bottom - 1.5 or box[1] < top + title_band:
            found.append(f"island {name} {tuple(round(value, 1) for value in box)} does not sit inside frame "
                         f"{layout.frame_of[name]} {FRAMES[layout.frame_of[name]]}")
    for first in range(len(flat)):
        for second in range(first + 1, len(flat)):
            # islands that moved by the same amount lie to each other as they did before
            if (flat[first][0] != flat[second][0] and MOVES[flat[first][0]] != MOVES[flat[second][0]]
                    and _overlap(flat[first][3], flat[second][3], air)):
                found.append(f"{flat[first][0]}:{flat[first][2]} touches {flat[second][0]}:{flat[second][2]}")
    for index, note in enumerate(layout.notes):
        box = note["boxes"][0]
        if not any(frame[0] + 1.0 <= box[0] and box[2] <= frame[2] - 1.0 and frame[1] + 1.0 <= box[1]
                   and box[3] <= frame[3] - 1.0 for frame in FRAMES.values()):
            found.append(f"note {note['name'][:40]!r} {tuple(round(value, 1) for value in box)} is in no frame")
        for other in layout.notes[index + 1:]:
            if _overlap(box, other["boxes"][0], air):
                found.append(f"notes {note['name'][:30]!r} and {other['name'][:30]!r} overlap")
        for island, kind, name, other_box in flat:
            if _overlap(box, other_box, air):
                found.append(f"note {note['name'][:30]!r} lies on {island}:{name} ({kind})")
    return found


def netlist_of(schematic, output):
    """(parts, nets) of a schematic file as KiCad exports them: what the board is checked against."""
    workspace.cli("sch", "export", "netlist", "--output", str(inside(output)), str(schematic))
    tree = kicad.Document.load(output).tree
    parts = {kicad.child(part, "ref")[1]: (kicad.child(part, "value")[1],
                                           (kicad.child(part, "footprint") or [None, ""])[1],
                                           str((kicad.child(part, "tstamps") or [None, ""])[1]))
             for part in kicad.children(kicad.child(tree, "components"), "comp")}
    nets = {kicad.child(net, "name")[1]: sorted((kicad.child(pad, "ref")[1], kicad.child(pad, "pin")[1])
                                                for pad in kicad.children(net, "node"))
            for net in kicad.children(kicad.child(tree, "nets"), "net")}
    return parts, nets
