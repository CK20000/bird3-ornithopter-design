"""Helpers for drawing the bird3 flight controller schematic with kicad_script (mode "files").

Run inside a kicad_script call with
    exec(Path(r"pcb\\tools\\sch_helpers.py").read_text(encoding="utf-8"), globals())
so that `kicad` and `workspace` of that call are in scope.  The sheet is drawn from nothing each time:
new_sheet(), then every file of tools\\blocks in order, then save_draft(), check() and picture().

Positions are grid points in units of 2.54 mm (x to the right, y down), unless a name says mm.
"""
from copy import deepcopy
from pathlib import Path
from uuid import uuid4
import io
import json
import re
import xml.etree.ElementTree as ElementTree

WORK = Path(r"pcb")
name = "bird3_fc"
project_dir = str(WORK)
sch_path = WORK / f"{name}.kicad_sch"
drafts = WORK / "drafts"
PROJECT_LIBRARY = str(WORK / f"{name}.kicad_sym")
PROJECT_SUPPLIES = {"VBAT", "5V_SERVO", "3V3_SENS"}
UNIT = 2.54
CHAR = 1.3                       # mm of width taken by one character of a 1.27 mm text, measured on KiCad's plot
DIRECTION_ROTATION = {(1, 0): 0, (-1, 0): 180, (0, -1): 90, (0, 1): 270}

sch = None
original_sha = None
_libraries = {}
_layouts = {}
_boxes = {}
_probe = None
_probe_count = 0
_counters = {}


def inside(path):
    """The path, refused when it is not inside the work folder."""
    resolved = Path(path).resolve()
    if WORK.resolve() not in (resolved, *resolved.parents):
        raise PermissionError(f"{resolved} is outside {WORK}")
    return resolved


def P(gx, gy):
    """Grid point to millimetres."""
    return (round(gx * UNIT, 4), round(gy * UNIT, 4))


def G(point_mm):
    """Millimetres to grid point."""
    return (round(point_mm[0] / UNIT, 4), round(point_mm[1] / UNIT, 4))


def library(nickname):
    """Path of a symbol library by its nickname; the project's own library is `bird3_fc`."""
    if nickname == name:
        return PROJECT_LIBRARY
    if nickname not in _libraries:
        file_name = nickname + ".kicad_sym"
        found = [path for path in workspace.libraries("symbols", file_name) if Path(path).name == file_name]
        if not found:
            raise RuntimeError(file_name + " is not among the installed symbol libraries")
        _libraries[nickname] = found[0]
    return _libraries[nickname]


def new_sheet():
    """An empty A3 sheet in memory; the digest of the published file is kept for kicad_publish."""
    global sch, original_sha
    original_sha = kicad.Schematic.load(sch_path).source_sha256
    sch = workspace.schematic(paper="A3")
    _counters.clear()
    block = kicad.node("title_block", kicad.node("title", "bird3 flight controller"), kicad.node("date", "2026-12-13"),
                       kicad.node("rev", "0.1"),
                       kicad.node("comment", 1, "STM32F405RG, ICM-42688-P + BMI270, DPS310, W25Q128, 5 V / 2 A buck"),
                       kicad.node("comment", 2, "after ornithopter-v3 docs/flight_controller_spec.md, version 0.1"))
    paper = kicad.child(sch.tree, "paper")
    sch.tree.insert(sch.tree.index(paper) + 1, block)
    return sch


def _symbol(reference):
    for item in sch.find("symbol"):
        for prop in kicad.children(item, "property"):
            if prop[1] == "Reference" and prop[2] == reference:
                return item
    raise KeyError(reference)


def set_text(reference, key, dx=0.0, dy=0.0, hide=False):
    """Put a field's text with its centre dx, dy mm from the symbol's origin, lying level; or hide it."""
    item = _symbol(reference)
    origin = kicad.child(item, "at")
    turned = len(origin) > 3 and int(origin[3]) % 180 == 90
    for prop in kicad.children(item, "property"):
        if prop[1] == key:
            where = kicad.child(prop, "at")
            where[1], where[2] = round(origin[1] + dx, 4), round(origin[2] + dy, 4)
            if len(where) > 3:
                where[3] = 90 if turned else 0
            else:
                where.append(90 if turned else 0)
            effects = kicad.node("effects", kicad.node("font", kicad.node("size", 1.27, 1.27)))
            if hide:
                effects.append(kicad.node("hide", "yes"))
            prop[prop.index(kicad.child(prop, "effects"))] = effects
            return
    raise KeyError(key)


def texts(reference, ref=None, val=None):
    """Reference and value texts by their centres, each (dx, dy) in mm from the symbol's origin; None hides one."""
    for key, where in (("Reference", ref), ("Value", val)):
        if where is None:
            set_text(reference, key, hide=True)
        else:
            set_text(reference, key, where[0], where[1])


def place(nickname, symbol, reference, gx, gy, rotation=0, mirror=None, value=None, footprint=None, ref=None, val=None):
    """Place a symbol with its origin on a grid point. ref/val: centres of the two texts in mm from the origin;
    left out, they go above and below the body, starting at its left edge."""
    extra = {"library_nickname": name} if nickname == name else {}
    node = sch.add_symbol(library(nickname), symbol, reference, at=P(gx, gy), rotation=rotation, mirror=mirror,
                          value=value, footprint=footprint, **extra)
    box = body_box(nickname, symbol, rotation, mirror)
    shown = value if value is not None else symbol
    if box is not None:
        left, top, right, bottom = box
        ref = ref or (left + len(reference) * CHAR / 2.0, top - 1.4)
        val = val or (left + len(shown) * CHAR / 2.0, bottom + 1.4)
        texts(reference, ref, val)
    elif ref is not None or val is not None:
        texts(reference, ref, val)
    return node


def pin(reference, number, unit=1):
    return next(entry for entry in sch.pins(reference, unit=unit) if entry["number"] == str(number))


def at(reference, number):
    """Grid point of the end of a pin."""
    return G(pin(reference, number)["at"])


def pin_layout(nickname, symbol, rotation=0, mirror=None):
    """{pin number: (dx, dy, out_x, out_y)} from the symbol's origin in grid units, measured on a scratch sheet."""
    global _probe, _probe_count
    key = (nickname, symbol, rotation, mirror)
    if key not in _layouts:
        if _probe is None:
            _probe = workspace.schematic(paper="A3")
        _probe_count += 1
        reference = f"ZZ{_probe_count}"
        extra = {"library_nickname": name} if nickname == name else {}
        _probe.add_symbol(library(nickname), symbol, reference, at=P(40, 40), rotation=rotation, mirror=mirror, **extra)
        _layouts[key] = {entry["number"]: (round(entry["at"][0] / UNIT - 40, 4), round(entry["at"][1] / UNIT - 40, 4),
                                           int(entry["out"][0]), int(entry["out"][1]))
                         for entry in _probe.pins(reference)}
    return _layouts[key]


def _walk(node, wanted):
    if isinstance(node, list):
        if node and str(node[0]) == wanted:
            yield node
        for item in node:
            yield from _walk(item, wanted)


def body_box(nickname, symbol, rotation=0, mirror=None):
    """(left, top, right, bottom) of a symbol's drawn body in mm from its origin as placed, or None when the
    symbol has fewer than two pins that fix its orientation (two-pin parts, power symbols)."""
    key = (nickname, symbol, rotation, mirror)
    if key in _boxes:
        return _boxes[key]
    resolved = kicad.SymbolLibrary.load(library(nickname)).resolve(symbol)
    drawn = {}
    for item in _walk(resolved, "pin"):
        number, where = kicad.child(item, "number"), kicad.child(item, "at")
        if number is not None and where is not None:
            drawn[str(number[1])] = (float(where[1]), float(where[2]))
    placed = pin_layout(nickname, symbol, rotation, mirror)
    matrix = None
    numbers = [number for number in drawn if number in placed]
    for first in numbers:
        for second in numbers:
            a, b = drawn[first], drawn[second]
            determinant = a[0] * b[1] - a[1] * b[0]
            if abs(determinant) < 1e-6:
                continue
            p, q = (placed[first][0] * UNIT, placed[first][1] * UNIT), (placed[second][0] * UNIT, placed[second][1] * UNIT)
            matrix = ((p[0] * b[1] - q[0] * a[1]) / determinant, (q[0] * a[0] - p[0] * b[0]) / determinant,
                      (p[1] * b[1] - q[1] * a[1]) / determinant, (q[1] * a[0] - p[1] * b[0]) / determinant)
            break
        if matrix:
            break
    if matrix is None:
        _boxes[key] = None
        return None
    points = []
    for kind in ("rectangle", "polyline", "circle", "arc"):
        for shape in _walk(resolved, kind):
            for part in ("start", "end", "mid", "center"):
                node = kicad.child(shape, part)
                if node is not None:
                    points.append((float(node[1]), float(node[2])))
            pts = kicad.child(shape, "pts")
            if pts is not None:
                points += [(float(xy[1]), float(xy[2])) for xy in kicad.children(pts, "xy")]
    if not points:
        points = list(drawn.values())
    moved = [(matrix[0] * x + matrix[1] * y, matrix[2] * x + matrix[3] * y) for x, y in points]
    _boxes[key] = (min(x for x, _ in moved), min(y for _, y in moved), max(x for x, _ in moved), max(y for _, y in moved))
    return _boxes[key]


def orientation(nickname, symbol, accept):
    """The first (rotation, mirror) whose pin layout `accept` approves."""
    for mirror in (None, "x", "y"):
        for rotation in (0, 90, 180, 270):
            if accept(pin_layout(nickname, symbol, rotation, mirror)):
                return rotation, mirror
    raise ValueError(f"no orientation of {symbol} is accepted")


def place_by_pin(nickname, symbol, reference, number, target, rotation=0, mirror=None, value=None, footprint=None,
                 ref=None, val=None):
    """Place a symbol so that the end of pin `number` lies on the grid point `target`."""
    dx, dy = pin_layout(nickname, symbol, rotation, mirror)[str(number)][:2]
    return place(nickname, symbol, reference, round(target[0] - dx, 4), round(target[1] - dy, 4), rotation=rotation,
                 mirror=mirror, value=value, footprint=footprint, ref=ref, val=val)


def between(nickname, symbol, reference, a, b, value=None, footprint=None, first="1", ref=None, val=None):
    """Place a two-pin part with its pin `first` on grid point a and its other pin on grid point b.
    Upright, its texts go to the right; lying, the reference above and the value below (ref/val override, in mm)."""
    centre = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
    for rotation in (0, 90, 180, 270):
        layout = pin_layout(nickname, symbol, rotation)
        if len(layout) != 2 or first not in layout:
            raise ValueError(f"{symbol} is not a two-pin part with a pin {first}")
        other = next(number for number in layout if number != first)
        if (abs(centre[0] + layout[first][0] - a[0]) < 1e-3 and abs(centre[1] + layout[first][1] - a[1]) < 1e-3
                and abs(centre[0] + layout[other][0] - b[0]) < 1e-3 and abs(centre[1] + layout[other][1] - b[1]) < 1e-3):
            shown = value if value is not None else symbol
            if abs(a[0] - b[0]) < 1e-6:
                ref = ref or (2.6 + len(reference) * CHAR / 2.0, -1.27)
                val = val or (2.6 + len(shown) * CHAR / 2.0, 1.27)
            else:
                ref = ref or (0.0, -2.9)
                val = val or (0.0, 2.9)
            extra = {"library_nickname": name} if nickname == name else {}
            node = sch.add_symbol(library(nickname), symbol, reference, at=P(*centre), rotation=rotation, value=value,
                                  footprint=footprint, **extra)
            texts(reference, ref, val)
            return node
    raise ValueError(f"{reference}: {symbol} does not span {a} to {b}")


def wire(*points):
    """Straight wire segments through grid points: one segment between each two, so every point given is a wire end."""
    for start, end in zip(points, points[1:]):
        if abs(start[0] - end[0]) > 1e-6 and abs(start[1] - end[1]) > 1e-6:
            raise ValueError(f"wire {start} to {end} is not straight")
        sch.wire(P(*start), P(*end))


def junction(*points):
    for point in points:
        sch.junction(P(*point))


def label(net, point, toward=(1, 0)):
    """A local label on a grid point; its text runs away from the point in the direction `toward`."""
    rotation = DIRECTION_ROTATION[tuple(toward)]
    before = len(sch.find("label"))
    sch.label(net, P(*point), rotation=rotation)
    labels = sch.find("label")
    if len(labels) != before + 1:
        raise RuntimeError("the label was not added as one node")
    # KiCad draws a label away from its point only with the matching justification: right for 180 and 270
    effects = kicad.child(labels[-1], "effects")
    justify = kicad.child(effects, "justify")
    wanted = kicad.node("justify", "right" if rotation in (180, 270) else "left", "bottom")
    if justify is None:
        effects.append(wanted)
    else:
        effects[effects.index(justify)] = wanted


def stub(reference, number, length=1, net=None):
    """A wire `length` grid units out of a pin; with net, a label at its end reading away from the pin. Returns the end."""
    entry = pin(reference, number)
    start = G(entry["at"])
    out = (int(entry["out"][0]), int(entry["out"][1]))
    end = (round(start[0] + out[0] * length, 4), round(start[1] + out[1] * length, 4))
    if length:
        wire(start, end)
    if net:
        label(net, end, out)
    return end


def no_connect(reference, *numbers):
    """Mark pins as left unconnected on purpose."""
    for number in numbers:
        x, y = pin(reference, number)["at"]
        sch.tree.append(kicad.node("no_connect", kicad.node("at", x, y), kicad.node("uuid", str(uuid4()))))


def note(words, gx, gy, size=1.6):
    """A text note with its lower left corner on a grid point."""
    x, y = P(gx, gy)
    sch.tree.append(kicad.node("text", words, kicad.node("at", x, y, 0),
                               kicad.node("effects", kicad.node("font", kicad.node("size", size, size)),
                                          kicad.node("justify", "left", "bottom")),
                               kicad.node("uuid", str(uuid4()))))


def supply(symbol, gx, gy, rotation=0, show=True):
    """A power symbol (or PWR_FLAG) with its pin on a grid point: its reference hidden, its name above it
    (below for a ground, hidden for a flag or with show=False). Returns its reference."""
    prefix = "#FLG" if symbol == "PWR_FLAG" else "#PWR"
    _counters[prefix] = _counters.get(prefix, 0) + 1
    reference = f"{prefix}{_counters[prefix]:03d}"
    extra = {"library_nickname": name} if symbol in PROJECT_SUPPLIES else {}
    sch.add_symbol(library(name if symbol in PROJECT_SUPPLIES else "power"), symbol, reference, at=P(gx, gy),
                   rotation=rotation, value=symbol, **extra)
    if symbol == "PWR_FLAG" or not show:
        texts(reference, None, None)
    elif symbol.startswith("GND"):
        texts(reference, None, (0.0, -3.81 if rotation == 180 else 3.81))
    else:
        texts(reference, None, (0.0, -3.556))
    return reference


def pad(reference, point, footprint, value="pad"):
    """A test point whose pin, pointing left, ends on a grid point; only its reference shows, to its right."""
    rotation, mirror = orientation("Connector", "TestPoint", lambda layout: layout["1"][2:] == (-1, 0))
    return place_by_pin("Connector", "TestPoint", reference, 1, point, rotation, mirror, value=value, footprint=footprint,
                        ref=(4.2 + len(reference) * CHAR / 2.0, 0.0), val=None)


def field(reference, key, value=None):
    """Read or set a field of a placed symbol: Value, Footprint, Datasheet, or one of the project's own such as MPN."""
    item = _symbol(reference)
    fields = {prop[1]: prop for prop in kicad.children(item, "property")}
    if value is not None and key not in fields:
        fields[key] = deepcopy(fields["Footprint"])
        fields[key][1] = key
        item.insert(item.index(fields["Footprint"]) + 1, fields[key])
    if value is not None:
        fields[key][2] = value
    return fields[key][2] if key in fields else ""


def part(reference, manufacturer, number, rating=None):
    """Record the real part behind a symbol in hidden fields."""
    field(reference, "Manufacturer", manufacturer)
    field(reference, "MPN", number)
    if rating:
        field(reference, "Rating", rating)


def references():
    return sorted(prop[2] for item in sch.find("symbol") for prop in kicad.children(item, "property")
                  if prop[1] == "Reference" and not str(prop[2]).startswith("#"))


def save_draft():
    """Write the sheet as the next draft revision in drafts and return its path."""
    drafts.mkdir(exist_ok=True)
    revision = 1 + max([int(found[1]) for path in drafts.glob(f"{name}-*.kicad_sch")
                        if (found := re.fullmatch(rf"{name}-(\d+)", path.stem))], default=0)
    draft = drafts / f"{name}-{revision}.kicad_sch"
    sch.save(inside(draft))
    return draft


def check(draft):
    """KiCad's electrical rules check of a draft, with how the sheet is joined."""
    report = draft.with_name(draft.stem + "-erc.json")
    workspace.cli("sch", "erc", "--format", "json", "--severity-all", "--output", str(inside(report)), str(draft), check=False)
    found = [{"severity": violation["severity"], "type": violation["type"], "what": violation["description"],
              "items": [item["description"] for item in violation.get("items", [])]}
             for sheet in json.loads(report.read_text(encoding="utf-8")).get("sheets", [])
             for violation in sheet.get("violations", [])]
    drawn = sch.connectivity()
    return {"draft": str(draft), "expectedSha256": original_sha, "found": found,
            "labelOnly": drawn["labelOnly"], "loose": drawn["loose"]}


def summary(result, show=12):
    """The check in a few lines: counts by kind, the first findings, what is loose."""
    kinds = {}
    for entry in result["found"]:
        key = entry["severity"] + ":" + entry["type"]
        kinds[key] = kinds.get(key, 0) + 1
    listed = [entry for entry in result["found"] if entry["type"] not in ("lib_symbol_issues", "footprint_link_issues")]
    return {"draft": result["draft"], "expectedSha256": result["expectedSha256"], "byKind": kinds,
            "findings": [[entry["severity"], entry["type"], entry["items"]] for entry in listed[:show]],
            "labelOnly": result["labelOnly"], "loose": result["loose"]}


def _style(inherited, declared):
    style = dict(inherited)
    for piece in (declared or "").split(";"):
        if ":" in piece:
            key, value = piece.split(":", 1)
            style[key.strip()] = value.strip()
    return style


def picture(path=None, region=None, scale=9.0):
    """PNG bytes of a schematic file as KiCad plots it. region = (gx1, gy1, gx2, gy2) in grid units; scale in px per mm."""
    from PIL import Image, ImageDraw
    path = Path(path or sch_path)
    folder = inside(drafts / "plot")
    folder.mkdir(exist_ok=True)
    workspace.cli("sch", "export", "svg", "--output", str(folder), "--no-background-color", str(path))
    root = ElementTree.fromstring((folder / (path.stem + ".svg")).read_text(encoding="utf-8"))
    sheet = [float(value) for value in root.attrib["viewBox"].split()]
    x1, y1, x2, y2 = (0.0, 0.0, sheet[2], sheet[3]) if region is None else [value * UNIT for value in region]
    canvas = Image.new("RGB", (max(1, int((x2 - x1) * scale)), max(1, int((y2 - y1) * scale))), "white")
    draw = ImageDraw.Draw(canvas)
    to_px = lambda x, y: ((x - x1) * scale, (y - y1) * scale)

    def colour(value, fallback=None):
        return value if value and value.startswith("#") and len(value) == 7 else fallback

    def walk(element, inherited):
        tag = element.tag.split("}")[-1]
        style = _style(inherited, element.attrib.get("style"))
        stroke, fill = colour(style.get("stroke"), "#000000"), colour(style.get("fill"))
        try:
            width = max(1, int(round(float(style.get("stroke-width", "0.15")) * scale)))
        except ValueError:
            width = 1
        if tag == "path":
            # KiCad writes "M x y L x y ...", "M x,y x,y ..." (lines implied after the move) and a few arcs
            tokens = re.findall(r"[MLAZmlaz]|-?\d+\.?\d*", element.attrib.get("d", ""))
            points, index, closed, command = [], 0, False, "M"
            while index < len(tokens):
                token = tokens[index]
                if token.upper() in ("M", "L", "A"):
                    command = token.upper()
                    index += 1
                elif token.upper() == "Z":
                    closed = True
                    index += 1
                elif command == "A" and index + 6 < len(tokens):
                    points.append(to_px(float(tokens[index + 5]), float(tokens[index + 6])))
                    index += 7
                elif index + 1 < len(tokens):
                    points.append(to_px(float(tokens[index]), float(tokens[index + 1])))
                    index += 2
                else:
                    index += 1
            if len(points) >= 3 and fill and (closed or points[0] == points[-1]):
                draw.polygon(points, fill=fill)
            if len(points) >= 2:
                draw.line(points + ([points[0]] if closed else []), fill=stroke, width=width)
        elif tag == "rect":
            x, y = float(element.attrib.get("x", 0)), float(element.attrib.get("y", 0))
            w, h = float(element.attrib.get("width", 0)), float(element.attrib.get("height", 0))
            draw.rectangle([to_px(x, y), to_px(x + w, y + h)], fill=fill, outline=stroke, width=width)
        elif tag == "circle":
            cx, cy, r = (float(element.attrib.get(key, 0)) for key in ("cx", "cy", "r"))
            draw.ellipse([to_px(cx - r, cy - r), to_px(cx + r, cy + r)], fill=fill, outline=stroke, width=width)
        for child in element:
            walk(child, style)

    walk(root, {})
    buffer = io.BytesIO()
    canvas.save(buffer, "PNG")
    return buffer.getvalue()
