# SPDX-License-Identifier: Apache-2.0
"""Compare board.h with the KiCad project of the bird3 flight controller.

Reads bird3_fc.net, bird3_fc.kicad_sch and bird3_fc.kicad_pcb and writes nothing
into the project folder. Used by `python build.py pcb`.
"""
import hashlib
import json
import math
import re
import shutil
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path

PROJECT = 'bird3_fc'
SOURCES = (PROJECT + '.kicad_sch', PROJECT + '.net', PROJECT + '-routed.kicad_pcb')
REFERENCE = 'pcb_reference.json'

# Data-sheet facts of the two IMUs.  pin1: the corner of pin 1 in the chip's own
# sensing axes, seen from above (ICM-42688-P: DS-000347 figure 15, the -X/+Y corner;
# BMI270: BST-BMI270-DS000 section 8.2, the +X/+Y corner).  height: of the package,
# in micrometres (2.5 x 3 x 0.91 mm and 2.5 x 3 x 0.83 mm).
IMU_CHIPS = {'ICM-42688-P': {'pin1': (-1, 1), 'height': 910},
             'BMI270': {'pin1': (1, 1), 'height': 830}}

# STM32F405 alternate function numbers (data sheet, alternate function mapping).
ALTERNATE = {'TIM1': 1, 'TIM2': 1, 'TIM3': 2, 'TIM4': 2, 'TIM5': 2, 'TIM8': 3, 'TIM9': 3, 'TIM10': 3,
             'TIM11': 3, 'I2C1': 4, 'I2C2': 4, 'I2C3': 4, 'SPI1': 5, 'SPI2': 5, 'SPI3': 6, 'USART1': 7,
             'USART2': 7, 'USART3': 7, 'UART4': 8, 'UART5': 8, 'USART6': 8, 'USB_OTG_FS': 10}

# What the documentation promises about the connectors: nets of pins 1, 2, 3 ...
CONNECTORS = {
    'J3': ['VBAT', 'GND', '/ESC_SIG'],
    'J4': ['VBAT', 'GND', '5V_SERVO'],
    'J6': ['+5V', 'GND', '/CRSF_RX', '/CRSF_TX'],
    'J7': ['+5V', 'GND', '/GPS_TX', '/GPS_RX', '/I2C1_SDA', '/I2C1_SCL'],
}
CENTRE_OUT = ('J1', 'J2', 'J6', 'J7')   # pin 1 nearest the centre line of the board


def parse(text):
    """KiCad S-expression -> nested lists of strings."""
    token = re.compile(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()"]+')
    stack = [[]]
    for match in token.finditer(text):
        item = match.group(0)
        if item == '(':
            stack.append([])
        elif item == ')':
            done = stack.pop()
            stack[-1].append(done)
        elif item[0] == '"':
            stack[-1].append(item[1:-1].replace('\\"', '"').replace('\\\\', '\\'))
        else:
            stack[-1].append(item)
    if len(stack) != 1 or len(stack[0]) != 1:
        raise ValueError('not a single S-expression')
    return stack[0][0]


def nodes(tree, name):
    return [item for item in tree if isinstance(item, list) and item and item[0] == name]


def node(tree, name):
    found = nodes(tree, name)
    return found[0] if found else None


def value(tree, name, default=None):
    found = node(tree, name)
    return found[1] if found is not None and len(found) > 1 else default


class Netlist:
    def __init__(self, tree):
        self.source = value(node(tree, 'design'), 'source', '')
        self.date = value(node(tree, 'design'), 'date', '')
        self.parts = {}
        for comp in nodes(node(tree, 'components'), 'comp'):
            self.parts[value(comp, 'ref')] = (value(comp, 'value'), value(comp, 'footprint'))
        self.net_of, self.function, self.members = {}, {}, {}
        for net in nodes(node(tree, 'nets'), 'net'):
            name = value(net, 'name')
            self.members[name] = set()
            for item in nodes(net, 'node'):
                pin = (value(item, 'ref'), value(item, 'pin'))
                self.net_of[pin] = name
                self.function[pin] = value(item, 'pinfunction', '')
                self.members[name].add(pin)

    def pin_named(self, ref, function):
        """Pin number of `ref` whose pin function is `function`."""
        found = [pin for (part, pin), name in self.function.items() if part == ref and name == function]
        return found[0] if len(found) == 1 else None

    def other_side(self, ref, net):
        """Net at the other pin of a two-pin part that has one pin on `net`."""
        pins = [pin for (part, pin) in self.net_of if part == ref]
        nets = [self.net_of[(ref, pin)] for pin in pins]
        if len(pins) != 2 or net not in nets:
            return None
        return nets[1 - nets.index(net)]

    def connectivity(self):
        return {name: frozenset(pins) for name, pins in self.members.items()}


class Board:
    def __init__(self, tree):
        xs, ys = [], []
        for kind in ('gr_line', 'gr_arc', 'gr_rect'):
            for item in nodes(tree, kind):
                if value(item, 'layer') != 'Edge.Cuts':
                    continue
                for key in ('start', 'end', 'mid'):
                    point = node(item, key)
                    if point:
                        xs.append(float(point[1]))
                        ys.append(float(point[2]))
        if not xs:
            raise ValueError('no outline on Edge.Cuts')
        self.size = (max(xs) - min(xs), max(ys) - min(ys))
        self.centre = ((min(xs) + max(xs))/2, (min(ys) + max(ys))/2)
        self.thickness = round(float(value(node(tree, 'general') or [], 'thickness', 0))*1000)   # micrometres
        self.revision = value(node(tree, 'title_block') or [], 'rev', '')
        self.texts = [(value(item, 'layer', ''), item[1]) for item in nodes(tree, 'gr_text')]
        self.footprints = {}
        for footprint in nodes(tree, 'footprint'):
            properties = {item[1]: item[2] for item in nodes(footprint, 'property')}
            at = node(footprint, 'at')
            pads = {}
            places = {}
            rotation = float(at[3]) if len(at) > 3 else 0.0
            for pad in nodes(footprint, 'pad'):
                net = node(pad, 'net')
                pads.setdefault(pad[1], set()).add(net[2] if net else None)
                local = node(pad, 'at')
                angle = math.radians(rotation)
                px, py = float(local[1]), float(local[2])
                # KiCad turns footprints counter-clockwise on a screen whose y axis points down.
                places[pad[1]] = self.frame((float(at[1]) + px*math.cos(angle) + py*math.sin(angle),
                                             float(at[2]) - px*math.sin(angle) + py*math.cos(angle)))
            self.footprints[properties.get('Reference')] = {
                'id': footprint[1], 'layer': value(footprint, 'layer'), 'rotation': rotation,
                'place': self.frame((float(at[1]), float(at[2]))), 'value': properties.get('Value'),
                'pads': pads, 'pad_places': places,
            }

    def frame(self, point):
        """Board frame of the specification in micrometres: +x nose, +y left, origin at the centre."""
        return (round((point[0] - self.centre[0])*1000), round((self.centre[1] - point[1])*1000))


def quarter_turns(chip_corner, board_corner):
    """Quarter turns about +z (counter-clockwise, seen from above) that carry the corner
    of pin 1 in chip axes onto the corner where pad 1 lies in board axes; None if none does."""
    x, y = chip_corner
    for turns in range(4):
        if (x, y) == tuple(board_corner):
            return turns
        x, y = -y, x
    return None


def mounting(footprint):
    """How a footprint lies on the board, from its pads: (on the component side and not
    mirrored, turned by whole quarter turns, origin in the middle of its pads, corner of pad 1)."""
    place = footprint['place']
    lands = {number: spot for number, spot in footprint['pad_places'].items() if number.isdigit()}
    if '1' not in lands or '2' not in lands:
        return False, False, False, (0, 0)
    middle = (sum(spot[0] for spot in lands.values())/len(lands), sum(spot[1] for spot in lands.values())/len(lands))
    first, second = ((lands[number][0] - place[0], lands[number][1] - place[1]) for number in ('1', '2'))
    # Seen from above, the pads of a part on the component side count counter-clockwise.
    on_top = footprint['layer'] == 'F.Cu' and first[0]*second[1] - first[1]*second[0] > 0
    square = abs(footprint['rotation']/90 - round(footprint['rotation']/90)) < 1e-6
    centred = math.hypot(middle[0] - place[0], middle[1] - place[1]) <= 5
    corner = tuple((component > 0) - (component < 0) for component in first)
    return on_top, square, centred, corner


def header_facts(text):
    def body(name):
        lines = text.splitlines()
        for index, line in enumerate(lines):
            if re.match(r'#define\s+' + name + r'\(X\)', line):
                found = [line]
                while found[-1].rstrip().endswith('\\'):
                    index += 1
                    found.append(lines[index])
                return '\n'.join(found)
        raise ValueError(name + ' is missing from board.h')

    row = re.compile(r'X\(\s*(\w+)\s*,\s*([A-H])\s*,\s*(\d+)\s*,\s*(\w+)\s*,\s*(\d+)\s*,\s*(\w+)\s*,'
                     r'\s*"([^"]*)"\s*,\s*"([^"]*)"\s*\)')
    short = re.compile(r'X\(\s*([A-H])\s*,\s*(\d+)\s*,\s*"([^"]*)"\s*\)')
    pins = [dict(signal=m[1], pin=f'P{m[2]}{m[3]}', first=m[4], af=int(m[5]), function=m[6], net=m[7], other=m[8])
            for m in row.finditer(body('B3_PINS'))]
    unused = {f'P{m[1]}{m[2]}': m[3] for m in short.finditer(body('B3_UNUSED_PINS'))}
    reserved = {f'P{m[1]}{m[2]}': m[3] for m in short.finditer(body('B3_RESERVED_PINS'))}
    constants = {}
    for match in re.finditer(r'^#define\s+(B3_\w+)\s+\(?\s*(-?(?:0x[0-9a-fA-F]+|\d+))u?\s*\)?\s*(?://.*)?$', text, re.M):
        constants[match[1]] = int(match[2], 0)
    name = re.search(r'^#define\s+B3_BOARD_NAME\s+"([^"]*)"', text, re.M)
    constants['B3_BOARD_NAME'] = name[1] if name else ''
    return pins, unused, reserved, constants


def ohms(text):
    match = re.fullmatch(r'(\d+)([RkM])(\d*)', text or '')
    if not match:
        return None
    scale = {'R': 1.0, 'k': 1e3, 'M': 1e6}[match[2]]
    return (int(match[1]) + (int(match[3])/10**len(match[3]) if match[3] else 0.0))*scale


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_netlist(kicad_cli, project, scratch):
    """Netlist of a private copy of the schematic, made by KiCad itself."""
    with tempfile.TemporaryDirectory(dir=scratch) as name:
        copy = Path(name)
        for item in (PROJECT + '.kicad_sch', PROJECT + '.kicad_pro', PROJECT + '.kicad_sym', 'sym-lib-table'):
            if (project / item).is_file():
                shutil.copyfile(project / item, copy / item)
        target = copy / 'fresh.net'
        subprocess.run([str(kicad_cli), 'sch', 'export', 'netlist', '--format', 'kicadsexpr',
                        '--output', str(target), str(copy / (PROJECT + '.kicad_sch'))],
                       check=True, capture_output=True, text=True, cwd=str(copy), timeout=180)
        return Netlist(parse(target.read_text(encoding='utf-8')))


def compare(firmware, project, scratch, kicad_cli=None, accept=False, report=print):
    """Returns the number of disagreements between board.h and the KiCad project."""
    failures = []

    def check(ok, title, detail=''):
        report(('ok    ' if ok else 'FAIL  ') + title + (': ' + detail if detail and not ok else ''))
        if not ok:
            failures.append(title)
        return ok

    missing = [name for name in SOURCES if not (project / name).is_file()]
    if missing:
        report('FAIL  KiCad files not found in ' + str(project) + ': ' + ', '.join(missing))
        return 1
    hashes = {name: digest(project / name) for name in SOURCES}
    netlist = Netlist(parse((project / SOURCES[1]).read_text(encoding='utf-8')))
    schematic = parse((project / SOURCES[0]).read_text(encoding='utf-8'))
    board = Board(parse((project / SOURCES[2]).read_text(encoding='utf-8')))
    pins, unused, reserved, facts = header_facts((firmware / 'board.h').read_text(encoding='utf-8'))
    report(f'board.h ({facts["B3_BOARD_NAME"]}) against {project}')

    # ---- which board this is ---------------------------------------------------------------
    sheet_revision = value(node(schematic, 'title_block') or [], 'rev', '')
    layout_revision = (board.revision.split() or [''])[0]
    drawn = f'{PROJECT}-{sheet_revision}-{layout_revision}'
    check(bool(sheet_revision) and bool(layout_revision) and facts['B3_BOARD_NAME'] == drawn,
          f'board name of board.h is the one drawn: schematic revision {sheet_revision or "?"}, layout revision {layout_revision or "?"}',
          f'the title blocks give {drawn}, board.h says {facts["B3_BOARD_NAME"]}')
    # The letter printed on the board ("F405 / A") is what a person reads: say so when it
    # is not the revision of the title block.  Not a disagreement of the firmware.
    printed = [match[1] for layer, words in board.texts if layer.endswith('.SilkS')
               for match in [re.fullmatch(r'F405\s*/\s*(\w+)', words.strip())] if match]
    if printed and printed[0] != layout_revision:
        report(f'note  the silkscreen of the board reads "F405 / {printed[0]}", its title block says revision {layout_revision}')

    # ---- the three KiCad files describe one board -------------------------------------
    symbols = {}
    for symbol in nodes(schematic, 'symbol'):
        properties = {item[1]: item[2] for item in nodes(symbol, 'property')}
        reference = properties.get('Reference', '#')
        if not reference.startswith('#'):
            symbols[reference] = (properties.get('Value'), properties.get('Footprint'))
            if value(symbol, 'dnp', 'no') != 'no' or value(symbol, 'on_board', 'yes') != 'yes':
                check(False, f'{reference} is fitted', 'marked do-not-populate or not on the board')
    check(symbols == netlist.parts, f'netlist lists the {len(symbols)} parts of the schematic with the same values and footprints',
          str(sorted(set(symbols.items()) ^ set(netlist.parts.items()))[:4]))
    if kicad_cli:
        fresh = export_netlist(kicad_cli, project, scratch)
        check(fresh.connectivity() == netlist.connectivity() and fresh.parts == netlist.parts,
              f'KiCad exports the same {len(netlist.members)} nets from the schematic')
    else:
        # A file time proves nothing (a copy is always new): say so, do not fail.
        try:
            exported = datetime.strptime(netlist.date, '%Y-%m-%dT%H:%M:%S%z').timestamp()
        except ValueError:
            exported = 0.0
        newer = (project / SOURCES[0]).stat().st_mtime > exported + 2
        report('note  the nets of the schematic were not re-derived'
               + (' and the schematic file is newer than the netlist export' if newer else '')
               + ' (pass --kicad-cli to export them with KiCad)')
    pad_faults = []
    pad_count = 0
    for reference, footprint in board.footprints.items():
        for number, pad_nets in footprint['pads'].items():
            if number == '':
                continue
            pad_count += 1
            expected = netlist.net_of.get((reference, number))
            if pad_nets != {expected}:
                pad_faults.append(f'{reference}.{number} {sorted(map(str, pad_nets))} != {expected}')
    absent = [f'{ref}.{pin}' for (ref, pin) in netlist.net_of if pin not in board.footprints.get(ref, {'pads': {}})['pads']]
    check(not pad_faults and not absent, f'all {pad_count} numbered pads of the board carry the net of the netlist',
          '; '.join((pad_faults + absent)[:5]))
    parts_on_board = {ref: (fp['value'], fp['id']) for ref, fp in board.footprints.items()}
    check(parts_on_board == netlist.parts, 'board and netlist hold the same parts, values and footprints',
          str(sorted(set(parts_on_board.items()) ^ set(netlist.parts.items()))[:4]))

    # ---- MCU pins -----------------------------------------------------------------------
    mcu = netlist.parts.get('U1', ('', ''))
    check(mcu[0].startswith('STM32F405RG') and 'LQFP-64' in mcu[1], 'U1 is an STM32F405RG in LQFP-64', str(mcu))
    mcu_pins = {netlist.function[pin]: pin for pin in netlist.function
                if pin[0] == 'U1' and re.fullmatch(r'P[A-H]\d+', netlist.function[pin])}
    wrong = []
    for row in pins:
        pin = mcu_pins.get(row['pin'])
        other = tuple(row['other'].split('.', 1))
        if pin is None:
            wrong.append(f'{row["signal"]}: U1 has no pin {row["pin"]}')
        elif netlist.net_of[pin] != row['net']:
            wrong.append(f'{row["signal"]}: {row["pin"]} is on {netlist.net_of[pin]}, not {row["net"]}')
        elif netlist.net_of.get(other) != row['net']:
            wrong.append(f'{row["signal"]}: {row["other"]} is on {netlist.net_of.get(other)}, not {row["net"]}')
    check(not wrong, f'{len(pins)} signals of board.h are on the MCU pins and nets of the netlist', '; '.join(wrong[:6]))
    listed = [row['pin'] for row in pins] + list(unused) + list(reserved)
    double = sorted({pin for pin in listed if listed.count(pin) > 1})
    forgotten = sorted(set(mcu_pins) - set(listed))
    invented = sorted(set(listed) - set(mcu_pins))
    check(not (double or forgotten or invented), f'every one of the {len(mcu_pins)} port pins of U1 is accounted for once',
          f'twice {double}, missing {forgotten}, not on the chip {invented}')
    wrong = []
    for name, expected in {**unused, **reserved}.items():
        actual = netlist.net_of.get(mcu_pins.get(name), '?')
        if (expected == '-') != actual.startswith('unconnected-') or (expected != '-' and actual != expected):
            wrong.append(f'{name}: {actual}, board.h says {expected}')
    check(not wrong, 'pins the firmware leaves alone carry the nets board.h names (open pins are open)', '; '.join(wrong[:6]))
    alternates = {}
    library = node(schematic, 'lib_symbols')
    stack = [item for item in nodes(library, 'symbol') if 'STM32F405' in item[1]]
    while stack:
        current = stack.pop()
        for item in current:
            if isinstance(item, list) and item:
                if item[0] == 'pin':
                    alternates[value(item, 'name')] = {alt[1] for alt in nodes(item, 'alternate')}
                else:
                    stack.append(item)
    wrong = []
    for row in pins:
        function = row['function']
        if function == 'GPIO':
            continue
        if function not in alternates.get(row['pin'], set()):
            wrong.append(f'{row["pin"]} cannot be {function}')
        family = function.rsplit('_', 1)[0]
        if family in ALTERNATE and row['af'] != ALTERNATE[family]:
            wrong.append(f'{function} is AF{ALTERNATE[family]}, board.h says AF{row["af"]}')
    check(bool(alternates) and not wrong, 'each peripheral function is one the symbol of U1 offers on that pin, with its AF number',
          '; '.join(wrong[:6]) or 'no pin alternates in the schematic')

    by_signal = {row['signal']: row for row in pins}

    def net(signal):
        return by_signal[signal]['net']

    # ---- signal chains, dividers, straps, polarities -------------------------------------
    chains = []
    for signal, resistor, target in (('ESC', 'R11', ('J3', '3')), ('SERVO_L', 'R5', ('J1', '1')), ('SERVO_R', 'R6', ('J2', '1'))):
        far = netlist.other_side(resistor, net(signal))
        if far is None or netlist.net_of.get(target) != far:
            chains.append(f'{signal} does not reach {target[0]}.{target[1]} through {resistor}')
    check(not chains, 'ESC and servo signals reach J3.3, J1.1 and J2.1 through their series resistors', '; '.join(chains))
    wrong = []
    for name, top, bottom, source, signal in (('VBAT', 'R1', 'R2', 'VBAT', 'VBAT_ADC'), ('SERVO', 'R3', 'R4', '5V_SERVO', 'SERVO_ADC'),
                                              ('VBUS', 'R9', 'R10', 'VBUS', 'VBUS')):
        sense = net(signal)
        if netlist.other_side(top, sense) != source or netlist.other_side(bottom, sense) != 'GND':
            wrong.append(f'{name}: {top}/{bottom} do not divide {source} onto {sense}')
        values = (ohms(netlist.parts[top][0]), ohms(netlist.parts[bottom][0]))
        stated = (facts.get(f'B3_{name}_TOP_OHM'), facts.get(f'B3_{name}_BOTTOM_OHM'))
        if values != stated:
            wrong.append(f'{name}: {values} ohm on the board, {stated} in board.h')
    check(not wrong, 'battery, servo-rail and VBUS dividers have the resistors board.h states', '; '.join(wrong))
    crystal = re.fullmatch(r'(\d+)MHz', netlist.parts['Y1'][0] or '')
    check(bool(crystal) and int(crystal[1])*1000000 == facts.get('B3_HSE_HZ') and netlist.net_of.get(('Y1', '1')) == '/HSE_IN',
          f'crystal Y1 ({netlist.parts["Y1"][0]}) is the HSE frequency of board.h')
    sdo = netlist.net_of.get(('U4', netlist.pin_named('U4', 'SDO')))
    csb = netlist.net_of.get(('U4', netlist.pin_named('U4', 'CSB')))
    address = 0x76 if sdo == 'GND' else 0x77
    check(netlist.parts['U4'][0] == 'DPS310' and csb not in (None, 'GND') and address == facts.get('B3_DPS310_ADDRESS'),
          f'barometer U4 answers at 0x{address:02x} (SDO on {sdo}, CSB on {csb})', f'board.h says 0x{facts.get("B3_DPS310_ADDRESS", 0):02x}')
    grounded = netlist.net_of.get(('U2', '9')) == 'GND' and netlist.net_of.get(('U2', '7')) == 'GND'
    check(grounded == bool(facts.get('B3_ICM_PIN9_GROUNDED')), 'pins 7 and 9 of the ICM-42688-P are grounded as board.h says')
    quiet = [name for name in (net('IMU1_INT'), net('IMU2_INT')) if len(netlist.members[name]) != 2]
    check(not quiet, 'the two IMU interrupt nets join one sensor pin to one MCU pin (no pull resistor: the sensors drive them)', str(quiet))
    wrong = []
    for signal, part, colour in (('LED_RED', 'D5', 'red'), ('LED_GREEN', 'D6', 'green')):
        cathode = netlist.net_of.get((part, netlist.pin_named(part, 'K')))
        anode = netlist.net_of.get((part, netlist.pin_named(part, 'A')))
        feeds = {netlist.other_side(ref, anode) for (ref, _pin) in netlist.members.get(anode, ()) if ref.startswith('R')}
        lit_low = cathode == net(signal) and '+3V3' in feeds
        if netlist.parts[part][0] != colour or lit_low != (facts.get('B3_LED_ON_LEVEL') == 0):
            wrong.append(f'{part} ({netlist.parts[part][0]}): cathode on {cathode}, anode fed from {sorted(map(str, feeds))}')
    check(not wrong, 'D5 is red, D6 green, and both light on the level board.h names', '; '.join(wrong))
    gate = netlist.net_of.get(('Q1', netlist.pin_named('Q1', 'G')))
    source = netlist.net_of.get(('Q1', netlist.pin_named('Q1', 'S')))
    check(gate == net('BUZZER') and source == 'GND' and facts.get('B3_BUZZER_ON_LEVEL') == 1,
          'buzzer pads are switched to ground by an N-FET whose gate is the BUZZER pin')
    check(netlist.parts['U5'][0].startswith('W25Q128'), 'log flash U5 is a W25Q128 (the JEDEC identity storage.c expects)',
          netlist.parts['U5'][0])
    wrong = [f'{ref}.{index + 1} is on {netlist.net_of.get((ref, str(index + 1)))}, not {name}'
             for ref, names in CONNECTORS.items() for index, name in enumerate(names)
             if netlist.net_of.get((ref, str(index + 1))) != name]
    for ref in ('J1', 'J2'):
        if netlist.net_of.get((ref, '2')) != '5V_SERVO' or netlist.net_of.get((ref, '3')) != 'GND':
            wrong.append(f'{ref}: pins 2 and 3 are not servo supply and ground')
    for ref in CENTRE_OUT:
        places = board.footprints[ref]['pad_places']
        order = [abs(places[str(index)][1]) for index in range(1, len([p for p in places if p.isdigit()]) + 1)]
        if order != sorted(order):
            wrong.append(f'{ref}: pin 1 is not the pin nearest the centre line')
    check(not wrong, 'connector pins carry the nets of the README, pin 1 nearest the centre line', '; '.join(wrong[:5]))

    # ---- where and how the IMUs are mounted -----------------------------------------------
    check(abs(board.size[0] - 36) < 0.01 and abs(board.size[1] - 36) < 0.01 and board.thickness == 1600,
          'outline is 36 x 36 mm, board 1.6 mm thick', f'{board.size[0]:g} x {board.size[1]:g} mm, {board.thickness/1000:g} mm')
    for index, reference in ((1, 'U2'), (2, 'U3')):
        footprint = board.footprints[reference]
        part = footprint['value']
        chip = IMU_CHIPS.get(part, {'pin1': (0, 0), 'height': 0})
        on_top, square, centred, corner = mounting(footprint)
        # The chip's axes follow from where its pin 1 lies, whatever the footprint and its rotation.
        quarters = quarter_turns(chip['pin1'], corner) if square and all(corner) else None
        place = footprint['place']
        stated = tuple(facts.get(f'B3_IMU{index}_{axis}_UM') for axis in 'XYZ')
        # board.h gives the height above the mid-plane: inside the package that lies on the top face.
        in_package = stated[2] is not None and board.thickness/2 <= stated[2] <= board.thickness/2 + chip['height']
        check(part in IMU_CHIPS and on_top and centred and quarters is not None and place == stated[:2] and in_package
              and quarters == facts.get(f'B3_IMU{index}_QUARTERS') and math.hypot(*place) <= 8000,
              f'{reference} {part}: {"component side" if on_top else "NOT on the component side"}, pad 1 at the '
              f'({"-+"[corner[0] > 0]}x, {"-+"[corner[1] > 0]}y) corner, centre at ({place[0]/1000:+.2f}, {place[1]/1000:+.2f}) mm, '
              f'{quarters} quarter turn(s) from chip to board axes',
              f'board.h says {stated} um and {facts.get(f"B3_IMU{index}_QUARTERS")} quarter turn(s); '
              f'the package reaches from {board.thickness//2} to {board.thickness//2 + chip["height"]} um above the mid-plane')

    # ---- which revision this was ------------------------------------------------------------
    reference_file = firmware / REFERENCE
    if accept and not failures:
        record = {'board': facts['B3_BOARD_NAME'], 'compared': datetime.now(timezone.utc).isoformat(timespec='seconds'),
                  'sha256': hashes}
        reference_file.write_text(json.dumps(record, indent=1) + '\n', encoding='utf-8')
        report('note  recorded the hashes of the compared files in ' + str(reference_file))
    elif reference_file.is_file():
        record = json.loads(reference_file.read_text(encoding='utf-8'))
        changed = [name for name in SOURCES if record.get('sha256', {}).get(name) != hashes[name]]
        if changed:
            report('note  changed since the comparison recorded on ' + record.get('compared', '?') + ': ' + ', '.join(changed)
                   + ' (the checks above are what counts; --accept records the new files)')
        else:
            report('note  the three files are the ones compared on ' + record.get('compared', '?'))
    report(f'{len(failures)} disagreement(s)' if failures else 'board.h agrees with the KiCad project')
    return len(failures)
